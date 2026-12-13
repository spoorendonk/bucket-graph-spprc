#!/usr/bin/env python3
"""Record how a CMake build compiled and linked its targets.

Usage: build_record.py OUT BUILD_DIR TARGET...

Reads the compiler, the compile lines and the link line of each TARGET from a
configured BUILD_DIR (Ninja or Makefiles, with compile_commands.json) and says
whether they have the benchmark flags: -O3 as the last -O, -march=native,
-DNDEBUG, and link-time optimization at compile and link (#283). OUT gets a
block with all that unless its last block already says the same, so a CSV's
record lists each build that wrote rows, from its date on.

The lines are what BUILD_DIR is configured to run now, not read from the
binary: after a reconfigure without a build, or with one that failed, the
binary is still the old one. So build after configuring, before a timed run.

Exits 0 with the benchmark flags, 1 without them, and 2 when BUILD_DIR cannot
be read: the block then says so, since the rows that follow are not the last
block's.
"""

from __future__ import annotations  # a macOS python3 may be 3.9

import json
import re
import shlex
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path


class RecordError(Exception):
    """A build directory that does not say how it builds."""


def read_cache(build: Path) -> dict[str, str]:
    """CMakeCache.txt's entries, without their types."""
    try:
        text = (build / "CMakeCache.txt").read_text()
    except OSError as e:
        raise RecordError(f"no CMakeCache.txt in {build}") from e
    return dict(re.findall(r"^([^#/\s][^:=]*):[^=]*=(.*)$", text, re.MULTILINE))


def compile_lines(build: Path, target: str) -> list[list[str]]:
    """The distinct compile commands of target, without their file names."""
    try:
        entries = json.loads((build / "compile_commands.json").read_text())
    except (OSError, ValueError) as e:
        raise RecordError(f"no compile_commands.json in {build}") from e
    lines: list[list[str]] = []
    for entry in entries:
        args = shlex.split(entry["command"])
        if not any(f"/{target}.dir/" in f"/{a}" for a in args):
            continue
        kept: list[str] = []
        skip = False
        for a in args:
            if skip or a in ("-o", "-c"):
                skip = not skip
            else:
                kept.append(a)
        if kept not in lines:
            lines.append(kept)
    if not lines:
        raise RecordError(f"no compile command of {target} in {build}")
    return lines


def link_line(build: Path, cache: dict[str, str], target: str) -> list[str]:
    """The command that links target."""
    if cache.get("CMAKE_GENERATOR") == "Ninja":
        cmd = [cache["CMAKE_MAKE_PROGRAM"], "-C", str(build), "-t", "commands", target]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode == 0 and res.stdout.strip():
            # Ninja's link rule is `: && c++ ... && :`.
            last = shlex.split(res.stdout.strip().splitlines()[-1])
            return [a for a in last if a not in (":", "&&")]
    else:
        for path in build.glob(f"**/CMakeFiles/{target}.dir/link.txt"):
            return shlex.split(path.read_text().splitlines()[0])
    raise RecordError(f"no link command of {target} in {build}")


def missing_flags(args: list[str], *, link: bool) -> list[str]:
    """The benchmark flags args lacks."""
    levels = [a for a in args if re.fullmatch(r"-O\w*", a)]
    missing = [] if levels and levels[-1] == "-O3" else ["-O3"]
    wanted = ["-march=native"] if link else ["-march=native", "-DNDEBUG"]
    missing += [f for f in wanted if f not in args]
    if not any(a == "-flto" or a.startswith("-flto=") for a in args):
        missing.append("-flto")
    return missing


def compiler_version(cxx: str) -> str:
    try:
        res = subprocess.run([cxx, "--version"], capture_output=True, text=True, check=False)
    except OSError as e:
        raise RecordError(f"{cxx}: {e.strerror}") from e
    return (res.stdout.splitlines() or ["unknown version"])[0]


def record(build: Path, targets: list[str]) -> tuple[str, list[str]]:
    """The block for targets, and what they lack of the benchmark flags."""
    cache = read_cache(build)
    cxx = cache.get("CMAKE_CXX_COMPILER", "")
    lines = [f"compiler: {cxx}: {compiler_version(cxx)}"]
    lacks: list[str] = []
    for target in targets:
        steps = [("compile", args) for args in compile_lines(build, target)]
        steps.append(("link", link_line(build, cache, target)))
        for step, args in steps:
            lines.append(f"{step} {target}: {shlex.join(args)}")
            if missing := missing_flags(args, link=step == "link"):
                lacks.append(f"{step} {target} lacks {' '.join(missing)}")
    lines.append(f"benchmark flags: {'; '.join(lacks) or 'yes'}")
    block = "\n".join(lines) + "\n"
    # Where the trees sit is this machine's business; the build is often
    # inside the source.
    for path, name in (
        (build.resolve(), "<build>"),
        (cache.get("CMAKE_HOME_DIRECTORY"), "<source>"),
    ):
        if path:
            block = block.replace(str(path), name)
    return block, lacks


def append_block(out: Path, block: str) -> None:
    """Adds block to out, dated, unless out already ends with it."""
    old = out.read_text() if out.exists() else ""
    last = re.split(r"^# .*\n", old, flags=re.MULTILINE)[-1]
    if last == block:
        return
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    gap = "\n" if old else ""
    out.write_text(f"{old}{gap}# {stamp}\n{block}")


def main(argv: list[str]) -> int:
    if len(argv) < 3:
        print("usage: build_record.py OUT BUILD_DIR TARGET...", file=sys.stderr)
        return 2
    try:
        block, lacks = record(Path(argv[1]), argv[2:])
    except RecordError as e:
        print(f"Note: build not recorded: {e}", file=sys.stderr)
        # Not the reason, whose path is this machine's business.
        append_block(Path(argv[0]), f"build not recorded: {' '.join(argv[2:])}\n")
        return 2
    append_block(Path(argv[0]), block)
    if lacks:
        print(f"Note: not the benchmark flags: {'; '.join(lacks)}", file=sys.stderr)
    return 1 if lacks else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
