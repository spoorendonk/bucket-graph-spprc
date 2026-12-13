#!/usr/bin/env python3
"""Run a command and record its process wall time and peak memory.

Usage: measure.py OUT CMD [ARG...]

Writes one line to OUT, `<wall_s> <peak_kib>`: the wall time around CMD in
seconds, to the microsecond, and the peak resident memory in KiB of CMD or the
largest process under it. The memory comes from GNU time (`/usr/bin/time -f
%M`) and so only on Linux where that is installed; elsewhere it is left out
and the line holds the time alone. CMD's input, output and exit status pass
through, a death by signal N as 128+N, as a shell gives it.

The wall time holds the start of CMD and of GNU time besides CMD's own run, a
few milliseconds in all.
"""

from __future__ import annotations  # a macOS python3 may be 3.9

import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path

GNU_TIME = Path("/usr/bin/time")

# The line GNU time writes before its format's when the command was killed.
KILLED = re.compile(r"^Command terminated by signal (\d+)$", re.MULTILINE)


def gnu_time() -> Path | None:
    """GNU time, where there is one: macOS's /usr/bin/time has no -f."""
    if sys.platform.startswith("linux") and os.access(GNU_TIME, os.X_OK):
        return GNU_TIME
    return None


def timed(cmd: list[str]) -> tuple[int, float]:
    """cmd's exit status as a shell gives it, and its wall time in seconds."""
    start = time.perf_counter_ns()
    try:
        rc = subprocess.run(cmd, check=False).returncode
    except OSError as e:
        print(f"measure.py: {cmd[0]}: {e.strerror}", file=sys.stderr)
        rc = 127 if isinstance(e, FileNotFoundError) else 126
    wall = (time.perf_counter_ns() - start) / 1e9
    return (128 - rc if rc < 0 else rc), wall


def measure(cmd: list[str], time_cmd: Path | None) -> tuple[int, float, int | None]:
    """cmd's exit status, wall time in seconds and peak memory in KiB.

    The memory is not this process's own getrusage(RUSAGE_CHILDREN): a child
    keeps its parent's peak across exec, so Python's 10 MB or more would be a
    floor under a solver that needs less.
    """
    if time_cmd is None:
        return *timed(cmd), None
    with tempfile.TemporaryDirectory() as tmp:
        report = Path(tmp) / "time"
        rc, wall = timed([str(time_cmd), "-o", str(report), "-f", "%M", *cmd])
        text = report.read_text() if report.exists() else ""
    # An older GNU time exits with the bare signal number, which reads as an
    # ordinary failure.
    if killed := KILLED.search(text):
        rc = 128 + int(killed[1])
    last = text.split("\n")[-2] if text.endswith("\n") else ""
    return rc, wall, int(last) if last.isdigit() else None


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print("usage: measure.py OUT CMD [ARG...]", file=sys.stderr)
        return 2
    rc, wall, peak = measure(argv[1:], gnu_time())
    Path(argv[0]).write_text(f"{wall:.6f}{'' if peak is None else f' {peak}'}\n")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
