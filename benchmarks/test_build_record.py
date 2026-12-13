"""Tests for build_record.py on small CMake build directories, made by hand."""

import json
import shlex
import sys
from pathlib import Path

import pytest
from build_record import append_block, main, missing_flags

FLAGS = "-O3 -march=native -DNDEBUG -flto=auto"


def make_build_dir(tmp_path: Path, compile_flags: str, link_flags: str) -> Path:
    """A Makefiles build of target `tool`, of two units, and of another one."""
    build = tmp_path / "src" / "build"
    (build / "CMakeFiles" / "tool.dir").mkdir(parents=True)
    (build / "CMakeCache.txt").write_text(
        "# a comment\n"
        f"CMAKE_CXX_COMPILER:FILEPATH={sys.executable}\n"
        "CMAKE_GENERATOR:INTERNAL=Unix Makefiles\n"
        f"CMAKE_HOME_DIRECTORY:INTERNAL={build.parent}\n"
    )
    entries = [
        {
            "directory": str(build),
            "command": f"c++ -I{build.parent}/inc {flags} "
            f"-o CMakeFiles/{target}.dir/{unit}.o -c {build.parent}/{unit}",
            "file": f"{build.parent}/{unit}",
        }
        for target, unit, flags in (
            ("tool", "a.cpp", compile_flags),
            ("tool", "b.cpp", compile_flags),
            ("tool-nosimd", "a.cpp", "-O0"),
        )
    ]
    (build / "compile_commands.json").write_text(json.dumps(entries))
    (build / "CMakeFiles" / "tool.dir" / "link.txt").write_text(
        f"c++ {link_flags} a.o b.o -o tool\n"
    )
    return build


def test_records_a_benchmark_build_once(tmp_path: Path) -> None:
    build = make_build_dir(tmp_path, FLAGS, "-O3 -march=native -flto=auto")
    out = tmp_path / "r.build.txt"
    assert main([str(out), str(build), "tool"]) == 0
    text = out.read_text()
    assert text.count("compile tool: ") == 1  # both units', without their names
    assert f"compile tool: c++ -I<source>/inc {FLAGS}\n" in text
    assert "link tool: c++ -O3 -march=native -flto=auto a.o b.o -o tool\n" in text
    assert "compiler: " in text and "Python" in text  # its --version
    assert text.endswith("benchmark flags: yes\n")
    assert str(tmp_path) not in text
    assert main([str(out), str(build), "tool"]) == 0
    assert out.read_text() == text


def test_another_build_adds_a_block(tmp_path: Path) -> None:
    out = tmp_path / "r.build.txt"
    for block in ("a: 1\n", "a: 2\n", "a: 2\n", "a: 1\n"):
        append_block(out, block)
    lines = out.read_text().splitlines()
    assert [line for line in lines if line.startswith("a")] == ["a: 1", "a: 2", "a: 1"]


def test_says_what_is_missing(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    build = make_build_dir(tmp_path, "-O3 -march=native -DNDEBUG", "-O2")
    out = tmp_path / "r.build.txt"
    assert main([str(out), str(build), "tool"]) == 1
    lacks = "compile tool lacks -flto; link tool lacks -O3 -march=native -flto"
    assert f"benchmark flags: {lacks}\n" in out.read_text()
    assert lacks in capsys.readouterr().err


@pytest.mark.parametrize(
    ("args", "link", "missing"),
    [
        (FLAGS, False, []),
        (f"{FLAGS} -O2", False, ["-O3"]),  # the last -O wins
        (f"-O2 {FLAGS}", False, []),
        ("-O3 -flto", False, ["-march=native", "-DNDEBUG"]),
        ("-O3 -march=native -flto=thin", True, []),
        ("-O3 -march=native -fno-lto", True, ["-flto"]),
    ],
)
def test_missing_flags(args: str, link: bool, missing: list[str]) -> None:
    assert missing_flags(shlex.split(args), link=link) == missing


def test_an_unreadable_build_ends_the_last_block(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Rows from it must not read as the recorded build's."""
    build = make_build_dir(tmp_path, FLAGS, FLAGS)
    out = tmp_path / "r.build.txt"
    assert main([str(out), str(build), "tool"]) == 0
    assert main([str(out), str(tmp_path), "tool"]) == 2
    assert out.read_text().endswith("Z\nbuild not recorded: tool\n")
    assert "no CMakeCache.txt" in capsys.readouterr().err


def test_link_line_from_ninja(tmp_path: Path) -> None:
    """Ninja lists a target's commands in order, its own link last."""
    build = make_build_dir(tmp_path, FLAGS, "-O0")
    ninja = tmp_path / "ninja"
    ninja.write_text(
        "#!/bin/sh\n"
        f'[ "$*" = "-C {build} -t commands tool" ] || exit 1\n'
        'echo "c++ -O0 -c a.cpp"\n'
        'echo ": && c++ -O3 -march=native -flto a.o -o tool && :"\n'
    )
    ninja.chmod(0o755)
    cache = build / "CMakeCache.txt"
    cache.write_text(
        cache.read_text().replace("Unix Makefiles", "Ninja")
        + f"CMAKE_MAKE_PROGRAM:FILEPATH={ninja}\n"
    )
    out = tmp_path / "r.build.txt"
    assert main([str(out), str(build), "tool"]) == 0
    assert "link tool: c++ -O3 -march=native -flto a.o -o tool\n" in out.read_text()
