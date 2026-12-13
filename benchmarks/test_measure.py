"""Tests for measure.py (#282): the command's output and status pass through, and
the memory is the command's, not Python's own. GNU time is a stand-in where
the host has none, as on macOS."""

import subprocess
import sys
from pathlib import Path

import pytest
from measure import gnu_time, measure

SCRIPT = Path(__file__).parent / "measure.py"

# GNU time as `time -o FILE -f %M CMD...`: 1234 KiB, and the line it writes
# before the format's for a failure. Like an older GNU time, it exits with the
# bare number of the signal that killed the command.
FAKE_TIME = """#!/bin/sh
out="$2"
shift 4
"$@"
rc=$?
if [ $rc -gt 128 ]; then
  rc=$((rc - 128))
  echo "Command terminated by signal $rc" >"$out"
elif [ $rc -gt 0 ]; then
  echo "Command exited with non-zero status $rc" >"$out"
else
  : >"$out"
fi
echo 1234 >>"$out"
exit $rc
"""


def _fake_time(tmp_path: Path) -> Path:
    p = tmp_path / "time"
    p.write_text(FAKE_TIME)
    p.chmod(0o755)
    return p


@pytest.mark.parametrize(
    ("script", "status"), [("exit 0", 0), ("exit 3", 3), ("exit 124", 124), ("kill -9 $$", 137)]
)
def test_status_with_and_without_gnu_time(tmp_path: Path, script: str, status: int) -> None:
    cmd = ["sh", "-c", script]
    rc, wall, peak = measure(cmd, None)
    assert (rc, peak) == (status, None)
    assert wall > 0
    rc, _, peak = measure(cmd, _fake_time(tmp_path))
    assert (rc, peak) == (status, 1234)


def test_missing_command_is_127(capsys: pytest.CaptureFixture[str]) -> None:
    rc, _, peak = measure(["/nonexistent/solver"], None)
    assert (rc, peak) == (127, None)
    assert "/nonexistent/solver" in capsys.readouterr().err


def test_command_line(tmp_path: Path) -> None:
    out = tmp_path / "out"
    cmd = ["sh", "-c", "cat; echo err >&2; sleep 0.2; exit 5"]
    res = subprocess.run(
        [sys.executable, str(SCRIPT), str(out), *cmd], input="in", capture_output=True, text=True
    )
    assert (res.returncode, res.stdout, res.stderr) == (5, "in", "err\n")
    fields = out.read_text().split()
    assert 0.2 <= float(fields[0]) < 10
    assert len(fields[0].split(".")[1]) == 6
    assert len(fields) == (1 if gnu_time() is None else 2)


def test_usage(tmp_path: Path) -> None:
    res = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path / "out")], capture_output=True)
    assert res.returncode == 2
    assert not (tmp_path / "out").exists()


@pytest.mark.skipif(gnu_time() is None, reason="needs GNU time")
def test_memory_is_the_commands_not_pythons() -> None:
    _, _, small = measure(["true"], gnu_time())
    _, _, large = measure([sys.executable, "-c", "x = bytearray(80 << 20)"], gnu_time())
    assert small is not None
    assert large is not None
    assert small < 8 << 10
    assert large > 80 << 10
