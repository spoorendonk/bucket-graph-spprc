"""Tests for merge_repetitions.py, on the run scripts' CSV columns."""

from __future__ import annotations

import itertools
import subprocess
import sys
from pathlib import Path

import pytest

# Resolved the same way as in test_compute_means.py: pytest puts benchmarks/ first.
from compute_means import Row
from merge_repetitions import MergeError, merge

SCRIPT = Path(__file__).parent / "merge_repetitions.py"
BG = "instance,set,ng,mode,cost,paths,time_s,timestamp,status,solve_s,wall_s,peak_kib"
PW = (
    "instance,set,ng,algo,parallel,status,cost,time_s,cost_scale,timestamp,"
    "wall_s,peak_kib,setup_solve_s"
)


def _bg(
    status: str = "OK", time: str = "", cost: str = "-5.000", wall: str = "1.0", kib: str = "100"
) -> str:
    """A run_benchmarks.sh row of instance A."""
    if status != "OK":
        return f"A,spprclib,8,para_bidir_vec,,,,t,{status},,{wall},{kib}"
    return f"A,spprclib,8,para_bidir_vec,{cost},1,{time},t,OK,{time},{wall},{kib}"


def _merge(tmp_path: Path, runs: list[list[str]], header: str = BG) -> list[Row]:
    """Merge the warm-up `runs[0]` and the repetitions after it."""
    paths = []
    for i, rows in enumerate(runs):
        paths.append(tmp_path / f"run{i}.csv")
        paths[-1].write_text("\n".join([header, *rows]) + "\n")
    return merge(paths[0], paths[1:])[1]


def test_median_of_each_time(tmp_path: Path) -> None:
    # Numbers, not text: 10.0 is the slowest. The warm-up's own 0.5 is out of
    # the median, its peak memory in.
    reps = [
        [_bg(time="10.0", wall="11.0", kib="120")],
        [_bg(time="9.0", wall="9.5")],
        [_bg(time="2.0", wall="2.5", kib="")],
    ]
    (row,) = _merge(tmp_path, [[_bg(time="0.5", kib="300")], *reps])
    assert (row["status"], row["cost"], row["time_s"], row["solve_s"]) == (
        "OK",
        "-5.000",
        "9.0",
        "9.0",
    )
    assert row["wall_s"] == "9.5" and row["peak_kib"] == "300"


def test_solved_with_two_of_three_at_the_slower_time(tmp_path: Path) -> None:
    # The run that timed out counts as 120 s, so the median is the slower of two.
    reps = [[_bg("TIMEOUT", wall="120.1")], [_bg(time="80.0")], [_bg(time="100.0")]]
    (row,) = _merge(tmp_path, [[_bg(time="90.0")], *reps])
    assert (row["status"], row["time_s"], row["paths"]) == ("OK", "100.0", "1")


@pytest.mark.parametrize("order", list(itertools.permutations(range(3))))
def test_unsolved_with_one_of_three(tmp_path: Path, order: tuple[int, ...]) -> None:
    reps = [[_bg(time="80.0")], [_bg("CAPPED")], [_bg("TIMEOUT")]]
    (row,) = _merge(tmp_path, [[_bg(time="90.0")], *(reps[i] for i in order)])
    assert row["status"] == "CAPPED"
    assert {row[c] for c in ("cost", "paths", "time_s", "solve_s")} == {""}


def test_runs_of_two_resource_orders_are_refused(tmp_path: Path) -> None:
    def run(order: str) -> list[str]:
        return [f"{_bg(time='1.0').replace('spprclib', 'ng8')},{order}"]

    header = BG + ",first_resource"
    (row,) = _merge(tmp_path, [run("time")] * 4, header)
    assert row["first_resource"] == "time"
    with pytest.raises(MergeError, match=r"A ng8 8 .*first_resource differs"):
        _merge(tmp_path, [run("time"), run("time"), run("capacity"), run("time")], header)


def test_a_row_the_warmup_did_not_finish_stands(tmp_path: Path) -> None:
    (row,) = _merge(tmp_path, [[_bg("TIMEOUT", kib="900")], [], [], []])
    assert row["status"] == "TIMEOUT" and row["peak_kib"] == "900"


def test_pathwyse_rows_by_algorithm_and_their_setup_time(tmp_path: Path) -> None:
    def rows(default: str, bucket: str) -> list[str]:
        return [
            f"A,spprclib,8,{a},1,OK,-5.000000,{t},1,t,1.0,100,{t}5"
            for a, t in (("PWDefault", default), ("PWBucket", bucket))
        ]

    runs = [rows("9.0", "9.0"), rows("1.0", "4.0"), rows("2.0", "6.0"), rows("3.0", "5.0")]
    merged = _merge(tmp_path, runs, PW)
    assert [(r["algo"], r["time_s"], r["setup_solve_s"]) for r in merged] == [
        ("PWDefault", "2.0", "2.05"),
        ("PWBucket", "5.0", "5.05"),
    ]


def test_pathwyse_without_the_patch_has_no_setup_time(tmp_path: Path) -> None:
    row = "A,spprclib,8,PWBucket,1,OK,-5.000000,1.0,1,t,1.0,100,"
    assert _merge(tmp_path, [[row]] * 4, PW)[0]["setup_solve_s"] == ""
    with pytest.raises(MergeError, match="setup_solve_s on some runs only"):
        _merge(tmp_path, [[row], [row], [row + "2.0"], [row]], PW)


@pytest.mark.parametrize(
    ("reps", "message"),
    [
        ([[_bg(time="1.0")], [_bg(time="1.0")], []], "A spprclib 8 para_bidir_vec: not in .*run3"),
        ([[_bg(time="1.0")], [_bg(time="1.0", cost="-5.002")], [_bg(time="1.0")]], "costs differ"),
        ([[_bg(time="1.0")], [_bg("UNPARSED")], [_bg(time="1.0")]], "UNPARSED is no result"),
        ([[_bg(time="1.0")], [_bg("ERROR(143)")], [_bg(time="1.0")]], "is no result"),
        ([[_bg(time="1.0")], [_bg(time="1.0")]], "must be odd"),
        ([[_bg(time="1.0")] * 2, [_bg(time="1.0")], [_bg(time="1.0")]], "two rows for"),
    ],
)
def test_refused(tmp_path: Path, reps: list[list[str]], message: str) -> None:
    with pytest.raises(MergeError, match=message):
        _merge(tmp_path, [[_bg(time="1.0")], *reps])


def test_a_row_the_warmup_lacks_or_did_not_finish_is_refused_in_a_repetition(
    tmp_path: Path,
) -> None:
    ok = [_bg(time="1.0")]
    with pytest.raises(MergeError, match=r"is not in .*run0"):
        _merge(tmp_path, [[], ok, ok, ok])
    with pytest.raises(MergeError, match="repeated, though its warm-up is TIMEOUT"):
        _merge(tmp_path, [[_bg("TIMEOUT")], ok, ok, ok])


def test_command_line(tmp_path: Path) -> None:
    runs = []
    for i, r in enumerate((_bg(time="1.0"), _bg("ERROR(137)"), _bg(time="1.0"), _bg(time="2.0"))):
        runs.append(tmp_path / f"run{i}.csv")
        runs[-1].write_text(f"{BG}\n{r}\n")
    out = tmp_path / "new" / "merged.csv"
    command = [sys.executable, str(SCRIPT), "--warmup", str(runs[0]), "--out", str(out)]
    done = subprocess.run(
        [*command, *map(str, runs[1:])], capture_output=True, text=True, check=True
    )
    assert "killed (137, out of memory?): A spprclib 8 para_bidir_vec" in done.stderr
    assert out.read_text() == f"{BG}\n{_bg(time='2.0')}\n"
    # Refused: nothing written over the old file.
    runs[1].write_text(f"{BG}\n{_bg('UNPARSED')}\n")
    before = out.read_text()
    failed = subprocess.run([*command, str(runs[1])], capture_output=True, text=True)
    assert failed.returncode == 1 and "UNPARSED is no result" in failed.stderr
    assert out.read_text() == before
