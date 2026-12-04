"""Tests for run_benchmarks.sh's CSV: each row records its run's status (#157),
so a failed run is not read as a timeout, nor a solve the label cap cut as an
exact one (#177), which the mono/bidir table, the ablations and the CSV's
readers hold to too. Runs the scripts on a fake solver."""

import csv
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

BENCH = Path(__file__).parent
LEGACY_HEADER = "instance,set,ng,mode,cost,paths,time_s,timestamp"

# A stand-in for bgspprc-solve, its behaviour picked by the instance's name.
FAKE_SOLVER = """#!/usr/bin/env bash
if [[ -n "${ARGS_LOG:-}" ]]; then echo "$*" >>"$ARGS_LOG"; fi
case "$(basename "${!#}")" in
  ok.*)      echo "bgspprc abc"; echo "ok  sppcc  n=3  arcs=4  cost=-1.500  paths=2  12.5ms" ;;
  crash.*)   echo "boom" >&2; exit 3 ;;
  garbled.*) echo "no result line" ;;
  slow.*)    sleep 10 ;;
  capped.*)  echo "bgspprc abc" >&2
             echo "capped  sppcc  n=3  arcs=4  cost=-1.000  paths=1  12.5ms"
             echo "${!#}: warning: the label cap cut the solve: the result is not exact" \
               "(--max-scc-labels sets the cap)" >&2 ;;
esac
"""

pytestmark = pytest.mark.skipif(
    shutil.which("bash") is None or shutil.which("timeout") is None,
    reason="run_benchmarks.sh needs bash and timeout",
)


def _run(
    tmp_path: Path,
    csv_path: Path,
    *names: str,
    script: str = "run_benchmarks.sh",
    args: tuple[str, ...] = (),
    check: bool = True,
) -> subprocess.CompletedProcess[str]:
    solver = tmp_path / "solve"
    solver.write_text(FAKE_SOLVER)
    solver.chmod(0o755)
    instances = tmp_path / "spprclib"
    instances.mkdir(exist_ok=True)
    for n in names:
        (instances / f"{n}.sppcc").touch()
    return subprocess.run(
        ["bash", str(BENCH / script), "--timeout", "1", *args, str(instances)],
        env={
            "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
            "SOLVE": str(solver),
            "BGSPPRC_CSV": str(csv_path),
            "ARGS_LOG": str(tmp_path / "args.log"),
        },
        capture_output=True,
        text=True,
        check=check,
    )


def _rows(csv_path: Path) -> dict[str, dict[str, str]]:
    with open(csv_path) as f:
        return {r["instance"]: r for r in csv.DictReader(f)}


def test_each_row_records_its_status(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    _run(tmp_path, out, "ok", "crash", "garbled", "slow")
    assert out.read_text().splitlines()[0] == LEGACY_HEADER + ",status"
    rows = _rows(out)
    assert {i: r["status"] for i, r in rows.items()} == {
        "ok": "OK",
        "crash": "ERROR(3)",
        "garbled": "UNPARSED",
        "slow": "TIMEOUT",
    }
    assert (rows["ok"]["cost"], rows["ok"]["paths"], rows["ok"]["time_s"]) == (
        "-1.500",
        "2",
        "0.013",
    )
    for i in ("crash", "garbled", "slow"):
        assert rows[i]["cost"] == rows[i]["paths"] == rows[i]["time_s"] == ""


def test_legacy_csv_gains_the_status_column(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    out.write_text(
        "\n".join(
            [
                LEGACY_HEADER,
                "solved,roberti,8,para_bidir_vec,-2,1,0.100,t",
                "blank,roberti,8,para_bidir_vec,,,,t",
                "costless,roberti,8,para_bidir_vec,,,0.100,t",
                "ok,spprclib,,para_bidir_vec,,,,t",  # replaced by the rerun
            ]
        )
        + "\n"
    )
    res = _run(tmp_path, out, "ok")
    assert "added the status column" in res.stderr
    rows = _rows(out)
    assert {i: r["status"] for i, r in rows.items()} == {
        "solved": "OK",
        "blank": "TIMEOUT",
        "costless": "TIMEOUT",
        "ok": "OK",
    }
    assert rows["ok"]["cost"] == "-1.500"


def test_capped_solve_is_not_recorded_as_ok(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    res = _run(tmp_path, out, "capped", "ok")
    rows = _rows(out)
    assert {i: r["status"] for i, r in rows.items()} == {"capped": "CAPPED", "ok": "OK"}
    assert rows["capped"]["cost"] == rows["capped"]["paths"] == rows["capped"]["time_s"] == ""
    assert [ln.split()[4] for ln in res.stdout.splitlines() if ln.startswith("capped")] == [
        "CAPPED"
    ]


def test_capped_solve_shows_in_the_mono_bidir_table(tmp_path: Path) -> None:
    res = _run(tmp_path, tmp_path / "unused.csv", "capped", "ok", script="compare_mono_bidir.sh")
    table = [ln.split() for ln in res.stdout.splitlines()]
    assert ["capped", "CAPPED", "-", "CAPPED", "-"] in table
    assert ["ok", "-1.500", "12.5", "-1.500", "12.5"] in table


def test_capped_solve_shows_in_an_ablation(tmp_path: Path) -> None:
    res = _run(
        tmp_path, tmp_path / "unused.csv", "capped", "ok", script="ablation/02_bidirectional.sh"
    )
    rows = list(csv.DictReader(res.stdout.splitlines()))
    got = [(r["instance"], r["mode"], r["cost"], r["time_ms"], r["status"]) for r in rows]
    assert got == [
        ("capped", "mono", "", "", "CAPPED"),
        ("capped", "bidir", "", "", "CAPPED"),
        ("ok", "mono", "-1.500", "12.5", "OK"),
        ("ok", "bidir", "-1.500", "12.5", "OK"),
    ]


def test_threads_reach_the_solver_and_the_mode(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    _run(tmp_path, out, "ok")
    _run(tmp_path, out, "ok", args=("--threads", "2"))
    assert (tmp_path / "args.log").read_text().splitlines()[-1].split()[:2] == ["--threads", "2"]
    with open(out) as f:
        modes = sorted(r["mode"] for r in csv.DictReader(f))
    # A --threads row is kept apart from the row on every thread.
    assert modes == ["para_bidir_vec", "para_bidir_vec-t2"]


@pytest.mark.parametrize("bad", ["0", "-1", "x", "1.5"])
def test_bad_threads_are_refused(tmp_path: Path, bad: str) -> None:
    res = _run(tmp_path, tmp_path / "bgspprc.csv", "ok", args=("--threads", bad), check=False)
    assert res.returncode == 1
    assert "Invalid --threads" in res.stderr
    assert not (tmp_path / "args.log").exists()


def _check_consistency(csv_path: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(BENCH / "check_consistency.py"), "--csv", str(csv_path)],
        capture_output=True,
        text=True,
    )


def test_check_consistency_counts_only_exact_rows(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    rows = [
        "i,spprclib,8,mono_vec,-2.000,1,0.100,t,OK",
        "i,spprclib,8,bidir_vec,-2.000,1,0.100,t,OK",
        # Not exact, so no mismatch even where a cost is given.
        "i,spprclib,8,para_bidir_vec,-1.000,1,0.100,t,CAPPED",
        "j,spprclib,8,para_bidir_vec,,,,t,CAPPED",
    ]
    out.write_text("\n".join([LEGACY_HEADER + ",status", *rows]) + "\n")
    res = _check_consistency(out)
    assert res.returncode == 0, res.stdout
    assert "partial-agree:       1 " in res.stdout
    assert "all-modes-unsolved:  1" in res.stdout
    # The same rows read as exact are a mismatch.
    out.write_text(out.read_text().replace("CAPPED", "OK"))
    assert _check_consistency(out).returncode == 1


def test_check_consistency_checks_threads_rows_apart(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    modes = ["mono_base", "mono_vec", "bidir_base", "bidir_vec", "para_bidir_base"]
    rows = [f"i,spprclib,8,{m},-2.000,1,0.100,t,OK" for m in [*modes, "para_bidir_vec"]]
    rows.append("i,spprclib,8,para_bidir_vec-t2,-2.000,1,0.100,t,OK")
    out.write_text("\n".join([LEGACY_HEADER + ",status", *rows]) + "\n")
    res = _check_consistency(out)
    assert res.returncode == 0, res.stdout
    assert "all-modes-agree:     1" in res.stdout
    # It is still compared with the others.
    out.write_text(out.read_text().replace("vec-t2,-2.000", "vec-t2,-1.000"))
    assert _check_consistency(out).returncode == 1
