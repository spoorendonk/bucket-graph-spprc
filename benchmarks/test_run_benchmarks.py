"""Tests for run_benchmarks.sh's CSV: each row records its run's status (#157),
so a failed run is not read as a timeout, nor a solve the label cap cut as an
exact one (#177), which the mono/bidir table, the ablations and the CSV's
readers hold to too. The row also has the solve-only time, the process's wall
time and its peak memory (#282). Runs the scripts on a fake solver."""

import csv
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest
from measure import gnu_time
from test_build_record import make_build_dir

BENCH = Path(__file__).parent
LEGACY_HEADER = "instance,set,ng,mode,cost,paths,time_s,timestamp"
STATUS_HEADER = LEGACY_HEADER + ",status"
MEASURED_HEADER = STATUS_HEADER + ",solve_s,wall_s,peak_kib"
HEADER = MEASURED_HEADER + ",first_resource"

# A stand-in for bgspprc-solve, its behaviour picked by the instance's name. It
# prints a row of --csv or a line of text, as the script asks; old is a binary
# from before solve_ms.
FAKE_SOLVER = """#!/usr/bin/env bash
if [[ -n "${ARGS_LOG:-}" ]]; then echo "$*" >>"$ARGS_LOG"; fi
name="$(basename "${!#}" .sppcc)"
result() {  # COST PATHS
  if [[ " $* " != *" --csv "* ]]; then
    echo "$name  sppcc  n=3  arcs=4  cost=$1  paths=$2  12.5ms"
  elif [[ "$name" == old ]]; then
    echo "name,type,cost,n_paths,ms"; echo "$name,sppcc,$1,$2,12.5"
  else
    echo "name,type,cost,n_paths,ms,n_label_slots,solve_ms"
    echo "a line of stderr's" >&2
    echo "$name,sppcc,$1,$2,12.5,7,9.357"
  fi
}
case "$(basename "${!#}")" in
  ok.*|old.*) echo "bgspprc abc"; result -1.500 2 "$@" ;;
  crash.*)   echo "boom" >&2; exit 3 ;;
  garbled.*) echo "no result line" ;;
  slow.*)    sleep 10 ;;
  capped.*)  echo "bgspprc abc" >&2
             result -1.000 1 "$@"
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
    env: dict[str, str] | None = None,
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
            **(env or {}),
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
    assert out.read_text().splitlines()[0] == HEADER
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
        "0.0125",
    )
    assert rows["ok"]["solve_s"] == "0.009357"
    for i in ("crash", "garbled", "slow"):
        assert rows[i]["cost"] == rows[i]["paths"] == rows[i]["time_s"] == rows[i]["solve_s"] == ""
    # The process's wall time is there whatever the status, the timeout's too.
    assert all(float(r["wall_s"]) > 0 for r in rows.values())
    assert float(rows["slow"]["wall_s"]) >= 1
    has_memory = gnu_time() is not None
    assert all(r["peak_kib"].isdigit() == has_memory for r in rows.values())


def test_a_solver_without_solve_ms_still_reads(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    _run(tmp_path, out, "old")
    row = _rows(out)["old"]
    assert (row["status"], row["cost"], row["time_s"], row["solve_s"]) == (
        "OK",
        "-1.500",
        "0.0125",
        "",
    )


def test_the_solvers_build_is_recorded_beside_the_csv(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    flags = "-O3 -march=native -DNDEBUG -flto"
    solver = make_build_dir(tmp_path, flags, flags) / "tool"
    solver.write_text(FAKE_SOLVER)
    solver.chmod(0o755)
    res = _run(tmp_path, out, "ok", env={"SOLVE": str(solver)})
    record = (tmp_path / "bgspprc.build.txt").read_text()
    assert f"compile tool: c++ -I<source>/inc {flags}\n" in record
    assert record.endswith("benchmark flags: yes\n")
    assert "benchmark flags" not in res.stderr
    # A solver outside a build directory still runs, and is told apart.
    res = _run(tmp_path, out, "ok")
    record = (tmp_path / "bgspprc.build.txt").read_text()
    assert record.endswith("\nbuild not recorded: solve\n")
    assert "build not recorded" in res.stderr
    assert _rows(out)["ok"]["status"] == "OK"


def test_the_lock_wait_is_not_in_the_wall_time(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    lock = tmp_path / "lock"
    lock.write_text('#!/usr/bin/env bash\nsleep 1\nexec "$@"\n')
    lock.chmod(0o755)
    _run(tmp_path, out, "ok", env={"RUN_PREFIX": str(lock)})
    assert float(_rows(out)["ok"]["wall_s"]) < 1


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
    assert out.read_text().splitlines()[0] == HEADER
    assert (rows["solved"]["solve_s"], rows["solved"]["peak_kib"]) == ("", "")


def test_csv_from_before_the_measured_columns_gains_them_empty(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    kept = "solved,roberti,8,para_bidir_vec,-2,1,0.100,t,OK"
    out.write_text(f"{STATUS_HEADER}\n{kept}\n")
    res = _run(tmp_path, out, "ok")
    assert "added empty solve_s, wall_s and peak_kib" in res.stderr
    lines = out.read_text().splitlines()
    assert lines[:2] == [HEADER, kept + ",,,,"]
    assert _rows(out)["ok"]["status"] == "OK"


def _run_graph(
    tmp_path: Path, *args: str, check: bool = True
) -> tuple[subprocess.CompletedProcess[str], Path]:
    """run_benchmarks.sh on ng8/ok.graph and spprclib/ok.sppcc."""
    out = tmp_path / "bgspprc.csv"
    graph = tmp_path / "ng8" / "ok.graph"
    graph.parent.mkdir(exist_ok=True)
    graph.touch()
    return _run(tmp_path, out, "ok", args=(*args, str(graph)), check=check), out


def _orders(csv_path: Path) -> dict[str, str]:
    with open(csv_path) as f:
        return {r["set"]: r["first_resource"] for r in csv.DictReader(f)}


@pytest.mark.parametrize("order", ["time", "capacity"])
def test_graph_rows_record_their_resource_order(tmp_path: Path, order: str) -> None:
    _, out = _run_graph(tmp_path, *(() if order == "time" else ("--first-resource", order)))
    assert _orders(out) == {"ng8": order, "spprclib": ""}
    # The solver is always told on a .graph, so that one without the option fails.
    for line in (tmp_path / "args.log").read_text().splitlines():
        assert (f"--first-resource {order}" in line) == line.endswith(".graph")


def test_two_resource_orders_in_one_csv_are_refused(tmp_path: Path) -> None:
    _, out = _run_graph(tmp_path)
    before = out.read_text()
    res, _ = _run_graph(tmp_path, "--first-resource", "capacity", check=False)
    assert res.returncode == 1 and "another resource first than capacity" in res.stderr
    assert out.read_text() == before
    # Files without an order are not held up by it.
    _run(tmp_path, out, "ok", args=("--first-resource", "capacity"))
    res, _ = _run_graph(tmp_path, "--first-resource", "cost", check=False)
    assert res.returncode == 1 and "must be time or capacity" in res.stderr


def test_rows_from_before_the_order_are_capacity_first(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    old = [f"a,{s},8,mono_vec,-2,1,0.1,t,OK,0.1,0.2,9" for s in ("ng8", "roberti")]
    out.write_text("\n".join([MEASURED_HEADER, *old]) + "\n")
    res, _ = _run_graph(tmp_path, check=False)
    assert res.returncode == 1 and "another resource first than time" in res.stderr
    assert out.read_text().splitlines() == [HEADER, old[0] + ",capacity", old[1] + ","]
    _run_graph(tmp_path, "--first-resource", "capacity")
    assert _orders(out) == {"ng8": "capacity", "roberti": "", "spprclib": ""}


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


def test_theta_reaches_the_solver_and_the_mode(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    _run(tmp_path, out, "ok", args=("--threads", "2", "--theta", "1e-3"))
    assert "--theta 1e-3" in (tmp_path / "args.log").read_text()
    with open(out) as f:
        assert [r["mode"] for r in csv.DictReader(f)] == ["para_bidir_vec-t2-theta1e-3"]
    res = _run(tmp_path, out, "ok", args=("--theta", "1,2"), check=False)
    assert res.returncode == 1 and "Invalid --theta" in res.stderr


def test_pricing_options_reach_the_solver_and_the_mode(tmp_path: Path) -> None:
    out = tmp_path / "bgspprc.csv"
    pricing = tmp_path / "pricing"
    pricing.mkdir()
    for name in ("ok.json", "ok.routes.json", "other.txt"):
        (pricing / name).touch()
    # Given in any order, one mode; a directory's pricing files, not the routes.
    for args in (
        ("--file-step", "--bucket-arcs"),
        ("--threads", "1", "--bucket-arcs"),
        (),
        ("--file-step", "--symmetric", "--threads", "1", "--bucket-arcs"),
    ):
        _run(tmp_path, out, args=(*args, str(pricing)))
    calls = (tmp_path / "args.log").read_text().splitlines()
    assert [c.split()[-1] for c in calls] == [str(pricing / "ok.json")] * 4
    assert "--bucket-arcs --file-step" in calls[0]
    assert "--bucket-arcs" in calls[1] and "--file-step" not in calls[1]
    assert "--bucket-arcs" not in calls[2] and "--file-step" not in calls[2]
    assert all("--symmetric" not in c for c in calls[:3])
    assert "--threads 1 --symmetric --bucket-arcs --file-step" in calls[3]
    with open(out) as f:
        modes = sorted((r["set"], r["mode"]) for r in csv.DictReader(f))
    assert modes == [
        ("pricing", "para_bidir_vec"),
        ("pricing", "para_bidir_vec-bucket-arcs-file-step"),
        ("pricing", "para_bidir_vec-t1-bucket-arcs"),
        ("pricing", "para_bidir_vec-t1-symmetric-bucket-arcs-file-step"),
    ]


def test_an_unknown_option_is_refused(tmp_path: Path) -> None:
    res = _run(tmp_path, tmp_path / "bgspprc.csv", "ok", args=("--symetric",), check=False)
    assert res.returncode == 1 and "Unknown option: --symetric" in res.stderr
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
