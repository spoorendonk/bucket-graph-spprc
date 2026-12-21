"""Tests for run_gap_study.py: its arms, the gaps it passes, what a job leaves
and picks up again, the statuses, the stop, and the report, on a fake CLI."""

import argparse
import json
import sys
from pathlib import Path

import pytest
import run_comparison as rc
import run_gap_study as gs
from merge_repetitions import read_runs, write_rows

# The study pins arms with taskset and measures through GNU time and /proc,
# as the Linux machine its timed runs go to has them; elsewhere (macOS) its
# fake runs fail on what the host lacks, not on the study.
pytestmark = pytest.mark.skipif(
    not sys.platform.startswith("linux"), reason="the gap study runs on Linux only"
)

# Stands in for bgspprc-solve --csv with --fix or --eliminate: a header and a
# row, cost 0 on both solves, unless `plan.json` has for the instance `exit`
# (an exit code), `cost_check` (the CLI's verdict), `capped` (the cap's
# warning), `silent` (no row), `row` (columns' values), `drop` (columns an
# older build lacks) or `add` (those of a newer one). A call goes to calls.txt
# as "INSTANCE NG STEP G OPTIONS...".
FAKE_CLI = """#!{python}
import json, sys
from pathlib import Path

here = Path(__file__).parent
args = sys.argv[1:]
file = Path(args[-1])
step = "--fix" if "--fix" in args else "--eliminate"
g = args[args.index(step) + 1]
extra = [a for a in args if a in ("--eliminate-label-based", "--no-jump-arcs", "--threads")]
with open(here / "calls.txt", "a") as f:
    print(file.stem, args[args.index("--ng") + 1], step, g, *extra, file=f)
plan = json.loads((here / "plan.json").read_text()).get(file.stem, {{}})
if plan.get("exit"):
    sys.exit(plan["exit"])
print("warning: nothing", file=sys.stderr)
if plan.get("silent"):
    sys.exit(0)
cols = [c for c in {columns!r} if c not in plan.get("drop", [])] + plan.get("add", [])
row = dict.fromkeys(cols, "1")
row.update(name=file.stem, cost="0.000", n_paths="1", ms="12.5", solve_ms="10.0")
row.update(gap=g, gap_exact="1", resolve_cost="0.000", resolve_rebuilt="0")
row.update(cost_check=plan.get("cost_check", "ok"), enum_paths="", enum_ms="", enum_complete="")
if step == "--fix":
    row.update(elim_ms="", gap_eliminated_arcs="", gap_eliminated_share="")
else:
    row.update(fix_ms="", gap_fixed_buckets="", gap_fixed_share="")
    row.update(gap_closed_fw_buckets="", gap_closed_bw_buckets="")
row.update(plan.get("row", {{}}))
print(",".join(cols))
print(",".join(row[c] for c in cols))
if plan.get("capped"):
    print("bgspprc-solve: warning: the label cap cut the solve", file=sys.stderr)
"""
# The real CLI's --csv header with --fix or --eliminate (cli/main.cpp,
# print_csv_header and kGapCsvColumns), copied, not taken from the driver.
CLI_HEADER = [
    "name",
    "type",
    "n_verts",
    "n_arcs",
    "theta",
    "cost",
    "n_paths",
    "ms",
    "n_buckets",
    "n_labels_created",
    "n_dominance_checks",
    "n_non_dominated",
    "n_fixed_buckets",
    "n_eliminated_arcs",
    "label_state_bytes",
    "n_dominance_checks_fw",
    "n_dominance_checks_bw",
    "n_non_dominated_fw",
    "n_non_dominated_bw",
    "n_label_slots",
    "solve_ms",
    "gap",
    "gap_exact",
    "fix_ms",
    "elim_ms",
    "resolve_ms",
    "gap_fixed_buckets",
    "gap_fixed_share",
    "gap_closed_fw_buckets",
    "gap_closed_bw_buckets",
    "gap_bucket_arcs",
    "gap_eliminated_arcs",
    "gap_eliminated_share",
    "gap_jump_arcs",
    "gap_jump_share",
    "resolve_cost",
    "resolve_paths",
    "resolve_labels_created",
    "resolve_non_dominated",
    "resolve_dominance_checks",
    "resolve_rebuilt",
    "cost_check",
    "enum_paths",
    "enum_ms",
    "enum_complete",
]
GAPS = {("C101", "8"): 0.0, ("R101", "8"): 10.0, ("RC105", "8"): 4.0, ("R101", "24"): 8.0}
GAPS[("R101", "16")] = 6.0


class Fake:
    """A benchmarks directory with root gaps and empty instances, and a run
    directory whose build is the fake CLI, of the commit checked out."""

    def __init__(self, tmp_path: Path) -> None:
        self.bench = tmp_path / "benchmarks"
        self.out = tmp_path / "out"
        self.bench.mkdir()
        (self.bench / "measure.py").symlink_to(Path(rc.__file__).parent / "measure.py")
        lines = ["instance,ng,ub,lb,gap,gap_pct,theta"]
        lines += [f"{i},{ng},1,1,0,0,{t}" for (i, ng), t in GAPS.items()]
        (self.bench / "root_bounds.csv").write_text("\n".join(lines) + "\n")
        for i, ng in [*GAPS, ("R999", "8")]:  # R999 has no root gap
            where = self.bench / "instances" / "rcspp" / f"ng{ng}"
            where.mkdir(parents=True, exist_ok=True)
            (where / f"{i}.graph").touch()
        cli = self.out / "builds" / "bench" / "bgspprc-solve"
        cli.parent.mkdir(parents=True)
        cli.write_text(FAKE_CLI.format(python=sys.executable, columns=CLI_HEADER))
        cli.chmod(0o755)
        (self.out / "commit.txt").write_text(rc.head() + "\n")
        self.plan()

    def plan(self, **instances: dict[str, object]) -> None:
        (self.out / "builds" / "bench" / "plan.json").write_text(json.dumps(instances))

    def calls(self) -> list[list[str]]:
        """The calls made since the last time this was asked."""
        path = self.out / "builds" / "bench" / "calls.txt"
        lines = path.read_text().splitlines() if path.exists() else []
        path.unlink(missing_ok=True)
        return [line.split() for line in lines]

    def run(self, job: str, *options: str) -> int:
        return gs.main([job, "--out", str(self.out), "--memory", "none", "--cpus", "0", *options])


@pytest.fixture
def fake(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Fake:
    f = Fake(tmp_path)
    monkeypatch.setattr(rc, "BENCH", f.bench)
    monkeypatch.setattr(rc, "INSTANCES", f.bench / "instances")
    monkeypatch.setattr(rc, "check_pinning", lambda cpus: None)
    monkeypatch.setattr(rc, "wait_for_idle", lambda max_busy: None)
    # Fewer arms: one gap below 1× is enough to see the rule.
    monkeypatch.setattr(gs, "SCALES", (1.0, 0.5))
    fix = tuple(a for a in gs.FIX_ARMS if a.scale in (1.0, 0.5))
    elim = tuple(a for a in gs.ELIM_ARMS if a.scale == 0.5)
    monkeypatch.setattr(gs, "FIX_ARMS", fix)
    monkeypatch.setattr(gs, "ELIM_ARMS", elim)
    monkeypatch.setattr(gs, "STUDIES", {"fix": fix, "elim": elim})
    return f


# ── The arms ──


def test_the_arms_cover_each_study() -> None:
    # Elimination on two threads at 1× only (#265's size plan).
    assert len(gs.FIX_ARMS) == 2 * 3 and len(gs.ELIM_ARMS) == 2 * 2 * (3 + 1)
    names = [a.name for a in (*gs.FIX_ARMS, *gs.ELIM_ARMS)]
    assert len(set(names)) == len(names)
    assert "par-label-nojumps-x0.25" in names and "t2-label-nojumps-x1" in names
    assert "t2-label-nojumps-x0.25" not in names and "t2-x0.25" in names
    for a in (*gs.FIX_ARMS, *gs.ELIM_ARMS):
        assert a.args[:2] == ("--theta", gs.THETA)
        assert a.pinned == ("--threads" in a.args) == a.name.startswith("t2")
        assert ("--eliminate-label-based" in a.args) == ("-label-" in a.name)
        assert ("--no-jump-arcs" in a.args) == ("-nojumps-" in a.name)
        assert a.step == ("--fix" if a in gs.FIX_ARMS else "--eliminate")


def test_parse_takes_the_row_after_the_header() -> None:
    out = "warning: x\nname,a,b\nnot,a row\nR101,1,2\nR102,3,4\n"
    assert gs.parse(out) == {"name": "R101", "a": "1", "b": "2"}
    assert gs.parse("no header\n") is None


# ── A job ──


def test_a_job_solves_each_row_at_its_gap(fake: Fake) -> None:
    assert fake.run("fix-ng8") == 0
    calls = fake.calls()
    # The warm-up and three repetitions, of each arm; R999 has no root gap.
    # C101's gap is 0, so it runs at 1× only.
    per_rep = sorted((c[0], c[3], "--threads" in c) for c in calls[: len(calls) // 4])
    assert per_rep == [
        ("C101", "0", False),
        ("C101", "0", True),
        ("R101", "10", False),
        ("R101", "10", True),
        ("R101", "5", False),
        ("R101", "5", True),
        ("RC105", "2", False),
        ("RC105", "2", True),
        ("RC105", "4", False),
        ("RC105", "4", True),
    ]
    assert len(calls) == 4 * len(per_rep)
    columns, rows = read_runs(fake.out / "fix" / "rep2" / "t2-x0.5.csv")
    assert columns == gs.COLUMNS
    assert sorted(k[0] for k in rows) == ["R101", "RC105"]
    r = rows[("R101", "ng8", "8", "t2-x0.5")]
    assert (r["status"], r["cost"], r["time_s"], r["solve_s"]) == (
        "OK",
        "0.000",
        "0.012500",
        "0.010000",
    )
    assert r["gap"] == "5" and r["fix_ms"] == "1" and r["elim_ms"] == ""
    # Done is done: the same command again solves nothing.
    assert fake.run("fix-ng8") == 0
    assert fake.calls() == []


def test_elimination_passes_its_options(fake: Fake) -> None:
    assert fake.run("elim-ng24") == 0
    calls = {tuple(c) for c in fake.calls()}
    label, nojumps = ("--eliminate-label-based",), ("--no-jump-arcs",)
    assert calls == {
        ("R101", "24", "--eliminate", "4", *extra)
        for extra in ((), nojumps, label, label + nojumps)
    }


def test_the_time_guard_leaves_the_rest_for_the_next_call(fake: Fake) -> None:
    assert fake.run("fix-ng8", "--minutes", "0") == 3
    assert fake.calls() == []
    assert fake.run("fix-ng8") == 0
    assert len(fake.calls()) == 4 * 10


def test_a_timeout_in_the_warm_up_is_not_repeated(fake: Fake) -> None:
    fake.plan(R101={"exit": 124}, RC105={"capped": True})
    assert fake.run("fix-ng8") == 0
    assert not any(c[0] in ("R101", "RC105") for c in fake.calls()[10:])
    rows = read_runs(fake.out / "fix" / "warmup" / "par-x1.csv")[1]
    assert rows[("R101", "ng8", "8", "par-x1")]["status"] == "TIMEOUT"
    assert rows[("R101", "ng8", "8", "par-x1")]["cost"] == ""
    assert rows[("RC105", "ng8", "8", "par-x1")]["status"] == "CAPPED"
    assert rows[("C101", "ng8", "8", "par-x1")]["status"] == "OK"


def test_a_failure_of_the_cli_stops_the_job(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(R101={"exit": 1})
    assert fake.run("fix-ng8") == 1
    assert "R101 ERROR(1)" in capsys.readouterr().err


def test_a_study_stops_at_its_hours(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    (fake.out / "hours.csv").write_text(f"job,ended,hours\nfix-ng24,t,{gs.STOP_HOURS['fix']}\n")
    assert fake.run("fix-ng8") == 1
    assert "ask first, then give --over" in capsys.readouterr().err
    assert fake.run("elim-ng8") == 0
    assert fake.run("fix-ng8", "--over") == 0


def test_a_job_refuses_another_commit(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    (fake.out / "commit.txt").write_text("0" * 40 + "\n")
    assert fake.run("fix-ng8") == 1
    assert "the builds are of" in capsys.readouterr().err


# ── The report ──


def test_the_report_checks_every_solved_row(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0
    assert fake.run("report") == 0
    out = capsys.readouterr().out
    # 4 rows at 1× and 4 at 0.5×, on two arms, four runs each; C101's gap is
    # 0, so it runs at 1× only and is counted and merged apart.
    assert "elim: 64 solves left" in out
    assert f"rows: {4 * 16} OK" in out and f"rows of gap 0: {4 * 2} OK" in out
    # Then the study's tables (compute_means.py's gap-fix), gap 0 apart.
    assert "| ng | gap | threads | solved |" in out and "T_fix (s) |" in out
    assert "% fixed by Solomon class, on `par`:" in out
    assert "| 8  | 0   | par     |    1/1 |" in out
    merged = read_runs(fake.out / "results" / "fix" / "par-x1.csv")[1]
    assert sorted(k[0] for k in merged) == ["R101", "R101", "R101", "RC105"]
    zero = read_runs(fake.out / "results" / "fix" / "gap0" / "par-x1.csv")[1]
    assert [k[0] for k in zero] == ["C101"]
    assert not (fake.out / "results" / "fix" / "gap0" / "par-x0.5.csv").exists()

    # One repetition only differs: the merged row keeps another's verdict.
    fake.plan(R101={"cost_check": "differ"})
    (fake.out / "fix" / "rep3" / "par-x1.csv").unlink()
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0
    assert fake.run("report") == 1
    assert "par-x1 R101 ng8: cost_check=differ" in capsys.readouterr().out


def test_a_table_error_fails_the_report_and_spares_the_rest(
    fake: Fake, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0

    def unreadable(out: Path, study: str) -> str:
        raise ValueError("not a Solomon instance: X")

    monkeypatch.setattr(gs, "gap_report", unreadable)
    assert fake.run("report") == 1
    out = capsys.readouterr().out
    assert "fix: no tables: not a Solomon instance: X" in out
    assert "elim: 64 solves left" in out


def test_the_report_checks_exactness_and_rebuilds(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    fake.plan(R101={"row": {"gap_exact": "0"}}, RC105={"row": {"resolve_rebuilt": "1"}})
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0
    assert fake.run("report") == 1
    out = capsys.readouterr().out
    assert "par-x1 R101 ng8: the first solve is not exact" in out
    assert "t2-x0.5 RC105 ng8: the second solve rebuilt the grid" in out


def test_the_report_takes_the_medians_of_the_step_times(fake: Fake) -> None:
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0
    # The medians come from different repetitions, so no one run's row has both.
    for rep, fix_ms, resolve_ms in (("rep1", "1", "8"), ("rep2", "3", "7"), ("rep3", "2", "9")):
        path = fake.out / "fix" / rep / "par-x1.csv"
        columns, rows = read_runs(path)
        rows[("R101", "ng8", "8", "par-x1")].update(fix_ms=fix_ms, resolve_ms=resolve_ms)
        write_rows(path, columns, list(rows.values()))
    assert fake.run("report") == 0
    r = read_runs(fake.out / "results" / "fix" / "par-x1.csv")[1][("R101", "ng8", "8", "par-x1")]
    assert (r["fix_ms"], r["resolve_ms"]) == ("2", "8")


def test_a_row_without_output_is_unparsed(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(R101={"silent": True})
    # Like an error, and unlike a timeout, it stops the job.
    assert fake.run("fix-ng8") == 1
    assert "R101 UNPARSED" in capsys.readouterr().err
    rows = read_runs(fake.out / "fix" / "warmup" / "par-x1.csv")[1]
    assert rows[("R101", "ng8", "8", "par-x1")]["status"] == "UNPARSED"


def test_an_older_build_stops_the_job(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(R101={"drop": ["resolve_rebuilt"]})
    assert fake.run("fix-ng8") == 1
    assert "no column resolve_rebuilt: an older build?" in capsys.readouterr().err


def test_a_newer_build_stops_the_job(fake: Fake, capsys: pytest.CaptureFixture[str]) -> None:
    fake.plan(R101={"add": ["n_new"]})
    assert fake.run("fix-ng8") == 1
    assert "columns n_new the driver does not keep" in capsys.readouterr().err


def test_the_whole_row_is_kept(fake: Fake) -> None:
    assert fake.run("fix-ng8") == 0
    columns = read_runs(fake.out / "fix" / "rep1" / "par-x1.csv")[0]
    mapped = {"name", "cost", "n_paths", "ms", "solve_ms"}
    # The base columns, then every one of the CLI's but those mapped to them.
    assert columns[: len(gs.BASE_COLUMNS)] == gs.BASE_COLUMNS
    assert columns[len(gs.BASE_COLUMNS) :] == [c for c in CLI_HEADER if c not in mapped]


def test_the_command_pins_t2_and_limits_memory(fake: Fake) -> None:
    ns = argparse.Namespace(out=fake.out, cpus="4,6", memory="8G", max_busy=0.05, minutes=45)
    run = gs.GapRun(ns)
    solve = (fake.bench / "instances" / "rcspp" / "ng8" / "R101.graph", "8")
    arms = {a.name: a for a in gs.FIX_ARMS}
    for name, pinned in (("par-x1", False), ("t2-x1", True)):
        cmd = run.solve_command(arms[name], Path("m"), solve, 120)
        assert cmd[:4] == ["systemd-run", "--user", "--scope", "--quiet"]
        assert "MemoryMax=8G" in cmd and "MemorySwapMax=0" in cmd
        assert (cmd[cmd.index("--") + 1 :][:3] == ["taskset", "-c", "4,6"]) == pinned
        assert cmd[-4:] == ["--fix", "10", "--csv", str(solve[0])]
    ns.memory = "none"
    assert gs.GapRun(ns).solve_command(arms["par-x1"], Path("m"), solve, 120)[0] == sys.executable


def test_checks_out_of_time_resumes(
    fake: Fake, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(rc, "check_instances", lambda run: "as fetched")
    monkeypatch.setattr(rc, "check_memory", lambda: "measured")
    assert fake.run("checks", "--minutes", "0") == 3
    assert "rows left" in capsys.readouterr().out
    assert not (fake.out / "checks.txt").exists()
    assert fake.run("checks") == 0
    assert (fake.out / "checks.txt").exists()


def test_a_study_stops_under_way_at_its_hours(fake: Fake) -> None:
    taken = gs.STOP_HOURS["fix"] - 1e-9
    (fake.out / "hours.csv").write_text(f"job,ended,hours\nfix-ng24,t,{taken}\n")
    assert fake.run("fix-ng8") == 3
    assert len(fake.calls()) < 4 * 10


def test_checks_runs_every_arm_on_its_rows(
    fake: Fake, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(rc, "check_instances", lambda run: "as fetched")
    monkeypatch.setattr(rc, "check_memory", lambda: "measured")
    assert fake.run("checks") == 0
    # C101 at 1× only: 2 rows on the two 1× arms, 1 on each of the 6 others.
    assert "rows: 10 solves with every column" in capsys.readouterr().out
    assert (fake.out / "checks.txt").exists()


@pytest.mark.parametrize(
    ("plan", "said"),
    [
        ({"row": {"gap_jump_arcs": ""}}, "R101 ng8: nothing in gap_jump_arcs"),
        ({"exit": 124}, "R101 ng8: TIMEOUT"),
        ({"row": {"resolve_rebuilt": "1"}}, "R101 ng8: the second solve rebuilt the grid"),
    ],
)
def test_checks_refuses_a_row_it_cannot_use(
    fake: Fake,
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    plan: dict[str, object],
    said: str,
) -> None:
    monkeypatch.setattr(rc, "check_instances", lambda run: "as fetched")
    monkeypatch.setattr(rc, "check_memory", lambda: "measured")
    fake.plan(R101=plan)
    assert fake.run("checks") == 1
    assert said in capsys.readouterr().err
    assert not (fake.out / "checks.txt").exists()


def test_an_unknown_row_or_no_root_gaps_is_an_error(
    fake: Fake, monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(gs, "SMOKE_ROWS", {"8": "R101 NOPE"})
    assert fake.run("status") == 1
    assert "ng8: no instance with a root gap named NOPE" in capsys.readouterr().err
    (fake.bench / "root_bounds.csv").unlink()
    assert fake.run("status") == 1
    assert "root_bounds.csv: the root gaps come from it" in capsys.readouterr().err


def test_the_smoke_is_reported_from_its_one_run(
    fake: Fake, capsys: pytest.CaptureFixture[str]
) -> None:
    monkey = {"8": "C101 R101", "24": "R101"}
    gs.SMOKE_ROWS, saved = monkey, gs.SMOKE_ROWS
    try:
        assert fake.run("smoke") == 0
        assert fake.run("report") == 0
    finally:
        gs.SMOKE_ROWS = saved
    assert "smoke\nrows: " in capsys.readouterr().out
