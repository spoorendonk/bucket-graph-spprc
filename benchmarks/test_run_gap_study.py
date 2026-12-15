"""Tests for run_gap_study.py: its arms, the gaps it passes, what a job leaves
and picks up again, the statuses, the stop, and the report, on a fake CLI."""

import json
import sys
from pathlib import Path

import pytest
import run_comparison as rc
import run_gap_study as gs
from merge_repetitions import read_runs

# Stands in for bgspprc-solve --csv with --fix or --eliminate: a header and a
# row, cost 0 on both solves, unless `plan.json` has for the instance `exit`
# (an exit code), `cost_check` (the CLI's verdict) or `capped` (the cap's
# warning). A call goes to calls.txt as "INSTANCE NG STEP G OPTIONS...".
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
cols = {columns!r}
row = dict.fromkeys(cols, "1")
row.update(name=file.stem, cost="0.000", n_paths="1", ms="12.5", solve_ms="10.0")
row.update(gap=g, gap_exact="1", resolve_cost="0.000", resolve_rebuilt="0")
row.update(cost_check=plan.get("cost_check", "ok"), enum_paths="", enum_ms="", enum_complete="")
if step == "--fix":
    row.update(elim_ms="", gap_eliminated_arcs="", gap_eliminated_share="")
else:
    row.update(fix_ms="", gap_fixed_buckets="", gap_fixed_share="")
    row.update(gap_closed_fw_buckets="", gap_closed_bw_buckets="")
print(",".join(cols))
print(",".join(row[c] for c in cols))
if plan.get("capped"):
    print("bgspprc-solve: warning: the label cap cut the solve", file=sys.stderr)
"""
CLI_HEADER = ["name", "type", "cost", "n_paths", "ms", "solve_ms", *gs.CLI_COLUMNS]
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
    elim = tuple(a for a in gs.ELIM_ARMS if a.scale == 0.5 and a.name.startswith("t2"))
    monkeypatch.setattr(gs, "FIX_ARMS", fix)
    monkeypatch.setattr(gs, "ELIM_ARMS", elim)
    monkeypatch.setattr(gs, "STUDIES", {"fix": fix, "elim": elim})
    return f


# ── The arms ──


def test_the_arms_cover_each_study() -> None:
    assert len(gs.FIX_ARMS) == 2 * 3 and len(gs.ELIM_ARMS) == 2 * 2 * 2 * 3
    names = [a.name for a in (*gs.FIX_ARMS, *gs.ELIM_ARMS)]
    assert len(set(names)) == len(names)
    assert "t2-label-nojumps-x0.25" in names and "par-x0.5" in names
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
        ("R101", "24", "--eliminate", "4", "--threads", *extra)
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
    # 5 rows at 1× and 4 at 0.5× (C101's gap is 0), on two arms, four runs each.
    assert "elim: 64 solves left" in out and f"rows: {4 * 18} OK" in out
    merged = read_runs(fake.out / "results" / "fix" / "par-x1.csv")[1]
    assert len(merged) == 5

    # One repetition only differs: the merged row keeps another's verdict.
    fake.plan(R101={"cost_check": "differ"})
    (fake.out / "fix" / "rep3" / "par-x1.csv").unlink()
    for job in ("fix-ng8", "fix-ng24", "fix-ng16"):
        assert fake.run(job) == 0
    assert fake.run("report") == 1
    assert "par-x1 R101 ng8: cost_check=differ" in capsys.readouterr().out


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
