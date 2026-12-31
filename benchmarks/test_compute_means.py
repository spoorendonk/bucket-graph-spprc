"""Tests for compute_means.py — the in-memory joins that replaced the former
run_comparison.sh / build_comparison_pathwyse.py producer scripts.

These lock in the join + cost-tolerance + TL logic that is now the sole source
of every published README number.
"""

import math
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import ClassVar

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import compute_means
from compute_means import (
    GAP_SHARES,
    OLD_SHIFT,
    PC_ARMS,
    PC_OPTIMA,
    PW11_ALGOS,
    SEED,
    UNBOUNDED_NG,
    best_cells,
    bg_status,
    check_files,
    classify,
    costs_agree,
    coverage_lines,
    faster_tied_slower,
    gap_arm,
    gap_class_table,
    gap_differences,
    gap_elim_page,
    gap_elim_shares,
    gap_fix_page,
    gap_fix_shares,
    gap_fix_work,
    gap_fix_zero_step,
    gap_pay,
    gap_report,
    gap_rows,
    gap_status,
    gap_table,
    gap_verdict,
    instance_ranges,
    join_pathwyse,
    join_pathwyse11,
    join_rcspp,
    main,
    mode_ablation_claim,
    mode_ablation_simd_claim,
    mode_ablation_table,
    modes_table,
    pathwyse11_agreement,
    pathwyse11_agreement_rcspp,
    pathwyse11_claim,
    pathwyse11_memory_claim,
    pathwyse11_profile,
    pathwyse11_rows,
    pathwyse11_summary,
    pathwyse11_table,
    pathwyse11_threads_claim,
    pathwyse_claim,
    pathwyse_table,
    pc_by_class,
    pc_claim,
    pc_class,
    pc_class_claim,
    pc_counts,
    pc_means,
    pc_memory,
    pc_new_claim,
    pc_profile,
    pc_references,
    pc_report,
    pc_rows,
    pc_symmetric,
    pc_tables,
    pull_claim,
    quartiles,
    ratio_ci,
    ratio_range,
    rcspp_costs_table,
    rcspp_table,
    script_failure,
    shifted_geomean,
    solomon_class,
    solver_failure,
    speed_claim,
    summary_table,
)

SCRIPT = Path(__file__).parent / "compute_means.py"

# bgspprc.csv before its status column (#157), and since.
BG_HEADER = "instance,set,ng,mode,cost,paths,time_s,timestamp"
BG_STATUS_HEADER = BG_HEADER + ",status"
PAPER_HEADER = "instance,ng,base_s,vectorised_s,parallel_s,bidir_s,all_s"
PW_HEADER = "instance,set,ng,cost,time_s,cost_scale,timestamp"
PW11_HEADER = "instance,set,ng,algo,parallel,status,cost,time_s,cost_scale,timestamp"


def _write(tmp_path: Path, name: str, header: str, rows: list[str]) -> Path:
    p = tmp_path / name
    p.write_text("\n".join([header, *rows]) + "\n")
    return p


class TestClassify:
    def test_leq_within_default_tolerance(self) -> None:
        assert classify("-10", "-10", 1_000_000) == "bg_leq"

    def test_gt(self) -> None:
        assert classify("-19", "-20", 1000) == "bg_gt"

    def test_tolerance_widens_at_low_cost_scale(self) -> None:
        # tol = max(1e-3, 100/1000) = 0.1 — bg just inside the widened band.
        assert classify("-19.95", "-20.0", 1000) == "bg_leq"

    def test_zero(self) -> None:
        assert classify("0", "-3", 1_000_000) == "bg_zero"

    def test_blank_when_either_cost_missing(self) -> None:
        assert classify("", "-3", 1_000_000) == ""
        assert classify("-3", "", 1_000_000) == ""


class TestJoinRcspp:
    def test_join(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [
                "A,ng8,8,para_bidir_vec,5,1,0.100,t",
                "A,ng8,8,mono_base,5,1,0.050,t",  # wrong mode → excluded
                "B,ng8,8,para_bidir_vec,,,,t",  # empty cost/time → TL
                "C,spprclib,8,para_bidir_vec,5,1,0.200,t",  # non-ng set → excluded
                "D,ng24,24,para_bidir_vec,5,1,2.000,t",
                "E,ng8,8,para_bidir_vec,5,1,0.300,t",  # not in paper → excluded
                "H,ng8,8,para_bidir_vec,5,1,0.400,t",
            ],
        )
        paper = _write(
            tmp_path,
            "pull_algo_runtimes.csv",
            PAPER_HEADER,
            [
                "A,8,0,0,0,0,0.050",
                "B,8,0,0,0,0,0.010",
                "D,24,0,0,0,0,1.000",
                "F,8,0,0,0,0,0.500",  # not in bg → excluded
                "H,8,0,0,0,0,200",  # > timeout → TL
            ],
        )
        rows = join_rcspp(bg, paper)
        # inner join, sorted by (ng, instance)
        assert [(r["instance"], r["ng"]) for r in rows] == [
            ("A", "8"),
            ("B", "8"),
            ("H", "8"),
            ("D", "24"),
        ]
        by = {r["instance"]: r for r in rows}
        assert by["A"]["bgspprc_s"] == "0.100" and by["A"]["paper_all_s"] == "0.050"
        assert by["A"]["ratio"] == "2.00"
        # bg timeout substitutes 120 in the ratio
        assert by["B"]["bgspprc_s"] == "TL" and by["B"]["ratio"] == "12000.00"
        # paper timeout substitutes 120 in the ratio
        assert by["H"]["paper_all_s"] == "TL" and by["H"]["ratio"] == "0.00"

    def test_ng_filter(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [
                "A,ng8,8,para_bidir_vec,5,1,0.1,t",
                "A,ng24,24,para_bidir_vec,5,1,0.2,t",
            ],
        )
        paper = _write(
            tmp_path,
            "pull_algo_runtimes.csv",
            PAPER_HEADER,
            [
                "A,8,0,0,0,0,0.05",
                "A,24,0,0,0,0,0.05",
            ],
        )
        rows = join_rcspp(bg, paper, ng_groups=(8,))
        assert [r["ng"] for r in rows] == ["8"]


class TestJoinPathwyse:
    def test_join(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [
                "P,spprclib,8,para_bidir_vec,-10,1,0.500,t",
                "P,spprclib,8,mono_base,-10,1,0.200,t",  # wrong mode → excluded
                "Q,roberti,8,para_bidir_vec,-20,1,1.000,t",
                "R,ng8,8,para_bidir_vec,-1,1,0.100,t",  # rcspp set → excluded
                "S,spprclib,8,para_bidir_vec,,,,t",  # empty cost/time
                "T,spprclib,24,para_bidir_vec,-5,1,2.000,t",  # not in pw → excluded
                "U,spprclib,8,para_bidir_vec,-5,1,0.300,t",
                "V,spprclib,8,para_bidir_vec,0,1,0.200,t",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            [
                "P,spprclib,8,-10,1.000,1000000,t",
                "Q,roberti,8,-1,9.900,1000,t",  # stale dup, overwritten
                "Q,roberti,8,-19,2.000,1000,t",  # last-wins
                "S,spprclib,8,-3,0.500,1000000,t",
                "U,spprclib,8,-10,0.600,1000000,t",
                "V,spprclib,8,-3,0.400,1000000,t",
            ],
        )
        rows = join_pathwyse(bg, pw)
        assert [r["instance"] for r in rows] == ["P", "Q", "S", "U", "V"]
        tags = {r["instance"]: r["bg_leq"] for r in rows}
        assert tags == {"P": "bg_leq", "Q": "bg_leq", "S": "", "U": "bg_gt", "V": "bg_zero"}
        by = {r["instance"]: r for r in rows}
        # last-seen pathwyse row wins on duplicate keys
        assert by["Q"]["pathwyse_s"] == "2.000" and by["Q"]["pathwyse_cost"] == "-19"
        assert by["P"]["ratio"] == "0.50"
        # empty bgspprc time → blank ratio
        assert by["S"]["ratio"] == ""

    def test_set_attached_to_row(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [
                "P,spprclib,8,para_bidir_vec,-10,1,0.5,t",
                "Q,roberti,8,para_bidir_vec,-20,1,1.0,t",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            [
                "P,spprclib,8,-10,1.0,1000000,t",
                "Q,roberti,8,-20,2.0,1000000,t",
            ],
        )
        rows = join_pathwyse(bg, pw)
        assert {r["instance"]: r["set"] for r in rows} == {"P": "spprclib", "Q": "roberti"}


class TestCostsAgree:
    def test_equal_within_tolerance(self) -> None:
        assert costs_agree("-10.000", "-10.0004", 1_000_000, False) == "eq"

    def test_lower_bgspprc_is_a_disagreement(self) -> None:
        # Same relaxation, so a lower bgspprc cost is as wrong as a higher one.
        assert costs_agree("-10.01", "-10", 1_000_000, False) == "ne"
        assert costs_agree("-9.99", "-10", 1_000_000, False) == "ne"

    def test_tolerance_widens_at_low_cost_scale(self) -> None:
        assert costs_agree("-19.95", "-20", 1000, False) == "eq"

    def test_integer_costs_are_exact(self) -> None:
        # Integer arc costs (.sppcc) convert exactly: no rounding band.
        assert costs_agree("-11", "-10", 1, True) == "ne"
        assert costs_agree("-10.000", "-10", 1, True) == "eq"

    def test_float_costs_at_scale_one_keep_the_rounding_band(self) -> None:
        # A .vrp converted with --cost-scale 1 rounds every arc.
        assert costs_agree("-11", "-10", 1, False) == "eq"

    def test_blank_on_timeout(self) -> None:
        # bgspprc returns no path when none costs less than 0 (F-n72-k4_a
        # ng8: PathWyse's best is +0.136107): that agrees, a negative one not.
        assert costs_agree("0.000", "0.136107", 1_000_000, False, "0") == "eq"
        assert costs_agree("0.000", "-0.5", 1_000_000, False, "0") == "ne"
        assert costs_agree("0.000", "0.136107", 1_000_000, False, "1") == "ne"
        assert costs_agree("", "-3", 1_000_000, False) == ""
        assert costs_agree("-3", "", 1_000_000, False) == ""


class TestQuartiles:
    def test_single_value(self) -> None:
        assert quartiles([2.0]) == (2.0, 2.0, 2.0)

    def test_inclusive(self) -> None:
        assert quartiles([1.0, 2.0, 3.0, 4.0, 5.0]) == (2.0, 3.0, 4.0)


def _pw11_fixture(tmp_path: Path) -> tuple[Path, Path]:
    bg = _write(
        tmp_path,
        "bgspprc.csv",
        BG_HEADER,
        [
            "P,spprclib,8,bidir_vec,-10,1,1.000,t",
            "P,spprclib,8,para_bidir_vec,-10,1,0.500,t",
            "Q,spprclib,8,bidir_vec,,,,t",  # bgspprc timeout
            "R,spprclib,8,bidir_vec,-5,1,1.000,t",  # PWBucket row missing
            "S,other,8,bidir_vec,-5,1,1.000,t",  # a set in no table
            "P,spprclib,8,mono_vec,-10,1,0.100,t",  # mode on no line
        ],
    )
    pw = _write(
        tmp_path,
        "pathwyse.csv",
        PW11_HEADER,
        [
            "P,spprclib,8,PWDefault,0,OK,-10,9.000,1,t",  # stale dup, overwritten
            "P,spprclib,8,PWDefault,0,OK,-10,3.000,1,t",
            "P,spprclib,8,PWBucket,0,OK,-10,1.000,1,t",
            "P,spprclib,8,PWDefault,1,OK,-10,2.000,1,t",
            "P,spprclib,8,PWBucket,1,OK,-11,0.500,1,t",  # cost disagrees
            "Q,spprclib,8,PWDefault,0,OK,-7,1.000,1,t",
            "Q,spprclib,8,PWBucket,0,TIMEOUT,,,1,t",  # PathWyse timeout
            "R,spprclib,8,PWDefault,0,OK,-5,1.000,1,t",
            "S,other,8,PWDefault,0,OK,-5,1.000,1,t",
            "S,other,8,PWBucket,0,OK,-5,1.000,1,t",
        ],
    )
    return bg, pw


class TestJoinPathwyse11:
    def test_join(self, tmp_path: Path) -> None:
        rows = join_pathwyse11(*_pw11_fixture(tmp_path))
        assert [(r["line"], r["instance"]) for r in rows] == [
            ("seq", "P"),
            ("seq", "Q"),
            ("par", "P"),
        ]
        seq_p, seq_q, par_p = rows
        # last-seen PathWyse row wins on duplicate keys
        assert seq_p["PWDefault_s"] == "3.000"
        assert seq_p["PWDefault_agree"] == "eq" and seq_p["PWBucket_agree"] == "eq"
        # a timeout leaves the time blank and the agreement blank
        assert seq_q["bgspprc_s"] == "" and seq_q["PWBucket_s"] == ""
        assert seq_q["PWDefault_agree"] == ""
        assert par_p["bgspprc_s"] == "0.500" and par_p["PWBucket_agree"] == "ne"

    def test_table(self, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
        out = pathwyse11_table(*_pw11_fixture(tmp_path), tl=120.0)
        lines = {tuple(c.strip() for c in ln.split("|")[3:5]): ln for ln in out.splitlines()[2:]}
        # seq: P (bg 1 s, PWDefault 3 s) and Q (bg TL, PWDefault 1 s):
        # ratios 3.01/1.01 and 1.01/120.01; the 1.01s cancel in the geomean.
        cells = [c.strip() for c in lines[("seq", "PWDefault")].split("|")]
        # 3 s and 1 s, shifted by 0.01 s and not.
        assert cells[6] == f"{math.sqrt(3.01 * 1.01) - 0.01:.3f}"
        assert cells[7] == f"{math.sqrt(3):.3f}"
        assert cells[8] == "2/2"
        assert cells[9] == f"{math.sqrt(3.01 / 120.01):.2f}"
        assert [c.strip() for c in lines[("seq", "bgspprc")].split("|")][8] == "1/2"
        assert [c.strip() for c in lines[("seq", "PWBucket")].split("|")][8] == "1/2"
        # par: one instance, so the ratio is its own spread.
        par = [c.strip() for c in lines[("par", "PWBucket")].split("|")]
        assert par[9] == "1.00" and par[10] == "1.00–1.00"
        # each line states its solvers' threads
        threads = {k: [c.strip() for c in ln.split("|")][5] for k, ln in lines.items()}
        assert threads[("seq", "bgspprc")] == "1" and threads[("seq", "PWBucket")] == "1"
        assert threads[("par", "bgspprc")] == "30" and threads[("par", "PWDefault")] == "2"
        err = capsys.readouterr().err
        assert "cost agreement (PWBucket, n=3): eq=1  ne=1  blank=1" in err
        assert "cost agreement (PWDefault, n=3): eq=2  ne=0  blank=1" in err

    def test_harness_failure_of_pathwyse_is_excluded_not_a_timeout(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            ["P,spprclib,8,bidir_vec,-10,1,1.000,t", "Q,spprclib,8,bidir_vec,-7,1,1.000,t"],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                "P,spprclib,8,PWDefault,0,ERROR(127),,,1,t",
                "P,spprclib,8,PWBucket,0,OK,-10,1.000,1,t",
                "Q,spprclib,8,PWDefault,0,OK,-7,1.000,1,t",
                "Q,spprclib,8,PWBucket,0,UNPARSED,,,1,t",
            ],
        )
        out = pathwyse11_table(bg, pw)
        assert len(out.splitlines()) == 2  # header only: both instances failed
        err = capsys.readouterr().err
        assert (
            "excluded (no result): P ng8 seq: bgspprc OK, PWDefault ERROR(127), PWBucket OK" in err
        )
        assert "excluded (no result): Q ng8 seq: bgspprc OK, PWDefault OK, PWBucket UNPARSED" in err

    def test_solver_failure_counts_as_unsolved(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        # A crash (killed by a signal, rc > 128) and a label-capped bgspprc
        # solve stay in, unsolved at the time limit, and agree on no cost.
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "P,spprclib,8,bidir_vec,-10,1,1.000,t,OK",
                "Q,spprclib,8,bidir_vec,-6,1,2.000,t,CAPPED",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                "P,spprclib,8,PWDefault,0,ERROR(136),,,1,t",
                "P,spprclib,8,PWBucket,0,OK,-10,1.000,1,t",
                "Q,spprclib,8,PWDefault,0,OK,-7,1.000,1,t",
                "Q,spprclib,8,PWBucket,0,OK,-7,1.000,1,t",
            ],
        )
        out = pathwyse11_table(bg, pw)
        solved = {
            c[4]: c[8] for c in ([x.strip() for x in ln.split("|")] for ln in out.splitlines()[2:])
        }
        assert solved == {"bgspprc": "1/2", "PWDefault": "1/2", "PWBucket": "2/2"}
        err = capsys.readouterr().err
        assert "unsolved: P ng8 seq: PWDefault ERROR(136)" in err
        assert "unsolved: Q ng8 seq: bgspprc CAPPED" in err
        assert "excluded" not in err
        # Q's capped cost is no optimum: blank, not ne, for both algorithms.
        assert "cost agreement (PWBucket, n=2): eq=1  ne=0  blank=1" in err

    def test_all_prints_the_published_tables(
        self,
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        capsys: pytest.CaptureFixture[str],
    ) -> None:
        # `all` (the default) prints the PathWyse 1.1.0 and pull labelling
        # tables, both from the 1.1.0 run's CSVs, and neither superseded one.
        bg11, pw11 = _pw11_t2_fixture(tmp_path)
        with open(bg11, "a") as f:
            f.write("A,ng8,8,para_bidir_vec,-1,1,1.000,t\n")
        paper = _write(tmp_path, "paper.csv", PAPER_HEADER, ["A,8,0,0,0,0,2.000"])
        missing = str(tmp_path / "superseded.csv")
        argv = ["compute_means.py", "--bg", missing, "--pw", missing, "--paper", str(paper)]
        argv += ["--bg11", str(bg11), "--pw11", str(pw11)]
        monkeypatch.setattr(sys, "argv", argv)
        assert main() == 0
        out = capsys.readouterr().out
        assert "### PathWyse 1.1.0 comparison" in out and "| t2   | bgspprc" in out
        assert "### Paper comparison (rcspp)" in out and "|  8 | bgspprc  |  **1.000** |" in out
        assert "mode/SIMD" not in out and "Pathwyse comparison" not in out

    def test_agreement_claim(self, tmp_path: Path) -> None:
        bg, pw = _pw11_fixture(tmp_path)
        # seq P agrees with both; seq Q is no comparison (bgspprc timed out);
        # par P agrees with PWDefault, and its PWBucket cost -11 is not -10.
        assert pathwyse11_agreement(bg, pw) == (
            "bgspprc disagrees with PWBucket in 1 of the 4 comparisons"
            " (instance, ng, line, algorithm) where both found an optimum"
        )
        bg, pw = _pw11_t2_fixture(tmp_path)
        # 3 per line (P with both, Q with PWDefault), on `par` and on `t2`
        assert pathwyse11_agreement(bg, pw).startswith("bgspprc and PathWyse agree in all 6 ")

    def test_solver_failure(self) -> None:
        assert solver_failure("CAPPED") and solver_failure("ERROR(136)")
        assert not solver_failure("ERROR(127)") and not solver_failure("ERROR(1)")
        assert not solver_failure("UNPARSED") and not solver_failure("TIMEOUT")

    def test_a_run_stopped_from_outside_is_no_solver_failure(self) -> None:
        for rc in (129, 130, 143):  # SIGHUP, SIGINT, SIGTERM
            assert not solver_failure(f"ERROR({rc})") and script_failure(f"ERROR({rc})")
        assert solver_failure("ERROR(137)")  # SIGKILL: the memory limit

    def test_script_failure(self) -> None:
        assert script_failure("UNPARSED") and script_failure("ERROR(127)")
        for status in ("OK", "TIMEOUT", "CAPPED", "ERROR(139)"):
            assert not script_failure(status)

    def test_harness_failure_of_bgspprc_is_excluded_not_a_timeout(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "P,spprclib,8,bidir_vec,-10,1,1.000,t,OK",
                "Q,spprclib,8,bidir_vec,,,,t,ERROR(127)",
                "R,spprclib,8,bidir_vec,,,,t,TIMEOUT",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                f"{i},spprclib,8,{a},0,OK,-7,1.000,1,t"
                for i in ("P", "Q", "R")
                for a in ("PWDefault", "PWBucket")
            ],
        )
        out = pathwyse11_table(bg, pw)
        cells = [c.strip() for c in out.splitlines()[2].split("|")]
        assert cells[4] == "bgspprc" and cells[8] == "1/2"  # P solved, R timed out
        err = capsys.readouterr().err
        assert "excluded (no result): Q ng8 seq: bgspprc ERROR(127)" in err
        assert " P ng8" not in err and " R ng8" not in err

    def test_bgspprc_row_without_ng_does_not_break_the_join(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            ["P,spprclib,8,bidir_vec,-10,1,1.000,t", "X,other,,bidir_vec,-1,1,1.000,t"],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                "P,spprclib,8,PWDefault,0,OK,-10,1.000,1,t",
                "P,spprclib,8,PWBucket,0,OK,-10,1.000,1,t",
            ],
        )
        assert [r["instance"] for r in join_pathwyse11(bg, pw)] == ["P"]

    def test_rcspp(self, tmp_path: Path) -> None:
        # One rcspp instance under its three directories' names, and a spprclib
        # one of the same name: each row joins its own set's, and a file run at
        # another ng than its own (ng8 at 24) stays out of both joins.
        runs = [("ng8", "8", 1), ("ng24", "24", 2), ("spprclib", "24", 3), ("ng8", "24", 9)]
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [f"P,{s},{ng},bidir_vec,-{t},1,{t}.000,t" for s, ng, t in runs],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                f"P,{s},{ng},{a},0,OK,-{t},{2 * t}.000,1000000,t"
                for s, ng, t in runs
                for a in ("PWDefault", "PWBucket")
            ],
        )
        rows = join_pathwyse11(bg, pw)
        assert [(r["set"], r["ng"], r["bgspprc_s"], r["PWBucket_s"]) for r in rows] == [
            ("rcspp", "8", "1.000", "2.000"),
            ("rcspp", "24", "2.000", "4.000"),
            ("spprclib", "24", "3.000", "6.000"),
        ]
        assert {r["PWDefault_agree"] for r in rows} == {"eq"}
        # spprclib before rcspp, as in every table.
        shown = [c[:2] for c in _cells(pathwyse11_table(bg, pw)) if c[3] == "bgspprc"]
        assert shown == [["spprclib", "24"], ["rcspp", "8"], ["rcspp", "24"]]

    def test_two_resource_orders_are_refused(self, tmp_path: Path) -> None:
        def join(bg_order: str | None, pw_order: str | None) -> list[dict[str, str]]:
            """None: a CSV from before the column, capacity first (#291)."""

            def csv_of(name: str, header: str, rows: list[str], order: str | None) -> Path:
                if order is not None:
                    header += ",first_resource"
                    rows = [f"{r},{order if ',ng8,' in r else ''}" for r in rows]
                return _write(tmp_path, name, header, rows)

            sets = ("ng8", "spprclib")
            bg = [f"P,{s},8,bidir_vec,-1,1,1.000,t" for s in sets]
            pw = [f"P,{s},8,{a},0,OK,-1,1.000,1,t" for s in sets for a in ("PWDefault", "PWBucket")]
            return join_pathwyse11(
                csv_of("bgspprc.csv", BG_HEADER, bg, bg_order),
                csv_of("pathwyse.csv", PW11_HEADER, pw, pw_order),
            )

        for bg_order, pw_order in (("time", "time"), ("capacity", None), (None, None)):
            assert len(join(bg_order, pw_order)) == 2
        for order, other in (("time", "capacity"), ("time", None), (None, "time")):
            with pytest.raises(SystemExit, match="rcspp rows with capacity and time first"):
                join(order, other)

    def test_rcspp_costs_are_reported_apart(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        # Per rcspp row: bgspprc's cost and paths, and PathWyse's cost.
        runs = {
            "A": ("-2.000", "1", "-2.000000"),  # equal
            "B": ("0.000", "0", "0.000000"),  # no path on either side
            "C": ("0.000", "0", "-0.500000"),  # bgspprc missed one
        }
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            ["P,spprclib,8,bidir_vec,-10,1,1.000,t", "D,ng8,8,bidir_vec,,,,t"]
            + [f"{i},ng8,8,bidir_vec,{c},{n},1.000,t" for i, (c, n, _) in runs.items()],
        )
        pw_costs = {("P", "spprclib"): "-10", ("D", "ng8"): "-1"}
        pw_costs |= {(i, "ng8"): c for i, (_, _, c) in runs.items()}
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                f"{i},{s},8,{a},0,OK,{c},1.000,1000000,t"
                for (i, s), c in pw_costs.items()
                for a in ("PWDefault", "PWBucket")
            ],
        )
        pathwyse11_table(bg, pw)
        err = capsys.readouterr().err
        assert "\ncost agreement (PWBucket, n=1): eq=1  ne=0  blank=0" in err
        assert (
            "rcspp cost agreement (PWBucket, n=4): equal=1  no improving path, confirmed=1"
            "  different=1  unsolved=1"
        ) in err
        assert pathwyse11_agreement(bg, pw).startswith("bgspprc and PathWyse agree in all 2 ")
        assert pathwyse11_agreement_rcspp(bg, pw) == (
            "of the 6 comparisons (instance, ng, line, algorithm) on rcspp that both solved,"
            " 2 have equal costs, 2 confirm that no path has a negative cost, and 2 disagree"
        )

    def test_time_is_setup_and_solve_where_the_csv_has_it(self, tmp_path: Path) -> None:
        bg, _ = _pw11_fixture(tmp_path)

        def joined(setup_solve: tuple[str, str]) -> dict[str, str]:
            header = PW11_HEADER + ",wall_s,peak_kib,setup_solve_s"
            rows = [
                f"P,spprclib,8,PWDefault,0,OK,-10,3.000,1,t,9,1,{setup_solve[0]}",
                f"P,spprclib,8,PWBucket,0,OK,-10,1.000,1,t,9,1,{setup_solve[1]}",
                "Q,spprclib,8,PWDefault,0,TIMEOUT,,,1,t,9,1,",  # no time to have
                "Q,spprclib,8,PWBucket,0,TIMEOUT,,,1,t,9,1,",
            ]
            pw = _write(tmp_path, "pathwyse.csv", header, rows)
            return join_pathwyse11(bg, pw)[0]

        row = joined(("4.000", "2.000"))
        assert (row["PWDefault_s"], row["PWBucket_s"]) == ("4.000", "2.000")
        row = joined(("", ""))
        assert (row["PWDefault_s"], row["PWBucket_s"]) == ("3.000", "1.000")
        with pytest.raises(SystemExit, match="setup_solve_s on some solved rows only"):
            joined(("4.000", ""))

    def test_two_thread_line(self, tmp_path: Path) -> None:
        # `run_benchmarks.sh --threads 2` rows (mode para_bidir_vec-t2) form
        # their own line against parallel=1, apart from the default threads.
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_HEADER,
            [
                "P,spprclib,24,para_bidir_vec,-10,1,1.000,t",
                "P,spprclib,24,para_bidir_vec-t2,-10,1,3.000,t",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW11_HEADER,
            [
                "P,spprclib,24,PWDefault,1,OK,-10,1.000,1,t",
                "P,spprclib,24,PWBucket,1,OK,-10,1.000,1,t",
            ],
        )
        rows = join_pathwyse11(bg, pw)
        assert [(r["line"], r["bgspprc_s"]) for r in rows] == [
            ("par", "1.000"),
            ("t2", "3.000"),
        ]
        out = pathwyse11_table(bg, pw)
        t2 = next(ln for ln in out.splitlines() if "| t2 " in ln and "bgspprc" in ln)
        cells = [c.strip() for c in t2.split("|")]
        assert cells[5] == "2" and cells[6] == "3.000"


def _pw11_t2_fixture(tmp_path: Path, bg_q: str = "1.000") -> tuple[Path, Path]:
    """Two spprclib ng24 instances on every line; on `t2` bgspprc takes 1 s
    on P and `bg_q` on Q ('' for a timeout), PWDefault 3 s on both and
    PWBucket 1 s on P and a timeout on Q."""
    q = f"-7,1,{bg_q}" if bg_q else ",,"
    bg = _write(
        tmp_path,
        "bgspprc.csv",
        BG_HEADER,
        [
            "P,spprclib,24,para_bidir_vec,-10,1,0.100,t",
            "Q,spprclib,24,para_bidir_vec,-7,1,0.100,t",
            "P,spprclib,24,para_bidir_vec-t2,-10,1,1.000,t",
            f"Q,spprclib,24,para_bidir_vec-t2,{q},t",
        ],
    )
    pw = _write(
        tmp_path,
        "pathwyse.csv",
        PW11_HEADER,
        [
            "P,spprclib,24,PWDefault,1,OK,-10,3.000,1,t",
            "Q,spprclib,24,PWDefault,1,OK,-7,3.000,1,t",
            "P,spprclib,24,PWBucket,1,OK,-10,1.000,1,t",
            "Q,spprclib,24,PWBucket,1,TIMEOUT,,,1,t",
        ],
    )
    return bg, pw


class TestRcsppCosts:
    BG = BG_STATUS_HEADER
    GOOD: ClassVar[list[str]] = [
        "A,ng8,8,para_bidir_vec-t2-theta1e-3,-2.000,1,1.000,t,OK",
        "B,ng8,8,para_bidir_vec-t2-theta1e-3,-0.000,1,1.000,t,OK",
        "C,ng8,8,para_bidir_vec-t2-theta1e-3,0.000,0,1.000,t,OK",
        "D,ng8,8,para_bidir_vec-t2-theta1e-3,,,,t,TIMEOUT",
        "A,ng24,4,para_bidir_vec-t2-theta1e-3,-7.000,1,1.000,t,OK",
        "A,ng8,8,para_bidir_vec-t2,-9.000,1,1.000,t,OK",  # a timed row: not read
    ]
    PW: ClassVar[dict[str, str]] = {
        "A,ng8,8": "OK,-2.000400",
        "B,ng8,8": "OK,0.000000",
        "C,ng8,8": "OK,0.300000",
        "D,ng8,8": "OK,-1.000000",
        "A,ng24,4": "OK,-7.000000",
    }

    def _report(self, tmp_path: Path, bg: list[str], pw: dict[str, str]) -> tuple[str, bool]:
        rows = []
        for k, v in pw.items():
            status, cost = v.split(",")
            for a in ("PWDefault", "PWBucket"):
                rows.append(f"{k},{a},1,{status},{cost},1.000,1000000,t")
        # Each group's rows from a CSV of its own.
        cut = len(rows) - 2
        return rcspp_costs_table(
            [_write(tmp_path, "theta.csv", self.BG, bg)],
            [
                _write(tmp_path, "main.csv", PW11_HEADER, rows[:cut]),
                _write(tmp_path, "ng4.csv", PW11_HEADER, rows[cut:]),
            ],
        )

    def test_counts(self, tmp_path: Path) -> None:
        table, ok = self._report(tmp_path, self.GOOD, self.PW)
        assert ok
        # files, ng, solver, equal, negative, no path, different, unsolved
        assert _cells(table)[0] == ["ng8", "8", "PWDefault", "2", "1", "1", "0", "1"]
        assert _cells(table)[3] == ["ng24", "4", "PWBucket", "1", "1", "0", "0", "0"]

    def test_no_path_is_checked_against_theta(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        # At --theta 0.5 a cost of 0.3 is a path bgspprc should have returned.
        bg = [r.replace("theta1e-3", "theta0.5") for r in self.GOOD]
        table, ok = self._report(tmp_path, bg, self.PW)
        assert not ok and _cells(table)[0][6] == "1"
        assert "different: C ng8 at ng8, PWBucket: 0.000 and 0.300000" in capsys.readouterr().err

    @pytest.mark.parametrize(
        ("pw", "message"),
        [
            ({"C,ng8,8": None}, "missing: C ng8 at ng8, PWDefault"),
            ({"C,ng8,8": "UNPARSED,"}, "no result: C ng8 at ng8, PWDefault: UNPARSED"),
        ],
    )
    def test_a_row_without_a_result_fails(
        self,
        tmp_path: Path,
        capsys: pytest.CaptureFixture[str],
        pw: dict[str, str | None],
        message: str,
    ) -> None:
        rows = {k: v for k, v in {**self.PW, **pw}.items() if v is not None}
        assert not self._report(tmp_path, self.GOOD, rows)[1]
        assert message in capsys.readouterr().err

    def test_nothing_to_compare_fails(self, tmp_path: Path) -> None:
        assert not self._report(tmp_path, self.GOOD[-1:], self.PW)[1]


def _with_memory(path: Path, kib: list[str]) -> None:
    """Add a peak_kib column to the CSV at `path`, one value per row."""
    header, *rows = path.read_text().splitlines()
    lines = [f"{header},peak_kib", *(f"{r},{k}" for r, k in zip(rows, kib, strict=True))]
    path.write_text("\n".join(lines) + "\n")


class TestPathwyse11Memory:
    def test_no_columns_without_it(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        assert "mem" not in pathwyse11_table(bg, pw)
        assert "memory" not in pathwyse11_summary(bg, pw)

    def test_geomean_and_max_over_the_instances_every_solver_has_it_on(
        self, tmp_path: Path
    ) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        # On `t2`: P 4 and Q 16 MiB for bgspprc, PWDefault 1 and 1, PWBucket 2
        # and, on the instance it timed out on, 8. The `par` line lacks Q's.
        _with_memory(bg, ["1024", "", "4096", "16384"])
        _with_memory(pw, ["1024", "1024", "2048", "8192"])
        table = pathwyse11_table(bg, pw)
        rows = {(c[2], c[3]): c for c in _cells(table)}
        assert table.splitlines()[0].endswith("| mem geo (MiB) | mem max (MiB) |")
        assert rows[("t2", "bgspprc")][-2:] == ["8.0", "16.0"]
        assert rows[("t2", "PWDefault")][-2:] == ["1.0", "1.0"]
        assert rows[("t2", "PWBucket")][-2:] == ["4.0", "8.0"]
        assert rows[("par", "PWBucket")][-2:] == ["2.0", "2.0"]  # P alone
        assert _cells(pathwyse11_summary(bg, pw))[0][-1] == "8.0 / 1.0 / 4.0"

    def test_a_cell_without_it_is_blank(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        _with_memory(bg, ["", "", "4096", "4096"])
        _with_memory(pw, ["1024"] * 4)
        rows = {(c[2], c[3]): c for c in _cells(pathwyse11_table(bg, pw))}
        assert rows[("par", "bgspprc")][-2:] == ["", ""]
        assert rows[("t2", "bgspprc")][-2:] == ["4.0", "4.0"]


class TestPathwyse11Profile:
    def test_counts_instances_at_least_each_ratio(self, tmp_path: Path) -> None:
        rows = {(c[2], c[3]): c for c in _cells(pathwyse11_profile(*_pw11_t2_fixture(tmp_path)))}
        # Instances, then those at >= 1/10, 1/4, 1/2, 1, 2, 4 and 10.
        assert rows[("t2", "PWDefault")][4:] == ["2", "2", "2", "2", "2", "2", "0", "0"]  # 3, 3
        assert rows[("t2", "PWBucket")][4:] == ["2", "2", "2", "2", "2", "1", "1", "1"]  # 1, 120

    def test_slower_and_unsolved_by_both(self, tmp_path: Path) -> None:
        # bgspprc times out on Q: PWDefault at 3/120, PWBucket timing out too.
        bg, pw = _pw11_t2_fixture(tmp_path, bg_q="")
        rows = {(c[2], c[3]): c for c in _cells(pathwyse11_profile(bg, pw))}
        assert rows[("t2", "PWDefault")][4:] == ["2", "1", "1", "1", "1", "1", "0", "0"]
        assert rows[("t2", "PWBucket")][4:] == ["2", "2", "2", "2", "2", "0", "0", "0"]


class TestOldShift:
    """At 1 s, the superseded tables' shift, no unshifted mean is shown."""

    def test_no_unshifted_mean(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        assert "geo" in pathwyse11_table(bg, pw) and "geo" in pathwyse11_summary(bg, pw)
        table = pathwyse11_table(bg, pw, OLD_SHIFT)
        summary = pathwyse11_summary(bg, pw, OLD_SHIFT)
        assert "geo" not in table and "geo" not in summary
        # PWDefault, 3 s to bgspprc's 1 s on both: (3 + 1) / (1 + 1).
        rows = {(c[2], c[3]): c for c in _cells(table)}
        assert rows[("t2", "PWDefault")][5:] == ["3.000", "2/2", "2.00", "2.00–2.00"]
        assert _cells(summary)[0][2:4] == ["**1.000**", "3.000"]
        assert pathwyse11_claim(bg, pw, OLD_SHIFT).startswith("2.00×–7.78× faster")

    def test_used_only_when_told(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)

        def table(*args: str) -> str:
            cmd = [sys.executable, str(SCRIPT), "pathwyse11", "--bg11", str(bg), "--pw11", str(pw)]
            return subprocess.run([*cmd, *args], capture_output=True, text=True, check=True).stdout

        assert table() == pathwyse11_table(bg, pw) + "\n"
        assert table("--shift", "1") == pathwyse11_table(bg, pw, OLD_SHIFT) + "\n"

    @pytest.mark.parametrize("shift", ["0", "-1", "inf", "nan"])
    def test_a_shift_not_above_zero_is_refused(self, shift: str) -> None:
        cmd = [sys.executable, str(SCRIPT), "pathwyse11", f"--shift={shift}"]
        run = subprocess.run(cmd, capture_output=True, text=True)
        assert run.returncode == 2 and "more than 0" in run.stderr


def test_geomean_of_a_zero_time() -> None:
    assert f"{shifted_geomean([0.0, 4.0], 0.0):.3f}" == "0.000"  # not -0.000
    assert math.isclose(shifted_geomean([0.0, 0.03], 0.01), 0.01)


class TestPathwyse11Summary:
    def test_summary_shows_the_two_thread_line(self, tmp_path: Path) -> None:
        out = pathwyse11_summary(*_pw11_t2_fixture(tmp_path))
        rows = out.splitlines()[2:]
        assert len(rows) == 1  # the `par` line is not shown
        cells = [c.strip() for c in rows[0].split("|")]
        # bgspprc 1 s on both: both means 1.000, bold as the best
        assert cells[3] == "**1.000** / **1.000**" and cells[4] == "3.000 / 3.000"
        # PWDefault: 3.01/1.01 on both instances
        assert cells[6] == "2.98× (2.98–2.98)"
        # PWBucket: ratios 1 and 120.01/1.01
        assert cells[7].startswith(f"{math.sqrt(120.01 / 1.01):.2f}× ")
        assert cells[8] == "**2** / **2** / 1 of 2"

    def test_claim_faster_everywhere(self, tmp_path: Path) -> None:
        claim = pathwyse11_claim(*_pw11_t2_fixture(tmp_path))
        assert claim == (
            f"2.98×–{math.sqrt(120.01 / 1.01):.2f}× faster than PathWyse 1.1.0 in every comparison"
            " and solves at least as many instances in each"
        )

    def test_claim_mixed_names_the_range_and_fewer_solved(self, tmp_path: Path) -> None:
        # bgspprc times out on Q: slower than PWDefault there.
        claim = pathwyse11_claim(*_pw11_t2_fixture(tmp_path, bg_q=""))
        # PWDefault: ratios 3.01/1.01 and 3.01/120.01, lead 0.27, slower;
        # PWBucket: 1 and 1 (both time out on Q), a tie.
        assert claim == (
            "slower than PathWyse 1.1.0 in 1 of 2 comparisons and tied in 1"
            " (ratios 0.27×–1.00×; PWDefault is faster on spprclib at ng 24),"
            " and solves fewer instances in 1 of 2"
        )

    def test_memory_claim(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        with pytest.raises(ValueError, match="peak memory"):
            pathwyse11_memory_claim(bg, pw)
        # On `t2`: bgspprc 8 MiB, PWDefault 1 and PWBucket 4.
        _with_memory(bg, ["1024", "1024", "8192", "8192"])
        _with_memory(pw, ["1024", "1024", "4096", "4096"])
        assert pathwyse11_memory_claim(bg, pw) == (
            "uses 2.00×–8.00× the peak memory of PathWyse 1.1.0"
        )

    def test_no_memory_claim_where_a_cell_has_none(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        _with_memory(bg, ["1024", "1024", "8192", "8192"])
        _with_memory(pw, ["1024", "1024", "4096", "4096"])
        with open(bg, "a") as f:
            f.write("P,spprclib,8,para_bidir_vec-t2,-10,1,1.000,t,\n")
        with open(pw, "a") as f:
            f.writelines(f"P,spprclib,8,{a},1,OK,-10,3.000,1,t,1024\n" for a in PW11_ALGOS)
        assert len(_cells(pathwyse11_summary(bg, pw))) == 2
        with pytest.raises(ValueError, match="one without peak memory"):
            pathwyse11_memory_claim(bg, pw)

    def test_memory_claim_mixed(self, tmp_path: Path) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        _with_memory(bg, ["1024", "1024", "2048", "2048"])
        _with_memory(pw, ["1024", "1024", "4096", "4096"])
        assert pathwyse11_memory_claim(bg, pw) == (
            "uses more peak memory than PathWyse 1.1.0 in 1 of 2 comparisons (ratios 0.50×–2.00×)"
        )

    def test_threads_claim(self, tmp_path: Path) -> None:
        # `par` 0.1 s and `t2` 1 s on both instances: 1.01/0.11.
        assert pathwyse11_threads_claim(*_pw11_t2_fixture(tmp_path)) == (
            "9.18× faster than two at every set and ng"
        )

    @pytest.mark.parametrize("mode", ["para_bidir_vec", "para_bidir_vec-t2"])
    def test_no_threads_claim_where_a_cell_has_one_line(self, tmp_path: Path, mode: str) -> None:
        bg, pw = _pw11_t2_fixture(tmp_path)
        with open(bg, "a") as f:
            f.write(f"P,spprclib,8,{mode},-10,1,1.000,t\n")
        with open(pw, "a") as f:
            f.writelines(f"P,spprclib,8,{a},1,OK,-10,3.000,1,t\n" for a in PW11_ALGOS)
        with pytest.raises(ValueError, match="without both par and t2"):
            pathwyse11_threads_claim(bg, pw)


class TestBgStatus:
    def test_legacy_row_reads_ok_with_a_cost_and_time_else_timeout(self) -> None:
        assert bg_status({"cost": "-1", "time_s": "0.100"}) == "OK"
        assert bg_status({"cost": "", "time_s": "0.100"}) == "TIMEOUT"
        assert bg_status({"cost": "", "time_s": ""}) == "TIMEOUT"

    def test_status_column_wins(self) -> None:
        assert bg_status({"time_s": "", "status": "ERROR(3)"}) == "ERROR(3)"
        assert bg_status({"time_s": "", "status": "UNPARSED"}) == "UNPARSED"
        assert bg_status({"time_s": "", "status": "TIMEOUT"}) == "TIMEOUT"


def _solved(table: str, *key: str) -> str:
    """The `solved` cell of the table row whose leading cells are `key`, bold
    or not."""
    for ln in table.splitlines()[2:]:
        cells = [c.strip() for c in ln.split("|")[1:-1]]
        if tuple(cells[: len(key)]) == key:
            return cells[-1].replace("**", "")
    raise AssertionError(f"no row {key} in\n{table}")


BG_STATUS_ROWS = (
    "A,spprclib,8,para_bidir_vec,-1,1,0.500,t,OK",
    "B,spprclib,8,para_bidir_vec,,,,t,TIMEOUT",
    "C,spprclib,8,para_bidir_vec,,,,t,ERROR(134)",
    "D,spprclib,8,para_bidir_vec,,,,t,UNPARSED",
    "A,ng8,8,para_bidir_vec,-1,1,0.500,t,OK",
    "B,ng8,8,para_bidir_vec,,,,t,TIMEOUT",
    "C,ng8,8,para_bidir_vec,,,,t,ERROR(6)",
)


class TestFailedBgspprcRunsExcluded:
    """A failed bgspprc run (ERROR/UNPARSED) is left out of every table that
    reads bgspprc.csv and named on stderr; a timeout still counts at 120 s."""

    def test_pathwyse_table(self, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
        # spprclib rows only: the join keys on (instance, ng), which the rcspp
        # rows of the same names would overwrite.
        spprclib = [r for r in BG_STATUS_ROWS if ",spprclib," in r]
        bg = _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, spprclib)
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            [f"{i},spprclib,8,-1,1.000,1000000,t" for i in "ABCD"],
        )
        out = pathwyse_table(bg, pw)
        assert _solved(out, "spprclib", "8", "bgspprc") == "1/2"
        assert _solved(out, "spprclib", "8", "pathwyse") == "2/2"
        err = capsys.readouterr().err
        assert "excluded (no result): C ng8: bgspprc ERROR(134)" in err
        assert "excluded (no result): D ng8: bgspprc UNPARSED" in err
        assert "B ng8" not in err
        # --rows keeps the failed rows, with their status
        statuses = {r["instance"]: r["bgspprc_status"] for r in join_pathwyse(bg, pw)}
        assert statuses == {"A": "OK", "B": "TIMEOUT", "C": "ERROR(134)", "D": "UNPARSED"}

    def test_rcspp_table(self, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
        bg = _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, list(BG_STATUS_ROWS))
        paper = _write(tmp_path, "paper.csv", PAPER_HEADER, [f"{i},8,0,0,0,0,1.000" for i in "ABC"])
        out = rcspp_table(bg, paper)
        assert _solved(out, "8", "bgspprc") == "1/2"
        assert _solved(out, "8", "paper") == "2/2"
        assert "excluded (no result): C ng8: bgspprc ERROR(6)" in capsys.readouterr().err
        rows = {r["instance"]: r for r in join_rcspp(bg, paper)}
        assert rows["C"]["bgspprc_s"] == "TL" and rows["C"]["bgspprc_status"] == "ERROR(6)"

    def test_modes_table(self, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
        bg = _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, list(BG_STATUS_ROWS))
        out = modes_table(bg)
        assert _solved(out, "spprclib", "8", "para_bidir_vec") == "1/2"
        assert _solved(out, "rcspp", "8", "para_bidir_vec") == "1/2"
        err = capsys.readouterr().err
        assert (
            "excluded (no result): C spprclib ng8 para_bidir_vec (all modes): bgspprc ERROR(134)"
            in err
        )
        assert "excluded (no result): C ng8 ng8 para_bidir_vec (all modes): bgspprc ERROR(6)" in err

    def test_modes_table_drops_a_failed_instance_from_every_mode(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "A,spprclib,8,mono_base,-1,1,0.500,t,OK",
                "D,spprclib,8,mono_base,,,,t,ERROR(134)",
                "A,spprclib,8,mono_vec,-1,1,0.500,t,OK",
                "D,spprclib,8,mono_vec,-1,1,90.000,t,OK",
                "D,spprclib,24,mono_vec,-1,1,90.000,t,OK",  # other ng: kept
            ],
        )
        out = modes_table(bg)
        assert _solved(out, "spprclib", "8", "mono_base") == "1/1"
        assert _solved(out, "spprclib", "8", "mono_vec") == "1/1"
        assert _solved(out, "spprclib", "24", "mono_vec") == "1/1"
        err = capsys.readouterr().err
        assert "excluded (no result): D spprclib ng8 mono_base (all modes)" in err

    def test_capped_solve_is_excluded_not_exact(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        # Left out with or without the cost and time run_benchmarks.sh blanks.
        rows = [
            "A,spprclib,8,para_bidir_vec,-1,1,0.500,t,OK",
            "B,spprclib,8,para_bidir_vec,,,,t,CAPPED",
            "C,spprclib,8,para_bidir_vec,-1,1,0.500,t,CAPPED",
        ]
        bg = _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, rows)
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            [f"{i},spprclib,8,-1,1.000,1000000,t" for i in "ABC"],
        )
        assert _solved(modes_table(bg), "spprclib", "8", "para_bidir_vec") == "1/1"
        assert _solved(pathwyse_table(bg, pw), "spprclib", "8", "bgspprc") == "1/1"
        err = capsys.readouterr().err
        for i in "BC":
            assert f"excluded (no result): {i} ng8: bgspprc CAPPED" in err

    # peak_kib is the only column of the merged rows after the status that counts.
    ABLATION_HEADER = BG_STATUS_HEADER + ",peak_kib"

    @staticmethod
    def _ablation_rows(instance: str, **cells: str) -> list[str]:
        """A row per mode, by default solved in 0.990 s with 2 MiB."""
        directions = {"mono": "-t1", "bidir": "-t1", "para_bidir": ""}
        return [
            f"{instance},spprclib,8,{d}_{b}{end}," + cells.get(f"{d}_{b}", "-1,1,0.990,t,OK,2048")
            for d, end in directions.items()
            for b in ("base", "vec")
        ]

    def test_mode_ablation_table(self, tmp_path: Path) -> None:
        rows = [
            *self._ablation_rows("A", mono_vec="-1,1,0.490,t,OK,1024"),
            # The memory limit's kill is unsolved, at 120 s, and its peak left out.
            *self._ablation_rows("B", mono_base=",,,t,ERROR(137),9999999"),
            "A,ng8,8,mono_base,-1,1,5.000,t,OK,1024",  # another set
        ]
        path = _write(tmp_path, "bgspprc.csv", self.ABLATION_HEADER, rows)
        lines = _cells(mode_ablation_table(path, "spprclib"))
        by_direction = {line[1]: line for line in lines}
        sgm = (120.01 * 1.0) ** 0.5 - 0.01
        vec = (0.5 * 1.0) ** 0.5 - 0.01
        ratio = (120.01 * 2.0) ** 0.5
        assert by_direction["mono"] == [
            *("8", "mono", "1", f"{sgm:.3f}", f"**{vec:.3f}**", f"{ratio:.2f}"),
            *("1/2", "2/2", "1.0"),
        ]
        assert by_direction["para_bidir"][2:6] == ["30", "0.990", "0.990", "1.00"]
        assert by_direction["bidir"][6:] == ["2/2", "2/2", "2.0"]

    def test_mode_ablation_claims(self, tmp_path: Path) -> None:
        rows = self._ablation_rows(
            "A", mono_vec="-1,1,1.990,t,OK,1", para_bidir_vec="-1,1,0.490,t,OK,1"
        )
        # A cell of another set where the default is not the fastest.
        rows += [
            r.replace("A,spprclib", "B,roberti")
            for r in self._ablation_rows("A", mono_vec="-1,1,0.490,t,OK,1")
        ]
        path = _write(tmp_path, "bgspprc.csv", self.ABLATION_HEADER, rows)
        assert mode_ablation_claim(path) == (
            "the default has the smallest sgm of the six on 1 of the 2 cells (set, ng);"
            " with SIMD, the ratio to it is 0.50–4.00 for `mono` and 1.00–2.00 for `bidir`"
        )
        assert mode_ablation_simd_claim(path) == (
            "scalar / SIMD is 0.50–2.00 for `mono`, 1.00–1.00 for `bidir`"
            " and 1.00–2.00 for `para_bidir`"
        )

    @pytest.mark.parametrize(
        ("rows", "problem"),
        [
            (["A,spprclib,8,mono_vec,-1,1,0.5,t,OK,1"], "the same instances"),
            (["A,spprclib,8,mono_vec,,,,t,UNPARSED,1"], "UNPARSED is no result"),
            (["A,spprclib,8,mono_vec,-1,1,0.5,t,OK,1"] * 2, "two rows"),
        ],
    )
    def test_mode_ablation_table_refuses_a_run_with_holes(
        self, tmp_path: Path, rows: list[str], problem: str
    ) -> None:
        path = _write(tmp_path, "bgspprc.csv", self.ABLATION_HEADER, rows)
        with pytest.raises(ValueError, match=problem):
            mode_ablation_table(path, "spprclib")

    def test_legacy_csv_reads_every_blank_row_as_a_timeout(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        legacy = [ln.rsplit(",", 1)[0] for ln in BG_STATUS_ROWS]
        out = modes_table(_write(tmp_path, "bgspprc.csv", BG_HEADER, legacy))
        assert _solved(out, "spprclib", "8", "para_bidir_vec") == "1/4"
        assert "excluded" not in capsys.readouterr().err


class TestUnboundedInstance:
    """G-n262-k25-316 has no finite optimum in the ng relaxation with
    cost-ranked sets (#345): out of the tables, with a footnote, unless some
    solver solved it."""

    NAME = UNBOUNDED_NG[1]

    def _pw11(
        self, tmp_path: Path, bg_u: tuple[str, str], default_u: str, bucket_u: str
    ) -> tuple[Path, Path]:
        """P, solved by all at ng 8 and 24, and the instance: bgspprc's
        (cost,paths,time and status) at both ng, PathWyse's status,cost,time at
        ng 24, a timeout and a crash at ng 8."""
        cells, status = bg_u
        bg = [f"P,spprclib,{ng},bidir_vec,-10,1,1.000,t,OK" for ng in (8, 24)]
        bg += [f"{self.NAME},spprclib,{ng},bidir_vec,{cells},t,{status}" for ng in (8, 24)]
        pw = [f"P,spprclib,{ng},{a},0,OK,-10,1.000,1,t" for ng in (8, 24) for a in PW11_ALGOS]
        pw += [
            f"{self.NAME},spprclib,8,PWDefault,0,TIMEOUT,,,1,t",
            f"{self.NAME},spprclib,8,PWBucket,0,ERROR(136),,,1,t",
            f"{self.NAME},spprclib,24,PWDefault,0,{default_u},1,t",
            f"{self.NAME},spprclib,24,PWBucket,0,{bucket_u},1,t",
        ]
        return (
            _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, bg),
            _write(tmp_path, "pathwyse.csv", PW11_HEADER, pw),
        )

    def test_left_out_of_the_pathwyse11_tables(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        paths = self._pw11(tmp_path, (",,", "CAPPED"), "TIMEOUT,,", "ERROR(136),,")
        rows, note = pathwyse11_rows(*paths)
        assert [(r["instance"], r["ng"]) for r in rows] == [("P", "8"), ("P", "24")]
        assert note.startswith(f"\n\n{self.NAME} is left out at ng 8 and 24: ")
        for table in (pathwyse11_table(*paths), pathwyse11_profile(*paths)):
            assert table.endswith(note)
        assert " 1/1 " in pathwyse11_table(*paths)
        # Not reported as unsolved either.
        assert self.NAME not in capsys.readouterr().err

    def test_the_row_dump_keeps_it(
        self,
        tmp_path: Path,
        capsys: pytest.CaptureFixture[str],
        monkeypatch: pytest.MonkeyPatch,
    ) -> None:
        bg, pw = self._pw11(tmp_path, (",,", "CAPPED"), "TIMEOUT,,", "ERROR(136),,")
        args = ["pathwyse11", "--rows", "--bg11", str(bg), "--pw11", str(pw)]
        monkeypatch.setattr(sys, "argv", ["compute_means.py", *args])
        assert main() == 0
        dumped = [ln.split(",")[:3] for ln in capsys.readouterr().out.splitlines()[1:]]
        assert [self.NAME, "spprclib", "8"] in dumped
        assert [self.NAME, "spprclib", "24"] in dumped

    def test_the_readme_table_has_the_footnote(self, tmp_path: Path) -> None:
        paths = self._pw11(tmp_path, (",,", "CAPPED"), "TIMEOUT,,", "ERROR(136),,")
        t2 = paths[0].read_text().replace("bidir_vec", "para_bidir_vec-t2")
        paths[0].write_text(t2)
        paths[1].write_text(paths[1].read_text().replace(",0,", ",1,"))
        table = pathwyse11_summary(*paths)
        assert table.count(" of 1 |") == 2
        assert table.endswith(pathwyse11_rows(*paths)[1]) and self.NAME in table

    def test_kept_at_an_ng_where_a_solver_solved_it(self, tmp_path: Path) -> None:
        paths = self._pw11(tmp_path, (",,", "CAPPED"), "OK,-7,3.000", "TIMEOUT,,")
        rows, note = pathwyse11_rows(*paths)
        assert [(r["instance"], r["ng"]) for r in rows] == [
            ("P", "8"),
            (self.NAME, "24"),
            ("P", "24"),
        ]
        assert f"{self.NAME} is left out at ng 8: " in note

    def test_a_capped_solves_cost_does_not_keep_it(self, tmp_path: Path) -> None:
        paths = self._pw11(tmp_path, ("-7,1,1.000", "CAPPED"), "TIMEOUT,,", "TIMEOUT,,")
        assert {r["instance"] for r in pathwyse11_rows(*paths)[0]} == {"P"}

    def test_no_footnote_without_it(self, tmp_path: Path) -> None:
        paths = _pw11_fixture(tmp_path)
        assert pathwyse11_rows(*paths)[1] == ""
        assert pathwyse11_table(*paths).splitlines()[-1].startswith("|")

    def test_other_sets_keep_the_name(self, tmp_path: Path) -> None:
        rows = [f"{self.NAME},roberti,8,mono_vec,,,,t,TIMEOUT"]
        table = modes_table(_write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, rows))
        assert _solved(table, "roberti", "8", "mono_vec") == "0/1"

    def test_modes_table(self, tmp_path: Path) -> None:
        # At ng 8 no mode solved it; at ng 24 one did, so it counts for both.
        rows = [
            f"{i},spprclib,{ng},{mode},{cells}"
            for i, ng, mode, cells in (
                ("A", 8, "mono_vec", "-1,1,1.000,t,OK"),
                (self.NAME, 8, "mono_vec", ",,,t,TIMEOUT"),
                (self.NAME, 24, "mono_vec", "-1,1,1.000,t,OK"),
                (self.NAME, 24, "bidir_vec", ",,,t,TIMEOUT"),
            )
        ]
        out = modes_table(_write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, rows))
        table, note = out.split("\n\n")
        assert _solved(table, "spprclib", "8", "mono_vec") == "1/1"
        assert _solved(table, "spprclib", "24", "mono_vec") == "1/1"
        assert _solved(table, "spprclib", "24", "bidir_vec") == "0/1"
        assert note.startswith(f"{self.NAME} is left out at ng 8: ")

    def test_superseded_pathwyse_tables(self, tmp_path: Path) -> None:
        rows = ["A,spprclib,8,para_bidir_vec,-1,1,1.000,t,OK"]
        rows += [f"{self.NAME},spprclib,8,para_bidir_vec,,,,t,TIMEOUT"]
        bg = _write(tmp_path, "bgspprc.csv", BG_STATUS_HEADER, rows)
        pw_rows = ["A,spprclib,8,-1,3.000,1000000,t", f"{self.NAME},spprclib,8,,,1,t"]
        pw = _write(tmp_path, "pathwyse.csv", PW_HEADER, pw_rows)
        for table in (pathwyse_table(bg, pw), summary_table(bg, pw)):
            shown, note = table.split("\n\n")
            assert "1/1" in shown or "**1** / **1** of 1" in shown
            assert note.startswith(f"{self.NAME} is left out at ng 8: ")
        assert "2.00× faster" in pathwyse_claim(bg, pw)

    def test_a_page_block_holds_the_footnote(self, tmp_path: Path) -> None:
        paths = self._pw11(tmp_path, (",,", "CAPPED"), "TIMEOUT,,", "ERROR(136),,")
        tables = {"pathwyse11": lambda: pathwyse11_table(*paths)}
        doc = tmp_path / "doc.md"
        doc.write_text("<!-- compute_means: pathwyse11 -->\n<!-- compute_means: end -->\n")
        assert check_files([doc], tables, write=True) == 0
        assert check_files([doc], tables) == 0
        written = doc.read_text()
        assert f"|\n\n{self.NAME} is left out" in written
        # A footnote that is missing or reworded is stale.
        doc.write_text(written.replace("no finite optimum", "an optimum"))
        assert check_files([doc], tables) == 1
        doc.write_text(written.replace(pathwyse11_rows(*paths)[1], ""))
        assert check_files([doc], tables) == 1


def _summary_fixture(tmp_path: Path) -> tuple[Path, Path]:
    """spprclib ng 8: A solved by both, B a bgspprc timeout, C a failed run."""
    bg = _write(
        tmp_path,
        "bgspprc.csv",
        BG_STATUS_HEADER,
        [
            "A,spprclib,8,para_bidir_vec,-1,1,1.000,t,OK",
            "B,spprclib,8,para_bidir_vec,,,,t,TIMEOUT",
            "C,spprclib,8,para_bidir_vec,,,,t,ERROR(1)",
        ],
    )
    pw = _write(
        tmp_path,
        "pathwyse.csv",
        PW_HEADER,
        [f"{i},spprclib,8,-1,3.000,1000000,t" for i in "ABC"],
    )
    return bg, pw


class TestRatioCi:
    def test_ratio_is_the_shifted_sgm_ratio_inside_its_interval(self) -> None:
        pairs = [(1.0, 3.0, True, True), (2.0, 2.0, True, True), (0.5, 4.0, True, True)]
        ratio, lo, hi = ratio_ci(pairs, 1.0)
        bg = shifted_geomean([1.0, 2.0, 0.5], 1.0)
        pw = shifted_geomean([3.0, 2.0, 4.0], 1.0)
        assert ratio == pytest.approx((pw + 1) / (bg + 1))
        assert lo < ratio < hi
        # The interval holds resampled means of the per-instance ratios, so
        # it lies within the smallest and largest of them.
        assert lo >= 1.0 - 1e-12
        assert hi <= 5.0 / 1.5 + 1e-12

    def test_equal_ratios_give_a_point_interval(self) -> None:
        # Every instance at (o + 1) / (b + 1) = 2: each resample gives 2.
        pairs = [(0.0, 1.0, True, True), (1.0, 3.0, True, True), (4.0, 9.0, True, True)]
        assert ratio_ci(pairs, 1.0) == pytest.approx((2.0, 2.0, 2.0))

    def test_seeded_and_reproducible(self) -> None:
        pairs = [(float(i), float(2 * i + i % 3), True, True) for i in range(20)]
        assert ratio_ci(pairs, 1.0) == ratio_ci(pairs, 1.0)
        assert ratio_ci(pairs, 1.0) != ratio_ci(pairs, 1.0, seed=SEED + 1)

    def test_no_pairs_is_an_error(self) -> None:
        with pytest.raises(ValueError):
            ratio_ci([], 1.0)


class TestFasterTiedSlower:
    def test_shifted_times_within_five_percent_tie(self) -> None:
        # Shift 1: 1.0 vs 1.09 is 2.0 vs 2.09, inside 5% (2.1), a tie;
        # 1.0 vs 1.11 is 2.0 vs 2.11, outside it, either way round.
        assert faster_tied_slower([(1.0, 1.09, True, True)], 1.0) == (0, 1, 0)
        assert faster_tied_slower([(1.09, 1.0, True, True)], 1.0) == (0, 1, 0)
        assert faster_tied_slower([(1.0, 1.11, True, True)], 1.0) == (1, 0, 0)
        assert faster_tied_slower([(1.11, 1.0, True, True)], 1.0) == (0, 0, 1)

    def test_a_solve_beats_a_timeout_whatever_the_times(self) -> None:
        # 119 s solved against the 120 s timeout is within 5%, yet not a tie.
        assert faster_tied_slower([(119.0, 120.0, True, False)], 1.0) == (1, 0, 0)
        assert faster_tied_slower([(120.0, 119.0, False, True)], 1.0) == (0, 0, 1)

    def test_two_timeouts_tie(self) -> None:
        assert faster_tied_slower([(120.0, 120.0, False, False)], 1.0) == (0, 1, 0)

    def test_counts_add_up(self) -> None:
        pairs = [
            (1.0, 5.0, True, True),
            (5.0, 1.0, True, True),
            (2.0, 2.0, True, True),
            (120.0, 3.0, False, True),
        ]
        assert faster_tied_slower(pairs, 1.0) == (1, 1, 2)


class TestSummaryTable:
    def test_row(self, tmp_path: Path) -> None:
        out = summary_table(*_summary_fixture(tmp_path), tl=120.0)
        (row,) = out.splitlines()[2:]
        cells = [c.strip() for c in row.split("|")[1:-1]]
        bg_sgm = math.sqrt(2 * 121) - 1  # 1 s and the 120 s timeout, shift 1
        # PathWyse's 3 s beats bgspprc's sgm, so it is the bold one.
        assert cells[:4] == ["spprclib", "8", f"{bg_sgm:.3f}", "**3.000**"]
        _, lo, hi = ratio_ci([(1.0, 3.0, True, True), (120.0, 3.0, False, True)], 1.0)
        assert cells[4] == f"{4 / (bg_sgm + 1):.2f}× ({lo:.2f}–{hi:.2f})"
        # A: bgspprc faster (2 s vs 4 s shifted); B: PathWyse solves, bgspprc not.
        assert cells[5] == "1 / 0 / 1"
        assert cells[6] == "1 / **2** of 2"

    def test_ties_bold_both(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            ["A,roberti,24,para_bidir_vec,-1,1,2.000,t,OK"],
        )
        pw = _write(tmp_path, "pathwyse.csv", PW_HEADER, ["A,roberti,24,-1,2.000,1000000,t"])
        (row,) = summary_table(bg, pw).splitlines()[2:]
        cells = [c.strip() for c in row.split("|")[1:-1]]
        assert cells[2:4] == ["**2.000**", "**2.000**"]
        assert cells[4] == "1.00× (1.00–1.00)"
        assert cells[5] == "0 / 1 / 0"
        assert cells[6] == "**1** / **1** of 1"


def _cells(table: str) -> list[list[str]]:
    return [[c.strip() for c in ln.split("|")[1:-1]] for ln in table.splitlines()[2:]]


class TestBestCells:
    def test_best_of_each_column_bold(self) -> None:
        cells = best_cells([(1.0, 9.0, 3, 4), (2.0, 5.0, 4, 4)])
        assert cells == [("**1.000**", "9.000", "3/4"), ("2.000", "**5.000**", "**4/4**")]

    def test_ties_as_printed_bold_all(self) -> None:
        cells = best_cells([(1.0001, 2.0, 4, 4), (1.0004, 2.0, 4, 4)])
        assert cells == [("**1.000**", "**2.000**", "**4/4**")] * 2

    def test_rcspp_bold_per_ng(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            ["A,ng8,8,para_bidir_vec,-1,1,2.000,t,OK", "B,ng8,8,para_bidir_vec,-1,1,1.000,t,OK"],
        )
        paper = _write(
            tmp_path, "paper.csv", PAPER_HEADER, ["A,8,0,0,0,0,1.000", "B,8,0,0,0,0,130.000"]
        )
        rows = _cells(rcspp_table(bg, paper))
        # bgspprc: 2 s and 1 s; paper: 1 s and a time past the limit, at 120 s.
        assert rows == [
            [
                "8",
                "bgspprc",
                f"**{math.sqrt(2.01 * 1.01) - 0.01:.3f}**",
                f"**{math.sqrt(2):.3f}**",
                "**1.500**",
                "**2/2**",
            ],
            [
                "8",
                "paper",
                f"{math.sqrt(1.01 * 120.01) - 0.01:.3f}",
                f"{math.sqrt(120):.3f}",
                "60.500",
                "1/2",
            ],
        ]

    def test_modes_bold_per_set_and_ng(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "A,spprclib,8,mono_base,-1,1,3.000,t,OK",
                "A,spprclib,8,mono_vec,-1,1,1.000,t,OK",
                "A,spprclib,24,mono_base,-1,1,5.000,t,OK",
            ],
        )
        rows = _cells(modes_table(bg))
        assert rows == [
            ["spprclib", "8", "mono_base", "3.000", "3.000", "**1/1**"],
            ["spprclib", "8", "mono_vec", "**1.000**", "**1.000**", "**1/1**"],
            # alone in its set and ng, so best in every column
            ["spprclib", "24", "mono_base", "**5.000**", "**5.000**", "**1/1**"],
        ]


class TestCheckFiles:
    def _doc(self, tmp_path: Path, table: str) -> Path:
        p = tmp_path / "doc.md"
        p.write_text(
            f"Intro.\n\n<!-- compute_means: summary -->\n{table}\n<!-- compute_means: end -->\n"
        )
        return p

    def test_current_table_passes(self, tmp_path: Path) -> None:
        bg, pw = _summary_fixture(tmp_path)
        doc = self._doc(tmp_path, summary_table(bg, pw))
        assert check_files([doc], {"summary": lambda: summary_table(bg, pw)}) == 0

    def test_stale_table_fails_with_a_diff(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        bg, pw = _summary_fixture(tmp_path)
        doc = self._doc(tmp_path, summary_table(bg, pw).replace("1 / **2** of 2", "2 / 2 of 2"))
        assert check_files([doc], {"summary": lambda: summary_table(bg, pw)}) == 1
        err = capsys.readouterr().err
        assert "table `summary` is stale" in err
        assert "+| spprclib" in err

    def test_unmarked_file_unknown_table_and_missing_end_fail(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        tables = {"summary": lambda: ""}
        plain = tmp_path / "plain.md"
        plain.write_text("No table here.\n")
        assert check_files([plain], tables) == 1
        unknown = tmp_path / "unknown.md"
        unknown.write_text("<!-- compute_means: bogus -->\n<!-- compute_means: end -->\n")
        assert check_files([unknown], tables) == 1
        open_ended = tmp_path / "open.md"
        open_ended.write_text("<!-- compute_means: summary -->\n| a |\n")
        assert check_files([open_ended], tables) == 1
        err = capsys.readouterr().err
        assert "marks no table" in err
        assert "no table `bogus`" in err
        assert "has no `<!-- compute_means: end -->`" in err


class TestClaims:
    """The prose claims (#195): worded from the rows, true whatever they say."""

    def test_ratio_range_as_printed(self) -> None:
        assert ratio_range([2.349, 1.3201, 1.9]) == "1.32×–2.35×"
        assert ratio_range([1.001, 0.999]) == "1.00×"

    def test_pathwyse_every_cell(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "A,spprclib,8,para_bidir_vec,-1,1,1.000,t,OK",
                "Q,roberti,8,para_bidir_vec,-1,1,0.000,t,OK",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            ["A,spprclib,8,-1,3.000,1000000,t", "Q,roberti,8,-1,2.000,1000000,t"],
        )
        # (3 + 1) / (1 + 1) = 2 and (2 + 1) / (0 + 1) = 3; the join keys on
        # (instance, ng), so the sets use different names.
        assert pathwyse_claim(bg, pw) == (
            "2.00×–3.00× faster than PathWyse in every cell"
            " and solves at least as many instances in each"
        )

    def test_pathwyse_slower(self, tmp_path: Path) -> None:
        # _summary_fixture: bgspprc's timeout makes PathWyse faster and
        # solve more.
        slower = math.sqrt(2 * 121) / 4  # bgspprc's shifted sgm / (3 + 1)
        assert pathwyse_claim(*_summary_fixture(tmp_path)) == (
            f"{slower:.2f}× slower than PathWyse in every cell and solves fewer instances in 1 of 1"
        )

    def test_pathwyse_mixed_has_one_and_per_clause(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "A,spprclib,8,para_bidir_vec,-1,1,1.000,t,OK",
                "Q,roberti,8,para_bidir_vec,-1,1,2.000,t,OK",
            ],
        )
        pw = _write(
            tmp_path,
            "pathwyse.csv",
            PW_HEADER,
            ["A,spprclib,8,-1,3.000,1000000,t", "Q,roberti,8,-1,2.000,1000000,t"],
        )
        assert pathwyse_claim(bg, pw) == (
            "faster than PathWyse in 1 of 2 cells and tied in 1,"
            " and solves at least as many instances in each"
        )

    def test_speed_mixed_counts_each_way_as_printed(self) -> None:
        # 1.004 prints as 1.00×: a tie, as 1 / 0.996 is.
        leads = [1.004, 2.0, 0.5, 0.996]
        assert speed_claim(leads, "X", "in", "cell", "cells") == (
            "faster than X in 1 of 4 cells, slower in 1 and tied in 2"
        )
        assert speed_claim([2.0, 0.5], "X", "at", "ng", "ng") == (
            "faster than X at 1 of 2 ng and slower at 1"
        )
        # The larger side leads; a side with no cells is left out.
        assert speed_claim([0.5, 0.5, 1.0], "X", "in", "cell", "cells") == (
            "slower than X in 2 of 3 cells and tied in 1"
        )
        assert speed_claim([1.0, 1.0], "X", "in", "cell", "cells") == "tied with X in every cell"

    def test_pull(self, tmp_path: Path) -> None:
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            ["A,ng8,8,para_bidir_vec,-1,1,3.000,t,OK", "A,ng24,24,para_bidir_vec,-1,1,0.000,t,OK"],
        )
        paper = _write(
            tmp_path, "paper.csv", PAPER_HEADER, ["A,8,0,0,0,0,1.000", "A,24,0,0,0,0,1.000"]
        )
        # bgspprc's lead: ng 8, 1.01 / 3.01; ng 24, 1.01 / 0.01.
        assert (
            pull_claim(bg, paper)
            == "faster than parallel pull labelling at 1 of 2 ng and slower at 1"
        )
        slow = _write(
            tmp_path, "slow.csv", BG_STATUS_HEADER, ["A,ng8,8,para_bidir_vec,-1,1,3.000,t,OK"]
        )
        assert pull_claim(slow, paper) == "2.98× slower than parallel pull labelling at every ng"

    def test_instance_ranges(self) -> None:
        names = ["RC102", "R209", "RC101", "R211", "R210", "RC201", "X", "C5", "C7"]
        assert instance_ranges(names) == "C5, C7, R209–R211, RC101–RC102, RC201 and X"
        assert instance_ranges(["A1"]) == "A1"

    def test_coverage(self, tmp_path: Path) -> None:
        rows = [
            f"{i},ng8,8,{m},-1,1,1.000,t,OK"
            for i in ("R1", "R2", "R3", "R4")
            for m in ("mono_base", "para_bidir_vec")
        ]
        bg = _write(tmp_path, "ok.csv", BG_STATUS_HEADER, rows)
        assert coverage_lines(bg) == ""
        failed = [
            r.replace("1.000,t,OK", ",t,ERROR(127)")
            if r.startswith(("R2,", "R3,")) and "para" in r
            else r
            for r in rows
        ]
        bg = _write(tmp_path, "failed.csv", BG_STATUS_HEADER, failed)
        assert coverage_lines(bg) == (
            "- At ng = 8 the table covers 2 of 4 instances:"
            " `para_bidir_vec` has no result for R2–R3."
        )

    def test_coverage_reads_only_the_pull_tables_rows(self, tmp_path: Path) -> None:
        # Another mode on rcspp, and any spprclib row, is on no page.
        bg = _write(
            tmp_path,
            "bgspprc.csv",
            BG_STATUS_HEADER,
            [
                "R1,ng8,8,mono_base,,,,t,ERROR(1)",
                "R1,ng8,8,para_bidir_vec,-1,1,1.000,t,OK",
                "A,spprclib,8,para_bidir_vec,,,,t,ERROR(1)",
            ],
        )
        assert coverage_lines(bg) == ""


class TestInlineAndWrite:
    TABLES: ClassVar[dict[str, Callable[[], str]]] = {
        "t": lambda: "| a |\n| b |",
        "c": lambda: "2.00×",
    }

    def test_inline_claim(self, tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
        doc = tmp_path / "doc.md"
        doc.write_text("It is <!-- compute_means: c -->2.00×<!-- compute_means: end --> faster.\n")
        assert check_files([doc], self.TABLES) == 0
        doc.write_text("It is <!-- compute_means: c -->1.9×<!-- compute_means: end --> faster.\n")
        assert check_files([doc], self.TABLES) == 1
        assert "claim `c` is stale:\n-1.9×\n+2.00×" in capsys.readouterr().err

    def test_write_rewrites_tables_and_claims_and_keeps_the_rest(self, tmp_path: Path) -> None:
        doc = tmp_path / "doc.md"
        doc.write_text(
            "Intro, <!-- compute_means: c -->1×<!-- compute_means: end -->.\n\n"
            "<!-- compute_means: t -->\n\n| old |\n\n<!-- compute_means: end -->\n"
            "- item\n  <!-- compute_means: t -->\n  <!-- compute_means: end -->\nOutro.\n"
        )
        assert check_files([doc], self.TABLES, write=True) == 0
        assert doc.read_text() == (
            "Intro, <!-- compute_means: c -->2.00×<!-- compute_means: end -->.\n\n"
            "<!-- compute_means: t -->\n\n| a |\n| b |\n\n<!-- compute_means: end -->\n"
            "- item\n  <!-- compute_means: t -->\n| a |\n| b |\n"
            "  <!-- compute_means: end -->\nOutro.\n"
        )
        assert check_files([doc], self.TABLES) == 0

    @pytest.mark.parametrize(
        "text",
        [
            # an inline claim split over two lines
            "It is <!-- compute_means: c -->1.9×\nfaster<!-- compute_means: end -->.\n",
            # an opening mark with no end
            "It is <!-- compute_means: c -->1.9× faster.\n",
            # a mistyped end
            "It is <!-- compute_means: c -->1.9×<!-- compute_means:end --> faster.\n",
            # an end with no opening
            "| a |\n<!-- compute_means: end -->\n",
        ],
    )
    def test_broken_mark_fails(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str], text: str
    ) -> None:
        doc = tmp_path / "doc.md"
        # A good mark first, so the file does not just mark nothing.
        doc.write_text("<!-- compute_means: c -->2.00×<!-- compute_means: end -->\n" + text)
        assert check_files([doc], self.TABLES) == 1
        assert check_files([doc], self.TABLES, write=True) == 1
        assert "neither a block" in capsys.readouterr().err

    def test_block_without_its_end_fails_before_the_next_mark(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        doc = tmp_path / "doc.md"
        text = (
            "<!-- compute_means: t -->\n| old |\nProse.\n"
            "<!-- compute_means: t -->\n| a |\n| b |\n<!-- compute_means: end -->\n"
        )
        doc.write_text(text)
        assert check_files([doc], self.TABLES) == 1
        assert check_files([doc], self.TABLES, write=True) == 1
        assert doc.read_text() == text
        assert "has no `<!-- compute_means: end -->` before the next mark" in (
            capsys.readouterr().err
        )

    def test_write_writes_no_file_when_one_is_broken(self, tmp_path: Path) -> None:
        stale = tmp_path / "stale.md"
        stale.write_text("<!-- compute_means: c -->1×<!-- compute_means: end -->\n")
        broken = tmp_path / "broken.md"
        broken.write_text("<!-- compute_means: c -->1×\n")
        assert check_files([stale, broken], self.TABLES, write=True) == 1
        assert stale.read_text() == "<!-- compute_means: c -->1×<!-- compute_means: end -->\n"

    def test_check_and_write_take_no_table(self, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(sys, "argv", ["compute_means.py", "summary", "--write", "README.md"])
        with pytest.raises(SystemExit) as e:
            main()
        assert e.value.code == 2

    def test_write_empties_a_block(self, tmp_path: Path) -> None:
        doc = tmp_path / "doc.md"
        doc.write_text("<!-- compute_means: e -->\n- gone\n<!-- compute_means: end -->\n")
        assert check_files([doc], {"e": lambda: ""}, write=True) == 0
        assert doc.read_text() == "<!-- compute_means: e -->\n<!-- compute_means: end -->\n"


GAP_HEADER = (
    "instance,ng,mode,status,cost,solve_s,fix_ms,elim_ms,resolve_ms,resolve_cost,cost_check,"
    "peak_kib,n_buckets,gap_fixed_share,gap_closed_fw_buckets,gap_closed_bw_buckets,"
    "gap_eliminated_share,gap_jump_share,gap_fixed_buckets,n_labels_created,"
    "resolve_labels_created,n_dominance_checks,resolve_dominance_checks,n_non_dominated,"
    "resolve_non_dominated"
)


def _gap_row(
    instance: str,
    arm: str,
    ng: str = "8",
    status: str = "OK",
    times: tuple[str, str, str] = ("0.9", "400", "400"),
    shares: tuple[str, str, str] = ("0.1", "5", "10"),
    kib: str = "1024",
    check: str = "ok",
    work: tuple[str, str, str] = ("9", "8", "7"),
) -> str:
    """A merged row of run_gap_study.py: the first solve in s, the step's and
    the second solve's in ms; the share fixed (or eliminated) and the buckets
    closed fw and bw of 100 (or the jump arcs' share); the labels the second
    solve creates, compares and keeps, of the first's 9, 8 and 7."""
    t0, step, t1 = times if status == "OK" else ("", "", "")
    fixed, fw, bw = shares
    cells = [instance, ng, arm, status, "0", t0, step, step, t1, "0", check if t0 else ""]
    n_fixed = str(round(100 * float(fixed))) if fixed else ""
    made, compared, kept = work
    counts = ["9", made, "8", compared, "7", kept] if t0 else [""] * 6
    return ",".join([*cells, kib, "100", fixed, fw, bw, fixed, bw, n_fixed, *counts])


def _gap_dir(tmp_path: Path, study: str, files: dict[str, list[str]]) -> Path:
    """DIR/results/STUDY/NAME.csv per entry of `files`, NAME possibly
    `gap0/ARM`; returns DIR/results."""
    for name, rows in files.items():
        path = tmp_path / "results" / study / f"{name}.csv"
        path.parent.mkdir(parents=True, exist_ok=True)
        _write(path.parent, path.name, GAP_HEADER, rows)
    return tmp_path / "results"


def _table_lines(table: str) -> list[list[str]]:
    return [[c.strip() for c in line.strip("|").split("|")] for line in table.splitlines()[2:]]


class TestGapStudy:
    def test_arm_names(self) -> None:
        assert gap_arm("par-bound-nojumps-x0.25") == ("par", "bound-nojumps", "x0.25")
        assert gap_arm("t2-x1") == ("t2", "", "x1")
        for bad in ("par-x2", "t4-x1", "x1"):
            with pytest.raises(ValueError, match="not an arm"):
                gap_arm(bad)

    def test_solomon_classes(self) -> None:
        assert [solomon_class(n) for n in ("C101", "C208", "R112", "R201", "RC105", "RC201")] == [
            "C1",
            "C2",
            "R1",
            "R2",
            "RC1",
            "RC2",
        ]
        with pytest.raises(ValueError, match="not a Solomon"):
            solomon_class("A-n32-k5")

    def test_fix_table(self, tmp_path: Path) -> None:
        results = _gap_dir(
            tmp_path,
            "fix",
            {
                "par-x1": [
                    _gap_row("R101", "par-x1", ng="24", check="ne"),
                    _gap_row("R101", "par-x1", shares=("0.1", "5", "10")),
                    _gap_row("R102", "par-x1", shares=("0.3", "15", "30"), kib="4096"),
                    _gap_row("R103", "par-x1", status="TIMEOUT", kib="8192"),
                ],
                "par-x0.5": [_gap_row("R101", "par-x0.5")],
                "gap0/par-x1": [_gap_row("C101", "par-x1")],
            },
        )
        rows = gap_rows(results, "fix")
        lines = _table_lines(gap_table(rows, "fix", gap_differences(tmp_path, "fix", rows)))
        # ng 8 before 24 (not as strings), gap 1, 1/2, then the rows of gap 0.
        assert [line[:3] for line in lines] == [
            ["8", "1", "par"],
            ["8", "1/2", "par"],
            ["8", "0", "par"],
            ["24", "1", "par"],
        ]
        # A timeout counts as unsolved; the times and the memory are over the
        # solved rows: 0.9 s, then 0.4 s and 0.4 s; 1 and 4 MiB.
        assert lines[0][3:] == [
            "2/3",
            "0.9000 / 0.9000",
            "0.4000 / 0.4000",
            "0.4000 / 0.4000",
            "2.25 / 2.25",
            "0.89 / 0.89",
            "20.0 (10.0–30.0)",
            "10.0 (5.0–15.0)",
            "20.0 (10.0–30.0)",
            "2.0",
            "4.0",
            "0",
        ]
        assert lines[3][-1] == "1"

    def test_unsolved_group(self, tmp_path: Path) -> None:
        results = _gap_dir(
            tmp_path, "fix", {"t2-x1": [_gap_row("R101", "t2-x1", status="TIMEOUT")]}
        )
        (line,) = _table_lines(gap_table(gap_rows(results, "fix"), "fix", {}))
        assert line[3:9] == ["0/1", "", "", "", "", ""]
        assert line[-3:] == ["", "", "0"]

    def test_no_ratio_over_times_recorded_as_zero(self, tmp_path: Path) -> None:
        results = _gap_dir(
            tmp_path, "fix", {"par-x1": [_gap_row("R101", "par-x1", times=("0.9", "0.0", "0.0"))]}
        )
        (line,) = _table_lines(gap_table(gap_rows(results, "fix"), "fix", {}))
        assert line[7:9] == ["– / –", "0.00 / 0.00"]

    def test_elim_class_tables(self, tmp_path: Path) -> None:
        arms = ("par-bound-jumps-x1", "par-bound-nojumps-x1", "t2-bound-jumps-x1")
        results = _gap_dir(
            tmp_path,
            "elim",
            {
                arm: [
                    _gap_row("R101", arm, shares=("0.5", "", "0.02")),
                    _gap_row("R102", arm, shares=("0.7", "", "0.04")),
                    _gap_row("RC201", arm, shares=("0.2", "", "0.1")),
                ]
                for arm in arms
            },
        )
        rows = gap_rows(results, "elim")
        lines = _table_lines(gap_table(rows, "elim", {}))
        assert [line[:5] for line in lines] == [
            ["8", "1", "par", "bound", "jumps"],
            ["8", "1", "par", "bound", "nojumps"],
            ["8", "1", "t2", "bound", "jumps"],
        ]
        _, (_, share) = GAP_SHARES["elim"]
        # On `par` only, and the jump arcs of the arms that add them.
        jumps = _table_lines(gap_class_table(rows, "elim", "% jump arcs", share))
        assert jumps == [
            ["8", "1", "bound-jumps", "", "", "3.0 (2.0–4.0)", "", "", "10.0 (10.0–10.0)"]
        ]
        (_, eliminated), _ = GAP_SHARES["elim"]
        assert len(_table_lines(gap_class_table(rows, "elim", "% arcs elim.", eliminated))) == 2

    def test_report_lists_cost_differences(
        self, tmp_path: Path, capsys: pytest.CaptureFixture[str]
    ) -> None:
        arm = "par-label-nojumps-x0.25"
        merged = [
            _gap_row("R101", arm, check="ne"),
            _gap_row("R102", arm, status="ERROR(6)"),
            _gap_row("R103", arm),
        ]
        _gap_dir(tmp_path, "elim", {arm: merged})
        # The merged row keeps another run's verdict: rep2's differs.
        runs = tmp_path / "elim" / "rep2"
        runs.mkdir(parents=True)
        _write(runs, f"{arm}.csv", GAP_HEADER, [_gap_row("R103", arm, check="ne")])
        report = gap_report(tmp_path, "elim")
        assert "keeps the arcs the jump arcs would stand in for (#274)" in report
        assert (
            "Second solve of another cost:\n"
            f"- {arm} R101 ng8: merged: cost 0, then 0\n"
            f"- {arm} R103 ng8: rep2: cost 0, then 0"
        ) in report
        assert _table_lines(report.split("\n\n")[0])[0][-1] == "2"
        assert f"no result: {arm} R102 ng8: ERROR(6)" in capsys.readouterr().err

    def test_main(
        self,
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        capsys: pytest.CaptureFixture[str],
    ) -> None:
        _gap_dir(tmp_path, "fix", {"par-x1": [_gap_row("R101", "par-x1")]})
        monkeypatch.setattr(sys, "argv", ["compute_means.py", "gap-fix", "--gap", str(tmp_path)])
        assert main() == 0
        assert "| 8  | 1   | par     |    1/1 |" in capsys.readouterr().out
        monkeypatch.setattr(sys, "argv", ["compute_means.py", "gap-elim", "--gap", str(tmp_path)])
        assert main() == 1
        assert "error: no rows under" in capsys.readouterr().err
        for argv in (["gap-fix", "--rows"], ["summary", "--gap", str(tmp_path)]):
            monkeypatch.setattr(sys, "argv", ["compute_means.py", *argv])
            with pytest.raises(SystemExit):
                main()

    def test_main_reads_the_committed_rows(
        self,
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        capsys: pytest.CaptureFixture[str],
    ) -> None:
        results = _gap_dir(
            tmp_path, "elim", {"t2-label-jumps-x1": [_gap_row("R101", "t2-label-jumps-x1")]}
        )
        monkeypatch.setattr(compute_means, "GAP_DIR", results)
        monkeypatch.setattr(sys, "argv", ["compute_means.py", "gap-elim"])
        assert main() == 0
        assert (
            "| 8  | 1   | t2      | label       | jumps     |    1/1 |" in capsys.readouterr().out
        )
        # No rows of fixing under this GAP_DIR.
        monkeypatch.setattr(sys, "argv", ["compute_means.py", "gap-fix"])
        with pytest.raises(SystemExit):
            main()
        assert "gap-fix takes --gap DIR" in capsys.readouterr().err

    def test_elim_claims(self, tmp_path: Path) -> None:
        def arm_rows(arm: str, eliminated: str, times: tuple[str, str, str]) -> list[str]:
            return [
                _gap_row("R101", arm, shares=(eliminated, "", "0.02"), times=times),
                _gap_row("R102", arm, shares=(eliminated, "", "0.02"), times=times),
            ]

        # T0 0.9 s: the step and the second solve take 0.8 s, then 1.3 s.
        cheap, dear = ("0.9", "400", "400"), ("0.9", "400", "900")
        results = _gap_dir(
            tmp_path,
            "elim",
            {
                "par-bound-jumps-x1": arm_rows("par-bound-jumps-x1", "0.1", cheap),
                "par-bound-jumps-x0.5": arm_rows("par-bound-jumps-x0.5", "0.3", dear),
                # On two threads: in the ratios, not in the shares.
                "t2-bound-jumps-x1": arm_rows("t2-bound-jumps-x1", "0.9", cheap),
                "gap0/par-label-jumps-x1": [
                    _gap_row("C101", "par-label-jumps-x1", times=dear),
                    _gap_row("C102", "par-label-jumps-x1", times=("0.1", "100", "50")),
                ],
            },
        )
        rows = gap_rows(results, "elim")
        # A group's times are equal, so its mean is that time, shifted or not.
        assert gap_pay(rows, "elim", zero=False) == (
            "T0/T1 is 1.00–2.25 over the table's lines with the means' shift and"
            " 1.00–2.25 without, and T_elim + T1 is 0.89–1.44 and 0.89–1.44 times T0;"
            " T_elim + T1 is below T0 on 4 of 6 rows (instance, ng, gap, arm)"
        )
        # Shifted by 0.01 s, T0 is √(0.91 · 0.11) − 0.01 and T1 √(0.91 · 0.06) − 0.01;
        # unshifted, √(0.9 · 0.1) and √(0.9 · 0.05).
        assert gap_pay(rows, "elim", zero=True) == (
            "T0/T1 is 1.37–1.37 over the table's lines with the means' shift and"
            " 1.41–1.41 without, and T_elim + T1 is 1.46–1.46 and 1.47–1.47 times T0;"
            " T_elim + T1 is below T0 on 0 of 2 rows (instance, ng, gap, arm)"
        )
        # The two lines of `cheap` rows.
        assert gap_verdict(rows, "elim") == (
            "elimination pays for itself on 2 of 4 combinations of ng, gap and arm, by either mean"
        )
        assert gap_verdict([r for r in rows if r["gap_group"] == "0"], "elim") == (
            "elimination pays for itself on none of 1 combinations of ng, gap and arm,"
            " by either mean"
        )
        assert gap_elim_shares(rows) == (
            "bound-based elimination removes a median of 10.0–30.0 % of the bucket"
            " arcs with jump arcs and no share without, label-based no share and no share"
        )
        assert gap_status(rows, "elim") == (
            "all 8 rows (instance, ng, gap, arm) finished within 120 s; each keeps the"
            " costs of one run, and in none of them the second solve ended at another"
            " cost than the first"
        )

    def test_elim_claims_on_bad_rows(self, tmp_path: Path) -> None:
        arm = "par-bound-jumps-x1"
        merged = [
            _gap_row("R101", arm, check="ne"),
            _gap_row("R102", arm, status="TIMEOUT"),
            _gap_row("R103", arm, times=("0.0", "0.0", "0.0")),
        ]
        rows = gap_rows(_gap_dir(tmp_path, "elim", {arm: merged}), "elim")
        assert gap_status(rows, "elim") == (
            "2 of 3 rows (instance, ng, gap, arm) finished within 120 s; each keeps the"
            " costs of one run, and in 1 of them the second solve ended at another"
            " cost than the first"
        )
        assert gap_pay(rows[2:], "elim", zero=False) == "the solves were too quick to compare"
        assert gap_pay(rows, "elim", zero=True) == "no row was solved"

    def test_fix_claims(self, tmp_path: Path) -> None:
        cheap, dear = ("0.9", "400", "400"), ("0.9", "400", "900")
        results = _gap_dir(
            tmp_path,
            "fix",
            {
                "par-x1": [
                    _gap_row("R101", "par-x1", times=dear, shares=("0.04", "2", "6")),
                    _gap_row("R201", "par-x1", times=dear, shares=("0", "0", "0")),
                ],
                "par-x0.5": [_gap_row("R101", "par-x0.5", times=dear, shares=("0.08", "0", "9"))],
                # On two threads: in the ratios and the rows with none fixed.
                "t2-x1": [
                    _gap_row("R101", "t2-x1", times=dear, shares=("0.9", "90", "90")),
                    _gap_row("R201", "t2-x1", times=dear, shares=("0", "0", "0")),
                ],
                "gap0/par-x1": [_gap_row("C101", "par-x1", times=cheap)],
            },
        )
        rows = gap_rows(results, "fix")
        assert gap_fix_shares(rows) == (
            "a median of 2.0–8.0 % of the buckets is fixed, 0.0–1.0 % closed to forward"
            " and 3.0–9.0 % to backward labels; no bucket is fixed on 2 of the 2 rows"
            " (instance, ng, gap, threads) with wide time windows (the classes ending"
            " in 2) and on 0 of the 3 rows with tight ones"
        )
        assert gap_pay(rows, "fix", zero=False) == (
            "T0/T1 is 1.00–1.00 over the table's lines with the means' shift and"
            " 1.00–1.00 without, and T_fix + T1 is 1.44–1.44 and 1.44–1.44 times T0;"
            " T_fix + T1 is below T0 on 0 of 5 rows (instance, ng, gap, threads)"
        )
        assert gap_status(rows, "fix").startswith("all 6 rows (instance, ng, gap, threads) ")
        assert gap_fix_shares([r for r in rows if r["gap_group"] == "0"]) == "no row was solved"

    @pytest.mark.parametrize(
        ("work", "change"),
        [(("6", "8", "7"), "33.33"), (("9", "10", "7"), "25.00"), (("9", "8", "0"), "100.00")],
    )
    def test_fix_work(self, tmp_path: Path, work: tuple[str, str, str], change: str) -> None:
        """Each count on its own tells the second solve's work from the first's."""
        cheap, dear = ("0.9", "0.3", "400"), ("0.9", "0.1", "900")
        results = _gap_dir(
            tmp_path,
            "fix",
            {
                "par-x1": [_gap_row("R101", "par-x1"), _gap_row("R102", "par-x1", work=work)],
                "gap0/par-x1": [
                    _gap_row("C101", "par-x1", times=cheap),
                    _gap_row("C102", "par-x1", times=cheap, work=work),
                    _gap_row("C103", "par-x1", times=dear),
                ],
            },
        )
        rows = gap_rows(results, "fix")
        said = (
            "the second solve creates, compares and keeps exactly as many labels as the"
            " first on 1 of 2 rows with a root gap and 2 of 3 rows without"
        )
        assert gap_fix_work(rows) == (
            f"{said}; on the others no count changes by more than {change} %"
        )
        assert gap_fix_work(rows[:1]) == (
            "the second solve creates, compares and keeps exactly as many labels as the"
            " first on 1 of 1 rows with a root gap and 0 of 0 rows without"
        )
        assert gap_fix_zero_step(rows) == (
            "T_fix is at most 0.3 ms, and on 1 of the 2 rows below T0 the second"
            " solve's counts of labels are the first's"
        )
        assert gap_fix_zero_step(rows[:2]) == "no row was solved"

    def test_fix_verdict_leaves_out_root_gap_0(
        self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        results = _gap_dir(
            tmp_path,
            "fix",
            {
                "par-x1": [_gap_row("R101", "par-x1", times=("0.9", "400", "900"))],
                "gap0/par-x1": [_gap_row("C101", "par-x1")],
            },
        )
        assert gap_verdict(gap_rows(results, "fix"), "fix") == (
            "fixing pays for itself on 1 of 2 combinations of ng, gap and arm, by either mean"
        )
        monkeypatch.setattr(compute_means, "GAP_DIR", results)
        assert gap_fix_page()["gap-fix-verdict-claim"]() == (
            "fixing pays for itself on none of 1 combinations of ng, gap and arm, by either mean"
        )

    def test_elim_verdicts_keep_root_gap_0_apart(
        self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        arm, cheap = "par-bound-jumps-x1", ("0.9", "400", "400")
        results = _gap_dir(
            tmp_path,
            "elim",
            {
                arm: [_gap_row("R101", arm, times=("0.9", "400", "900"))],
                f"gap0/{arm}": [_gap_row("C101", arm, times=cheap)],
            },
        )
        monkeypatch.setattr(compute_means, "GAP_DIR", results)
        page = gap_elim_page()
        assert page["gap-elim-verdict-claim"]() == (
            "elimination pays for itself on none of 1 combinations of ng, gap and arm,"
            " by either mean"
        )
        assert page["gap-elim-zero-verdict-claim"]() == (
            "elimination pays for itself on 1 of 1 combinations of ng, gap and arm, by either mean"
        )

    @pytest.mark.parametrize(
        ("study", "arm", "page"),
        [("elim", "par-bound-jumps-x1", gap_elim_page), ("fix", "par-x1", gap_fix_page)],
    )
    def test_page_refuses_a_row_without_a_result(
        self,
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        study: str,
        arm: str,
        page: Callable[[], dict[str, Callable[[], str]]],
    ) -> None:
        results = _gap_dir(tmp_path, study, {arm: [_gap_row("R101", arm, status="ERROR")]})
        monkeypatch.setattr(compute_means, "GAP_DIR", results)
        for make in page().values():
            with pytest.raises(ValueError, match=f"no result: {arm} R101"):
                make()


# ── The prize-collecting family ──

PC_HEADER = "instance,limit_s,status,cost,time_s,wall_s,peak_kib"
PC_EASY = "Loggi-n401-k23.vrp-n50-c25-nl8-tw1"
PC_OPEN = "Loggi-n401-k23.vrp-n100-c40-nl8-tw0"
PC_HARD = "Loggi-n501-k24.vrp-n50-c40-nl18-tw0"


def _pc_row(name: str, time: str = "", limit: str = "120", status: str = "OK") -> str:
    """A proven row at cost -10, or one with only its wall time and memory."""
    cost = "-10.000" if status == "OK" else ""
    return f"{name},{limit},{status},{cost},{time},{time or limit},2048"


def _pc_dir(tmp_path: Path) -> Path:
    """Three instances: every arm proves EASY, PWBucket alone does not prove
    OPEN, and only par proves HARD, t2 not in its long pass either."""
    rows = {
        "main/t2": [_pc_row(PC_EASY, "0.9"), _pc_row(PC_OPEN, "3.9")],
        "main/par": [_pc_row(PC_EASY, "0.4"), _pc_row(PC_OPEN, "1"), _pc_row(PC_HARD, "50")],
        "main/PWBucket": [_pc_row(PC_EASY, "1.9"), _pc_row(PC_OPEN, status="BOUND")],
        "long/t2": [_pc_row(PC_HARD, limit="600", status="CAPPED")],
        "long/PWBucket": [
            _pc_row(PC_OPEN, "300", "600"),
            _pc_row(PC_HARD, limit="600", status="TIMEOUT"),
        ],
    }
    for arm in ("t2", "PWBucket"):
        rows[f"main/{arm}"].append(_pc_row(PC_HARD, status="TIMEOUT"))
    for name, lines in rows.items():
        path = tmp_path / "results" / f"{name}.csv"
        path.parent.mkdir(parents=True, exist_ok=True)
        _write(path.parent, path.name, PC_HEADER, lines)
    return tmp_path / "results"


def _pc_record(tmp_path: Path, objective: str = "-10") -> Path:
    """The record: EASY's optimum, and no result on the others."""
    return _write(
        tmp_path,
        "PC_results.csv",
        "instance,PWBucket_status,solution_status,objective,tour",
        [f"{PC_EASY},OptimizationComplete,Optimal,{objective},0 1 2 ", f"{PC_HARD},TimeLimit,,,"],
    )


class TestPrizeCollecting:
    def test_class(self) -> None:
        assert pc_class(PC_EASY) == {"size": "50", "capacity": "25", "limit": "8", "tw": "1"}
        with pytest.raises(ValueError, match="not named"):
            pc_class("A-n32-k5")

    def test_references_add_the_committed_optima(self, tmp_path: Path) -> None:
        optima = pc_references(_pc_record(tmp_path))
        assert optima[PC_EASY] == -10 and PC_HARD not in optima
        assert len(optima) == len(PC_OPTIMA.read_text().splitlines())

    def test_counts_at_both_limits(self, tmp_path: Path) -> None:
        results = _pc_dir(tmp_path)
        table = pc_counts(pc_rows(results, "main"), pc_rows(results, "long"))
        assert "proven in 120 s" in table and "proven in 600 s" in table
        assert _table_lines(table) == [
            ["t2", "2/3", "1/2", "1/1", "2/3", "1/2", "1/1", "1 TIMEOUT"],
            # No long pass: no count at its limit.
            ["par", "3/3", "2/2", "1/1", "", "", "", ""],
            ["PWBucket", "1/3", "0/2", "1/1", "2/3", "1/2", "1/1", "1 BOUND, 1 TIMEOUT"],
        ]

    def test_counts_before_the_long_pass(self, tmp_path: Path) -> None:
        main_rows = pc_rows(_pc_dir(tmp_path), "main")
        table = pc_counts(main_rows, {arm: {} for arm in PC_ARMS})
        assert "600" not in table
        assert _table_lines(table)[0] == ["t2", "2/3", "1/2", "1/1", "1 TIMEOUT"]

    def test_means_are_over_the_rows_both_prove(self, tmp_path: Path) -> None:
        lines = _table_lines(pc_means(pc_rows(_pc_dir(tmp_path), "main")))
        assert lines[0] == [
            "t2",
            "1",
            "setup and solve",
            "0.900",
            "1.900",
            "2.11",
            "0.900",
            "1.900",
            "2.11",
        ]
        assert [line[:3] for line in lines] == [
            [arm, "1", time] for arm in ("t2", "par") for time in ("setup and solve", "wall")
        ]

    def test_profile_is_over_all_instances(self, tmp_path: Path) -> None:
        lines = _table_lines(pc_profile(pc_rows(_pc_dir(tmp_path), "main")))
        # PWBucket is 2.1 times slower than t2 on EASY, 4.75 times than par.
        assert lines == [
            ["t2, PWBucket", "t2", "67%", "67%", "67%", "67%", "67%", "67%"],
            ["t2, PWBucket", "PWBucket", "0%", "0%", "33%", "33%", "33%", "33%"],
            ["par, PWBucket", "par", "100%", "100%", "100%", "100%", "100%", "100%"],
            ["par, PWBucket", "PWBucket", "0%", "0%", "33%", "33%", "33%", "33%"],
        ]

    def test_memory(self, tmp_path: Path) -> None:
        table = pc_memory(pc_rows(_pc_dir(tmp_path), "main"))
        assert "1 rows all prove" in table
        assert _table_lines(table)[0] == ["t2", "2", "2", "2"]

    def test_by_class(self, tmp_path: Path) -> None:
        lines = _table_lines(pc_by_class(pc_rows(_pc_dir(tmp_path), "main")))
        assert [line[:3] for line in lines] == [
            ["time windows", "no", "2"],
            ["time windows", "yes", "1"],
            ["node limit", "8", "2"],
            ["node limit", "18", "1"],
            ["capacity", "25", "1"],
            ["capacity", "40", "2"],
            ["size", "50", "2"],
            ["size", "100", "1"],
        ]
        assert lines[0][3:] == ["1", "2", "0", "0", "", ""]
        assert lines[1][3:] == ["1", "1", "1", "1", "0.900", "1.900"]

    def test_new_claim(self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
        rows = [f"{PC_EASY},-10,", f"{PC_OPEN},-20,61.0"]
        path = _write(tmp_path, "optima.csv", "instance,objective,pathwyse_s", rows)
        monkeypatch.setattr(compute_means, "PC_OPTIMA", path)
        assert pc_new_claim() == (
            "bgspprc proves 2 optima that the published results leave open."
            " PathWyse 1.1.0 confirms 1 of the 2 at the same cost, in up to 2 minutes"
        )

    def test_symmetric(self, tmp_path: Path) -> None:
        results = _pc_dir(tmp_path)
        path = results / "main" / "sym-t1.csv"
        _write(path.parent, path.name, PC_HEADER, [_pc_row(PC_OPEN, "2.9")])
        # Beside t2, which proves OPEN, and PWBucket, which does not.
        lines = _table_lines(pc_symmetric(pc_rows(results, "main")))
        assert lines[0] == ["all", "", "1", "1", "1", "0", "0", "", "", ""]
        assert [line[:2] for line in lines[1:]] == [
            ["node limit", "8"],
            ["capacity", "40"],
            ["size", "100"],
        ]
        assert "symmetric mode on one thread" in pc_tables(results)
        for arm in PC_ARMS:
            (results / "main" / f"{arm}.csv").unlink()
        assert "2.900" in pc_tables(results)

    def test_claim(self, tmp_path: Path) -> None:
        results = _pc_dir(tmp_path)
        counts = "bgspprc proves 2 of the 3 optima in 120 s and PathWyse 1"
        means = "On the 1 that both prove in 120 s, the mean times are 0.900 s and 1.900 s"
        assert pc_claim(results) == f"{counts}; with 600 s, 2 and 2. {means}"
        for arm in ("t2", "PWBucket"):
            (results / "long" / f"{arm}.csv").unlink()
        assert pc_claim(results) == f"{counts}. {means}"
        path = results / "main" / "PWBucket.csv"
        path.write_text("".join(path.read_text().splitlines(keepends=True)[:-1]))
        with pytest.raises(ValueError, match="lack rows of the same instances"):
            pc_claim(results)
        path.unlink()
        with pytest.raises(ValueError, match="lack rows of the same instances"):
            pc_claim(results)

    def test_class_claim(self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(compute_means, "PC_SHIFT", 0.1)  # for the tie below
        results = _pc_dir(tmp_path)
        path = results / "main" / "PWBucket.csv"
        path.write_text(
            path.read_text().replace(f"{PC_OPEN},120,BOUND,,,", f"{PC_OPEN},120,OK,-10,1.9,")
        )
        # EASY takes 0.9 s and 1.9 s, OPEN 3.9 s and 1.9 s: at node limit 8, which
        # both have, the shifted means tie at 1.9 s, and a tie is not faster.
        assert pc_class_claim(results) == (
            "faster with time windows, at capacity 25, at size 50;"
            " not faster without time windows, at node limit 8, at capacity 40, at size 100"
        )
        path.unlink()
        with pytest.raises(ValueError, match="no row that t2 and PWBucket both prove"):
            pc_class_claim(results)

    def test_costs(self, tmp_path: Path) -> None:
        results = _pc_dir(tmp_path)
        text, ok = pc_report(results, _pc_record(tmp_path))
        assert ok
        assert "Costs: 3 instances proven, 1 at the known optimum." in text
        assert f"  {PC_HARD}: -10 by par" in text
        assert f"  {PC_OPEN}: -10 by t2, par, PWBucket" in text
        text, ok = pc_report(results, _pc_record(tmp_path, "-11"))
        assert not ok
        assert "1 DIFFER" in text and "reference -11.000" in text

    def test_arms_that_disagree_on_an_unknown_optimum(self, tmp_path: Path) -> None:
        results = _pc_dir(tmp_path)
        path = results / "main" / "par.csv"
        path.write_text(path.read_text().replace(f"{PC_OPEN},120,OK,-10", f"{PC_OPEN},120,OK,-9"))
        text, ok = pc_report(results, _pc_record(tmp_path))
        assert not ok and "reference none" in text

    def test_main(
        self,
        tmp_path: Path,
        monkeypatch: pytest.MonkeyPatch,
        capsys: pytest.CaptureFixture[str],
    ) -> None:
        results = _pc_dir(tmp_path)
        argv = ["compute_means.py", "prize-collecting", "--pc", str(results), "--pc-record"]
        monkeypatch.setattr(sys, "argv", [*argv, str(_pc_record(tmp_path))])
        assert main() == 0
        assert "Proven elementary optima:" in capsys.readouterr().out
        monkeypatch.setattr(sys, "argv", [*argv, str(_pc_record(tmp_path, "-11"))])
        assert main() == 1
        argv[3] = str(tmp_path / "none")
        monkeypatch.setattr(sys, "argv", [*argv, str(_pc_record(tmp_path))])
        assert main() == 1
        assert "error: no rows in" in capsys.readouterr().err
        for bad in (["prize-collecting"], ["summary", "--pc", str(results)]):
            monkeypatch.setattr(sys, "argv", ["compute_means.py", *bad])
            with pytest.raises(SystemExit):
                main()
