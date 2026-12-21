"""Tests for gen_optimal_ng.py: the consensus of a run and its differences
from a reference table, where a solve of no path agrees with a value of 0 or
more (rcspp-dataset#6)."""

from pathlib import Path

import gen_optimal_ng as gen

HEADER = "instance,set,ng,mode,cost,paths,time_s,timestamp,status\n"


def _run(tmp_path: Path, *rows: str) -> Path:
    path = tmp_path / "bgspprc.csv"
    path.write_text(HEADER + "".join(f"{r},1.0,t,OK\n" for r in rows))
    return path


def test_consensus_marks_the_rows_of_no_path(tmp_path: Path) -> None:
    run = _run(
        tmp_path,
        "a,roberti,16,mono_base,0.000,0",
        "a,roberti,16,bidir_base,0.000,0",
        "b,roberti,16,mono_base,-0.000,1",
        "b,roberti,16,bidir_base,0.000,0",
        "c,roberti,16,mono_base,-2.000,3",
    )
    cons, no_path = gen.consensus(run, ["roberti"])
    assert cons[("roberti", "16")] == {"a": 0.0, "b": 0.0, "c": -2.0}
    # b has a path from one mode: its cost is a value, not only a bound.
    assert no_path == {("roberti", "16", "a")}


def test_no_path_agrees_with_a_value_of_0_or_more() -> None:
    ours = {"a": 0.0, "b": 0.0, "c": 0.0}
    table = {"a": 0.005, "b": 0.0, "c": -0.001}
    differ, unsolved = gen.differences(ours, table, frozenset({"a", "b", "c"}))
    assert differ == ["c: 0.000, the table has -0.001"]
    assert not unsolved


def test_no_path_is_no_value_to_send() -> None:
    differ, unsolved = gen.differences({"a": 0.0, "b": 0.0}, {}, frozenset({"a"}))
    assert differ == ["b: 0.000, not in the table"]
    assert not unsolved


def test_a_cost_of_0_with_a_path_is_a_value() -> None:
    differ, _ = gen.differences({"a": 0.0}, {"a": 0.005})
    assert differ == ["a: 0.000, the table has 0.005"]
