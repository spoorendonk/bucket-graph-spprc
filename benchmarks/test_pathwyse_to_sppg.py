"""Tests for pathwyse_to_sppg.py, the PathWyse text format reader (#319)."""

import csv
import itertools
import os
import sys
import textwrap
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from pathwyse_to_sppg import (
    MAIN_CHOICES,
    FormatError,
    Sppg,
    cap_nodes,
    check,
    main,
    parse_pathwyse,
    read_sppg,
    to_sppg,
    walk,
    write_sppg,
)

ROOT = Path(__file__).resolve().parent.parent
FIXTURE = ROOT / "tests" / "fixtures" / "pathwyse" / "synthetic-pc-8"
# The elementary optimum of FIXTURE, which tests/pc_smoke.sh also checks.
FIXTURE_OPTIMUM = -3776
RECORD = (
    Path(os.environ.get("INSTANCES_DIR", ROOT / "benchmarks" / "instances")) / "prize_collecting"
)

# Origin 0, nodes 1 and 2; the copy of the origin is vertex 3.
SMALL = textwrap.dedent("""\
    NAME : small
    TYPE : CVRP
    SIZE : 3
    DIRECTED : 0
    CYCLIC : 1
    RESOURCES : 4
    RES_NAMES : 0 1 2 3
    RES_TYPE
    0 CAP
    1 CAP
    2 NODELIM
    3 TW
    END
    RES_BOUND
    0 0 10
    1 0 4
    2 0 4
    END
    RES_NODE_BOUND
    3 1 5 20
    3 2 0 9
    END
    EDGE_COST
    1 0 -10
    2 0 -20
    2 1 -5
    END
    NODE_CONSUMPTION
    0 0 0
    0 1 3
    0 2 6
    1 1 2
    1 2 2
    3 1 4
    3 2 1
    END
    EDGE_CONSUMPTION
    3 1 0 2
    3 2 0 7
    3 2 1 3
    END
    EOF
""")


def small(changes: dict[str, str]) -> str:
    """SMALL with whole lines replaced: {old line: new line}."""
    text = SMALL
    for old, new in changes.items():
        assert old in text
        text = text.replace(old, new)
    return text


def arcs_by_ends(s: Sppg) -> dict[tuple[int, int], tuple[int, list[int]]]:
    return {(u, v): (c, q) for u, v, c, q in s.arcs}


def test_parse_reads_every_section() -> None:
    pw = parse_pathwyse(SMALL)
    assert pw.name == "small"
    assert pw.size == 3
    assert not pw.directed
    assert pw.res_types == ["CAP", "CAP", "NODELIM", "TW"]
    assert pw.res_bound == {0: (0, 10), 1: (0, 4), 2: (0, 4)}
    assert pw.node_bound == {(3, 1): (5, 20), (3, 2): (0, 9)}
    assert pw.edge_cost == {(1, 0): -10, (2, 0): -20, (2, 1): -5}
    assert pw.edge_cons[(3, 2, 1)] == 3


def test_file_name_wins_over_name() -> None:
    assert parse_pathwyse(SMALL, "file").name == "file"


def test_arcs_both_ways_origin_copied_as_sink() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    assert (s.n_vertices, s.source, s.sink, s.n_main) == (4, 0, 3, 1)
    # Out of the source, between the nodes both ways, into the copy; none
    # into the source or out of the sink.
    assert sorted(arcs_by_ends(s)) == [(0, 1), (0, 2), (1, 2), (1, 3), (2, 1), (2, 3)]
    by = arcs_by_ends(s)
    assert by[(1, 2)][0] == by[(2, 1)][0] == -5
    assert by[(2, 3)][0] == -20


def test_consumptions_and_windows() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    by = arcs_by_ends(s)
    # CAP 0, CAP 1, NODELIM, TW: the head's demand, 1 node, tail service + edge.
    assert by[(0, 1)][1] == [3, 2, 1, 0 + 2]
    assert by[(1, 2)][1] == [6, 2, 1, 4 + 3]
    assert by[(2, 1)][1] == [3, 2, 1, 1 + 3]
    assert by[(2, 3)][1] == [0, 0, 1, 1 + 7]
    assert [s.lb[r][0] for r in range(4)] == [0, 0, 1, 0]
    assert [s.ub[r][1] for r in range(4)] == [10, 4, 4, 20]
    assert (s.lb[3][1], s.lb[3][2]) == (5, 0)
    # The depot's window never binds: past the latest arrival any arc
    # allows, 20 + 4 + 3 into node 2.
    assert s.ub[3][0] == s.ub[3][3] == 27


def test_main_choices_reorder_resources() -> None:
    pw = parse_pathwyse(SMALL)
    nodelim = to_sppg(pw, "nodelim")
    assert nodelim.n_main == 1
    assert [nodelim.ub[r][1] for r in range(4)] == [4, 10, 4, 20]
    both = to_sppg(pw, "both")
    assert both.n_main == 2
    assert [both.ub[r][1] for r in range(4)] == [10, 4, 4, 20]


def test_cap_nodes_counts_both_ends() -> None:
    # CAP 0: bound 10, demands 3 and 6, the origin's 0: 10 / 4.5 + 2.
    pw = parse_pathwyse(SMALL)
    assert cap_nodes(pw, 0) == pytest.approx(10 / 4.5 + 2)
    # The origin's consumption is taken off the bound.
    assert cap_nodes(parse_pathwyse(small({"0 0 0": "0 0 1"})), 0) == pytest.approx(9 / 4.5 + 2)
    # With a DESTINATION there is no copy, and the destination's demand counts.
    explicit = parse_pathwyse(small({"SIZE : 3": "SIZE : 3\nDESTINATION : 2"}))
    assert cap_nodes(explicit, 0) == pytest.approx(10 / 4.5 + 1)
    # CAP 1 has demand 2 at both nodes.
    assert cap_nodes(pw, 1) == pytest.approx(4 / 2 + 2)


def test_cap_nodes_without_demand_is_unbounded() -> None:
    pw = parse_pathwyse(small({"0 1 3": "0 1 0", "0 2 6": "0 2 0"}))
    assert cap_nodes(pw, 0) == float("inf")


@pytest.mark.parametrize(
    ("changes", "first_ub"),
    [
        # Node limit 4 < 10 / 4.5 + 2 nodes under CAP 0: the node limit first.
        ({}, [4, 10, 4, 20]),
        # Node limit 5 > 4.2: CAP 0 first, as --main both.
        ({"2 0 4": "2 0 5"}, [10, 5, 4, 20]),
        # A tie keeps CAP 0 first: 12 / 4 + 2 = 5.
        ({"0 0 10": "0 0 12", "0 2 6": "0 2 5", "2 0 4": "2 0 5"}, [12, 5, 4, 20]),
    ],
)
def test_binding_puts_the_tighter_resource_first(
    changes: dict[str, str], first_ub: list[int]
) -> None:
    s = to_sppg(parse_pathwyse(small(changes)), "binding")
    assert s.n_main == 2
    assert [s.ub[r][1] for r in range(4)] == first_ub
    assert s.comments[0].endswith("--main binding")


def test_walk_follows_the_rules() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    assert walk(s, [0, 1, 3]) == -20
    # CAP 0: 6 + 3 <= 10, CAP 1: 2 + 2 <= 4, NODELIM: 4 nodes <= 4, TW: at 2
    # by 7 <= 9, at 1 by 7 + 1 + 3 = 11 <= 20.
    assert walk(s, [0, 2, 1, 3]) == -35


@pytest.mark.parametrize(
    ("changes", "resource"),
    [({"0 0 10": "0 0 8"}, 0), ({"1 0 4": "1 0 3"}, 1), ({"2 0 4": "2 0 3"}, 2)],
)
def test_walk_checks_each_bound(changes: dict[str, str], resource: int) -> None:
    s = to_sppg(parse_pathwyse(small(changes)))
    with pytest.raises(ValueError, match=f"resource {resource} "):
        walk(s, [0, 2, 1, 3])


def test_walk_waits_for_the_window() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    # Arrival at 1 is lifted from 2 to its lower bound 5, so node 2 is
    # reached at 5 + 4 + 3 = 12 > 9; without the wait it would be 9.
    with pytest.raises(ValueError, match="resource 3 "):
        walk(s, [0, 1, 2, 3])
    s = to_sppg(parse_pathwyse(small({"3 1 5 20": "3 1 0 20"})))
    assert walk(s, [0, 1, 2, 3]) == -10 - 5 - 20


def test_walk_refuses_cycles_and_missing_arcs() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    with pytest.raises(ValueError, match="elementary"):
        walk(s, [0, 1, 2, 1, 3])
    with pytest.raises(ValueError, match="no arc"):
        walk(s, [0, 3])


def test_write_and_read_back() -> None:
    for choice in MAIN_CHOICES:
        s = to_sppg(parse_pathwyse(SMALL), choice)
        text = write_sppg(s)
        assert "p sppg 1 4 6 4 " in text
        assert "k d d d d" in text
        back = read_sppg(text)
        assert (back.lb, back.ub, back.arcs) == (s.lb, s.ub, s.arcs)
        assert (back.source, back.sink, back.n_main) == (s.source, s.sink, s.n_main)


def test_directed_keeps_one_way() -> None:
    text = small({"DIRECTED : 0": "DIRECTED : 1", "2 1 -5": "2 1 -5\n1 2 -6"})
    by = arcs_by_ends(to_sppg(parse_pathwyse(text)))
    assert by[(1, 2)][0] == -6
    assert by[(2, 1)][0] == -5
    # (1, 0) and (2, 0) go to the copy; no arc leaves the origin.
    assert (0, 1) not in by
    assert (1, 3) in by


def test_explicit_destination_is_the_sink() -> None:
    s = to_sppg(parse_pathwyse(small({"SIZE : 3": "SIZE : 3\nDESTINATION : 2"})))
    assert (s.n_vertices, s.source, s.sink) == (3, 0, 2)
    assert sorted(arcs_by_ends(s)) == [(0, 1), (0, 2), (1, 2)]


def test_undirected_edge_consumption_may_name_the_edge_either_way() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    assert to_sppg(parse_pathwyse(small({"3 2 1 3": "3 1 2 3"}))) == s


def test_an_undirected_self_loop_is_read_and_dropped() -> None:
    s = to_sppg(parse_pathwyse(SMALL))
    assert to_sppg(parse_pathwyse(small({"2 1 -5": "2 1 -5\n1 1 -1"}))) == s


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"0 CAP": "0 TIME"}, "TIME is not converted"),
        ({"END\nRES_BOUND": "END\nNODE_COST\n1 -3\nEND\nRES_BOUND"}, "NODE_COST"),
        ({"0 0 10": "0 1 10"}, "only an upper bound"),
        ({"2 0 4\n": ""}, "has no RES_BOUND"),
        ({"3 1 5 20": "3 1 5 20\n0 1 0 9"}, "only an upper bound"),
        ({"3 2 0 9\n": ""}, "a node has no window"),
        ({"RES_NAMES : 0 1 2 3": "RES_NAMES : 0 1 3 2"}, "RES_NAMES"),
        ({"2 1 -5": "2 1 -5\n1 2 -6"}, "both ways"),
        ({"2 1 -5": "2 1 -5\n2 1 -6"}, "second row"),
        ({"2 1 -5": "2 1 x"}, "not an integer"),
        ({"2 1 -5": "2 4 -5"}, "out of range"),
        ({"3 2 1 3": "3 2 1 3\n0 2 1 3"}, "EDGE_CONSUMPTION"),
        ({"3 2 1 3": "3 2 1 3\n3 1 2 3"}, "EDGE_CONSUMPTION: edge 1 2 listed both ways"),
        ({"3 2 1 3\nEND\nEOF\n": "3 2 1 3\n"}, "has no END"),
        ({"TYPE : CVRP": "BOGUS"}, "unknown section"),
        ({"TYPE : CVRP": "BOGUS : 1"}, "BOGUS is not converted"),
        ({"CYCLIC : 1": "CYCLIC : 0"}, "CYCLIC other than 1"),
        ({"SIZE : 3\n": ""}, "missing SIZE"),
    ],
)
def test_refusals(changes: dict[str, str], message: str) -> None:
    with pytest.raises(FormatError, match=message):
        to_sppg(parse_pathwyse(small(changes)))


@pytest.mark.parametrize("choice", ["nodelim", "both", "binding"])
def test_main_needs_its_resource(choice: str) -> None:
    text = small({"2 NODELIM": "2 CAP"})
    with pytest.raises(FormatError, match="NODELIM"):
        to_sppg(parse_pathwyse(text), choice)


def test_binding_needs_both_bounds() -> None:
    with pytest.raises(FormatError, match=r"resource 2 \(NODELIM\) has no RES_BOUND"):
        to_sppg(parse_pathwyse(small({"2 0 4\n": ""})), "binding")
    with pytest.raises(FormatError, match=r"resource 0 \(CAP\) has no RES_BOUND"):
        to_sppg(parse_pathwyse(small({"0 0 10\n": ""})), "binding")


def brute_force(s: Sppg) -> int:
    inner = [v for v in range(s.n_vertices) if v not in (s.source, s.sink)]
    best: int | None = None
    for k in range(len(inner) + 1):
        for perm in itertools.permutations(inner, k):
            try:
                cost = walk(s, [s.source, *perm, s.sink])
            except ValueError:
                continue
            best = cost if best is None else min(best, cost)
    assert best is not None
    return best


def test_fixture_optimum() -> None:
    pw = parse_pathwyse(FIXTURE.read_text(), FIXTURE.name)
    for choice in MAIN_CHOICES:
        assert brute_force(to_sppg(pw, choice)) == FIXTURE_OPTIMUM


def test_convert_writes_one_file_each(tmp_path: Path) -> None:
    assert main(["convert", "--main", "both", "--outdir", str(tmp_path), str(FIXTURE)]) == 0
    text = (tmp_path / "synthetic-pc-8.sppg").read_text()
    assert text.startswith("c synthetic-pc-8: converted by")
    assert "p sppg 1 9 56 4 2" in text


def test_convert_reports_a_refusal(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    bad = tmp_path / "bad"
    bad.write_text(small({"0 CAP": "0 TIME"}))
    assert main(["convert", "--outdir", str(tmp_path), str(bad)]) == 1
    assert "TIME is not converted" in capsys.readouterr().err


def test_check_finds_a_wrong_objective(tmp_path: Path) -> None:
    (tmp_path / "small").write_text(SMALL)
    results = tmp_path / "results.csv"
    results.write_text("instance,objective,tour\nsmall,-35,0 2 1 3\n")
    assert check(results, tmp_path) == 0
    results.write_text("instance,objective,tour\nsmall,-36,0 2 1 3\n")
    assert check(results, tmp_path) == len(MAIN_CHOICES)


@pytest.mark.skipif(
    not (RECORD / "PC_results.csv").is_file(),
    reason="the record is not fetched (benchmarks/fetch_prize_collecting.sh)",
)
def test_published_tours_reprice() -> None:
    """Every tour of PC_results.csv: elementary, feasible, at its objective."""
    assert check(RECORD / "PC_results.csv", RECORD / "pathwyse") == 0


@pytest.mark.skipif(
    not (RECORD / "PC_results.csv").is_file(),
    reason="the record is not fetched (benchmarks/fetch_prize_collecting.sh)",
)
def test_proved_optima_reprice_where_the_record_has_none() -> None:
    """prize_collecting_optima.csv: each tour at its objective, each instance
    one PC_results.csv leaves without an objective."""
    optima = ROOT / "benchmarks" / "prize_collecting_optima.csv"
    with (RECORD / "PC_results.csv").open() as f:
        solved = {r["instance"] for r in csv.DictReader(f) if r["objective"]}
    with optima.open() as f:
        names = [r["instance"] for r in csv.DictReader(f)]
    assert names
    assert not solved & set(names)
    assert check(optima, RECORD / "pathwyse") == 0
