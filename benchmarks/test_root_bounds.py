"""Tests for root_bounds.py: the dual recovery and its checks (#264)."""

import csv
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from root_bounds import (
    Bound,
    InconsistentDuals,
    bound,
    main,
    read_graph,
    recover_duals,
    root_lb,
    service_offset,
    summary,
)

# A depot 0, customers 1..4 and the sink 5, with symmetric integer costs (the
# ×10 truncated distances), service offset SIGMA and these customer duals; the
# depot's two copies take ±PI_DEPOT, so they sum to 0.
SIGMA = 100
PI = {1: 30.0, 2: 41.5, 3: 27.25, 4: 55.0}
PI_DEPOT = 12.5
COST = {
    frozenset(p): c
    for p, c in {
        (0, 1): 20,
        (0, 2): 35,
        (0, 3): 18,
        (0, 4): 44,
        (1, 2): 15,
        (1, 3): 22,
        (1, 4): 31,
        (2, 3): 27,
        (2, 4): 19,
        (3, 4): 26,
    }.items()
}


def pi_of(v: int) -> float:
    if v == 0:
        return PI_DEPOT
    if v == 5:
        return -PI_DEPOT
    return PI[v]


def arcs(
    sigma_of: dict[int, int] | None = None, rc_shift: dict[tuple[int, int], float] | None = None
) -> list[tuple[int, int, float, int]]:
    """(tail, head, rc, time) of each arc out of the depot, between customers, into the sink."""
    out = []
    customers = list(PI)
    pairs = [(0, j) for j in customers]
    pairs += [(i, j) for i in customers for j in customers if i != j]
    pairs += [(i, 5) for i in customers]
    for i, j in pairs:
        c = COST[frozenset((i, 0 if j == 5 else j))]
        rc = c - (pi_of(i) + pi_of(j)) / 2.0 + (rc_shift or {}).get((i, j), 0.0)
        sigma = 0 if i == 0 else (sigma_of or {}).get(i, SIGMA)
        out.append((i, j, rc, c + sigma))
    return out


def write_graph(path: Path, arc_list: list[tuple[int, int, float, int]]) -> Path:
    lines = [f"p SYN 6 {len(arc_list)} 2"]
    lines += [f"v {v} 0 1000 0 200" for v in range(6)]
    lines += [f"e {k} {i} {j} {rc:.6f} {t}" for k, (i, j, rc, t) in enumerate(arc_list)]
    path.write_text("\n".join(lines) + "\n")
    return path


def test_recovers_the_duals(tmp_path: Path) -> None:
    g = read_graph(write_graph(tmp_path / "SYN.graph", arcs()))
    assert g.name == "SYN"
    assert g.n_vertices == 6
    assert service_offset(g) == SIGMA
    pi = recover_duals(g)
    for v in range(6):
        assert pi[v] == pytest.approx(pi_of(v), abs=1e-6)
    assert root_lb(g) == pytest.approx(sum(PI.values()) / 10.0, abs=1e-6)


def test_a_perturbed_reduced_cost_raises(tmp_path: Path) -> None:
    g = read_graph(write_graph(tmp_path / "SYN.graph", arcs(rc_shift={(2, 4): 0.5})))
    with pytest.raises(InconsistentDuals, match="residual"):
        recover_duals(g)


def test_service_offsets_of_more_than_one_value_raise(tmp_path: Path) -> None:
    g = read_graph(write_graph(tmp_path / "SYN.graph", arcs(sigma_of={3: 90})))
    with pytest.raises(InconsistentDuals, match="service offsets"):
        service_offset(g)


def test_lb_above_ub_raises(tmp_path: Path) -> None:
    g = read_graph(write_graph(tmp_path / "SYN.graph", arcs()))
    lb = sum(PI.values()) / 10.0
    with pytest.raises(InconsistentDuals, match="> UB"):
        bound(g, "ng8", lb - 1.0)


def test_lb_at_ub_to_rounding_is_a_zero_gap(tmp_path: Path) -> None:
    g = read_graph(write_graph(tmp_path / "SYN.graph", arcs()))
    lb = sum(PI.values()) / 10.0
    b = bound(g, "ng8", lb - 5e-5)
    assert b.lb == b.ub
    assert b.gap == 0.0
    assert b.theta == 0.0


def test_gap_and_theta() -> None:
    b = Bound("R101", "ng8", 1637.7, 1631.15)
    assert b.gap == pytest.approx(6.55)
    assert b.theta == pytest.approx(65.5)
    assert b.gap_pct == pytest.approx(100.0 * 6.55 / 1637.7)


def test_summary_counts_zero_gaps() -> None:
    rows = [Bound("A", "ng8", 10.0, 10.0), Bound("B", "ng8", 10.0, 9.0)]
    s = summary(rows)
    assert "| 8 | 2 | 0.00 | 5.00 | 10.00 | 1 |" in s


def test_main_writes_the_csv(tmp_path: Path) -> None:
    instances = tmp_path / "rcspp"
    for ng in ("ng8", "ng16", "ng24"):
        (instances / ng).mkdir(parents=True)
        write_graph(instances / ng / "SYN.graph", arcs())
    optima = tmp_path / "optima.csv"
    ub = 20.0
    optima.write_text(f"instance,ub\nSYN,{ub}\n")
    out = tmp_path / "bounds.csv"
    assert main(["--instances", str(instances), "--optima", str(optima), "--out", str(out)]) == 0
    with out.open(newline="") as f:
        rows = list(csv.DictReader(f))
    assert [r["ng"] for r in rows] == ["8", "16", "24"]
    lb = sum(PI.values()) / 10.0
    assert math.isclose(float(rows[0]["lb"]), lb, abs_tol=1e-4)
    assert math.isclose(float(rows[0]["theta"]), 10.0 * (ub - lb), abs_tol=1e-3)


def test_main_without_an_optimum_fails(tmp_path: Path) -> None:
    instances = tmp_path / "rcspp"
    for ng in ("ng8", "ng16", "ng24"):
        (instances / ng).mkdir(parents=True)
        write_graph(instances / ng / "SYN.graph", arcs())
    optima = tmp_path / "optima.csv"
    optima.write_text("instance,ub\nOTHER,1.0\n")
    out = tmp_path / "bounds.csv"
    assert main(["--instances", str(instances), "--optima", str(optima), "--out", str(out)]) == 1
    assert not out.exists()
