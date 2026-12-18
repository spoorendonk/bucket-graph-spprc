"""Tests for convert_to_pathwyse.py instance format conversion."""

import sys
import textwrap
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from convert_to_pathwyse import (
    WIDE_COST_SCALES,
    _scale_int,
    convert_file,
    euc_2d,
    graph_ng_sets,
    main,
    parse_graph,
    parse_sppcc,
    parse_vrp,
    write_ng_sets,
    write_pathwyse,
)

FIXTURES = Path(__file__).resolve().parent.parent / "tests" / "fixtures"


@pytest.fixture
def graph_instance(tmp_path: Path) -> Path:
    """Create a minimal .graph instance file."""
    content = textwrap.dedent("""\
        c test graph
        p test 4 4 8
        c
        c vertex a b d Q
        v 0 0 100 0 50
        v 1 10 50 10 50
        v 2 20 80 20 50
        v 3 0 100 0 50
        c
        c edge id src tgt cost time
        e 0 0 1 10.5 15
        e 1 0 2 20.0 25
        e 2 1 3 30.5 35
        e 3 2 3 5.0 10
    """)
    p = tmp_path / "test.graph"
    p.write_text(content)
    return p


@pytest.fixture
def sppcc_instance(tmp_path: Path) -> Path:
    """Create a minimal .sppcc instance file."""
    content = textwrap.dedent("""\
        NAME : test
        TYPE : SPPCC
        DIMENSION : 3
        CAPACITY : 100
        EDGE_WEIGHT_TYPE : EXPLICIT
        EDGE_WEIGHT_FORMAT : FULL_MATRIX
        EDGE_WEIGHT_SECTION
        0 10 20
        10 0 15
        20 15 0
        NODE_WEIGHT_SECTION
        -5 -3 -7
        DEMAND_SECTION
        1 0
        2 10
        3 20
    """)
    p = tmp_path / "test.sppcc"
    p.write_text(content)
    return p


@pytest.fixture
def vrp_instance(tmp_path: Path) -> Path:
    """Create a minimal .vrp instance file."""
    content = textwrap.dedent("""\
        NAME : test
        TYPE : CVRP
        DIMENSION : 3
        CAPACITY : 100
        EDGE_WEIGHT_TYPE : EUC_2D
        NODE_COORD_SECTION
        1 0 0
        2 3 4
        3 6 8
        DEMAND_SECTION
        1 0
        2 10
        3 20
        DEPOT_SECTION
        1
        -1
        PROFIT_SECTION
        1 1.0
        2 2.0
        3 3.0
        EOF
    """)
    p = tmp_path / "test.vrp"
    p.write_text(content)
    return p


class TestParseGraph:
    def test_vertex_count(self, graph_instance: Path) -> None:
        inst = parse_graph(str(graph_instance))
        assert inst["n_vertices"] == 4

    def test_source_sink(self, graph_instance: Path) -> None:
        inst = parse_graph(str(graph_instance))
        assert inst["source"] == 0
        assert inst["sink"] == 3

    def test_arc_count(self, graph_instance: Path) -> None:
        inst = parse_graph(str(graph_instance))
        assert len(inst["arcs"]) == 4

    def test_has_time_windows(self, graph_instance: Path) -> None:
        inst = parse_graph(str(graph_instance))
        assert inst["has_tw"] is True
        assert inst["tw_lb"] == [0, 10, 20, 0]
        assert inst["tw_ub"] == [100, 50, 80, 100]

    def test_demands(self, graph_instance: Path) -> None:
        inst = parse_graph(str(graph_instance))
        assert inst["demands"] == [0, 10, 20, 0]


class TestParseSppcc:
    def test_vertex_count(self, sppcc_instance: Path) -> None:
        inst = parse_sppcc(str(sppcc_instance))
        # 3 original + 1 sink = 4
        assert inst["n_vertices"] == 4

    def test_source_sink(self, sppcc_instance: Path) -> None:
        inst = parse_sppcc(str(sppcc_instance))
        assert inst["source"] == 0
        assert inst["sink"] == 3

    def test_no_time_windows(self, sppcc_instance: Path) -> None:
        inst = parse_sppcc(str(sppcc_instance))
        assert inst["has_tw"] is False


class TestParseVrp:
    def test_vertex_count(self, vrp_instance: Path) -> None:
        inst = parse_vrp(str(vrp_instance))
        # 3 original + 1 sink = 4
        assert inst["n_vertices"] == 4

    def test_source_sink(self, vrp_instance: Path) -> None:
        inst = parse_vrp(str(vrp_instance))
        assert inst["source"] == 0
        assert inst["sink"] == 3

    def test_euc_2d_rounds_half_away_from_zero(self) -> None:
        """C++'s std::round, not Python's round(), which takes 2.5 to 2."""
        assert [euc_2d(d) for d in (0.0, 0.2, 0.5, 1.414, 1.5, 1.562, 2.5, 3.5)] == [
            0.0,
            0.0,
            1.0,
            1.0,
            2.0,
            2.0,
            3.0,
            4.0,
        ]
        assert euc_2d(0.49999999999999994) == 0.0  # floor(d + 0.5) would give 1

    def test_distances_rounded_as_bgspprc_and_cptp(self, tmp_path: Path) -> None:
        """tests/fixtures/euc2d.vrp, whose distances are not integers: the
        same arc costs as test_instance_io.cpp checks for bgspprc's reader,
        rounded as cptp's euc2d, and exact at the default scale of 1000 (#303)."""
        inst = parse_vrp(FIXTURES / "euc2d.vrp")
        D = [[0, 1, 2, 3], [1, 0, 0, 2], [2, 0, 0, 2], [3, 2, 2, 0]]
        profit = [0, 1.25, 2.5, 3.75]
        sink = inst["sink"]
        want = {
            (i, j): D[i][0 if j == sink else j] - profit[0 if j == sink else j]
            for i, j, _, _ in inst["arcs"]
        }
        assert len(inst["arcs"]) == 12
        assert {(i, j): c for i, j, c, _ in inst["arcs"]} == pytest.approx(want)

        write_pathwyse(inst, tmp_path / "euc2d.txt", cost_scale=1000)
        lines = (tmp_path / "euc2d.txt").read_text().split("EDGE_COST\n", 1)[1]
        written: dict[tuple[int, int], int] = {}
        for line in lines.split("END\n", 1)[0].splitlines():
            i, j, c = map(int, line.split())
            written[(i, j)] = c
        assert written == {k: round(v * 1000) for k, v in want.items()}

    def test_exact_half_rounds_up_as_bgspprc(self) -> None:
        """F-n135-k7_a's arc 14-29 and its mirror image are 14.5 long in plain
        doubles: 15, as test_instance_io.cpp checks for bgspprc's reader (#316)."""
        inst = parse_vrp(FIXTURES / "euc2d_half.vrp")
        cost = {(i, j): c for i, j, c, _ in inst["arcs"]}
        sink = inst["sink"]
        assert [cost[a] for a in ((0, 1), (1, sink), (2, 3), (3, 2))] == [15.0] * 4


class TestWritePathwyse:
    def test_graph_output(self, graph_instance: Path, tmp_path: Path) -> None:
        inst = parse_graph(str(graph_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath))

        content = outpath.read_text()
        assert "NAME : test" in content
        assert "SIZE : 4" in content
        assert "ORIGIN : 0" in content
        assert "DESTINATION : 3" in content
        assert "RESOURCES : 2" in content
        assert "0 TW" in content
        assert "1 CAP" in content
        assert "EDGE_COST" in content
        assert "NODE_CONSUMPTION" in content
        assert "EDGE_CONSUMPTION" in content

    def test_graph_resource_order(self, graph_instance: Path, tmp_path: Path) -> None:
        """Time first unless told otherwise (#291), and the other order is the
        same instance: every line with a resource id has the other one."""
        inst = parse_graph(str(graph_instance))
        write_pathwyse(inst, tmp_path / "default.txt")
        write_pathwyse(inst, tmp_path / "cap.txt", first_resource="capacity")
        scales = {n: (tmp_path / f"{n}.scales").read_text() for n in ("default", "cap")}
        assert "first_resource=time\n" in scales["default"]
        assert "first_resource=capacity\n" in scales["cap"]

        def resource_lines(name: str, time: str) -> dict[str, list[str]]:
            """Each section's lines, `T` or `C` for the resource id."""
            found: dict[str, list[str]] = {}
            section = ""
            for line in (tmp_path / f"{name}.txt").read_text().splitlines():
                if line.startswith(("RES_", "NODE_", "EDGE_")) and ":" not in line:
                    section = line
                elif line != "END" and section and section != "EDGE_COST":
                    res, rest = line.split(" ", 1)
                    found.setdefault(section, []).append(("T " if res == time else "C ") + rest)
            return {k: sorted(v) for k, v in found.items()}

        first = resource_lines("default", time="0")
        assert first == resource_lines("cap", time="1")
        assert first["RES_TYPE"] == ["C CAP", "T TW"]
        assert all(line[0] == "C" for line in first["NODE_CONSUMPTION"])
        assert all(line[0] == "T" for line in first["EDGE_CONSUMPTION"])
        with pytest.raises(ValueError, match="first_resource"):
            write_pathwyse(inst, tmp_path / "bad.txt", first_resource="cost")

    def test_sppcc_output(self, sppcc_instance: Path, tmp_path: Path) -> None:
        inst = parse_sppcc(str(sppcc_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath))

        content = outpath.read_text()
        assert "RESOURCES : 1" in content
        assert "0 CAP" in content
        assert "EDGE_COST" in content
        assert "NODE_CONSUMPTION" in content
        # No time window sections for sppcc, and no order of one resource.
        assert "TW" not in content
        assert "first_resource" not in (tmp_path / "out.scales").read_text()

    def test_vrp_output(self, vrp_instance: Path, tmp_path: Path) -> None:
        inst = parse_vrp(str(vrp_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath))

        content = outpath.read_text()
        assert "RESOURCES : 1" in content
        assert "EDGE_COST" in content


class TestScaleInt:
    def test_positive(self) -> None:
        assert _scale_int(10.5, 1_000_000) == 10_500_000

    def test_negative(self) -> None:
        assert _scale_int(-3.7, 1000) == -3700

    def test_zero(self) -> None:
        assert _scale_int(0, 1_000_000) == 0

    def test_identity(self) -> None:
        assert _scale_int(42, 1) == 42

    def test_overflow_raises(self) -> None:
        with pytest.raises(OverflowError):
            _scale_int(3000.0, 1_000_000)


class TestWriteScaling:
    def test_edge_costs_are_integers(self, graph_instance: Path, tmp_path: Path) -> None:
        inst = parse_graph(str(graph_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath))
        content = outpath.read_text()
        in_section = False
        for line in content.splitlines():
            if line.strip() == "EDGE_COST":
                in_section = True
                continue
            if line.strip() == "END" and in_section:
                break
            if in_section:
                parts = line.split()
                assert parts[2].lstrip("-").isdigit(), f"Non-integer cost: {parts[2]}"

    def test_sidecar_file_created(self, graph_instance: Path, tmp_path: Path) -> None:
        inst = parse_graph(str(graph_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath), cost_scale=1000)
        scales_path = tmp_path / "out.scales"
        assert scales_path.exists()
        content = scales_path.read_text()
        assert "cost_scale=1000" in content
        assert "time_scale=1000" in content
        assert "cap_scale=1" in content

    def test_custom_scales(self, sppcc_instance: Path, tmp_path: Path) -> None:
        inst = parse_sppcc(str(sppcc_instance))
        outpath = tmp_path / "out.txt"
        write_pathwyse(inst, str(outpath), cost_scale=100, time_scale=10, cap_scale=2)
        scales_path = tmp_path / "out.scales"
        content = scales_path.read_text()
        assert "cost_scale=100" in content
        assert "time_scale=10" in content
        assert "cap_scale=2" in content


def _edge_costs(path: Path) -> list[int]:
    costs, in_section = [], False
    for line in path.read_text().splitlines():
        if line.strip() == "EDGE_COST":
            in_section = True
        elif line.strip() == "END" and in_section:
            break
        elif in_section:
            costs.append(int(line.split()[2]))
    return costs


class TestWideCosts:
    def test_wide_scales_add_three_decimals_on_float_formats(self) -> None:
        assert WIDE_COST_SCALES == {".sppcc": 1, ".vrp": 1_000_000, ".graph": 1_000_000}

    def test_cost_past_int32_is_written_with_wide_costs(
        self, graph_instance: Path, tmp_path: Path
    ) -> None:
        inst = parse_graph(str(graph_instance))
        # 2000 * 1e6 = 2e9 > int32: refused narrow, written wide.
        a = inst["arcs"][0]
        inst["arcs"][0] = (a[0], a[1], 2000.0, a[3])
        with pytest.raises(OverflowError):
            write_pathwyse(inst, str(tmp_path / "narrow.txt"), cost_scale=1_000_000)
        out = tmp_path / "wide.txt"
        write_pathwyse(inst, str(out), cost_scale=1_000_000, wide_costs=True)
        assert 2_000_000_000 in _edge_costs(out)

    def test_cost_past_twelve_digits_is_refused(self, graph_instance: Path, tmp_path: Path) -> None:
        inst = parse_graph(str(graph_instance))
        a = inst["arcs"][0]
        inst["arcs"][0] = (a[0], a[1], 1_000_000.0, a[3])
        with pytest.raises(OverflowError):
            write_pathwyse(inst, str(tmp_path / "out.txt"), cost_scale=1_000_000, wide_costs=True)

    def test_convert_file_picks_wide_scale(self, vrp_instance: Path, tmp_path: Path) -> None:
        convert_file(str(vrp_instance), str(tmp_path), None, 1000, 1, wide_costs=True)
        scales = list(tmp_path.rglob("*.scales"))
        assert len(scales) == 1
        assert "cost_scale=1000000" in scales[0].read_text()


# Vertex 1's arcs, cheapest first: the sink (4), then 3 and 2 at one cost, which
# go by vertex id, then 2 again. Vertex 3 has no arc but to the sink.
NG_GRAPH = """\
p ng 5 8 {size}
v 0 0 100 0 50
v 1 0 100 1 50
v 2 0 100 1 50
v 3 0 100 1 50
v 4 0 100 0 50
e 0 0 2 1.5 1
e 1 0 1 1.5 1
e 2 1 4 -9 1
e 3 1 3 2 1
e 4 1 2 2 1
e 5 1 2 3 1
e 6 2 1 -1 1
e 7 3 4 0 1
{n_lines}"""


def _ng_graph(tmp_path: Path, size: int, n_lines: str = "") -> Path:
    p = tmp_path / "ng.graph"
    p.write_text(NG_GRAPH.format(size=size, n_lines=n_lines))
    return p


class TestGraphNgSets:
    """The sets bgspprc-solve --ng K uses on a .graph file (#284)."""

    def test_the_files_own_sets_with_each_vertex_in_its_own(self, tmp_path: Path) -> None:
        inst = parse_graph(_ng_graph(tmp_path, 2, "n 1 3\nn 2 1 3\n"))
        assert graph_ng_sets(inst, 2) == [[0], [1, 3], [1, 2, 3], [3], [4]]

    def test_a_file_without_sets_gets_the_cheapest_arcs(self, tmp_path: Path) -> None:
        # Up to K in all, the vertex itself among them; source and sink never.
        inst = parse_graph(_ng_graph(tmp_path, 2))
        assert graph_ng_sets(inst, 2) == [[0, 1], [1, 2], [1, 2], [3], [4]]

    def test_another_size_than_the_files_is_computed(self, tmp_path: Path) -> None:
        inst = parse_graph(_ng_graph(tmp_path, 2, "n 1 3\nn 2 1 3\n"))
        assert graph_ng_sets(inst, 3) == [[0, 1, 2], [1, 2, 3], [1, 2], [3], [4]]

    def test_written_as_pathwyse_reads_them(
        self, tmp_path: Path, monkeypatch: pytest.MonkeyPatch
    ) -> None:
        graph = _ng_graph(tmp_path, 2, "n 1 3\n")
        args = ["convert", "--write-ng", str(tmp_path), "--ng", "2", str(graph)]
        monkeypatch.setattr(sys, "argv", args)
        main()
        assert (tmp_path / "ng.ng2.csv").read_text().splitlines() == [
            "1,0,0,0,0",
            "0,1,0,1,0",
            "0,0,1,0,0",
            "0,0,0,1,0",
            "0,0,0,0,1",
        ]

    def test_refusals(self, tmp_path: Path, sppcc_instance: Path) -> None:
        with pytest.raises(ValueError, match=r"takes \.graph only"):
            write_ng_sets(sppcc_instance, tmp_path, 8)
        with pytest.raises(ValueError, match="K > 0"):
            write_ng_sets(_ng_graph(tmp_path, 2), tmp_path, 0)
