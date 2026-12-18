#include "approx.h"
#include "instance_io.h"
#include "sppg_io.h"

#include <algorithm>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/side.h>
#include <bgspprc/solver.h>
#include <bit>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <streambuf>
#include <string>
#include <unistd.h>
#include <utility>
#include <vector>

using namespace bgspprc;

#ifndef FIXTURE_DIR
#error "FIXTURE_DIR must be defined"
#endif

static std::string fixture(const char* name) {
    return std::string(FIXTURE_DIR) + "/" + name;
}

// ── Parser tests ──

TEST_CASE("load_sppcc: parse tiny.sppcc") {
    auto inst = io::load_sppcc(fixture("tiny.sppcc"));

    // 4 original nodes + 1 sink copy = 5 vertices
    CHECK(inst.n_vertices == 5);
    CHECK(inst.source == 0);
    CHECK(inst.sink == 4);
    CHECK(inst.n_main_resources == 1);

    // Arcs: source(0)→{1,2,3}, 1→{2,3}, 2→{1,3}, 3→{1,2} = 3+2+2+2 = 9 customer arcs
    // Plus return arcs: 1→4, 2→4, 3→4 = 3 sink arcs
    // Total = 12
    CHECK(inst.arc_from.size() == 12);

    // Check a specific arc: 0→1 cost = dist[0][1] + node_weight[1] + depot_dual
    // dist[0][1]=10, node_weight[1]=0, depot_dual=0 → cost=10
    bool found_0_1 = false;
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_from[a] == 0 && inst.arc_to[a] == 1) {
            CHECK(inst.arc_cost[a] == approx(10.0));
            CHECK(inst.arc_demand[a] == approx(10.0));
            found_0_1 = true;
            break;
        }
    }
    CHECK(found_0_1);
}

TEST_CASE("load_roberti_vrp: parse tiny.vrp") {
    auto inst = io::load_roberti_vrp(fixture("tiny.vrp"));

    // 4 original nodes + 1 sink copy = 5 vertices
    CHECK(inst.n_vertices == 5);
    CHECK(inst.source == 0);  // depot=1 (1-indexed) → 0 (0-indexed)
    CHECK(inst.sink == 4);
    CHECK(inst.n_main_resources == 1);

    // Arcs: source(0)→{1,2,3}, 1→{2,3}, 2→{1,3}, 3→{1,2} = 9 customer arcs
    // Plus return arcs: 1→4, 2→4, 3→4 = 3 sink arcs
    // Total = 12
    CHECK(inst.arc_from.size() == 12);

    // Check arc 0→1: dist((0,0),(3,0)) - profit[1] = 3.0 - 0 = 3.0
    bool found_0_1 = false;
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_from[a] == 0 && inst.arc_to[a] == 1) {
            CHECK(inst.arc_cost[a] == approx(3.0));
            CHECK(inst.arc_demand[a] == approx(10.0));
            found_0_1 = true;
            break;
        }
    }
    CHECK(found_0_1);

    // Check arc 0→2: dist((0,0),(0,4)) - profit[2] = 4.0 - 0 = 4.0
    bool found_0_2 = false;
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_from[a] == 0 && inst.arc_to[a] == 2) {
            CHECK(inst.arc_cost[a] == approx(4.0));
            found_0_2 = true;
            break;
        }
    }
    CHECK(found_0_2);
}

TEST_CASE("load_roberti_vrp: EUC_2D rounds each distance to the nearest integer") {
    // euc2d.vrp's distances are √2, √2.44, 2.5, 0.2, √3.25 and √2.69: rounded as
    // cptp's euc2d, std::round(std::sqrt(...)), they are 1, 2, 3 (a half goes
    // up), 0, 2 and 2 (#303).
    auto inst = io::load_roberti_vrp(fixture("euc2d.vrp"));
    const double D[4][4] = {{0, 1, 2, 3}, {1, 0, 0, 2}, {2, 0, 0, 2}, {3, 2, 2, 0}};
    const double profit[4] = {0, 1.25, 2.5, 3.75};

    REQUIRE(inst.arc_from.size() == 12);
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        const int i = inst.arc_from[a];
        const int j = inst.arc_to[a] == inst.sink ? inst.source : inst.arc_to[a];
        CAPTURE(i, inst.arc_to[a]);
        CHECK(inst.arc_cost[a] == approx(D[i][j] - profit[j]));
    }
    REQUIRE(inst.n_orig == 4);
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            CAPTURE(i, j);
            CHECK(inst.ng_dist[i * 4 + j] == D[i][j]);
            CHECK(inst.ng_cost[i * 4 + j] == approx(D[i][j] - profit[j]));
        }
    }

    // The elementary optimum is cptp's: 0→1→2→3→0 (or its reverse) at
    // 1 + 0 + 2 + 3 − 7.5 = −1.5. Unrounded it would be −1.746 (0→3→2→1→0).
    io::compute_ng_neighbors(inst, /*k=*/4);
    auto pv = inst.problem_view();
    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, inst.ng_neighbors);
    Solver<ResourcePack<NgPathResource>> solver(pv, make_resource_pack(std::move(ng)),
                                                {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(-1.5));
    CHECK(paths[0].vertices.size() == 5);
}

TEST_CASE("load_roberti_vrp: an exact half rounds up on every build") {
    // 14.5 in plain doubles, 14.499999999999998 when dx² (0→1) or dy² (2→3) is
    // fused into the sum, as -march=native lets a compiler do (#316).
    auto inst = io::load_roberti_vrp(fixture("euc2d_half.vrp"));
    REQUIRE(inst.n_orig == 4);
    for (const auto& [i, j] : {std::pair{0, 1}, {1, 0}, {2, 3}, {3, 2}}) {
        CAPTURE(i, j);
        CHECK(inst.ng_dist[i * 4 + j] == 15.0);
        bool found = false;
        for (size_t a = 0; a < inst.arc_from.size(); ++a) {
            const int to = inst.arc_to[a] == inst.sink ? inst.source : inst.arc_to[a];
            if (inst.arc_from[a] == i && to == j) {
                CHECK(inst.arc_cost[a] == 15.0);
                found = true;
            }
        }
        CHECK(found);
    }
}

TEST_CASE("load_rcspp_graph: parse tiny.graph") {
    auto inst = io::load_rcspp_graph(fixture("tiny.graph"));

    CHECK(inst.n_vertices == 5);
    CHECK(inst.source == 0);
    CHECK(inst.sink == 4);
    CHECK(inst.n_main_resources == 2);

    // 7 arcs
    CHECK(inst.arc_from.size() == 7);

    // Time data populated
    CHECK(inst.arc_time.size() == 7);

    // Check arc 0→1: cost=10, time=2
    bool found = false;
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_from[a] == 0 && inst.arc_to[a] == 1) {
            CHECK(inst.arc_cost[a] == approx(10.0));
            CHECK(inst.arc_time[a] == approx(2.0));
            found = true;
            break;
        }
    }
    CHECK(found);

    // ng-neighbors parsed from file
    CHECK(inst.ng_neighbors.size() == 5);
    // Vertex 0's neighbors: {0, 1, 2} (self included)
    CHECK(inst.ng_neighbors[0].size() == 3);
}

TEST_CASE("problem_view: a .graph's time comes before its capacity, unless capacity_first") {
    auto inst = io::load_rcspp_graph(fixture("tiny.graph"));
    for (const bool capacity_first : {false, true}) {
        CAPTURE(capacity_first);
        inst.capacity_first = capacity_first;
        const auto pv = inst.problem_view();
        REQUIRE(pv.n_resources == 2);
        CHECK(pv.n_main_resources == 2);
        const int time = capacity_first ? 1 : 0;
        CHECK(pv.arc_resource[time] == inst.arc_time.data());
        CHECK(pv.vertex_lb[time] == inst.tw_lb.data());
        CHECK(pv.vertex_ub[time] == inst.tw_ub.data());
        CHECK(pv.arc_resource[1 - time] == inst.arc_demand.data());
        CHECK(pv.vertex_lb[1 - time] == inst.cap_lb.data());
        CHECK(pv.vertex_ub[1 - time] == inst.cap_ub.data());
    }
}

// Write text to a fresh file under the temp directory and return its path.
// The pid in the name keeps overlapping test runs from sharing a file.
static std::string write_temp(const char* name, const std::string& text) {
    const auto path =
        std::filesystem::temp_directory_path() / (std::to_string(::getpid()) + "_" + name);
    std::ofstream(path) << text;
    return path.string();
}

TEST_CASE("load_rcspp_graph: a name with ':' stays whole") {
    const std::string text =
        "p R101:a 2 1 1\n"
        "v 0 0 20 0 100\n"
        "v 1 0 20 0 100\n"
        "e 0 0 1 3 1\n";
    auto inst = io::load_rcspp_graph(write_temp("bgspprc_colon_name.graph", text));
    CHECK(inst.name == "R101:a");
    CHECK(inst.n_vertices == 2);
    CHECK(inst.arc_from.size() == 1);
}

TEST_CASE("load_rcspp_graph: a malformed line throws") {
    const std::string head =
        "p bad 2 1 1\n"
        "v 0 0 20 0 100\n"
        "v 1 0 20 0 100\n";
    // A missing field, a number that is not one, and a vertex out of range.
    for (const char* e : {"e 0 0 1 3\n", "e 0 0 1 x 1\n", "e 0 0 7 3 1\n"}) {
        CAPTURE(e);
        CHECK_THROWS_AS(io::load_rcspp_graph(write_temp("bgspprc_bad_e.graph", head + e)),
                        std::runtime_error);
    }
    CHECK_THROWS_AS(
        io::load_rcspp_graph(write_temp("bgspprc_bad_v.graph", "p bad 2 0 1\nv 5 0 20 0 100\n")),
        std::runtime_error);
}

static std::string fixture_text(const char* name) {
    std::ifstream file(fixture(name));
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

// The text of a fixture, with its one `from` replaced by `to`.
static std::string fixture_with(const char* name, const std::string& from, const std::string& to) {
    std::string s = fixture_text(name);
    const auto pos = s.find(from);
    REQUIRE(pos != std::string::npos);
    s.replace(pos, from.size(), to);
    return s;
}

struct BadEdit {
    const char* from;
    const char* to;
    const char* error;  // a part of the message
};

// Every edit of the fixture must throw std::runtime_error with its message.
template <typename Load>
static void check_bad_edits(const char* name, const std::vector<BadEdit>& edits, Load load) {
    const std::string temp = std::string("bgspprc_bad_") + name;
    for (const BadEdit& edit : edits) {
        CAPTURE(edit.from);
        CAPTURE(edit.to);
        std::string error;
        try {
            load(write_temp(temp.c_str(), fixture_with(name, edit.from, edit.to)));
        } catch (const std::runtime_error& e) {
            error = e.what();
        }
        CAPTURE(error);
        CHECK(error.contains(edit.error));
    }
}

TEST_CASE("load_sppcc: malformed data throws") {
    const std::string matrix =
        "EDGE_WEIGHT_SECTION\n  0 10  5 20\n 10  0  3  8\n  5  3  0  6\n 20  8  6  0\n";
    const std::string demands = "DEMAND_SECTION\n 1 0\n 2 10\n 3 20\n 4 0\n";
    const std::string twice = matrix + "NODE_WEIGHT_SECTION";
    check_bad_edits(
        "tiny.sppcc",
        {
            {.from = "10  0  3  8", .to = "10  0  oops  8", .error = "bad number oops"},
            {.from = "10  0  3  8", .to = "10  0  nan  8", .error = "bad number nan"},
            {.from = "10  0  3  8", .to = "10  0  1e999  8", .error = "bad number 1e999"},
            {.from = "10  0  3  8", .to = "10  0  3", .error = "bad number NODE_WEIGHT_SECTION"},
            {.from = "10  0  3  8", .to = "10  0  3  8  9", .error = "malformed line: 0"},
            {.from = " 0 0 0 0\n", .to = " 0 0 0 0 0\n", .error = "malformed line: 0"},
            {.from = "2 10", .to = "2.5 10", .error = "bad number 2.5"},
            {.from = "2 10", .to = "5 10", .error = "id 5"},
            {.from = "2 10", .to = "0 10", .error = "id 0"},
            {.from = "2 10", .to = "1 10", .error = "id 1"},
            {.from = " 4 0\nEOF", .to = "EOF", .error = "bad number EOF"},
            {.from = " 4 0\nEOF\n", .to = "", .error = "ends early"},
            {.from = matrix.c_str(), .to = "", .error = "needs DIMENSION"},
            {.from = demands.c_str(), .to = "", .error = "needs DIMENSION"},
            {.from = "NODE_WEIGHT_SECTION", .to = "X_SECTION", .error = "needs DIMENSION"},
            {.from = "CAPACITY : 100", .to = "", .error = "needs DIMENSION"},
            {.from = "CAPACITY : 100",
             .to = "CAPACITY : 100 50",
             .error = "malformed line: CAPACITY"},
            {.from = "CAPACITY : 100", .to = "CAPACITY : -1", .error = "malformed line: CAPACITY"},
            {.from = "CAPACITY : 100",
             .to = "CAPACITY : 100\nCAPACITY : 5",
             .error = "second CAPACITY"},
            {.from = "NODE_WEIGHT_SECTION",
             .to = twice.c_str(),
             .error = "second EDGE_WEIGHT_SECTION"},
            {.from = " 0 0 0 0\n",
             .to = " 0 0 0 0\nNODE_WEIGHT_SECTION\n 1 1 1 1\n",
             .error = "second NODE_WEIGHT_SECTION"},
            {.from = "EOF", .to = demands.c_str(), .error = "second DEMAND_SECTION"},
            {.from = "20  8  6  0", .to = "20  8  6  0 x", .error = "malformed line: x"},
            {.from = "20  8  6  0", .to = "20  8  6  0 nan\n 7", .error = "malformed line: nan"},
            {.from = " 0 0 0 0\n", .to = " 0 0 0 0 oops 5\n", .error = "malformed line: oops 5"},
            {.from = " 4 0\nEOF", .to = " 4 0 x\n 5 6\nEOF", .error = "malformed line: x"},
            {.from = "10  0  3  8", .to = "10  0  :3  8", .error = "bad number :3"},
            {.from = "EDGE_WEIGHT_SECTION",
             .to = "EDGE_WEIGHT_SECTION 99",
             .error = "malformed line: EDGE_WEIGHT_SECTION 99"},
            {.from = "EDGE_WEIGHT_SECTION", .to = "EDGE_WEIGHT_SECTION_2", .error = "needs"},
            {.from = " 20  8  6  0\nNODE_WEIGHT_SECTION\n  0 0 0 0",
             .to = " 20 1.7e308 6 0\nNODE_WEIGHT_SECTION\n 0 1.7e308 0 0",
             .error = "outside double's range"},
            {.from = "10  0  3  8", .to = "10  0  +-3  8", .error = "bad number +-3"},
            {.from = "10  0  3  8", .to = "10  0  +  8", .error = "bad number +"},
            {.from = "10  0  3  8", .to = "10  0  1e-400  8", .error = "bad number 1e-400"},
            {.from = "DIMENSION : 4", .to = "", .error = "before DIMENSION"},
            {.from = "DIMENSION : 4", .to = "DIMENSION : 0", .error = "malformed line: DIMENSION"},
            {.from = "DIMENSION : 4",
             .to = "DIMENSION : 2000000000",
             .error = "malformed line: DIMENSION"},
            {.from = "DIMENSION : 4",
             .to = "DIMENSION : 4\nDIMENSION : 5",
             .error = "second DIMENSION"},
            {.from = "DIMENSION : 4",
             .to = "DIMENSION : 5",
             .error = "bad number NODE_WEIGHT_SECTION"},
        },
        [](const std::string& path) { io::load_sppcc(path); });
}

TEST_CASE("load_sppcc: sections that are not read are skipped") {
    auto inst = io::load_sppcc(write_temp(
        "bgspprc_skip.sppcc", fixture_with("tiny.sppcc", "EOF", "X_SECTION\n 1 2\n 3\nEOF\n 4")));
    CHECK(inst.arc_from.size() == 12);
    inst = io::load_sppcc(write_temp(
        "bgspprc_skip.sppcc",
        fixture_with("tiny.sppcc", "CAPACITY : 100", "CAPACITY_OLD : 7\nCAPACITY : 100")));
    CHECK(inst.cap_ub[0] == 100);
    inst = io::load_sppcc(write_temp("bgspprc_noname.sppcc",
                                     fixture_with("tiny.sppcc", "NAME : tiny_sppcc", "NAME:")));
    CHECK(inst.name.empty());
}

TEST_CASE("loaders: a leading + is read") {
    auto inst = io::load_sppcc(
        write_temp("bgspprc_plus.sppcc", fixture_with("tiny.sppcc", "10  0  3  8", "10 0 +4.5 8")));
    CHECK(std::ranges::contains(inst.arc_cost, 4.5));
    inst = io::load_rcspp_graph(
        write_temp("bgspprc_plus.graph", fixture_with("tiny.graph", "n 3 3 1 2", "n +3 +3 +1 +2")));
    CHECK(inst.ng_neighbors[3] == std::vector<int>{3, 1, 2});
}

TEST_CASE("load_roberti_vrp: malformed data throws") {
    check_bad_edits(
        "tiny.vrp",
        {
            {.from = " 2 3 0\n", .to = " 2 oops 0\n", .error = "malformed line: 2 oops 0"},
            {.from = " 2 3 0\n", .to = " 2 inf 0\n", .error = "malformed line: 2 inf 0"},
            {.from = " 2 3 0\n", .to = " 2 3\n", .error = "malformed line: 2 3"},
            {.from = " 2 3 0\n", .to = " 2 3 0 4\n", .error = "malformed line: 2 3 0 4"},
            {.from = " 2 3 0\n", .to = " 5 3 0\n", .error = "malformed line: 5 3 0"},
            {.from = " 2 3 0\n", .to = " 0 3 0\n", .error = "malformed line: 0 3 0"},
            {.from = " 2 3 0\n", .to = " 1 3 0\n", .error = "malformed line: 1 3 0"},
            {.from = " 2 3 0\n", .to = "", .error = "NODE_COORD_SECTION lists 3 of 4 ids"},
            {.from = " 2 3 0\n",
             .to = "oops 3 0\n",
             .error = "NODE_COORD_SECTION lists 1 of 4 ids"},
            {.from = " 2 10\n", .to = " 2 10 5\n", .error = "malformed line: 2 10 5"},
            {.from = " 2 10\n", .to = "", .error = "DEMAND_SECTION lists 3 of 4 ids"},
            {.from = " 4 0\n", .to = "", .error = "PROFIT_SECTION lists 3 of 4 ids"},
            {.from = " 4 0\n", .to = " 4 x\n", .error = "malformed line: 4 x"},
            {.from = "PROFIT_SECTION",
             .to = "X_SECTION",
             .error = "PROFIT_SECTION lists 0 of 4 ids"},
            {.from = "DEPOT_SECTION\n 1", .to = "DEPOT_SECTION\n 5", .error = "malformed line: 5"},
            {.from = "DEPOT_SECTION\n 1",
             .to = "DEPOT_SECTION\n 1\n 2",
             .error = "malformed line: 2"},
            {.from = "DEPOT_SECTION\n 1", .to = "DEPOT_SECTION", .error = "needs DIMENSION"},
            {.from = "DEPOT_SECTION\n 1", .to = "DEPOT_SECTION\n x", .error = "needs DIMENSION"},
            {.from = "CAPACITY : 100", .to = "", .error = "needs DIMENSION"},
            {.from = "CAPACITY : 100",
             .to = "CAPACITY : 100 50",
             .error = "malformed line: CAPACITY"},
            {.from = "CAPACITY : 100",
             .to = "CAPACITY : 100\nCAPACITY : 5",
             .error = "second CAPACITY"},
            {.from = "CAPACITY : 100", .to = "CAPACITY : 100\n 50 60", .error = "line: 50 60"},
            {.from = "DEPOT_SECTION\n",
             .to = "DEPOT_SECTION 1\n",
             .error = "malformed line: DEPOT_SECTION 1"},
            {.from = " 2 3 0\n", .to = " 2 1e200 0\n", .error = "outside double's range"},
            {.from = "NAME : tiny_vrp", .to = "NAME : tiny_vrp\n 1", .error = "malformed line: 1"},
            {.from = "DIMENSION : 4", .to = "DIMENSION : 4\n 1", .error = "malformed line: 1"},
            {.from = " -1\n", .to = " -1\n 2\n", .error = "malformed line: 2"},
            {.from = " 4 0\n", .to = " 4 0\nNAME : a\n 5 0\n", .error = "malformed line: 5 0"},
            {.from = "DIMENSION : 4", .to = "", .error = "malformed line: 1 0 0"},
            {.from = "DIMENSION : 4", .to = "DIMENSION : -4", .error = "malformed line: DIMENSION"},
            {.from = "DIMENSION : 4", .to = "DIMENSION : 5", .error = "lists 4 of 5 ids"},
        },
        [](const std::string& path) { io::load_roberti_vrp(path); });
}

TEST_CASE("load_roberti_vrp: a section that is not read ends the one before it") {
    auto inst = io::load_roberti_vrp(write_temp(
        "bgspprc_tw.vrp", fixture_with("tiny.vrp", "DEPOT_SECTION",
                                       "TIME_WINDOW_SECTION\n 1 7\n 2 7\nDEPOT_SECTION")));
    bool found = false;
    for (size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_from[a] == 0 && inst.arc_to[a] == 1) {
            found = true;
            CHECK(inst.arc_cost[a] == approx(3.0));  // profit 0, not 7
        }
    }
    CHECK(found);
}

TEST_CASE("load_rcspp_graph: malformed records throw") {
    check_bad_edits(
        "tiny.graph",
        {
            {.from = "n 3 3 1 2", .to = "n 9 3 1 2", .error = "malformed line: n 9"},
            {.from = "n 3 3 1 2", .to = "n -1 3 1 2", .error = "malformed line: n -1"},
            {.from = "n 3 3 1 2", .to = "n 3 3 5 2", .error = "malformed line: n 3 3 5 2"},
            {.from = "n 3 3 1 2", .to = "n 3 3 x 2", .error = "malformed line: n 3 3 x 2"},
            {.from = "n 3 3 1 2", .to = "n 3: 3 1 2", .error = "malformed line: n 3:"},
            {.from = "n 3 3 1 2", .to = "n 3 3 1 1", .error = "malformed line: n 3 3 1 1"},
            {.from = "n 3 3 1 2", .to = "n 2 3 1 2", .error = "two n lines for vertex 2"},
            {.from = "n 3 3 1 2", .to = "n", .error = "malformed line: n"},
            {.from = "n 3 3 1 2", .to = "x 3 3 1 2", .error = "malformed line: x"},
            {.from = "n 3 3 1 2", .to = "n3 3 1 2", .error = "malformed line: n3"},
            {.from = "v 1 0 20 0 100", .to = "v 1 0 inf 0 100", .error = "malformed line: v 1"},
            {.from = "v 1 0 20 0 100", .to = "v 1 0 20 0 100 7", .error = "malformed line: v 1"},
            {.from = "v 1 0 20 0 100", .to = "v 2 0 20 0 100", .error = "two v lines for vertex 2"},
            {.from = "v 1 0 20 0 100\n", .to = "", .error = "4 v lines"},
            {.from = "e 1 0 2 3 4\n", .to = "", .error = "6 e lines"},
            {.from = "e 1 0 2 3 4", .to = "e 0 0 2 3 4", .error = "two e lines with id 0"},
            {.from = "e 1 0 2 3 4", .to = "e 7 0 2 3 4", .error = "malformed line: e 7"},
            {.from = "e 1 0 2 3 4", .to = "e -1 0 2 3 4", .error = "malformed line: e -1"},
            {.from = "p tiny 5 7 2", .to = "p tiny 5 7 -2", .error = "malformed line: p"},
            {.from = "p tiny 5 7 2",
             .to = "p tiny 5 7 2\np tiny 5 7 2",
             .error = "malformed line: p"},
            {.from = "p tiny 5 7 2", .to = "p tiny 2000000000 7 2", .error = "5 v lines"},
            {.from = "p tiny 5 7 2", .to = "", .error = "malformed line: v 0"},
        },
        [](const std::string& path) { io::load_rcspp_graph(path); });
    CHECK_THROWS_MATCHES(io::load_rcspp_graph(write_temp("bgspprc_empty.graph", "c nothing\n")),
                         std::runtime_error, Catch::Matchers::Message("graph: no p line"));
}

TEST_CASE("load_rcspp_graph: demands do not depend on the record order") {
    auto inst = io::load_rcspp_graph(write_temp("bgspprc_order.graph",
                                                "p order 2 1 1\n"
                                                "e 0 0 1 3 1\n"
                                                "v 0 0 20 0 100\n"
                                                "v 1 0 20 7 100\n"));
    REQUIRE(inst.arc_demand.size() == 1);
    CHECK(inst.arc_demand[0] == 7.0);
}

// A complete digraph on n vertices, no n lines, of the given ng size.
static std::string complete_graph(int n, int ng_size) {
    std::string v_lines;
    std::string e_lines;
    int m = 0;
    for (int i = 0; i < n; ++i) {
        v_lines += "v " + std::to_string(i) + " 0 100 1 100\n";
        for (int j = 0; j < n; ++j) {
            if (i != j) {
                e_lines += "e " + std::to_string(m++) + " " + std::to_string(i) + " " +
                           std::to_string(j) + " 1 1\n";
            }
        }
    }
    return "p complete " + std::to_string(n) + " " + std::to_string(m) + " " +
           std::to_string(ng_size) + "\n" + v_lines + e_lines;
}

TEST_CASE("load_rcspp_graph: ng sets default to the file's size, and then to 8") {
    auto inst = io::load_rcspp_graph(write_temp("bgspprc_ng0.graph", complete_graph(12, 0)));
    CHECK(inst.ng_size == 0);
    CHECK(inst.ng_neighbors[1].size() == 8);
    inst = io::load_rcspp_graph(write_temp("bgspprc_ng5.graph", complete_graph(12, 5)));
    CHECK(inst.ng_neighbors[1].size() == 5);
    // n lines without neighbors are no sets.
    inst = io::load_rcspp_graph(write_temp("bgspprc_ngn.graph", complete_graph(12, 0) + "n 1\n"));
    CHECK(inst.ng_neighbors[1].size() == 8);
}

TEST_CASE("compute_ng_neighbors: at most the entries a state holds") {
    auto inst = io::load_rcspp_graph(write_temp("bgspprc_ng40.graph", complete_graph(45, 40)));
    for (int v = 0; v < inst.n_vertices - 1; ++v) {
        CHECK(inst.ng_neighbors[v].size() == kMaxNgNeighbors);
    }
    // The sets are the ones the solver relaxes: every entry has its bit.
    const auto pv = inst.problem_view();
    const NgPathData ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, inst.ng_neighbors);
    for (const int w : inst.ng_neighbors[1]) {
        CHECK(ng.bit_map[static_cast<size_t>(pv.n_vertices) + w] >= 0);
    }
    io::compute_ng_neighbors(inst, 31);
    const auto sets = inst.ng_neighbors;
    io::compute_ng_neighbors(inst, 44);
    CHECK(inst.ng_neighbors == sets);
    // A global ng set keeps every entry, so the CLI asks for more (#310).
    io::compute_ng_neighbors(inst, 40, false, inst.n_vertices);
    for (int v = 1; v < inst.n_vertices - 1; ++v) {
        CHECK(inst.ng_neighbors[v].size() == 40);
        CHECK(std::ranges::equal(sets[v], inst.ng_neighbors[v] | std::views::take(31)));
    }
}

TEST_CASE("compute_ng_neighbors: distance without distances throws") {
    auto inst = io::load_rcspp_graph(fixture("tiny.graph"));
    const auto sets = inst.ng_neighbors;
    CHECK_THROWS_AS(io::compute_ng_neighbors(inst, 3, true), std::invalid_argument);
    CHECK(inst.ng_neighbors == sets);
}

TEST_CASE("compute_ng_neighbors: on sppcc instance with k=2") {
    auto inst = io::load_sppcc(fixture("tiny.sppcc"));
    io::compute_ng_neighbors(inst, 2);

    // Each vertex should have itself + 1 neighbor = 2 entries
    CHECK(inst.ng_neighbors.size() == 5);
    for (int v = 0; v < 4; ++v) {
        CHECK(inst.ng_neighbors[v].size() == 2);
        CHECK(inst.ng_neighbors[v][0] == v);  // self is first
    }
    // Source (depot, vertex 0) must not appear as an ng-candidate of any
    // customer (it's the start/end, never an intermediate-revisit target).
    for (int v = 1; v < 4; ++v) {
        for (int w : inst.ng_neighbors[v]) {
            CHECK(w != inst.source);
        }
    }
    // Sink is terminal — its ng-set is {sink} only.
    REQUIRE(inst.ng_neighbors[4].size() == 1);
    CHECK(inst.ng_neighbors[4][0] == 4);
}

// ── Solve-through-parser tests ──

TEST_CASE("Solve through parser: tiny.sppcc") {
    auto inst = io::load_sppcc(fixture("tiny.sppcc"));
    auto pv = inst.problem_view();

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    // 0→2→4(sink): dist[0][2] + dist[2][0] = 5 + 5 = 10
    CHECK(paths[0].reduced_cost == approx(10.0));
}

TEST_CASE("Solve through parser: tiny.vrp") {
    auto inst = io::load_roberti_vrp(fixture("tiny.vrp"));
    auto pv = inst.problem_view();

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    // 0→1→4(sink): dist((0,0),(3,0)) + dist((3,0),(0,0)) = 3 + 3 = 6
    CHECK(paths[0].reduced_cost == approx(6.0));
}

TEST_CASE("Solve through parser: tiny.graph (optimal cost=9)") {
    auto inst = io::load_rcspp_graph(fixture("tiny.graph"));
    auto pv = inst.problem_view();

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(9.0));
    CHECK(paths[0].vertices.size() == 4);
    CHECK(paths[0].vertices[0] == 0);
    CHECK(paths[0].vertices[1] == 2);
    CHECK(paths[0].vertices[2] == 3);
    CHECK(paths[0].vertices[3] == 4);
}

TEST_CASE("Solve through parser: tiny.graph with ng-path") {
    auto inst = io::load_rcspp_graph(fixture("tiny.graph"));
    auto pv = inst.problem_view();

    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, inst.ng_neighbors);
    using NgPack = ResourcePack<NgPathResource>;

    Solver<NgPack> solver(pv, make_resource_pack(std::move(ng)),
                          {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(9.0));
}

TEST_CASE("Solve through parser: tiny.sppcc with computed ng-path (k=2)") {
    // End-to-end test: load .sppcc → compute_ng_neighbors (skip-source policy
    // + sink ng-set = {sink}) → NgPathResource → solve. Verifies the new
    // ng-set construction policy doesn't break solver correctness.
    auto inst = io::load_sppcc(fixture("tiny.sppcc"));
    io::compute_ng_neighbors(inst, /*k=*/2);
    auto pv = inst.problem_view();

    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, inst.ng_neighbors);
    using NgPack = ResourcePack<NgPathResource>;

    Solver<NgPack> solver(pv, make_resource_pack(std::move(ng)),
                          {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    // 0→2→4(sink): dist[0][2] + dist[2][0] = 5 + 5 = 10 (same as no-ng case)
    CHECK(paths[0].reduced_cost == approx(10.0));
}

// ── sppg ──

static std::expected<io::Instance, std::string> read_sppg_text(const std::string& text) {
    std::istringstream in(text);
    return io::read_sppg(in);
}

TEST_CASE("read_sppg: the format's two-arc example") {
    auto inst = read_sppg_text(
        "c two-arc example\n"
        "p sppg 1 3 2 2 1\n"
        "t 0 2\n"
        "k d n\n"
        "w 0 0 0 0 10\n"
        "w 2 0 100 0 10\n"
        "a 0 1 1.5 3 1\n"
        "a 1 2 -0.25 4 2");  // no final newline
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();
    CHECK(pv.n_vertices == 3);
    CHECK(pv.n_arcs == 2);
    CHECK(pv.n_resources == 2);
    CHECK(pv.n_main_resources == 1);
    CHECK(pv.source == 0);
    CHECK(pv.sink == 2);
    REQUIRE(pv.resource_nondisposable != nullptr);
    CHECK_FALSE(pv.resource_nondisposable[0]);
    CHECK(pv.resource_nondisposable[1]);
    CHECK(pv.arc_base_cost[1] == -0.25);
    CHECK(pv.arc_resource[1][1] == 2.0);
    CHECK(pv.vertex_ub[0][2] == 100.0);
    // Vertex 1 has no w line: [-inf, +inf].
    CHECK(pv.vertex_lb[0][1] == -std::numeric_limits<double>::infinity());
    CHECK(pv.vertex_ub[1][1] == std::numeric_limits<double>::infinity());
}

TEST_CASE("read_sppg: CRLF, tabs, domain and layers read") {
    auto inst = read_sppg_text(
        "p sppg 1 2 1 1 1\r\n"
        "domain time_indexed\r\n"
        "layers\r\n"
        "t\t0 1\r\n"
        "\r\n"
        "l 0 -1\r\n"
        "a 0 1 inf -inf\r\n"
        "l 1 3\r\n");
    REQUIRE(inst.has_value());
    CHECK(inst->arc_cost[0] == std::numeric_limits<double>::infinity());
    CHECK(inst->res_nondisposable == nullptr);
}

TEST_CASE("read_sppg: errors carry their line") {
    // {text, error}
    const std::pair<const char*, const char*> cases[] = {
        {"", "line 0: no p line"},
        {"t 0 1\n", "line 1: expected the p line first"},
        {"p sppg 2 1 0 0 0\n", "line 1: unsupported sppg version 2"},
        {"p sppg 1 -1 0 0 0\n", "line 1: counts must be non-negative integers"},
        {"p sppg 1 2 0 0 0\n", "line 0: no t line"},
        {"p sppg 1 2 0 0 0\nt 0 2\n", "line 2: source or sink out of range"},
        {"p sppg 1 2 1 0 0\nt 0 1\na 0 1 1\nk\n", "line 4: header line k after the body"},
        {"p sppg 1 2 1 1 0\nt 0 1\na 0 1 nan 1\n", "line 3: bad number"},
        {"p sppg 1 2 1 1 0\nt 0 1\na 0 1 +1 1\n", "line 3: bad number"},
        {"p sppg 1 2 1 1 0\nt 0 1\na 0 1 1\n",
         "line 3: expected a <from> <to> <cost> and a "
         "consumption per resource"},
        {"p sppg 1 2 2 0 0\nt 0 1\na 0 1 1\n", "line 0: fewer a lines than n_arcs"},
        {"p sppg 1 2 0 0 0\nt 0 1\na 0 1 1\n", "line 3: more a lines than n_arcs"},
        {"p sppg 1 2 0 1 0\nt 0 1\nw 1 0 1\nw 1 0 1\n", "line 4: second w line for one vertex"},
        {"p sppg 1 2 0 1 0\nt 0 1\nk x\n", "line 3: kind must be d or n"},
        {"p sppg 1 2 0 0 0\nt 0 1\nl 0 0\n", "line 3: l line without a layers line"},
        {"p sppg 1 2 0 0 0\nlayers\nt 0 1\nl 0 0\n",
         "line 0: layers given but not one l line per vertex"},
        {"p sppg 1 2 0 0 0\nt 0 1\nn 0 1\n", "line 3: unknown tag n"},
        {"p sppg 1 2 0 0 0\nw 0\n", "line 2: missing t line before the body"},
    };
    for (const auto& [text, error] : cases) {
        CAPTURE(text);
        auto inst = read_sppg_text(text);
        REQUIRE_FALSE(inst.has_value());
        CHECK(inst.error() == error);
    }
}

// The text, and then a read error in place of the end.
class FailingBuf : public std::streambuf {
public:
    explicit FailingBuf(std::string text) : text_(std::move(text)) {
        setg(text_.data(), text_.data(), text_.data() + text_.size());
    }

protected:
    int_type underflow() override { throw std::runtime_error("read error"); }

private:
    std::string text_;
};

// Cut after the a lines the counts match, and vertex 2's window is lost (#180).
TEST_CASE("read_sppg: a read error is not the end of the file") {
    const std::pair<std::string, const char*> cases[] = {
        {"", "read error after line 0"},
        {"p sppg 1 3 2 1 1\nt 0 2\na 0 1 1 1\na 1 2 1 1\n", "read error after line 4"},
        {"p sppg 1 3 2 1 1\nt 0 2\na 0 1 1 1\na 1 2 1 1\nw 2 0 1", "read error after line 4"},
        {"p sppg 1 3 2 1 1\nt 0 2\na 0 1 1 1\n", "read error after line 3"},
    };
    for (const auto& [text, error] : cases) {
        CAPTURE(text);
        FailingBuf buf(text);
        std::istream in(&buf);
        auto inst = io::read_sppg(in);
        REQUIRE_FALSE(inst.has_value());
        CHECK(inst.error() == error);
    }
}

TEST_CASE("the loaders report a read error") {
    // Opens, and cannot be read.
    const std::string dir = std::filesystem::temp_directory_path().string();
    CHECK_THROWS_MATCHES(io::load_sppcc(dir), std::runtime_error,
                         Catch::Matchers::Message("sppcc: read error"));
    CHECK_THROWS_MATCHES(io::load_roberti_vrp(dir), std::runtime_error,
                         Catch::Matchers::Message("vrp: read error"));
    CHECK_THROWS_MATCHES(io::load_rcspp_graph(dir), std::runtime_error,
                         Catch::Matchers::Message("graph: read error"));
    auto inst = io::load_sppg(dir);
    REQUIRE_FALSE(inst.has_value());
    CHECK(inst.error() == "read error after line 0");
}

// A text, read in pieces, with an EIO once, at the byte fail_at if there is
// one. Reading on after it would find the rest.
struct FakeFile {
    std::string text;
    std::size_t fail_at = std::string::npos;
    std::size_t pos = 0;

    long read(char* buf, std::size_t n) {
        if (pos == fail_at) {
            fail_at = std::string::npos;
            errno = EIO;
            return -1;
        }
        n = std::min({n, text.size() - pos, std::size_t{1000}});
        if (pos < fail_at) {
            n = std::min(n, fail_at - pos);
        }
        std::copy_n(text.data() + pos, n, buf);
        pos += n;
        return static_cast<long>(n);
    }

    // A stdio stream of it, which is not to outlive it.
    io::detail::UniqueFile open() {
#ifdef __APPLE__
        return io::detail::UniqueFile(::funopen(
            this,
            [](void* self, char* buf, int n) {
                return static_cast<int>(
                    static_cast<FakeFile*>(self)->read(buf, static_cast<std::size_t>(n)));
            },
            nullptr, nullptr, nullptr));
#else
        return io::detail::UniqueFile(
            ::fopencookie(this, "r",
                          {.read = [](void* self, char* buf, std::size_t n) -> ssize_t {
                               return static_cast<FakeFile*>(self)->read(buf, n);
                           },
                           .write = nullptr,
                           .seek = nullptr,
                           .close = nullptr}));
#endif
    }
};

// A fixture with an error before each byte up to `end`. Were an error the end
// of the file or passed over, many of these would load.
template <typename Read>
static void check_cuts(const std::string& text, std::size_t end, const char* kind, Read read) {
    for (std::size_t cut = 0; cut <= end; ++cut) {
        CAPTURE(cut);
        FakeFile fake{.text = text, .fail_at = cut};
        io::detail::InputFile file(fake.open(), kind);
        const std::string error = std::string(kind) + ": read error";
        CHECK_THROWS_MATCHES(read(file), std::runtime_error, Catch::Matchers::Message(error));
    }
}

TEST_CASE("a read error part-way through a file is its error") {
    // Nothing after the EOF line is read.
    std::string text = fixture_text("tiny.sppcc");
    REQUIRE(text.contains("EOF"));
    check_cuts(text, text.find("EOF") + 3, "sppcc",
               [](io::detail::InputFile& file) { io::read_sppcc(file); });
    text = fixture_text("tiny.vrp");
    REQUIRE(text.contains("EOF"));
    check_cuts(text, text.find("EOF") + 3, "vrp",
               [](io::detail::InputFile& file) { io::read_roberti_vrp(file); });
    text = fixture_text("tiny.graph");
    check_cuts(text, text.size(), "graph",
               [](io::detail::InputFile& file) { io::read_rcspp_graph(file); });

    text = fixture_text("tiny.sppg");
    for (std::size_t cut = 0; cut <= text.size(); ++cut) {
        CAPTURE(cut);
        FakeFile fake{.text = text, .fail_at = cut};
        io::detail::FileBuf buf(fake.open(), "sppg");
        std::istream in(&buf);
        const auto inst = io::read_sppg(in);
        REQUIRE_FALSE(inst.has_value());
        CHECK(inst.error() == "read error after line " +
                                  std::to_string(std::ranges::count(text.substr(0, cut), '\n')));
    }
}

// A pipe whose writer stays open would block it.
TEST_CASE("InputFile: a line is served without reading on") {
    FakeFile fake{.text = std::string(999, 'x') + '\n' + std::string(50000, 'y')};
    io::detail::InputFile file(fake.open(), "x");
    std::string line;
    CHECK(static_cast<bool>(std::getline(file, line)));
    CHECK(line.size() == 999);
    CHECK(fake.pos == 1000);
}

// Sizes around a chunk's, 16 KiB.
TEST_CASE("InputFile: the whole text, or its read error") {
    for (const std::size_t size : {1, 999, 1000, 16383, 16384, 16385, 32768, 50000}) {
        CAPTURE(size);
        for (const bool fails : {false, true}) {
            CAPTURE(fails);
            FakeFile fake{.text = std::string(size, '\xff')};
            fake.fail_at = fails ? size : std::string::npos;
            io::detail::InputFile file(fake.open(), "x");
            std::string line;
            if (fails) {
                CHECK_THROWS_MATCHES(std::getline(file, line), std::runtime_error,
                                     Catch::Matchers::Message("x: read error"));
            } else {
                CHECK(static_cast<bool>(std::getline(file, line)));
                CHECK(file.eof());
                CHECK(line == fake.text);
            }
        }
    }
}

// The counts here are small enough to allocate, should the reader do so: the
// large ones are in test_cli.sh, under a memory limit (#179).
TEST_CASE("read_sppg: counts the lines do not bear out are refused") {
    const std::string p_line =
        "line 2: more vertices or resources than the w, a and l lines bear out";
    // {text after a comment line, error}
    const std::pair<const char*, std::string> cases[] = {
        {"p sppg 1 2000000 0 1 1\nt 0 1\n", p_line},
        {"p sppg 1 2000000 0 1 1\nt 0 1\nw 1999999 0 1\n", p_line},
        {"p sppg 1 2000000 1 1 1\nt 0 1\na 0 1999999 1 1\n", p_line},
        {"p sppg 1 2000000 0 0 0\nt 0 1\n", p_line},
        {"p sppg 1 600000 0 2 1\nt 0 1\n", p_line},
        {"p sppg 1 1 0 1100000 0\nt 0 0\n", p_line},
        {"p sppg 1 2 2000000 1 1\nt 0 1\na 0 1 1 1\n", "line 0: fewer a lines than n_arcs"},
        {"p sppg 1 2000000 0 1 1\nlayers\nt 0 1\nl 1999999 0\n",
         "line 0: layers given but not one l line per vertex"},
    };
    for (const auto& [text, error] : cases) {
        CAPTURE(text);
        auto inst = read_sppg_text("c\n" + std::string(text));
        REQUIRE_FALSE(inst.has_value());
        CHECK(inst.error() == error);
    }
}

TEST_CASE("read_sppg: vertices no line names have unbounded windows") {
    const double inf = std::numeric_limits<double>::infinity();
    auto inst = read_sppg_text("p sppg 1 100000 1 2 1\nt 0 1\nw 99999 1 2 3 4\na 0 1 1 1 1\n");
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();
    CHECK(pv.vertex_lb[0][99999] == 1.0);
    CHECK(pv.vertex_ub[0][99999] == 2.0);
    CHECK(pv.vertex_lb[1][99999] == 3.0);
    CHECK(pv.vertex_ub[1][99999] == 4.0);
    CHECK(pv.vertex_lb[1][99998] == -inf);
    CHECK(pv.vertex_ub[0][99998] == inf);
}

TEST_CASE("read_sppg: windows past the cap load when the lines bear them out") {
    // 3300 vertices with 1000 resources: 1100 in w lines, 2200 arc ends. Not
    // counting the w lines, or one end of each arc, is 1.1M windows over.
    std::string text = "p sppg 1 3300 1100 1000 1\nt 0 3299\n";
    for (int v = 0; v < 1100; ++v) {
        text += "w " + std::to_string(v);
        for (int r = 0; r < 1000; ++r) {
            text += " 0 1";
        }
        text += '\n';
    }
    for (int a = 0; a < 1100; ++a) {
        text += "a " + std::to_string(1100 + a) + ' ' + std::to_string(2200 + a) + " 1";
        for (int r = 0; r < 1000; ++r) {
            text += " 2";
        }
        text += '\n';
    }
    auto inst = read_sppg_text(text);
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();
    CHECK(pv.n_resources == 1000);
    CHECK(pv.vertex_ub[999][1099] == 1.0);
    CHECK(pv.vertex_ub[999][1100] == std::numeric_limits<double>::infinity());
    CHECK(pv.arc_resource[999][1099] == 2.0);
}

TEST_CASE("read_sppg: l lines bear out one window each") {
    constexpr int kVertices = 1'100'000;
    std::string body = "layers\nt 0 1\n";
    for (int v = 0; v < kVertices; ++v) {
        body += "l " + std::to_string(v) + " 0\n";
    }
    const std::string p = "p sppg 1 " + std::to_string(kVertices) + " 0 ";
    CHECK(read_sppg_text(p + "1 1\n" + body).has_value());
    CHECK_FALSE(read_sppg_text(p + "20 1\n" + body).has_value());
}

TEST_CASE("write_sppg writes the w lines read_sppg needs to take the file back") {
    constexpr std::size_t kVertices = 1'100'000;
    const double inf = std::numeric_limits<double>::infinity();
    io::Instance inst;
    inst.general_resources = true;
    inst.n_vertices = static_cast<int>(kVertices);
    inst.sink = 1;
    inst.n_main_resources = 1;
    inst.res_arc = {{}};
    inst.res_lb = {std::vector<double>(kVertices, -inf)};
    inst.res_ub = {std::vector<double>(kVertices, inf)};
    inst.res_ub[0][7] = 3.0;

    std::ostringstream out;
    io::write_sppg(out, inst.problem_view());
    auto back = read_sppg_text(out.str());
    REQUIRE(back.has_value());
    CHECK(back->n_vertices == inst.n_vertices);
    CHECK(back->res_ub[0] == inst.res_ub[0]);
    CHECK(back->res_lb[0] == inst.res_lb[0]);
}

TEST_CASE("write_sppg then read_sppg gives back the same bits") {
    const double inf = std::numeric_limits<double>::infinity();
    io::Instance inst;
    inst.general_resources = true;
    inst.n_vertices = 3;
    inst.source = 0;
    inst.sink = 2;
    inst.n_main_resources = 1;
    inst.arc_from = {0, 1};
    inst.arc_to = {1, 2};
    inst.arc_cost = {0.1, -0.0};
    inst.res_arc = {{1.0 / 3.0, 1e-300}, {-0.0, 2.5}};
    inst.res_lb = {{0, -inf, 0}, {0, -inf, -1}};
    inst.res_ub = {{10, inf, 1e17}, {4, inf, inf}};
    inst.res_nondisposable = std::make_unique<bool[]>(2);
    inst.res_nondisposable[1] = true;

    std::ostringstream out;
    io::write_sppg(out, inst.problem_view());
    CHECK(!out.str().contains("w 1 "));  // unbounded vertex: no w line
    auto back = read_sppg_text(out.str());
    REQUIRE(back.has_value());

    auto bits = [](double x) { return std::bit_cast<std::uint64_t>(x); };
    auto a = inst.problem_view();
    auto b = back->problem_view();
    REQUIRE(b.n_arcs == a.n_arcs);
    REQUIRE(b.n_resources == a.n_resources);
    CHECK(b.n_main_resources == a.n_main_resources);
    CHECK(b.resource_nondisposable[1]);
    CHECK_FALSE(b.resource_nondisposable[0]);
    for (int e = 0; e < a.n_arcs; ++e) {
        CHECK(bits(b.arc_base_cost[e]) == bits(a.arc_base_cost[e]));
        for (int r = 0; r < a.n_resources; ++r) {
            CHECK(bits(b.arc_resource[r][e]) == bits(a.arc_resource[r][e]));
        }
    }
    for (int v = 0; v < a.n_vertices; ++v) {
        for (int r = 0; r < a.n_resources; ++r) {
            CHECK(bits(b.vertex_lb[r][v]) == bits(a.vertex_lb[r][v]));
            CHECK(bits(b.vertex_ub[r][v]) == bits(a.vertex_ub[r][v]));
        }
    }
}

TEST_CASE("Solve through parser: tiny.sppg (optimal cost=9)") {
    auto inst = io::load_sppg(fixture("tiny.sppg"));
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(9.0));
    CHECK(paths[0].vertices == std::vector<int>{0, 2, 3, 4});
}

TEST_CASE("Solve through parser: tiny.graph written as sppg solves the same") {
    auto graph = io::load_rcspp_graph(fixture("tiny.graph"));
    std::ostringstream out;
    io::write_sppg(out, graph.problem_view());
    auto inst = read_sppg_text(out.str());
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();
    CHECK(pv.n_main_resources == 2);

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(9.0));
}

TEST_CASE("Solve through parser: tiny_side.sppg enforces its non-main resource") {
    auto inst = io::load_sppg(fixture("tiny_side.sppg"));
    REQUIRE(inst.has_value());
    auto pv = inst->problem_view();
    using SidePack = ResourcePack<SideResources>;

    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        Solver<SidePack> solver(pv, make_resource_pack(SideResources(pv, 1, 1)),
                                {.bidirectional = bidir, .theta = 1e9});
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();

        // 0->2->3->4 (cost 9) spends 6 of a budget of 4; 0->2->4 is next.
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == approx(10.0));
        CHECK(paths[0].vertices == std::vector<int>{0, 2, 4});
    }
}
