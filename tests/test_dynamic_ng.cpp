// Growing ng sets (#310): the cycle helpers, and solve_dynamic_ng against a
// brute-force elementary optimum on small digraphs whose ng optimum laps a
// cycle.
#include "approx.h"

#include <algorithm>
#include <bgspprc/dynamic_ng.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/solver.h>
#include <bgspprc/types.h>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <new>
#include <random>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

using Sets = std::vector<std::vector<int>>;

/// The cycles for_each_ng_cycle reports, as (v, inner) pairs.
std::vector<std::pair<int, std::vector<int>>> cycles_of(const std::vector<int>& walk) {
    std::vector<std::pair<int, std::vector<int>>> out;
    for_each_ng_cycle(walk, [&](int v, std::span<const int> inner) {
        out.emplace_back(v, std::vector<int>(inner.begin(), inner.end()));
    });
    return out;
}

/// A digraph with one main resource (time, every window [0, horizon]) and
/// the arrays a ProblemView borrows, all on the heap, so the view survives a
/// move of the graph (not a copy).
struct Graph {
    int n = 0;
    std::vector<int> from, to;
    std::vector<double> cost, time;
    std::vector<double> lb, ub;
    std::vector<const double*> arc_res, v_lb, v_ub;
    ProblemView pv;

    void add(int i, int j, double c, double t) {
        from.push_back(i);
        to.push_back(j);
        cost.push_back(c);
        time.push_back(t);
    }

    /// Fills the view; call once every arc is added.
    void finish(double horizon) {
        lb.assign(static_cast<std::size_t>(n), 0.0);
        ub.assign(static_cast<std::size_t>(n), horizon);
        arc_res = {time.data()};
        v_lb = {lb.data()};
        v_ub = {ub.data()};
        pv = ProblemView{};
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = 1;
    }
};

/// The cheapest elementary source-to-sink path within the windows, by DFS;
/// INF when there is none.
double brute_force_elementary(const Graph& g) {
    std::vector<std::vector<int>> out(static_cast<std::size_t>(g.n));
    for (int a = 0; a < static_cast<int>(g.from.size()); ++a) {
        out[static_cast<std::size_t>(g.from[a])].push_back(a);
    }
    std::vector<char> on_path(static_cast<std::size_t>(g.n), 0);
    double best = INF;
    const auto dfs = [&](auto& self, int v, double t, double c) -> void {
        if (v == g.n - 1) {
            best = std::min(best, c);
            return;
        }
        on_path[static_cast<std::size_t>(v)] = 1;
        for (const int a : out[static_cast<std::size_t>(v)]) {
            const int w = g.to[a];
            const double tw = std::max(t + g.time[a], g.lb[static_cast<std::size_t>(w)]);
            if (on_path[static_cast<std::size_t>(w)] != 0 || w == 0 ||
                tw > g.ub[static_cast<std::size_t>(w)]) {
                continue;
            }
            self(self, w, tw, c + g.cost[a]);
        }
        on_path[static_cast<std::size_t>(v)] = 0;
    };
    dfs(dfs, 0, 0.0, 0.0);
    return best;
}

/// A random digraph of 7 to 9 vertices: arcs between inner vertices mostly
/// pay, so cycles pay too, a few inner self-loops, and arcs off the source
/// and into the sink. Every arc takes 1 to 3 time units of a horizon of 12.
Graph random_graph(std::mt19937& rng) {
    Graph g;
    g.n = std::uniform_int_distribution<int>(7, 9)(rng);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    std::uniform_int_distribution<int> inner_cost(-10, 2);
    std::uniform_int_distribution<int> end_cost(-2, 5);
    std::uniform_int_distribution<int> dur(1, 3);
    const int sink = g.n - 1;
    // Two draws in one argument list come in the compiler's order, so GCC and
    // Clang would test different instances.
    const auto add = [&](int from, int to, auto& cost) {
        const int time = dur(rng);
        g.add(from, to, cost(rng), time);
    };
    for (int i = 1; i < sink; ++i) {
        if (unit(rng) < 0.6) {
            add(0, i, end_cost);
        }
        if (unit(rng) < 0.6) {
            add(i, sink, end_cost);
        }
        if (unit(rng) < 0.1) {
            add(i, i, inner_cost);
        }
        for (int j = 1; j < sink; ++j) {
            if (j != i && unit(rng) < 0.35) {
                add(i, j, inner_cost);
            }
        }
    }
    g.finish(12.0);
    return g;
}

/// Starting sets: empty, or each vertex with one random other vertex.
Sets random_sets(std::mt19937& rng, int n) {
    Sets sets(static_cast<std::size_t>(n));
    if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
        return sets;
    }
    std::uniform_int_distribution<int> pick(0, n - 1);
    for (int v = 0; v < n; ++v) {
        sets[static_cast<std::size_t>(v)] = {v, pick(rng)};
    }
    return sets;
}

template <typename R>
using DynPack = ResourcePack<R>;

/// solve_dynamic_ng from `sets` on the exact stage, no limits.
template <typename R>
DynamicNgResult<typename Solver<DynPack<R>>::Path> solve_dynamic(const Graph& g, Sets sets,
                                                                 bool bidir, double theta = 1e9,
                                                                 bool ng_reachability = false) {
    const ProblemView& pv = g.pv;
    Solver<DynPack<R>> s(
        pv, make_resource_pack(R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
        {.bidirectional = bidir, .theta = theta, .ng_reachability = ng_reachability});
    s.set_stage(Stage::Exact);
    auto res = solve_dynamic_ng(s, sets);
    CHECK(s.current_stage() == Stage::Exact);
    return res;
}

/// The fixture of tests/fixtures/cycle.sppg: 0 -> 1, the cycle 1 -> 2 -> 3
/// -> 1 at -10 an arc, and 1, 2, 3 -> 4, every arc 1 time unit of 10. The
/// elementary optimum 0 1 2 3 4 costs -20; with no ng sets the best path
/// laps the cycle twice more, -80.
Graph cycle_graph(int extra_vertices = 0) {
    Graph g;
    g.n = 5 + extra_vertices;
    const int sink = g.n - 1;
    g.add(0, 1, 0, 1);
    g.add(1, 2, -10, 1);
    g.add(2, 3, -10, 1);
    g.add(3, 1, -10, 1);
    g.add(1, sink, 0, 1);
    g.add(2, sink, 0, 1);
    g.add(3, sink, 0, 1);
    g.finish(10.0);
    return g;
}

}  // namespace

TEST_CASE("for_each_ng_cycle: each two visits of a vertex, none between") {
    using C = std::vector<std::pair<int, std::vector<int>>>;
    CHECK(cycles_of({0, 1, 2, 4}).empty());
    CHECK(cycles_of({0, 1, 2, 3, 1, 2, 4}) == C{{1, {2, 3}}, {2, {3, 1}}});
    // A loop's inner is empty.
    CHECK(cycles_of({0, 3, 3, 4}) == C{{3, {}}});
    // A vertex thrice gives two cycles, the second from the second visit.
    CHECK(cycles_of({0, 1, 2, 1, 3, 1, 4}) == C{{1, {2}}, {1, {3}}});
    // A tour's return to its first vertex closes no cycle.
    CHECK(cycles_of({0, 1, 2, 0}).empty());
    CHECK(cycles_of({0, 1, 2, 1, 0}) == C{{1, {2}}});
    CHECK(cycles_of({}).empty());
    CHECK(cycles_of({5}).empty());
}

TEST_CASE("is_elementary: no vertex twice but a tour's ends") {
    CHECK(is_elementary(std::vector<int>{0, 1, 2}));
    CHECK(is_elementary(std::vector<int>{0, 1, 0}));
    CHECK_FALSE(is_elementary(std::vector<int>{0, 1, 1, 2}));
    CHECK_FALSE(is_elementary(std::vector<int>{0, 1, 2, 1, 3}));
}

TEST_CASE("grow_ng_sets: the cycle's vertex into every inner vertex's set") {
    Sets sets(5);
    sets[3] = {1};
    const std::vector<int> walk{0, 1, 2, 3, 1, 4};
    NgGrowth g = grow_ng_sets(sets, walk, kMaxNgNeighbors);
    CHECK(g.added == 1);  // N(3) already held 1
    CHECK(g.unforbiddable == 0);
    CHECK(sets[2] == std::vector<int>{1});
    CHECK(sets[3] == std::vector<int>{1});
    CHECK(sets[1].empty());
    // Once in, the same walk adds nothing.
    g = grow_ng_sets(sets, walk, kMaxNgNeighbors);
    CHECK(g.added == 0);
    CHECK(g.unforbiddable == 0);
}

TEST_CASE("grow_ng_sets: a loop into its own set, the sets grown to the walk") {
    Sets sets;
    const NgGrowth g = grow_ng_sets(sets, std::vector<int>{0, 3, 3, 4}, kMaxNgNeighbors);
    CHECK(g.added == 1);
    REQUIRE(sets.size() == 4);
    CHECK(sets[3] == std::vector<int>{3});
}

TEST_CASE("grow_ng_sets: a full set leaves its cycle whole, counted") {
    Sets sets(6);
    sets[2] = {4, 5};
    // The cycle 1 2 3 1 needs 1 in N(2), full at 2 entries: N(3) gets
    // nothing either. The cycle 2 3 1 2 needs 2 in N(3) and N(1): room.
    const NgGrowth g = grow_ng_sets(sets, std::vector<int>{0, 1, 2, 3, 1, 2, 5}, 2);
    CHECK(g.unforbiddable == 1);
    CHECK(g.added == 2);
    CHECK(sets[2] == std::vector<int>{4, 5});
    CHECK(sets[3] == std::vector<int>{2});
    CHECK(sets[1] == std::vector<int>{2});
}

TEST_CASE("grow_ng_sets: an entry past the capacity is not held") {
    Sets sets(4);
    sets[2] = {5, 6, 1};  // NgPathResource at capacity 2 never sees the 1
    const NgGrowth g = grow_ng_sets(sets, std::vector<int>{0, 1, 2, 1, 3}, 2);
    CHECK(g.unforbiddable == 1);
    CHECK(g.added == 0);
    CHECK(sets[2] == std::vector<int>{5, 6, 1});
}

TEST_CASE("kNgSetCapacity and growable_ng_t name the ng resources the loop grows") {
    STATIC_CHECK(kNgSetCapacity<NgPathResource> == kMaxNgNeighbors);
    STATIC_CHECK(kNgSetCapacity<NgSetResource<2>> == 128);
    STATIC_CHECK(kNgSetCapacity<NgPathView> == 0);
    STATIC_CHECK(std::is_same_v<growable_ng_t<EmptyPack>, void>);
    STATIC_CHECK(std::is_same_v<growable_ng_t<ResourcePack<NgPathResource>>, NgPathResource>);
    STATIC_CHECK(std::is_same_v<growable_ng_t<ResourcePack<NgPathView, NgSetResource<1>>>,
                                NgSetResource<1>>);
}

TEST_CASE("solve_dynamic_ng: the cycle fixture's elementary optimum in 2 rounds") {
    const Graph g = cycle_graph();
    for (const bool bidir : {false, true}) {
        CAPTURE(bidir);
        const auto res = solve_dynamic<NgPathResource>(g, Sets(5), bidir);
        CHECK(res.status == DynamicNgStatus::Elementary);
        CHECK(res.rounds == 2);
        REQUIRE(!res.paths.empty());
        CHECK(res.paths[0].reduced_cost == approx(-20.0));
        CHECK(res.paths[0].vertices == std::vector<int>{0, 1, 2, 3, 4});

        // One round: the ng optimum, cyclic, and the sets left as it used them.
        Sets sets(5);
        const ProblemView& pv = g.pv;
        Solver<DynPack<NgPathResource>> s(
            pv,
            make_resource_pack(
                NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
            {.bidirectional = bidir, .theta = 1e9});
        s.set_stage(Stage::Exact);
        const auto one = solve_dynamic_ng(s, sets, {.max_rounds = 1});
        CHECK(one.status == DynamicNgStatus::RoundLimit);
        CHECK(one.rounds == 1);
        CHECK(one.entries_added == 0);
        REQUIRE(!one.paths.empty());
        CHECK(one.paths[0].reduced_cost == approx(-80.0));
        CHECK(sets == Sets(5));
        CHECK(s.exact_complete());

        // A time limit past before the first round ends stops after it.
        const auto timed = solve_dynamic_ng(s, sets, {.time_limit_seconds = 1e-12});
        CHECK(timed.status == DynamicNgStatus::TimeLimit);
        CHECK(timed.rounds == 1);
    }
}

TEST_CASE("solve_dynamic_ng: an NgPathResource set at its 31 entries cannot forbid") {
    // N(2) holds 31 isolated vertices, so 1 cannot join it and the cycles
    // 1 2 3 1 and 3 1 2 3 stay open. The first round's 0 1 2 3 1 2 3 1 2 3 4
    // also laps 2 3 1 2, which round 2 refuses, so it finds 0 1 2 3 1 4,
    // whose only cycle needs N(2). The global ng set has room.
    const Graph g = cycle_graph(kMaxNgNeighbors);
    Sets sets(static_cast<std::size_t>(g.n));
    for (int w = 0; w < kMaxNgNeighbors; ++w) {
        sets[2].push_back(4 + w);
    }
    for (const bool bidir : {false, true}) {
        CAPTURE(bidir);
        const auto capped = solve_dynamic<NgPathResource>(g, sets, bidir);
        CHECK(capped.status == DynamicNgStatus::CannotForbid);
        CHECK(capped.rounds == 2);
        REQUIRE(!capped.paths.empty());
        CHECK(capped.paths[0].reduced_cost == approx(-30.0));
        CHECK(capped.paths[0].vertices == std::vector<int>{0, 1, 2, 3, 1, g.n - 1});

        const auto whole = solve_dynamic<NgSetResource<1>>(g, sets, bidir);
        CHECK(whole.status == DynamicNgStatus::Elementary);
        REQUIRE(!whole.paths.empty());
        CHECK(whole.paths[0].reduced_cost == approx(-20.0));
    }
}

TEST_CASE("solve_dynamic_ng: no path below theta is NoPath") {
    Graph g = cycle_graph();
    for (double& c : g.cost) {
        c = 5.0;  // every path costs at least 10
    }
    const auto res = solve_dynamic<NgPathResource>(g, Sets(5), false, -1e-6);
    CHECK(res.status == DynamicNgStatus::NoPath);
    CHECK(res.paths.empty());
    CHECK(res.rounds == 1);
}

TEST_CASE("fill_ng_sets: every vertex up to the capacity, the set's own first (#337)") {
    CHECK(detail::fill_ng_sets({{2}, {}, {0, 1}}, 3, 31) == Sets{{2, 0, 1}, {0, 1, 2}, {0, 1, 2}});
    CHECK(detail::fill_ng_sets({{3}, {}, {2, 1, 0}}, 4, 2) == Sets{{3, 0}, {0, 1}, {2, 1, 0}});
}

TEST_CASE("cut_cycles: one visit of each vertex, repriced, or none (#337)") {
    using S = Solver<DynPack<NgPathResource>>;
    // 0 1 2 3 1 4: the last visits need 0 -> 2, which is missing, then takes
    // too long, then is there twice.
    for (const int variant : {0, 1, 2}) {
        CAPTURE(variant);
        Graph g = cycle_graph();
        if (variant == 1) {
            g.add(0, 2, -5, 9);
        } else if (variant == 2) {
            g.add(0, 2, 3, 1);
            g.add(0, 2, -5, 1);
        }
        g.finish(10.0);
        const ProblemView& pv = g.pv;
        const Sets sets(5);
        S s(pv,
            make_resource_pack(
                NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
            {.theta = 1e9});
        const S::Path lap{.vertices = {0, 1, 2, 3, 1, 4},
                          .arcs = {0, 1, 2, 3, 4},
                          .reduced_cost = -30.0,
                          .original_cost = -30.0};
        const auto first = detail::cut_cycles(s, lap, true);
        REQUIRE(first.has_value());
        if (!first) {
            continue;  // for clang-tidy, which does not see REQUIRE end the test
        }
        CHECK(first->vertices == std::vector<int>{0, 1, 2, 3, 4});
        CHECK(first->arcs == std::vector<int>{0, 1, 2, 6});
        CHECK(first->reduced_cost == approx(-20.0));
        CHECK(first->original_cost == approx(-20.0));
        const auto last = detail::cut_cycles(s, lap, false);
        REQUIRE(last.has_value() == (variant == 2));
        if (last) {
            CHECK(last->vertices == std::vector<int>{0, 2, 3, 1, 4});
            CHECK(last->arcs == std::vector<int>{8, 2, 3, 4});
            CHECK(last->reduced_cost == approx(-25.0));
        }
    }
}

TEST_CASE("solve_dynamic_ng: elementary_cutoff solves at the bound, theta put back (#337)") {
    using S = Solver<DynPack<NgPathResource>>;
    const Graph g = cycle_graph();
    const ProblemView& pv = g.pv;
    for (const bool bidir : {false, true}) {
        for (const Stage stage : {Stage::Exact, Stage::Heuristic2}) {
            CAPTURE(bidir, static_cast<int>(stage));
            Sets sets(5);
            S s(pv,
                make_resource_pack(
                    NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
                {.bidirectional = bidir, .theta = 5.0, .completion_prune = true});
            s.set_stage(stage);
            const auto res = solve_dynamic_ng(s, sets, {.elementary_cutoff = true});
            CHECK(res.status == DynamicNgStatus::Elementary);
            REQUIRE(!res.paths.empty());
            CHECK(res.paths[0].reduced_cost == approx(-20.0));
            CHECK(res.paths[0].vertices == std::vector<int>{0, 1, 2, 3, 4});
            // The heuristic solve finds the optimum here; only Exact runs it.
            CHECK(res.theta == approx(stage == Stage::Exact ? -20.0 : 5.0));
            CHECK(s.theta() == 5.0);
            CHECK(s.exact_complete() == (stage == Stage::Exact));
            CHECK(s.current_stage() == stage);
        }
    }
}

TEST_CASE("cut_cycles: no visit of the path's ends between them (#337)") {
    using S = Solver<DynPack<NgPathResource>>;
    Graph g = cycle_graph();
    g.add(1, 0, -10, 1);
    g.finish(10.0);
    const ProblemView& pv = g.pv;
    const Sets sets(5);
    const S s(
        pv,
        make_resource_pack(NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
        {.theta = 1e9});
    const S::Path back{.vertices = {0, 1, 0, 1, 2, 4},
                       .arcs = {0, 7, 0, 1, 5},
                       .reduced_cost = -20.0,
                       .original_cost = -20.0};
    for (const bool keep_first : {true, false}) {
        CAPTURE(keep_first);
        const auto cut = detail::cut_cycles(s, back, keep_first);
        REQUIRE(cut.has_value());
        if (cut) {
            CHECK(cut->vertices == std::vector<int>{0, 1, 2, 4});
            CHECK(cut->reduced_cost == approx(-10.0));
        }
    }
}

namespace {

/// Constrains nothing; throws std::bad_alloc at the `*left`-th extension from
/// setting it, 0 for never.
struct FuseResource {
    using State = int;
    int* left;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc_id*/) const {
        if (*left > 0) {
            --*left;
            if (*left == 0) {
                throw std::bad_alloc();
            }
        }
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*vertex*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State /*s1*/,
                                         State /*s2*/) const {
        return 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*s1*/,
                                            State /*s2*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

}  // namespace

TEST_CASE("solve_dynamic_ng: a throw leaves theta, stage, path limits and ng sets (#337, #364)") {
    using S = Solver<ResourcePack<NgPathResource, FuseResource>>;
    const Graph g = cycle_graph();
    const ProblemView& pv = g.pv;
    int empty = 0;  // throws before the sets grew, the heuristic solve's first
    int grown = 0;
    bool done = false;
    for (int at = 1; at < 1000 && !done; ++at) {
        CAPTURE(at);
        int left = 0;
        Sets sets(5);
        S s(pv,
            make_resource_pack(
                NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets),
                FuseResource{&left}),
            {.max_paths = 2, .max_built_paths = 1, .theta = 5.0, .completion_prune = true});
        s.build();
        s.set_stage(Stage::Exact);
        left = at;
        try {
            solve_dynamic_ng(s, sets, {.elementary_cutoff = true, .grow_paths = 5});
            done = true;
        } catch (const std::bad_alloc&) {
            CHECK(s.current_stage() == Stage::Exact);
            CHECK(s.theta() == 5.0);
            CHECK(s.max_paths() == 2);
            CHECK(s.max_built_paths() == 1);
            const bool none = sets == Sets(5);
            ++(none ? empty : grown);
            // At the caller's sets and theta: laps while the sets are empty.
            const auto paths = s.solve();
            REQUIRE(paths.size() == 1);
            CHECK(paths[0].reduced_cost == approx(none ? -80.0 : -20.0));
        }
    }
    CHECK(done);
    CHECK(empty > 0);
    CHECK(grown > 0);
}

template <typename Paths>
static std::vector<double> sorted_costs(const Paths& paths) {
    std::vector<double> costs;
    costs.reserve(paths.size());
    for (const auto& p : paths) {
        costs.push_back(p.reduced_cost);
    }
    std::ranges::sort(costs);
    return costs;
}

/// `cutoff`: with elementary_cutoff and the completion prune it prunes by, at
/// max_paths 0 and 1, and elimination and fixing after the loop at a gap above
/// the last round's theta.
template <typename R>
static void check_random_elementary(bool bidir, bool cutoff = false) {
    int cyclic_first = 0;
    int solved = 0;
    int bounded = 0;
    int above = 0;  // paths above the optimum and below the gap
    for (unsigned seed = 1; seed <= 80; ++seed) {
        CAPTURE(seed, bidir);
        std::mt19937 rng(seed);
        const Graph g = random_graph(rng);
        const Sets sets = random_sets(rng, g.n);
        const double want = brute_force_elementary(g);
        const ProblemView& pv = g.pv;
        Solver<DynPack<R>> s(
            pv, make_resource_pack(R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
            {.bidirectional = bidir,
             .max_paths = cutoff && seed % 2 == 0 ? 1 : 0,
             .theta = 1e9,
             .completion_prune = cutoff});
        s.set_stage(Stage::Exact);
        Sets grown = sets;
        const auto res = solve_dynamic_ng(s, grown, {.elementary_cutoff = cutoff});
        CHECK(s.current_stage() == Stage::Exact);
        CHECK(s.theta() == 1e9);
        CHECK(s.exact_complete());
        if (want == INF) {
            CHECK(res.status == DynamicNgStatus::NoPath);
            continue;
        }
        if (cutoff) {
            CHECK(res.theta >= want);
            if (res.theta < 1e9) {
                ++bounded;
            }
            s.eliminate_arcs(want + 3.0);
            s.fix_buckets(want + 3.0);
            s.set_stage(Stage::Exact);
            const auto again = s.solve();
            REQUIRE(!again.empty());
            CHECK(again[0].reduced_cost == approx(want));
            if (seed % 2 == 1) {
                // All ng paths below the gap, not just the best, against a
                // solver that ran no loop: elimination and fixing on bounds
                // of the last round's theta would lose some.
                Solver<DynPack<R>> fresh(
                    pv,
                    make_resource_pack(R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, grown)),
                    {.bidirectional = bidir, .theta = 1e9});
                const auto kept = sorted_costs(s.enumerate(want + 3.0));
                CHECK(kept == sorted_costs(fresh.enumerate(want + 3.0)));
                above += static_cast<int>(kept.size()) - 1;
            }
        }
        ++solved;
        CHECK(res.status == DynamicNgStatus::Elementary);
        // The sets grow between solves, and with them who is out of reach.
        const auto reach = solve_dynamic<R>(g, sets, bidir, 1e9, true);
        CHECK(reach.status == DynamicNgStatus::Elementary);
        REQUIRE(!reach.paths.empty());
        CHECK(reach.paths[0].reduced_cost == approx(want));
        REQUIRE(!res.paths.empty());
        CHECK(res.paths[0].reduced_cost == approx(want));
        CHECK(is_elementary(res.paths[0].vertices));
        if (res.rounds > 1) {
            ++cyclic_first;
            CHECK(res.entries_added > 0);
        }
    }
    // The instances are meant to have cyclic ng optima: most of them do.
    CHECK(solved >= 60);
    CHECK(cyclic_first >= 20);
    CHECK((!cutoff || bounded >= 60));
    CHECK((!cutoff || above >= 40));
}

TEST_CASE("solve_dynamic_ng: brute-force elementary optima, NgPathResource mono") {
    check_random_elementary<NgPathResource>(false);
}

TEST_CASE("solve_dynamic_ng: brute-force elementary optima, NgPathResource bidir") {
    check_random_elementary<NgPathResource>(true);
}

TEST_CASE("solve_dynamic_ng: brute-force elementary optima, NgSetResource mono") {
    check_random_elementary<NgSetResource<1>>(false);
}

TEST_CASE("solve_dynamic_ng: brute-force elementary optima, NgSetResource bidir") {
    check_random_elementary<NgSetResource<1>>(true);
}

TEST_CASE("solve_dynamic_ng: brute-force elementary optima under elementary_cutoff (#337)") {
    for (const bool bidir : {false, true}) {
        check_random_elementary<NgPathResource>(bidir, true);
        check_random_elementary<NgSetResource<1>>(bidir, true);
    }
}

TEST_CASE("solve_dynamic_ng: grow_paths takes fewer rounds, returns the caller's count (#364)") {
    using R = NgPathResource;
    struct Limits {
        int max_paths;
        int max_built;
        bool prune = false;
    };
    for (const bool bidir : {false, true}) {
        for (const bool cutoff : {false, true}) {
            for (const auto& [max_paths, max_built, prune] :
                 {Limits{.max_paths = 1, .max_built = 0}, Limits{.max_paths = 0, .max_built = 1},
                  Limits{.max_paths = 0, .max_built = 2, .prune = true},
                  Limits{.max_paths = 3, .max_built = 2}, Limits{.max_paths = 0, .max_built = 0}}) {
                CAPTURE(bidir, cutoff, max_paths, max_built, prune);
                int rounds_off = 0;
                int rounds_on = 0;
                for (unsigned seed = 1; seed <= 40; ++seed) {
                    CAPTURE(seed);
                    std::mt19937 rng(seed);
                    const Graph g = random_graph(rng);
                    const Sets sets = random_sets(rng, g.n);
                    const double want = brute_force_elementary(g);
                    const ProblemView& pv = g.pv;
                    const auto solver = [&](const Sets& from) {
                        return Solver<DynPack<R>>(
                            pv,
                            make_resource_pack(
                                R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, from)),
                            {.bidirectional = bidir,
                             .max_paths = max_paths,
                             .max_built_paths = max_built,
                             .prune_to_built_paths = prune,
                             .theta = 1e9});
                    };
                    auto off = solver(sets);
                    off.set_stage(Stage::Exact);
                    Sets off_sets = sets;
                    rounds_off += solve_dynamic_ng(off, off_sets,
                                                   {.elementary_cutoff = cutoff, .grow_paths = 0})
                                      .rounds;

                    auto s = solver(sets);
                    s.set_stage(Stage::Exact);
                    Sets grown = sets;
                    const auto res =
                        solve_dynamic_ng(s, grown, {.elementary_cutoff = cutoff});  // on by default
                    rounds_on += res.rounds;
                    CHECK(s.max_paths() == max_paths);
                    CHECK(s.max_built_paths() == max_built);
                    if (want == INF) {
                        CHECK(res.status == DynamicNgStatus::NoPath);
                        CHECK(res.paths.empty());
                        continue;
                    }
                    CHECK(res.status == DynamicNgStatus::Elementary);
                    REQUIRE(!res.paths.empty());
                    CHECK(res.paths[0].reduced_cost == approx(want));
                    CHECK(is_elementary(res.paths[0].vertices));
                    if (!cutoff) {
                        // As many paths, at the same costs, as one solve over
                        // the last sets gives at the caller's limits.
                        auto fresh = solver(grown);
                        fresh.set_stage(Stage::Exact);
                        const auto paths = fresh.solve();
                        REQUIRE(res.paths.size() == paths.size());
                        for (std::size_t k = 0; k < paths.size(); ++k) {
                            CHECK(res.paths[k].reduced_cost == approx(paths[k].reduced_cost));
                        }
                    } else if (max_paths > 0 || max_built > 0) {
                        CHECK(std::cmp_less_equal(res.paths.size(), max_built > 0 ? max_built : 1));
                    }
                }
                // Where every path comes back anyway the option does nothing.
                if (max_paths == 0 && max_built == 0) {
                    CHECK(rounds_on == rounds_off);
                } else if (max_paths == 1 || max_built == 1) {
                    // From two or three paths on, the gain here is too small
                    // to hold on every standard library's draws.
                    CHECK(rounds_on < rounds_off);
                }
            }
        }
    }
}

TEST_CASE("solve_dynamic_ng: grow_paths leaves an enumeration's max_paths alone (#364)") {
    const Graph g = cycle_graph();
    const ProblemView& pv = g.pv;
    Sets sets(5);
    Solver<DynPack<NgPathResource>> s(
        pv,
        make_resource_pack(NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
        {.max_paths = 1, .theta = 1e9});
    s.set_stage(Stage::Enumerate);
    const auto res = solve_dynamic_ng(s, sets, {.max_rounds = 1, .grow_paths = 50});
    CHECK(res.paths.size() == 1);
    CHECK_FALSE(s.enumeration_complete());  // cut at one path, and says so
}

TEST_CASE("solve_dynamic_ng: an elementary path that ties with a cyclic best one ends it (#364)") {
    using R = NgPathResource;
    int behind = 0;  // rounds whose elementary best path came after a cyclic one
    for (unsigned seed = 1; seed <= 1000; ++seed) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        const Graph g = random_graph(rng);
        const ProblemView& pv = g.pv;
        const Sets sets(static_cast<std::size_t>(g.n));
        const auto solver = [&](int max_paths) {
            return Solver<DynPack<R>>(
                pv, make_resource_pack(R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
                {.max_paths = max_paths, .theta = 1e9});
        };
        // The one round's own paths, before the cut to the caller's one.
        auto all = solver(100);
        all.set_stage(Stage::Exact);
        const auto paths = all.solve();
        if (paths.empty()) {
            continue;
        }
        const bool tied = std::ranges::any_of(paths, [&](const auto& p) {
            return p.reduced_cost <= paths[0].reduced_cost && is_elementary(p.vertices);
        });
        behind += tied && !is_elementary(paths[0].vertices) ? 1 : 0;

        auto s = solver(1);
        s.set_stage(Stage::Exact);
        Sets grown = sets;
        const auto res = solve_dynamic_ng(s, grown, {.max_rounds = 1, .grow_paths = 100});
        REQUIRE(res.paths.size() == 1);
        CHECK(res.paths[0].reduced_cost == paths[0].reduced_cost);
        CHECK((res.status == DynamicNgStatus::Elementary) == tied);
        CHECK(is_elementary(res.paths[0].vertices) == tied);
        if (tied) {
            CHECK(res.paths[0].reduced_cost == approx(brute_force_elementary(g)));
        }
    }
    CHECK(behind > 0);
}

TEST_CASE("Solver::set_max_paths gives the next solve what a construction with K gives (#364)") {
    const Graph g = cycle_graph();
    const ProblemView& pv = g.pv;
    const Sets sets(5);
    for (const bool bidir : {false, true}) {
        const auto solver = [&](int max_paths) {
            return Solver<DynPack<NgPathResource>>(
                pv,
                make_resource_pack(
                    NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets)),
                {.bidirectional = bidir, .max_paths = max_paths, .theta = 1e9});
        };
        auto s = solver(0);
        s.set_stage(Stage::Exact);
        CHECK(s.max_paths() == 0);
        REQUIRE(s.solve().size() > 3);
        for (const int k : {1, 3, 2, 0}) {
            CAPTURE(bidir, k);
            s.set_max_paths(k);
            CHECK(s.max_paths() == k);
            CHECK(s.exact_complete());
            auto built = solver(k);
            built.set_stage(Stage::Exact);
            const auto want = built.solve();
            const auto got = s.solve();
            REQUIRE(got.size() == want.size());
            CHECK((k == 0 || std::cmp_equal(got.size(), k)));
            for (std::size_t i = 0; i < got.size(); ++i) {
                CHECK(got[i].reduced_cost == approx(want[i].reduced_cost));
            }
        }
    }
}
