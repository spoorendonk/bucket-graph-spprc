// Reachability in ng dominance (#338): the limits of detail::NgReachability
// against ones worked out by hand, and solves with Options::ng_reachability
// against the same solves without it, whose optimum must be the same.
#include "approx.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/ng_reach.h>
#include <bgspprc/problem_view.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/solver.h>
#include <bgspprc/types.h>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

using namespace bgspprc;

namespace {

using Sets = std::vector<std::vector<int>>;

/// A graph and the arrays a ProblemView borrows. The view points into them, so
/// the graph stays where it is.
struct Graph {
    int n;
    int n_main;
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> use, lb, ub;  // by main resource
    std::array<const double*, 2> arc_res{}, v_lb{}, v_ub{};
    ProblemView pv;

    /// Every window starts as [0, horizon].
    Graph(int n_vertices, int main_resources, double horizon)
        : n(n_vertices), n_main(main_resources) {
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(static_cast<std::size_t>(n), 0.0);
            ub[r].assign(static_cast<std::size_t>(n), horizon);
        }
    }
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;

    void add(int i, int j, double c, double use0, double use1 = 0.0) {
        from.push_back(i);
        to.push_back(j);
        cost.push_back(c);
        use[0].push_back(use0);
        use[1].push_back(use1);
    }

    /// Fills the view; call once every arc is added.
    void finish(int sink) {
        for (std::size_t r = 0; r < 2; ++r) {
            arc_res[r] = use[r].data();
            v_lb[r] = lb[r].data();
            v_ub[r] = ub[r].data();
        }
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = n_main;
    }

    template <typename Ng>
    [[nodiscard]] Ng ng(const Sets& sets) const {
        return Ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets);
    }
};

/// The members of N(v) that a label at v with main resources q cannot reach.
template <typename Ng, typename Key>
std::vector<int> out_of_reach(const Ng& ng, const detail::NgReachability<Key>& reach, int v,
                              Direction dir, const std::array<double, 2>& q) {
    using Traits = detail::NgKeyTraits<Key>;
    const Key key = reach.with_unreachable(Key{}, v, dir, q);
    std::vector<int> out;
    ng.for_each_ng_member(v, [&](int w, const Key& bit) {
        for (std::size_t i = 0; i < Traits::kWords; ++i) {
            if ((Traits::word(key, i) & Traits::word(bit, i)) != 0) {
                out.push_back(w);
            }
        }
    });
    std::ranges::sort(out);
    return out;
}

template <typename Key, typename Ng>
detail::NgReachability<Key> prepared(const Graph& g, const Ng& ng, bool symmetric = false) {
    CsrAdjacency adj;
    adj.build(g.pv);
    detail::NgReachability<Key> reach;
    reach.prepare(ng,
                  {.pv = g.pv,
                   .adj = adj.view(),
                   .n_main = g.n_main,
                   .symmetric = symmetric,
                   .backward = !symmetric},
                  [](int /*arc*/) { return false; });
    return reach;
}

/// 1 -> 2 takes 10, but 1 -> 3 -> 2 only 2 + 3: the arcs break the triangle
/// inequality. 0 is the source, 4 the sink.
void add_detour(Graph& g) {
    g.add(0, 1, 0.0, 1.0);
    g.add(1, 2, 0.0, 10.0);
    g.add(1, 3, 0.0, 2.0);
    g.add(3, 2, 0.0, 3.0);
    g.add(2, 4, 0.0, 1.0);
}

template <typename Key, typename Ng>
void check_detour_limits() {
    Graph g(5, 1, 100.0);
    add_detour(g);
    g.ub[0][2] = 12.0;
    g.ub[0][3] = 50.0;
    g.lb[0][1] = 4.0;
    g.finish(4);
    const Ng ng = g.ng<Ng>({{0}, {1, 2, 3}, {1, 2, 3}, {3}, {4}});
    const auto reach = prepared<Key>(g, ng);
    const auto fw = [&](double q) {
        return out_of_reach(ng, reach, 1, Direction::Forward, {q, 0.0});
    };
    // 2 closes at 12, 5 away over 3; the arc alone would say 10 away.
    CHECK(fw(4.0).empty());
    CHECK(fw(7.0).empty());
    CHECK(fw(7.1) == std::vector<int>{2});
    CHECK(fw(48.0) == std::vector<int>{2});
    CHECK(fw(48.1) == std::vector<int>{2, 3});
    // Backward at 2: 1 opens at 4, 5 before; 3 opens at 0, 3 before.
    const auto bw = [&](double q) {
        return out_of_reach(ng, reach, 2, Direction::Backward, {q, 0.0});
    };
    CHECK(bw(9.0).empty());
    CHECK(bw(8.9) == std::vector<int>{1});
    CHECK(bw(3.0) == std::vector<int>{1});
    CHECK(bw(2.9) == std::vector<int>{1, 3});
}

enum class Mode : std::uint8_t { Mono, Bidir, Symmetric };

/// Random costs in [-10, 10] and integer consumptions that need not satisfy
/// the triangle inequality. Symmetric mode has one depot, one window per
/// resource and the same numbers on an arc and its mirror. Each pair of
/// customers is joined with probability `density`.
void fill_random(Graph& g, unsigned seed, Mode mode, double density = 1.0) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> cost(-10.0, 10.0);
    std::uniform_int_distribution<int> time(1, 9);
    std::uniform_int_distribution<int> load(1, 4);
    std::uniform_int_distribution<int> open(0, 12);
    std::uniform_int_distribution<int> width(4, 14);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const bool symmetric = mode == Mode::Symmetric;
    const int customers_end = symmetric ? g.n : g.n - 1;
    const int sink = symmetric ? 0 : g.n - 1;
    if (!symmetric) {
        for (int v = 1; v < customers_end; ++v) {
            g.lb[0][static_cast<std::size_t>(v)] = open(rng);
            g.ub[0][static_cast<std::size_t>(v)] =
                g.lb[0][static_cast<std::size_t>(v)] + width(rng);
        }
    }
    std::ranges::fill(g.ub[1], 12.0);
    for (int i = 1; i < customers_end; ++i) {
        for (int j = i + 1; j < customers_end; ++j) {
            if (density < 1.0 && unit(rng) >= density) {
                continue;
            }
            const double c = cost(rng);
            const double t = time(rng);
            const double d = load(rng);
            g.add(i, j, c, t, d);
            g.add(j, i, symmetric ? c : cost(rng), symmetric ? t : time(rng),
                  symmetric ? d : load(rng));
        }
        const double c = cost(rng);
        const double t = time(rng);
        g.add(0, i, c, t, 1.0);
        g.add(i, sink, symmetric ? c : cost(rng), symmetric ? t : time(rng), 1.0);
    }
    g.finish(sink);
}

struct Run {
    double best = INF;
    double best_after = INF;  // after elimination and fixing at theta
    int64_t created = 0;
};

template <typename Ng, typename Exec>
Run solve(const Graph& g, const Ng& ng, Mode mode, bool reach, Exec exec,
          Stage stage = Stage::Exact) {
    using Pack = ResourcePack<Ng>;
    const double theta = 1e6;
    BucketGraph<Pack, Exec> bg(g.pv, Pack(ng),
                               {.bucket_steps = {2.0, g.n_main == 2 ? 2.0 : 0.0},
                                .theta = theta,
                                .bidirectional = mode != Mode::Mono,
                                .symmetric = mode == Mode::Symmetric,
                                .stage = stage,
                                .ng_reachability = reach},
                               exec);
    bg.build();
    const auto best = [&](const auto& paths) {
        double b = INF;
        for (const auto& p : paths) {
            b = std::min(b, p.reduced_cost);
            const auto c = bg.cost_of(p.arcs);
            REQUIRE(c.has_value());
            CHECK(c->reduced_cost == approx(p.reduced_cost));
        }
        return b;
    };
    Run out;
    out.best = best(bg.solve());
    out.created = bg.labels_created();
    if (stage == Stage::Exact) {
        CHECK(bg.exact_complete());
        const double gap = out.best < INF ? out.best + 1.0 : theta;
        bg.eliminate_arcs(gap);
        bg.fix_buckets(gap);
        out.best_after = best(bg.solve());
    }
    return out;
}

/// N(v) = every vertex when `size` is 0, else v and the `size` - 1 after it,
/// less the depot, which a symmetric tour comes back to.
Sets make_sets(int n, int size) {
    Sets sets(static_cast<std::size_t>(n));
    for (int v = 0; v < n; ++v) {
        auto& s = sets[static_cast<std::size_t>(v)];
        const int k = size == 0 ? n : size;
        for (int i = 0; i < k; ++i) {
            if (const int w = (v + i) % n; w != 0) {
                s.push_back(w);
            }
        }
    }
    return sets;
}

/// Solves random graphs with the option on and off: the same optimum, before
/// and after elimination and fixing. Returns the labels the option saved.
template <typename Ng, typename Exec>
int64_t check_agree(int n, int ng_size, double horizon, int seeds, Mode mode, Exec exec,
                    double density = 1.0) {
    int64_t saved = 0;
    int solved = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 1; seed <= seeds; ++seed) {
            CAPTURE(n, ng_size, n_main, seed, static_cast<int>(mode));
            Graph g(n, n_main, horizon);
            fill_random(g, static_cast<unsigned>(seed), mode, density);
            const Ng ng = g.ng<Ng>(make_sets(n, ng_size));
            const Run off = solve(g, ng, mode, false, exec);
            const Run on = solve(g, ng, mode, true, exec);
            if (off.best == INF) {
                CHECK(on.best == INF);
                continue;
            }
            ++solved;
            CHECK(on.best == approx(off.best));
            CHECK(off.best_after == approx(off.best));
            CHECK(on.best_after == approx(off.best));
            saved += off.created - on.created;
        }
    }
    CHECK(solved > seeds);
    return saved;
}

}  // namespace

TEST_CASE("ng reachability: the limits follow least paths, not arcs (#338)") {
    check_detour_limits<uint32_t, NgPathResource>();
    check_detour_limits<std::array<uint64_t, 1>, NgSetResource<1>>();
    check_detour_limits<std::array<uint64_t, 2>, NgSetResource<2>>();
}

TEST_CASE("ng reachability: the second main resource alone puts a customer out of reach (#338)") {
    Graph g(5, 2, 100.0);
    add_detour(g);
    g.use[1] = {1.0, 1.0, 4.0, 4.0, 1.0};
    g.ub[1].assign(5, 6.0);
    g.finish(4);
    const auto ng = g.ng<NgPathResource>({{0}, {1, 2, 3}, {2}, {3}, {4}});
    const auto reach = prepared<uint32_t>(g, ng);
    const auto fw = [&](double q0, double q1) {
        return out_of_reach(ng, reach, 1, Direction::Forward, {q0, q1});
    };
    // By load 2 is 1 away and 3 is 4 away; each resource takes its own path.
    CHECK(fw(1.0, 2.0).empty());
    CHECK(fw(1.0, 2.1) == std::vector<int>{3});
    CHECK(fw(1.0, 5.1) == std::vector<int>{2, 3});
    CHECK(fw(95.5, 0.0) == std::vector<int>{2});
}

TEST_CASE("ng reachability: a customer no path leads to is out of reach (#338)") {
    Graph g(5, 1, 100.0);
    add_detour(g);
    g.finish(4);
    // Nothing leads from 2 to 1 or 3.
    const auto ng = g.ng<NgPathResource>({{0}, {1}, {1, 2, 3}, {3}, {4}});
    const auto reach = prepared<uint32_t>(g, ng);
    CHECK(out_of_reach(ng, reach, 2, Direction::Forward, {0.0, 0.0}) == std::vector<int>{1, 3});
}

TEST_CASE("ng reachability: a negative consumption rules out nobody (#338)") {
    Graph g(5, 1, 100.0);
    add_detour(g);
    g.use[0][4] = -1.0;
    g.finish(4);
    const auto ng = g.ng<NgPathResource>({{0}, {1, 2, 3}, {1, 2, 3}, {3}, {4}});
    const auto reach = prepared<uint32_t>(g, ng);
    CHECK(out_of_reach(ng, reach, 1, Direction::Forward, {1000.0, 0.0}).empty());
    CHECK(out_of_reach(ng, reach, 2, Direction::Backward, {-1000.0, 0.0}).empty());
}

TEST_CASE("ng reachability: sets of 31 local bits and of ids past 64 (#338)") {
    // A chain 0 -> 1 -> ... -> n - 1, one unit an arc.
    const auto chain = [](Graph& g) {
        for (int v = 0; v + 1 < g.n; ++v) {
            g.add(v, v + 1, 0.0, 1.0);
        }
        g.finish(g.n - 1);
    };
    {
        Graph g(kMaxNgNeighbors + 1, 1, 40.0);
        chain(g);
        Sets sets(static_cast<std::size_t>(g.n));
        for (int w = 1; w <= kMaxNgNeighbors; ++w) {
            sets[1].push_back(w);
        }
        const auto ng = g.ng<NgPathResource>(sets);
        const auto reach = prepared<uint32_t>(g, ng);
        // From 1 at 20.5, w is reached at 20.5 + w - 1, by 40 up to w = 20.
        const auto out = out_of_reach(ng, reach, 1, Direction::Forward, {20.5, 0.0});
        REQUIRE(out.size() == static_cast<std::size_t>(kMaxNgNeighbors - 20));
        CHECK(out.front() == 21);
        CHECK(out.back() == kMaxNgNeighbors);
    }
    {
        Graph g(100, 1, 200.0);
        chain(g);
        const auto ng = g.ng<NgSetResource<2>>(make_sets(100, 0));
        const auto reach = prepared<std::array<uint64_t, 2>>(g, ng);
        // Vertices 1 to 49 are out of reach for good, 91 to 99 from 160.
        const auto out = out_of_reach(ng, reach, 50, Direction::Forward, {160.0, 0.0});
        REQUIRE(out.size() == 49 + 9);
        CHECK(out[48] == 49);
        CHECK(out[49] == 91);
    }
}

TEST_CASE("ng_reachability: same optimum, fewer labels (#338)") {
    // Mono, bidir, symmetric; the sets hold 4 customers or all 9.
    for (const int size : {4, 0}) {
        CAPTURE(size);
        CHECK(check_agree<NgPathResource>(9, size, 30.0, 40, Mode::Mono, SequentialExecutor{}) > 0);
        CHECK(check_agree<NgPathResource>(9, size, 30.0, 40, Mode::Bidir, SequentialExecutor{}) >
              0);
        CHECK(check_agree<NgPathResource>(9, size, 30.0, 40, Mode::Symmetric,
                                          SequentialExecutor{}) > 0);
        CHECK(check_agree<NgSetResource<1>>(9, size, 30.0, 40, Mode::Bidir, SequentialExecutor{}) >
              0);
        CHECK(check_agree<NgPathResource>(9, size, 30.0, 40, Mode::Bidir, StdThreadExecutor{}) > 0);
    }
}

TEST_CASE("ng_reachability: same optimum with sets of 20, 39 and 69 customers (#338)") {
    // Thin graphs: a dense one of this size runs into the label cap.
    const SequentialExecutor seq;
    CHECK(check_agree<NgPathResource>(40, 20, 20.0, 5, Mode::Bidir, seq, 0.12) > 0);
    CHECK(check_agree<NgSetResource<1>>(40, 0, 20.0, 5, Mode::Bidir, seq, 0.12) > 0);
    CHECK(check_agree<NgSetResource<2>>(70, 0, 20.0, 5, Mode::Mono, seq, 0.07) > 0);
}

TEST_CASE("ng_reachability: the heuristic stages and enumeration do not change (#338)") {
    for (const Stage stage : {Stage::Heuristic1, Stage::Heuristic2, Stage::Enumerate}) {
        CAPTURE(static_cast<int>(stage));
        for (unsigned seed = 1; seed <= 5; ++seed) {
            CAPTURE(seed);
            Graph g(7, 1, 20.0);
            fill_random(g, seed, Mode::Bidir);
            const auto ng = g.ng<NgPathResource>(make_sets(7, 0));
            const Run off = solve(g, ng, Mode::Bidir, false, SequentialExecutor{}, stage);
            const Run on = solve(g, ng, Mode::Bidir, true, SequentialExecutor{}, stage);
            CHECK(on.best == off.best);
            CHECK(on.created == off.created);
        }
    }
}

// The limits are kept between solves, so a build() after the windows change
// must drop them: limits of the narrow windows would rule out customers the
// wide ones let a label reach.
TEST_CASE("ng_reachability: a build() after the view changed takes the new windows (#338)") {
    using Pack = ResourcePack<NgPathResource>;
    int changed = 0;
    for (unsigned seed = 1; seed <= 20; ++seed) {
        CAPTURE(seed);
        Graph g(9, 1, 30.0);
        fill_random(g, seed, Mode::Bidir);
        const auto ng = g.ng<NgPathResource>(make_sets(9, 0));
        const auto wide = g.ub[0];
        for (std::size_t v = 0; v < 9; ++v) {
            g.ub[0][v] = g.lb[0][v] + ((g.ub[0][v] - g.lb[0][v]) / 2);
        }
        BucketGraph<Pack> bg(g.pv, Pack(ng),
                             {.bucket_steps = {2.0, 0.0}, .theta = 1e6, .ng_reachability = true});
        bg.build();
        const auto narrow_paths = bg.solve();
        std::ranges::copy(wide, g.ub[0].begin());
        bg.build();
        const auto paths = bg.solve();
        const double want = solve(g, ng, Mode::Bidir, false, SequentialExecutor{}).best;
        if (want == INF) {
            CHECK(paths.empty());
            continue;
        }
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == approx(want));
        if (narrow_paths.empty() || narrow_paths[0].reduced_cost > want + 1e-6) {
            ++changed;
        }
    }
    CHECK(changed > 5);
}

TEST_CASE("ng_reachability: off by default (#338)") {
    using Pack = ResourcePack<NgPathResource>;
    CHECK_FALSE(BucketGraph<Pack>::Options{}.ng_reachability);
    CHECK_FALSE(Solver<Pack>::Options{}.ng_reachability);
}
