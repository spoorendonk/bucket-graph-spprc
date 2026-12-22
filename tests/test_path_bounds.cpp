// The exact DP over ng-paths (ng_oracle.h, #302) against a list of every walk,
// and solves against the DP.
#include "approx.h"
#include "ng_graph.h"
#include "ng_oracle.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/problem_view.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/types.h>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <vector>

using namespace bgspprc;
using namespace ng_test;

namespace {

using Load = NgOracle::Load;

/// Every walk the windows and the ng sets allow, one arc at a time. The ng
/// rule is taken from its definition on the walk, not from a memory: w may not
/// come again when it is in the set of each vertex between its two visits, or
/// in its own when there is none.
class Walks {
public:
    Walks(const ProblemView& pv, const Sets& sets) : pv_(pv), sets_(sets) {}

    /// Calls visit(vertices, arcs, load) for each walk from v at load q, the
    /// one without an arc first. A walk ends where it reaches the sink.
    using Visit =
        std::function<void(const std::vector<int>&, const std::vector<int>&, const Load&)>;
    void each(int v, const Load& q, const Visit& visit) {
        vertices_ = {v};
        arcs_.clear();
        walk(q, visit);
    }

private:
    [[nodiscard]] bool holds(int v, int w) const {
        const auto& set = sets_[static_cast<std::size_t>(v)];
        return std::ranges::find(set, w) != set.end();
    }

    [[nodiscard]] bool ng_allows(int w) const {
        for (std::size_t a = 0; a < vertices_.size(); ++a) {
            if (vertices_[a] != w) {
                continue;
            }
            const bool loop = a + 1 == vertices_.size();
            bool refused = !loop || holds(w, w);
            for (std::size_t b = a + 1; b < vertices_.size(); ++b) {
                refused = refused && holds(vertices_[b], w);
            }
            if (refused) {
                return false;
            }
        }
        return true;
    }

    void walk(const Load& q, const Visit& visit) {  // NOLINT(misc-no-recursion): short walks
        visit(vertices_, arcs_, q);
        const int v = vertices_.back();
        if (v == pv_.sink && (pv_.source != pv_.sink || !arcs_.empty())) {
            return;
        }
        for (int a = 0; a < pv_.n_arcs; ++a) {
            const int j = pv_.arc_to[a];
            if (pv_.arc_from[a] != v || (j == pv_.source && j != pv_.sink) || !ng_allows(j)) {
                continue;
            }
            Load next{};
            bool fits = true;
            for (int r = 0; r < pv_.n_main_resources; ++r) {
                const double x = std::max(q[static_cast<std::size_t>(r)] + pv_.arc_resource[r][a],
                                          pv_.vertex_lb[r][j]);
                fits = fits && x <= pv_.vertex_ub[r][j];
                next[static_cast<std::size_t>(r)] = static_cast<int>(x);
            }
            if (fits) {
                vertices_.push_back(j);
                arcs_.push_back(a);
                walk(next, visit);
                vertices_.pop_back();
                arcs_.pop_back();
            }
        }
    }

    const ProblemView& pv_;
    const Sets& sets_;
    std::vector<int> vertices_;
    std::vector<int> arcs_;
};

/// make_sets, or with own == false the same less each vertex's own entry, which
/// lets a loop at it repeat and must change nothing else.
Sets sets_of(int n, int size, bool own) {
    Sets sets = make_sets(n, size);
    if (!own) {
        for (std::size_t v = 0; v < sets.size(); ++v) {
            std::erase(sets[v], static_cast<int>(v));
        }
    }
    return sets;
}

/// fill_random with a loop that gains at vertex 1.
void fill_with_loop(Graph& g, unsigned seed, Mode mode) {
    fill_random(g, seed, mode);
    g.add(1, 1, -2.0, 3.0, 2.0);
    g.finish(g.pv.sink);
}

double cost_of(const ProblemView& pv, const std::vector<int>& arcs) {
    double c = 0.0;
    for (const int a : arcs) {
        c += pv.arc_base_cost[a];
    }
    return c;
}

/// Calls f(q) for each whole load in v's windows.
template <typename F>
void each_load(const ProblemView& pv, int v, F f) {
    const auto lo = [&](int r) { return static_cast<int>(pv.vertex_lb[r][v]); };
    const auto hi = [&](int r) { return static_cast<int>(pv.vertex_ub[r][v]); };
    const bool two = pv.n_main_resources == 2;
    for (int q0 = lo(0); q0 <= hi(0); ++q0) {
        for (int q1 = two ? lo(1) : 0; q1 <= (two ? hi(1) : 0); ++q1) {
            f(Load{q0, q1});
        }
    }
}

/// Both INF, or equal as the tests compare doubles.
bool same(double a, double b) {
    return (a >= INF || b >= INF) ? (a >= INF && b >= INF) : a == approx(b);
}

/// Holds the DP against the walks of g: every prefix and suffix value at
/// every whole load, every arc's value, and the best path's cost.
void check_oracle(const Graph& g, const Sets& sets) {
    NgOracle oracle(g.pv, sets);
    Walks walks(g.pv, sets);
    const bool tours = g.pv.source == g.pv.sink;
    const auto n = static_cast<std::size_t>(g.n);

    struct Prefix {
        Load q;
        double cost;
    };
    std::vector<std::vector<Prefix>> prefixes(n);
    std::vector<double> through(static_cast<std::size_t>(g.pv.n_arcs), INF);
    double best = INF;
    Load start{};
    for (int r = 0; r < g.pv.n_main_resources; ++r) {
        start[static_cast<std::size_t>(r)] = static_cast<int>(g.pv.vertex_lb[r][g.pv.source]);
    }
    walks.each(
        g.pv.source, start,
        [&](const std::vector<int>& vertices, const std::vector<int>& arcs, const Load& q) {
            const double c = cost_of(g.pv, arcs);
            prefixes[static_cast<std::size_t>(vertices.back())].push_back({.q = q, .cost = c});
            if (vertices.back() == g.pv.sink && !arcs.empty()) {
                best = std::min(best, c);
                for (const int a : arcs) {
                    auto& t = through[static_cast<std::size_t>(a)];
                    t = std::min(t, c);
                }
            }
        });

    CHECK(same(oracle.best(), best));
    for (int a = 0; a < g.pv.n_arcs; ++a) {
        CAPTURE(a);
        CHECK(same(oracle.through(a), through[static_cast<std::size_t>(a)]));
    }
    for (int v = 0; v < g.n; ++v) {
        if (tours && v == g.pv.source) {
            continue;  // both ends of a tour
        }
        each_load(g.pv, v, [&](const Load& q) {
            CAPTURE(v, q[0], q[1]);
            double prefix = INF;
            for (const auto& p : prefixes[static_cast<std::size_t>(v)]) {
                if (p.q[0] <= q[0] && p.q[1] <= q[1]) {
                    prefix = std::min(prefix, p.cost);
                }
            }
            CHECK(same(oracle.prefix(v, q), prefix));
            double suffix = INF;
            walks.each(v, q,
                       [&](const std::vector<int>& vertices, const std::vector<int>& arcs,
                           const Load& /*q*/) {
                           if (vertices.back() == g.pv.sink) {
                               suffix = std::min(suffix, cost_of(g.pv, arcs));
                           }
                       });
            CHECK(same(oracle.suffix(v, q), suffix));
        });
    }
}

}  // namespace

TEST_CASE("NgOracle: a cycle the ng sets allow, worked out by hand (#302)") {
    // 0 -> 1 -> 2 -> 1 -> 3 costs -9 and laps 1 2 1 once: 1 is not in N(2).
    Graph g(4, 1, 6.0);
    g.add(0, 1, 1.0, 1.0);
    g.add(1, 2, -5.0, 1.0);
    g.add(2, 1, -5.0, 1.0);
    g.add(1, 3, 0.0, 1.0);
    g.ub[0][3] = 4.0;
    g.finish(3);
    NgOracle free(g.pv, {{0}, {1}, {2}, {3}});
    CHECK(free.best() == approx(-9.0));
    CHECK(free.prefix(1, {1, 0}) == approx(1.0));
    CHECK(free.prefix(1, {2, 0}) == approx(1.0));
    CHECK(free.prefix(1, {3, 0}) == approx(-9.0));
    CHECK(free.prefix(2, {1, 0}) == INF);
    CHECK(free.suffix(2, {2, 0}) == approx(-5.0));
    CHECK(free.suffix(2, {3, 0}) == INF);
    CHECK(free.through(1) == approx(-9.0));

    NgOracle elementary(g.pv, {{0}, {1, 2}, {1, 2}, {3}});
    CHECK(elementary.best() == approx(1.0));
    CHECK(elementary.through(1) == INF);
    // A suffix knows nothing of the visits before its start.
    CHECK(elementary.suffix(2, {2, 0}) == approx(-5.0));
}

TEST_CASE("NgOracle: refuses loads it cannot take (#302)") {
    Graph half(2, 1, 4.0);
    half.add(0, 1, 0.0, 0.5);
    half.finish(1);
    CHECK_THROWS_AS(NgOracle(half.pv, {{0}, {1}}), std::invalid_argument);
    Graph none(2, 1, 4.0);
    none.add(0, 1, 0.0, 0.0);
    none.finish(1);
    CHECK_THROWS_AS(NgOracle(none.pv, {{0}, {1}}), std::invalid_argument);
}

TEST_CASE("NgOracle: every value against a list of all walks (#302)") {
    for (const Mode mode : {Mode::Bidir, Mode::Symmetric}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (const int ng_size : {1, 2, 3}) {
                for (unsigned seed = 1; seed <= 8; ++seed) {
                    const bool own = seed % 2 == 0;
                    CAPTURE(static_cast<int>(mode), n_main, ng_size, seed);
                    Graph g(5, n_main, 14.0);
                    fill_with_loop(g, seed, mode);
                    check_oracle(g, sets_of(g.n, ng_size, own));
                }
            }
        }
    }
}

TEST_CASE("NgOracle: exact solves find its best path (#302)") {
    int with_path = 0;
    for (const Mode mode : {Mode::Mono, Mode::Bidir, Mode::Symmetric}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (unsigned seed = 1; seed <= 20; ++seed) {
                CAPTURE(static_cast<int>(mode), n_main, seed);
                Graph g(7, n_main, 24.0);
                fill_with_loop(g, seed, mode);
                const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
                using Pack = ResourcePack<NgPathResource>;
                BucketGraph<Pack> bg(g.pv, Pack(g.ng<NgPathResource>(sets)),
                                     {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                      .theta = 1e6,
                                      .bidirectional = mode != Mode::Mono,
                                      .symmetric = mode == Mode::Symmetric,
                                      .stage = Stage::Exact});
                bg.build();
                double best = INF;
                for (const auto& p : bg.solve()) {
                    best = std::min(best, p.reduced_cost);
                }
                REQUIRE(bg.exact_complete());
                CHECK(same(best, NgOracle(g.pv, sets).best()));
                with_path += best < INF ? 1 : 0;
            }
        }
    }
    CHECK(with_path > 60);
}
