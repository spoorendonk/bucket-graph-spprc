// Path bounds (#302): the exact DP over ng-paths (ng_oracle.h) against a list
// of every walk, then path_bounds() and label_path_bounds() against both.
#include "approx.h"
#include "ng_graph.h"
#include "ng_oracle.h"

#include <algorithm>
#include <array>
#include <bgspprc/arc.h>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/path_bounds.h>
#include <bgspprc/problem_view.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/solver.h>
#include <bgspprc/types.h>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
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

namespace {

constexpr double kTol = 1e-6;

using NgPack = ResourcePack<NgPathResource>;

template <typename BG>
BG::Options exact_options(Mode mode, int n_main, double step = 2.0) {
    return {.bucket_steps = {step, n_main == 2 ? step : 0.0},
            .theta = 1e6,
            .bidirectional = mode != Mode::Mono,
            .symmetric = mode == Mode::Symmetric,
            .stage = Stage::Exact};
}

/// The bounds, where a test needs them to be there.
PathBounds found(std::optional<PathBounds> b) {
    if (!b) {
        throw std::runtime_error("no path bounds");
    }
    return *std::move(b);
}

std::array<double, 2> as_loads(const Load& q) {
    return {static_cast<double>(q[0]), static_cast<double>(q[1])};
}

/// A source-sink walk: its loads at each vertex and its cost up to there.
struct Route {
    std::vector<int> vertices, arcs;
    std::vector<Load> loads;
    std::vector<double> costs;
    [[nodiscard]] double cost() const { return costs.back(); }
};

std::vector<Route> all_routes(const Graph& g, const Sets& sets) {
    const ProblemView& pv = g.pv;
    Load start{};
    for (int r = 0; r < g.n_main; ++r) {
        start[static_cast<std::size_t>(r)] = static_cast<int>(pv.vertex_lb[r][pv.source]);
    }
    std::vector<Route> out;
    Walks(pv, sets).each(
        pv.source, start,
        [&](const std::vector<int>& vertices, const std::vector<int>& arcs, const Load&) {
            if (vertices.back() != pv.sink || arcs.empty()) {
                return;
            }
            Route route{.vertices = vertices, .arcs = arcs, .loads = {start}, .costs = {0.0}};
            for (const int a : arcs) {
                Load q = route.loads.back();
                for (int r = 0; r < g.n_main; ++r) {
                    auto& x = q[static_cast<std::size_t>(r)];
                    x = std::max(x + static_cast<int>(pv.arc_resource[r][a]),
                                 static_cast<int>(pv.vertex_lb[r][pv.arc_to[a]]));
                }
                route.loads.push_back(q);
                route.costs.push_back(route.costs.back() + pv.arc_base_cost[a]);
            }
            out.push_back(std::move(route));
        });
    return out;
}

/// How often `b` is above what it bounds, over the routes costing less than
/// `below` and valid_below: at each vertex of the route the part before and
/// the part after it, and the route itself at each arc.
int too_high(const PathBounds& b, const std::vector<Route>& routes, double below = INF) {
    int wrong = 0;
    for (const Route& route : routes) {
        const double cost = route.cost();
        if (cost >= std::min(below, b.valid_below) - kTol) {
            continue;
        }
        for (std::size_t k = 0; k < route.vertices.size(); ++k) {
            const auto q = as_loads(route.loads[k]);
            wrong += b.prefix(route.vertices[k], q) > route.costs[k] + kTol ? 1 : 0;
            wrong += b.suffix(route.vertices[k], q) > cost - route.costs[k] + kTol ? 1 : 0;
        }
        for (const int a : route.arcs) {
            wrong += b.through[static_cast<std::size_t>(a)] > cost + kTol ? 1 : 0;
        }
    }
    return wrong;
}

/// The least cost of a route over each arc; INF without one.
std::vector<double> least_through(const Graph& g, const std::vector<Route>& routes) {
    std::vector<double> least(static_cast<std::size_t>(g.pv.n_arcs), INF);
    for (const Route& route : routes) {
        for (const int a : route.arcs) {
            auto& t = least[static_cast<std::size_t>(a)];
            t = std::min(t, route.cost());
        }
    }
    return least;
}

/// How many arc values differ from `least`, where one of valid_below or more
/// has to read valid_below.
int arcs_off(const PathBounds& b, const std::vector<double>& least) {
    int wrong = 0;
    for (std::size_t a = 0; a < least.size(); ++a) {
        wrong += same(b.through[a], std::min(least[a], b.valid_below)) ? 0 : 1;
    }
    return wrong;
}

std::vector<double> least_through(const Graph& g, NgOracle& oracle) {
    std::vector<double> least;
    least.reserve(static_cast<std::size_t>(g.pv.n_arcs));
    for (int a = 0; a < g.pv.n_arcs; ++a) {
        least.push_back(oracle.through(a));
    }
    return least;
}

/// How many vertex values f(bound, exact) refuses, at every whole load. Not at
/// the depot of a tour, which is both ends.
template <typename F>
int vertices_off(const PathBounds& b, const Graph& g, NgOracle& oracle, F holds) {
    int wrong = 0;
    for (int v = g.pv.source == g.pv.sink ? 1 : 0; v < g.n; ++v) {
        each_load(g.pv, v, [&](const Load& q) {
            wrong += holds(b.prefix(v, as_loads(q)), oracle.prefix(v, q)) ? 0 : 1;
            wrong += holds(b.suffix(v, as_loads(q)), oracle.suffix(v, q)) ? 0 : 1;
        });
    }
    return wrong;
}

/// Runs f(mode, n_main, seed) for every mode, one and two main resources and
/// seeds 1 to `seeds`.
template <typename F>
void each_case(unsigned seeds, F f) {
    for (const Mode mode : {Mode::Mono, Mode::Bidir, Mode::Symmetric}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (unsigned seed = 1; seed <= seeds; ++seed) {
                CAPTURE(static_cast<int>(mode), n_main, seed);
                f(mode, n_main, seed);
            }
        }
    }
}

/// Bucket arcs left of arc a in a direction.
template <typename BG>
std::vector<int> arcs_left(const BG& bg, int n_arcs, Direction dir) {
    std::vector<int> count(static_cast<std::size_t>(n_arcs), 0);
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        for (const auto& ba : bg.bucket_arcs(bi, dir)) {
            ++count[static_cast<std::size_t>(ba.arc_id)];
        }
    }
    return count;
}

template <typename Paths>
double best_cost(const Paths& paths) {
    double best = INF;
    for (const auto& p : paths) {
        best = std::min(best, p.reduced_cost);
    }
    return best;
}

/// Changes no path or cost, but throws from an extension while *armed and
/// claims the given least domination cost.
struct ProbeResource {
    using State = int;
    const bool* armed;
    double least_domination = 0.0;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc*/) const {
        if (*armed) {
            throw std::runtime_error("armed");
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
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*fw*/,
                                            State /*bw*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return least_domination; }
};

}  // namespace

TEST_CASE("PathBounds: steps and lookups by hand (#302)") {
    using Step = PathBounds::Step;
    SECTION("one main resource") {
        PathBounds b;
        std::vector<Step> none;
        std::vector<Step> up{{.load = {5.0, 0.0}, .cost = 3.0},
                             {.load = {2.0, 0.0}, .cost = 4.0},
                             {.load = {7.0, 0.0}, .cost = 3.0},
                             {.load = {9.0, 0.0}, .cost = INF},
                             {.load = {8.0, 0.0}, .cost = -1.0}};
        detail::append_steps(none, 1.0, b.prefixes);
        detail::append_steps(up, 1.0, b.prefixes);
        std::vector<Step> down{{.load = {5.0, 0.0}, .cost = 3.0},
                               {.load = {2.0, 0.0}, .cost = 4.0},
                               {.load = {1.0, 0.0}, .cost = 2.0}};
        detail::append_steps(none, -1.0, b.suffixes);
        detail::append_steps(down, -1.0, b.suffixes);

        CHECK(b.prefixes.at(0).empty());
        CHECK(b.prefixes.at(1).size() == 3);  // not the one at 7, nor the INF one
        const auto prefix = [&](double q) { return b.prefix(1, std::array{q}); };
        CHECK(prefix(1.9) == INF);
        CHECK(prefix(2.0) == 4.0);
        CHECK(prefix(2.0 - (EPS / 2)) == 4.0);  // within EPS, as the join
        CHECK(prefix(5.0) == 3.0);
        CHECK(prefix(100.0) == -1.0);
        CHECK(b.prefix(1) == -1.0);
        CHECK(b.prefix(0) == INF);

        CHECK(b.suffixes.at(1).size() == 2);  // not the one at 2, dearer than at 5
        const auto suffix = [&](double q) { return b.suffix(1, std::array{q}); };
        CHECK(suffix(5.1) == INF);
        CHECK(suffix(5.0 + (EPS / 2)) == 3.0);
        CHECK(suffix(1.5) == 3.0);
        CHECK(suffix(0.0) == 2.0);
        CHECK(b.suffix(1) == 2.0);
        CHECK(b.suffix(0) == INF);
    }
    SECTION("two main resources") {
        PathBounds b;
        b.n_main = 2;
        std::vector<Step> up{{.load = {1.0, 5.0}, .cost = 4.0},
                             {.load = {3.0, 2.0}, .cost = 6.0},
                             {.load = {4.0, 6.0}, .cost = 4.0},
                             {.load = {4.0, 1.0}, .cost = 5.0},
                             {.load = {4.0, 3.0}, .cost = 1.0}};
        std::vector<Step> down = up;
        detail::append_steps(up, 1.0, b.prefixes);
        detail::append_steps(down, -1.0, b.suffixes);
        CHECK(b.prefixes.at(0).size() == 4);  // (4, 6) costs no less than (1, 5)
        CHECK(b.prefix(0, std::array{0.0, 9.0}) == INF);
        CHECK(b.prefix(0, std::array{9.0, 0.0}) == INF);
        CHECK(b.prefix(0, std::array{3.5, 9.0}) == 4.0);
        CHECK(b.prefix(0, std::array{3.5, 2.0}) == 6.0);
        CHECK(b.prefix(0, std::array{4.0, 2.0}) == 5.0);
        CHECK(b.prefix(0, std::array{4.0, 3.0}) == 1.0);
        // Downwards (4, 3) at 1 makes (3, 2) and (4, 1) redundant.
        CHECK(b.suffixes.at(0).size() == 2);
        CHECK(b.suffix(0, std::array{4.0, 6.0}) == 4.0);
        CHECK(b.suffix(0, std::array{4.0, 3.0}) == 1.0);
        CHECK(b.suffix(0, std::array{1.0, 5.0}) == 4.0);
        CHECK(b.suffix(0, std::array{4.5, 0.0}) == INF);
    }
}

TEST_CASE("label_path_bounds(INF) gives the least costs (#302)") {
    const auto run = [](auto ng, auto exec, Mode mode, int n_main, unsigned seed) {
        using Pack = ResourcePack<typename decltype(ng)::type>;
        using BG = BucketGraph<Pack, decltype(exec)>;
        Graph g(7, n_main, 24.0);
        fill_with_loop(g, seed, mode);
        const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
        NgOracle oracle(g.pv, sets);
        // The loads of the values do not depend on the grid.
        BG bg(g.pv, Pack(g.ng<typename decltype(ng)::type>(sets)),
              exact_options<BG>(mode, n_main, seed % 3 == 0 ? 5.0 : 2.0));
        const PathBounds b = found(bg.label_path_bounds(INF));  // builds the grid itself
        CHECK(b.from_labels);
        CHECK(b.valid_below == INF);
        CHECK(b.n_main == n_main);
        CHECK(arcs_off(b, least_through(g, oracle)) == 0);
        CHECK(vertices_off(b, g, oracle, same) == 0);
        const double best = oracle.best();
        CHECK(same(std::ranges::min(b.through), best));
        return best < INF ? 1 : 0;
    };
    int with_path = 0;
    each_case(12, [&](Mode mode, int n_main, unsigned seed) {
        const std::type_identity<NgPathResource> path;
        const std::type_identity<NgSetResource<2>> set;
        with_path += run(path, SequentialExecutor{}, mode, n_main, seed);
        with_path += run(set, SequentialExecutor{}, mode, n_main, seed);
        with_path += run(path, StdThreadExecutor{}, mode, n_main, seed);
    });
    CHECK(with_path > 150);
}

TEST_CASE("label_path_bounds(gap) is exact below the gap and holds for its paths (#302)") {
    int below = 0;
    int above = 0;
    const auto run = [&](auto exec, Mode mode, int n_main, unsigned seed) {
        using BG = BucketGraph<NgPack, decltype(exec)>;
        Graph g(6, n_main, 18.0);
        fill_with_loop(g, seed, mode);
        const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
        const auto routes = all_routes(g, sets);
        const auto least = least_through(g, routes);
        BG bg(g.pv, NgPack(g.ng<NgPathResource>(sets)), exact_options<BG>(mode, n_main));
        for (const double gap : {-12.0, 0.0, 9.0}) {
            CAPTURE(gap);
            const PathBounds b = found(bg.label_path_bounds(gap));
            CHECK(b.valid_below == gap);
            CHECK(arcs_off(b, least) == 0);
            CHECK(too_high(b, routes) == 0);
            for (const double c : least) {
                (c < gap ? below : above) += 1;
            }
        }
    };
    each_case(10, [&](Mode mode, int n_main, unsigned seed) {
        run(SequentialExecutor{}, mode, n_main, seed);
        run(StdThreadExecutor{}, mode, n_main, seed);
    });
    CHECK(below > 500);
    CHECK(above > 500);
}

TEST_CASE("path_bounds() is what elimination reads, and never too high (#302)") {
    int gone = 0;
    int kept = 0;
    const auto run = [&](auto exec, Mode mode, int n_main, unsigned seed) {
        using BG = BucketGraph<NgPack, decltype(exec)>;
        Graph g(6, n_main, 18.0);
        fill_with_loop(g, seed, mode);
        const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
        const auto routes = all_routes(g, sets);
        NgOracle oracle(g.pv, sets);
        const double best = oracle.best();
        for (const double theta : {-8.0, 0.0, 8.0}) {
            CAPTURE(theta);
            BG bg(g.pv, NgPack(g.ng<NgPathResource>(sets)), exact_options<BG>(mode, n_main));
            bg.build();
            bg.solve();
            const PathBounds b = found(bg.path_bounds());
            CHECK_FALSE(b.from_labels);
            CHECK(b.valid_below >= 1e6);
            CHECK(too_high(b, routes) == 0);
            CHECK(vertices_off(b, g, oracle, [](double bound, double exact) {
                      return bound <= exact + kTol;
                  }) == 0);

            bg.eliminate_arcs(theta);
            const auto fw = arcs_left(bg, g.pv.n_arcs, Direction::Forward);
            const auto bw = arcs_left(bg, g.pv.n_arcs, Direction::Backward);
            int wrong = 0;
            for (std::size_t a = 0; a < fw.size(); ++a) {
                const bool out = fw[a] == 0 || (mode != Mode::Mono && bw[a] == 0);
                wrong += out == (b.through[a] > theta + EPS) ? 0 : 1;
                (out ? gone : kept) += 1;
            }
            CHECK(wrong == 0);

            // What is left still bounds the paths within theta, before and
            // after the next solve, and labels still find their least costs.
            bg.fix_buckets(theta);
            const PathBounds left = found(bg.path_bounds());
            CHECK(too_high(left, routes, theta) == 0);
            const double again = best_cost(bg.solve());
            CHECK((best >= theta || same(again, best)));
            const PathBounds solved = found(bg.path_bounds());
            CHECK(too_high(solved, routes, theta) == 0);
            const PathBounds exact = found(bg.label_path_bounds(theta));
            CHECK(too_high(exact, routes) == 0);
            CHECK(arcs_off(exact, least_through(g, routes)) == 0);
        }
    };
    each_case(8, [&](Mode mode, int n_main, unsigned seed) {
        run(SequentialExecutor{}, mode, n_main, seed);
        run(StdThreadExecutor{}, mode, n_main, seed);
    });
    CHECK(gone > 500);
    CHECK(kept > 500);
}

TEST_CASE("Path bounds hold with drop_below_midpoint (#350)") {
    std::int64_t kept = 0;
    std::int64_t kept_with_drop = 0;
    const auto run = [&](auto exec, int n_main, unsigned seed) {
        using BG = BucketGraph<NgPack, decltype(exec)>;
        Graph g(6, n_main, 18.0);
        fill_with_loop(g, seed, Mode::Bidir);
        const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
        const auto routes = all_routes(g, sets);
        const auto least = least_through(g, routes);
        NgOracle oracle(g.pv, sets);
        const double theta = 8.0;
        for (const bool drop : {false, true}) {
            CAPTURE(drop);
            auto o = exact_options<BG>(Mode::Bidir, n_main);
            o.drop_below_midpoint = drop;
            BG bg(g.pv, NgPack(g.ng<NgPathResource>(sets)), o);
            bg.build();
            bg.solve();
            (drop ? kept_with_drop : kept) += bg.non_dominated_labels();
            const PathBounds b = found(bg.path_bounds());
            CHECK(too_high(b, routes) == 0);
            CHECK(vertices_off(b, g, oracle, [](double bound, double exact) {
                      return bound <= exact + kTol;
                  }) == 0);
            // It labels backward over the whole window, so it drops nothing.
            const PathBounds exact = found(bg.label_path_bounds(INF));
            CHECK(arcs_off(exact, least) == 0);
            CHECK(vertices_off(exact, g, oracle, same) == 0);

            bg.solve();
            bg.eliminate_arcs(theta);
            bg.fix_buckets(theta);
            CHECK(too_high(found(bg.path_bounds()), routes, theta) == 0);
            const double again = best_cost(bg.solve());
            CHECK((oracle.best() >= theta || same(again, oracle.best())));
            CHECK(too_high(found(bg.path_bounds()), routes, theta) == 0);
        }
    };
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (unsigned seed = 1; seed <= 12; ++seed) {
            CAPTURE(n_main, seed);
            run(SequentialExecutor{}, n_main, seed);
            run(StdThreadExecutor{}, n_main, seed);
        }
    }
    CHECK(kept_with_drop < kept);
}

TEST_CASE("Symmetric: bounds laid late are those of the solve (#372)") {
    // Between the solve and the first call that needs the backward side, the
    // caller overwrites its costs in place, or asks to stop.
    using BG = BucketGraph<NgPack>;
    int64_t eliminated = 0;
    int fixed = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (unsigned seed = 1; seed <= 8; ++seed) {
            for (const bool costs_at_build : {false, true}) {
                CAPTURE(n_main, seed, costs_at_build);
                Graph g(6, n_main, 18.0);
                fill_with_loop(g, seed, Mode::Symmetric);
                const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
                const std::vector<double> base(g.pv.arc_base_cost,
                                               g.pv.arc_base_cost + g.pv.n_arcs);
                auto options = exact_options<BG>(Mode::Symmetric, n_main);
                options.arc_costs_at_build = costs_at_build;
                const auto stop = [] { return true; };

                BG kept(g.pv, NgPack(g.ng<NgPathResource>(sets)), options);
                BG moved(g.pv, NgPack(g.ng<NgPathResource>(sets)), options);
                std::vector<double> costs = base;
                kept.update_arc_costs(base.data());
                moved.update_arc_costs(costs.data());
                for (int round = 0; round < 2; ++round) {
                    CAPTURE(round);
                    for (BG* bg : {&kept, &moved}) {
                        if (round == 0) {
                            bg->build();
                        } else {
                            bg->reset_elimination();
                        }
                        bg->solve();
                        CHECK(bg->completion_bounds(Direction::Backward).empty());
                    }
                    std::ranges::fill(costs, 1e3);
                    moved.set_interrupt(Interrupt::of(stop), std::chrono::nanoseconds(1));
                    // Fixing first in one round, elimination first in the other.
                    if (round == 0) {
                        CHECK(moved.fix_buckets(0.0) == kept.fix_buckets(0.0));
                    }
                    kept.eliminate_arcs(0.0);
                    moved.eliminate_arcs(0.0);
                    CHECK(moved.eliminated_bucket_arcs() == kept.eliminated_bucket_arcs());
                    eliminated += kept.eliminated_bucket_arcs();
                    fixed += kept.n_fixed_buckets();
                    CHECK(std::ranges::equal(moved.completion_bounds(Direction::Backward),
                                             kept.completion_bounds(Direction::Backward)));
                    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
                        CHECK(arcs_left(moved, g.pv.n_arcs, dir) ==
                              arcs_left(kept, g.pv.n_arcs, dir));
                    }
                    CHECK(found(moved.path_bounds()).through == found(kept.path_bounds()).through);
                    moved.set_interrupt({});
                    costs = base;
                    moved.update_arc_costs(costs.data());
                }
            }
        }
    }
    CHECK(eliminated > 0);
    CHECK(fixed > 0);
}

TEST_CASE("Symmetric: a finished tour ends the completion bound (#388)") {
    // Tour 0-1-0 costs -20. A bound that goes on through the depot takes it
    // again and again, as often as the horizon allows.
    using BG = BucketGraph<NgPack>;
    Graph g(3, 1, 10.0);
    const auto both = [&](int i, int j, double c) {
        g.add(i, j, c, 1.0);
        g.add(j, i, c, 1.0);
    };
    both(0, 1, -10.0);
    both(0, 2, 3.0);
    both(1, 2, 1.0);
    g.finish(0);
    BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))),
          exact_options<BG>(Mode::Symmetric, 1, 1.0));
    bg.build();
    CHECK(best_cost(bg.solve()) == approx(-20.0));
    bg.eliminate_arcs(1e5);  // lays the backward side; removes dead ends alone
    const std::array least = {-20.0, -10.0, -9.0};  // at the depot, a whole tour
    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
        const auto bounds = bg.completion_bounds(dir);
        REQUIRE(std::ssize(bounds) == bg.n_buckets());
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            const Bucket& b = bg.bucket(bi);
            CAPTURE(static_cast<int>(dir), b.vertex, b.lb[0]);
            // Where the rest of the tour fits; elsewhere it may be dearer.
            const bool fits = dir == Direction::Forward ? b.ub[0] <= 8.0 : b.lb[0] >= 2.0;
            const double want = least[static_cast<std::size_t>(b.vertex)];
            CHECK((fits ? bounds[static_cast<std::size_t>(bi)] == approx(want)
                        : bounds[static_cast<std::size_t>(bi)] >= want - kTol));
        }
    }
}

TEST_CASE("Symmetric: laps bound the way back to the depot by its own arc (#388)") {
    // One bucket a vertex, and 1-2-1 gains 2 a lap for a load of 2: at most 10
    // of load before the arc back, which costs 5. Its own load is not counted
    // on top of the 10, which would give -6 and prune less than a bound that
    // goes on through the depot.
    using BG = BucketGraph<NgPack>;
    Graph g(3, 1, 10.0);
    for (const auto& [i, j, c] : {std::tuple{0, 1, 5.0}, {0, 2, 5.0}, {1, 2, -1.0}}) {
        g.add(i, j, c, 1.0);
        g.add(j, i, c, 1.0);
    }
    g.finish(0);
    BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))),
          exact_options<BG>(Mode::Symmetric, 1, 10.0));
    bg.build();
    bg.solve();
    bg.eliminate_arcs(1e5);  // lays the backward side
    REQUIRE(bg.n_buckets() == 3);
    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
        const auto bounds = bg.completion_bounds(dir);
        REQUIRE(bounds.size() == 3);
        for (int bi = 0; bi < 3; ++bi) {
            if (bg.bucket(bi).vertex != 0) {
                CHECK(bounds[static_cast<std::size_t>(bi)] == approx(-5.0));
            }
        }
    }
}

TEST_CASE("Symmetric: a cheap arc of the depot does not price the customers' laps (#390)") {
    // The graph above and a customer 3 that only the depot reaches, at -10 an
    // arc. The labelling's component holds them all, but no lap of 1-2-1 takes
    // the depot's arcs: priced over all of them, the bound at 1 and 2 was -95.
    using BG = BucketGraph<NgPack>;
    Graph g(4, 1, 10.0);
    for (const auto& [i, j, c] :
         {std::tuple{0, 1, 5.0}, {0, 2, 5.0}, {1, 2, -1.0}, {0, 3, -10.0}}) {
        g.add(i, j, c, 1.0);
        g.add(j, i, c, 1.0);
    }
    g.finish(0);
    BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))),
          exact_options<BG>(Mode::Symmetric, 1, 10.0));
    bg.build();
    CHECK(best_cost(bg.solve()) == approx(-20.0));
    bg.eliminate_arcs(1e5);  // lays the backward side
    REQUIRE(bg.n_buckets() == 4);
    const std::array least = {-20.0, -5.0, -5.0, -10.0};
    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
        const auto bounds = bg.completion_bounds(dir);
        REQUIRE(bounds.size() == 4);
        for (int bi = 0; bi < 4; ++bi) {
            CAPTURE(static_cast<int>(dir), bg.bucket(bi).vertex);
            CHECK(bounds[static_cast<std::size_t>(bi)] ==
                  approx(least[static_cast<std::size_t>(bg.bucket(bi).vertex)]));
        }
    }
}

TEST_CASE("Symmetric: an arc into the depot is held against the finished tour alone (#390)") {
    // Every tour through 2 costs 8 or more, but 0-1-0 costs -20: against the
    // depot's own bound its arcs back seemed worth keeping.
    using BG = BucketGraph<NgPack>;
    Graph g(3, 1, 10.0);
    for (const auto& [i, j, c] : {std::tuple{0, 1, -10.0}, {0, 2, 4.0}, {1, 2, 15.0}}) {
        g.add(i, j, c, 1.0);
        g.add(j, i, c, 1.0);
    }
    g.finish(0);
    BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))),
          exact_options<BG>(Mode::Symmetric, 1, 1.0));
    bg.build();
    CHECK(best_cost(bg.solve()) == approx(-20.0));
    bg.eliminate_arcs(-1.0);
    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
        const auto left = arcs_left(bg, g.pv.n_arcs, dir);
        for (int a = 0; a < g.pv.n_arcs; ++a) {
            const auto [tail, head] = dir == Direction::Forward
                                          ? std::pair{g.pv.arc_from[a], g.pv.arc_to[a]}
                                          : std::pair{g.pv.arc_to[a], g.pv.arc_from[a]};
            if (head == 0) {
                CAPTURE(static_cast<int>(dir), tail);
                CHECK((left[static_cast<std::size_t>(a)] > 0) == (tail == 1));
            }
        }
    }
    CHECK(best_cost(bg.solve()) == approx(-20.0));
}

TEST_CASE("Symmetric: a loop at the depot does not end the completion bound (#388)") {
    // A label that took 0-0 has not left the depot yet and goes on (never_left),
    // so the best route takes the loop as often as the load allows and then the
    // tour 0-1-0: 8 * -3 - 20. A bound that ends with the loop sees -20 at most
    // left to gain, and at theta = -25 drops the label after the first loop.
    using BG = BucketGraph<NgPack>;
    Graph g(2, 1, 10.0);
    g.add(0, 1, -10.0, 1.0);
    g.add(1, 0, -10.0, 1.0);
    g.add(0, 0, -3.0, 1.0);
    g.finish(0);
    for (const double step : {1.0, 2.0, 10.0}) {
        for (const bool prune : {false, true}) {
            CAPTURE(step, prune);
            auto options = exact_options<BG>(Mode::Symmetric, 1, step);
            options.theta = -25.0;
            options.completion_prune = prune;
            BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))), options);
            bg.build();
            CHECK(best_cost(bg.solve()) == approx(-44.0));
            REQUIRE(bg.exact_complete());
            bg.eliminate_arcs(-25.0);
            bg.fix_buckets(-25.0);
            CHECK(best_cost(bg.solve()) == approx(-44.0));
        }
    }
}

TEST_CASE("Symmetric: bounds keep the best route beside a loop at the depot (#388)") {
    // The join mirrors a label that took the loop first, so a half that has not
    // taken it needs a bound with the loop after the way back. Against solves
    // without the prune: the walk oracle ends a tour at a loop.
    using BG = BucketGraph<NgPack>;
    int looped = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (unsigned seed = 1; seed <= 25; ++seed) {
            Graph g(6, n_main, 18.0);
            fill_random(g, seed, Mode::Symmetric);
            g.add(0, 0, -2.0, 3.0, 2.0);
            g.finish(0);
            const Sets sets = make_sets(g.n, 3);
            const auto graph = [&](bool prune, double theta) {
                auto options = exact_options<BG>(Mode::Symmetric, n_main);
                options.theta = theta;
                options.completion_prune = prune;
                auto bg = std::make_unique<BG>(g.pv, NgPack(g.ng<NgPathResource>(sets)), options);
                bg->build();
                return bg;
            };
            const auto all = graph(false, 1e6)->solve();
            const double best = best_cost(all);
            for (const auto& p : all) {
                looped += p.reduced_cost == approx(best) && p.arcs.size() > 1 &&
                                  g.pv.arc_to[p.arcs.front()] == 0
                              ? 1
                              : 0;
            }
            CAPTURE(n_main, seed, best);
            const double theta = best + 0.5;  // tight, so that the prune acts
            const auto bg = graph(true, theta);
            CHECK(same(best_cost(bg->solve()), best));
            REQUIRE(bg->exact_complete());
            bg->eliminate_arcs(theta);
            bg->fix_buckets(theta);
            CHECK(same(best_cost(bg->solve()), best));
        }
    }
    CHECK(looped > 0);
}

TEST_CASE("Symmetric: the completion bound prunes beside a very cheap tour (#388)") {
    // 0-1-0 costs -20 and little load; between the others every arc costs. A
    // label more than 20 above the best tour is on no path below theta = 0,
    // which a bound over several tours does not see.
    using BG = BucketGraph<NgPack>;
    Graph g(13, 1, 30.0);
    const auto both = [&](int i, int j, double c) {
        g.add(i, j, c, 1.0);
        g.add(j, i, c, 1.0);
    };
    both(0, 1, -10.0);
    for (int i = 1; i < g.n; ++i) {
        if (i > 1) {
            both(0, i, 4.0 + (0.1 * i));
        }
        for (int j = i + 1; j < g.n; ++j) {
            both(i, j, 3.0 + (0.01 * ((7 * i * j) % 11)));
        }
    }
    g.finish(0);
    const auto created = [&](bool prune) {
        auto options = exact_options<BG>(Mode::Symmetric, 1, 1.0);
        options.theta = -1e-6;
        options.completion_prune = prune;
        BG bg(g.pv, NgPack(g.ng<NgPathResource>(make_sets(g.n, 0))), options);
        bg.build();
        CHECK(best_cost(bg.solve()) == approx(-20.0));
        CHECK(bg.exact_complete());
        return bg.labels_created();
    };
    // 168 against 278 when written; the bound over several tours saved none.
    CHECK(created(true) * 4 < created(false) * 3);
}

TEST_CASE("Symmetric: solves, elimination, fixing and enumeration against all tours (#388)") {
    // Each tour once, whichever way round it was found.
    using Tours = std::vector<std::vector<int>>;
    const auto add_tour = [](Tours& tours, std::vector<int> vertices) {
        std::vector<int> back(vertices.rbegin(), vertices.rend());
        if (back < vertices) {
            vertices.swap(back);
        }
        tours.push_back(std::move(vertices));
    };
    using BG = BucketGraph<NgPack>;
    std::int64_t gone = 0;
    int fixed = 0;
    std::size_t n_tours = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (unsigned seed = 1; seed <= 25; ++seed) {
            Graph g(6, n_main, 18.0);
            fill_with_loop(g, seed, Mode::Symmetric);
            const Sets sets = sets_of(g.n, 3, seed % 2 == 0);
            const auto routes = all_routes(g, sets);
            for (const double theta : {-8.0, 0.0, 8.0}) {
                CAPTURE(n_main, seed, theta);
                double best = INF;
                Tours want;
                for (const Route& route : routes) {
                    if (route.cost() < theta) {
                        best = std::min(best, route.cost());
                        add_tour(want, route.vertices);
                    }
                }
                std::ranges::sort(want);
                want.erase(std::ranges::unique(want).begin(), want.end());
                n_tours += want.size();

                auto options = exact_options<BG>(Mode::Symmetric, n_main);
                options.theta = theta;
                BG bg(g.pv, NgPack(g.ng<NgPathResource>(sets)), options);
                bg.build();
                const auto enumerated = [&] {
                    bg.set_stage(Stage::Enumerate);
                    Tours got;
                    for (const auto& p : bg.solve()) {
                        std::vector<int> vertices{0};
                        for (const int a : p.arcs) {
                            vertices.push_back(g.pv.arc_to[a]);
                        }
                        CHECK(p.reduced_cost == approx(cost_of(g.pv, p.arcs)));
                        add_tour(got, std::move(vertices));
                    }
                    CHECK(bg.enumeration_complete());
                    bg.set_stage(Stage::Exact);
                    std::ranges::sort(got);
                    return got;
                };
                CHECK(enumerated() == want);
                // The first solve on the whole grid, the second on what
                // elimination and fixing at its own theta leave of it.
                for (int round = 0; round < 2; ++round) {
                    CAPTURE(round);
                    CHECK(same(best_cost(bg.solve()), best));
                    REQUIRE(bg.exact_complete());
                    bg.eliminate_arcs(theta);
                    bg.fix_buckets(theta);
                    CHECK(too_high(found(bg.path_bounds()), routes, theta) == 0);
                }
                gone += bg.eliminated_bucket_arcs();
                fixed += bg.n_fixed_buckets();
                CHECK(enumerated() == want);
            }
        }
    }
    CHECK(gone > 0);
    CHECK(fixed > 0);
    CHECK(n_tours > 500);
}

TEST_CASE("path_bounds() is empty when the last labelling proves nothing (#302)") {
    each_case(2, [](Mode mode, int n_main, unsigned seed) {
        using Pack = ResourcePack<NgPathResource, ProbeResource>;
        using BG = BucketGraph<Pack>;
        Graph g(7, n_main, 24.0);
        fill_random(g, seed, mode);
        const Sets sets = make_sets(g.n, 3);
        bool armed = false;
        const Pack pack(g.ng<NgPathResource>(sets), ProbeResource{.armed = &armed});
        BG bg(g.pv, pack, exact_options<BG>(mode, n_main));
        CHECK_FALSE(bg.path_bounds());
        bg.build();
        CHECK_FALSE(bg.path_bounds());
        const auto solved = [&] {
            bg.solve();
            return bg.path_bounds().has_value();
        };
        CHECK(solved());

        bg.update_arc_costs(g.cost.data());
        CHECK_FALSE(bg.path_bounds());
        CHECK(solved());
        bg.reset_elimination();
        CHECK_FALSE(bg.path_bounds());
        CHECK(solved());
        bg.build();
        CHECK_FALSE(bg.path_bounds());
        CHECK(solved());
        bg.set_stage(Stage::Heuristic1);
        CHECK_FALSE(solved());
        // Labels exactly whatever the stage, and leaves the stage alone.
        CHECK(bg.label_path_bounds(INF));
        CHECK(bg.path_bounds());
        CHECK_FALSE(solved());
        bg.set_stage(Stage::Exact);
        CHECK(solved());

        const PathBounds before = found(bg.label_path_bounds(INF));
        armed = true;
        CHECK_THROWS_AS(bg.label_path_bounds(INF), std::runtime_error);
        CHECK_FALSE(bg.path_bounds());
        CHECK_FALSE(bg.exact_complete());
        CHECK_THROWS_AS(bg.solve(), std::runtime_error);
        CHECK_FALSE(bg.path_bounds());
        armed = false;
        const PathBounds after = found(bg.label_path_bounds(INF));
        CHECK(after.through == before.through);
        CHECK(bg.path_bounds());

        // One bucket a vertex, so that the cycles meet in one SCC.
        auto capped_options = exact_options<BG>(mode, n_main, 30.0);
        capped_options.max_scc_labels = 1;
        BG capped(g.pv, pack, capped_options);
        CHECK_FALSE(capped.label_path_bounds(INF));
        CHECK(capped.label_cap_hit());
        CHECK_FALSE(capped.path_bounds());
        auto small_options = exact_options<BG>(mode, n_main);
        small_options.max_label_bytes = 1;
        BG small(g.pv, pack, small_options);
        CHECK_FALSE(small.label_path_bounds(INF));
        CHECK(small.memory_cap_hit());
    });
}

TEST_CASE("Path bounds refuse a pack with a negative domination cost (#302)") {
    using Pack = ResourcePack<ProbeResource>;
    using BG = BucketGraph<Pack>;
    Graph g(5, 1, 14.0);
    fill_random(g, 1, Mode::Bidir);
    const bool armed = false;
    BG bg(g.pv, Pack(ProbeResource{.armed = &armed, .least_domination = -1.0}),
          exact_options<BG>(Mode::Bidir, 1));
    bg.build();
    bg.solve();
    CHECK_THROWS_AS(bg.path_bounds(), std::invalid_argument);
    CHECK_THROWS_AS(bg.label_path_bounds(INF), std::invalid_argument);
    CHECK(bg.exact_complete());  // refused before anything changed
}

TEST_CASE("label_path_bounds() leaves the engine as a solve does (#302)") {
    const auto run = [](auto exec, Mode mode, int n_main, unsigned seed) {
        using BG = BucketGraph<NgPack, decltype(exec)>;
        Graph g(7, n_main, 24.0);
        fill_random(g, seed, mode);
        const Sets sets = make_sets(g.n, 3);
        const NgPack pack(g.ng<NgPathResource>(sets));
        auto options = exact_options<BG>(mode, n_main);
        options.ng_reachability = seed % 2 == 0;
        BG bg(g.pv, pack, options);
        BG fresh(g.pv, pack, options);
        bg.build();
        fresh.build();
        REQUIRE(bg.label_path_bounds(5.0));
        if (mode == Mode::Mono) {
            CHECK(std::ranges::max(arcs_left(bg, g.pv.n_arcs, Direction::Backward)) == 0);
        }

        // The next solve makes the labels of one never asked.
        const double best = best_cost(fresh.solve());
        CHECK(same(best_cost(bg.solve()), best));
        CHECK(bg.labels_created() == fresh.labels_created());
        CHECK(bg.dominance_checks() == fresh.dominance_checks());
        CHECK(bg.midpoint() == fresh.midpoint());
        CHECK(found(bg.path_bounds()).through == found(fresh.path_bounds()).through);

        // Its labels carry elimination and fixing up to the gap, not beyond.
        for (const bool label_based : {false, true}) {
            CAPTURE(label_based);
            bg.reset_elimination();
            const double gap = best < INF ? best + 6.0 : 6.0;
            REQUIRE(bg.label_path_bounds(gap));
            CHECK(bg.midpoint() == fresh.midpoint());
            CHECK(bg.bounds_cover_gap(gap, true));
            CHECK_FALSE(bg.bounds_cover_gap(gap + 1.0));
            if (label_based) {
                bg.eliminate_arcs_label_based(gap);
            } else {
                bg.eliminate_arcs(gap);
            }
            bg.fix_buckets(gap);
            CHECK(bg.eliminated_bucket_arcs() > 0);
            CHECK(same(best_cost(bg.solve()), best));
            const PathBounds kept = found(bg.label_path_bounds(gap));
            NgOracle oracle(g.pv, sets);
            CHECK(arcs_off(kept, least_through(g, oracle)) == 0);
        }
    };
    each_case(8, [&](Mode mode, int n_main, unsigned seed) {
        run(SequentialExecutor{}, mode, n_main, seed);
        run(StdThreadExecutor{}, mode, n_main, seed);
    });
}

TEST_CASE("Path bounds hold for the paths a bucket arc filter allows (#302)") {
    int raised = 0;
    for (const Mode mode : {Mode::Mono, Mode::Bidir}) {
        for (unsigned seed = 1; seed <= 20; ++seed) {
            CAPTURE(static_cast<int>(mode), seed);
            using BG = BucketGraph<NgPack>;
            Graph g(6, 1, 18.0);
            fill_random(g, seed, mode);
            const Sets sets = make_sets(g.n, 3);
            // Forward, one interval of tail loads per arc; backward, all.
            std::mt19937 rng(seed);
            std::uniform_int_distribution<int> end(0, 18);
            std::vector<int> begin{0};
            std::vector<double> lo;
            std::vector<double> hi;
            for (int a = 0; a < g.pv.n_arcs; ++a) {
                const auto [l, h] = std::minmax({end(rng), end(rng)});
                lo.push_back(g.pv.arc_from[a] == 0 ? 0.0 : l);
                hi.push_back(h);
                begin.push_back(a + 1);
            }
            const std::vector<double> none(lo.size(), 0.0);
            const std::vector<double> horizon(lo.size(), 18.0);
            std::vector<Route> allowed = all_routes(g, sets);
            std::erase_if(allowed, [&](const Route& route) {
                for (std::size_t k = 0; k < route.arcs.size(); ++k) {
                    const auto a = static_cast<std::size_t>(route.arcs[k]);
                    if (route.loads[k][0] < lo[a] || route.loads[k][0] > hi[a]) {
                        return true;
                    }
                }
                return false;
            });

            BG bg(g.pv, NgPack(g.ng<NgPathResource>(sets)), exact_options<BG>(mode, 1));
            const PathBounds whole = found(bg.label_path_bounds(INF));
            bg.set_bucket_arc_filter(
                BucketArcFilter{.forward = {.begin = begin, .lo = lo, .hi = hi},
                                .backward = {.begin = begin, .lo = none, .hi = horizon}});
            bg.build();
            bg.solve();
            const PathBounds b = found(bg.path_bounds());
            CHECK(too_high(b, allowed) == 0);
            const PathBounds exact = found(bg.label_path_bounds(INF));
            CHECK(too_high(exact, allowed) == 0);
            for (std::size_t a = 0; a < lo.size(); ++a) {
                raised += exact.through[a] > whole.through[a] + kTol ? 1 : 0;
            }
        }
    }
    CHECK(raised > 50);
}

TEST_CASE("Path bounds where the first main resource falls (#302)") {
    // Bidirectional search turns itself off there (#271).
    for (unsigned seed = 1; seed <= 30; ++seed) {
        CAPTURE(seed);
        using BG = BucketGraph<EmptyPack>;
        Graph g(7, 1, 12.0);
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> cost(-10.0, 10.0);
        std::uniform_int_distribution<int> use(-4, 7);
        for (int i = 0; i < g.n; ++i) {
            for (int j = i + 1; j < g.n; ++j) {
                // Not in one argument list, whose order is the compiler's.
                const int q = use(rng);
                g.add(i, j, cost(rng), q);
            }
        }
        g.use[0][8] = -3.0;
        g.finish(g.n - 1);
        const auto routes = all_routes(g, Sets(static_cast<std::size_t>(g.n)));
        BG bg(g.pv, EmptyPack{}, exact_options<BG>(Mode::Bidir, 1));
        bg.build();
        bg.solve();
        const PathBounds b = found(bg.path_bounds());
        CHECK(too_high(b, routes) == 0);
        const PathBounds exact = found(bg.label_path_bounds(INF));
        CHECK(too_high(exact, routes) == 0);
        CHECK(arcs_off(exact, least_through(g, routes)) == 0);
        CHECK(std::ranges::max(arcs_left(bg, g.pv.n_arcs, Direction::Backward)) == 0);
    }
}

TEST_CASE("Path bounds cover a path whose load rounds past its window (#348)") {
    // In doubles 0.1 + 0.2 is over 0.3, and 0.3 - 0.2 - 0.1 under 0.
    for (const Mode mode : {Mode::Mono, Mode::Bidir}) {
        CAPTURE(static_cast<int>(mode));
        using BG = BucketGraph<EmptyPack>;
        Graph g(3, 1, 0.3);
        g.add(0, 1, -1.0, 0.1);
        g.add(1, 2, -2.0, 0.2);
        g.finish(2);
        BG bg(g.pv, EmptyPack{}, exact_options<BG>(mode, 1, 0.1));
        bg.build();
        REQUIRE(bg.solve().size() == 1);
        for (const double through : found(bg.path_bounds()).through) {
            CHECK(through <= -3.0 + kTol);
        }

        const PathBounds exact = found(bg.label_path_bounds(INF));
        CHECK(exact.through.at(0) == approx(-3.0));
        CHECK(exact.through.at(1) == approx(-3.0));
        CHECK(exact.prefix(1, std::array{0.1}) == approx(-1.0));
        CHECK(exact.prefix(2, std::array{0.3}) == approx(-3.0));
        CHECK(exact.suffix(1, std::array{0.1}) == approx(-2.0));
        CHECK(exact.suffix(0, std::array{0.0}) == approx(-3.0));

        // That labelling is what elimination and fixing now read.
        bg.fix_buckets(-2.5);
        bg.eliminate_arcs(-2.5);
        const auto again = bg.solve();
        REQUIRE(again.size() == 1);
        CHECK(again[0].reduced_cost == approx(-3.0));
    }
}

TEST_CASE("Path bounds charge a rank-1 cut across the join (#302)") {
    int charged = 0;
    each_case(10, [&](Mode mode, int n_main, unsigned seed) {
        using Pack = ResourcePack<NgPathResource, R1CResource>;
        using BG = BucketGraph<Pack>;
        Graph g(6, n_main, 18.0);
        fill_random(g, seed, mode);
        const Sets sets = make_sets(g.n, 3);
        auto routes = all_routes(g, sets);
        const auto free = least_through(g, routes);
        // floor(visits to 1, 2 and 3, halved), at 3 each.
        const std::vector<R1VertexCut> cuts{{.coefficients = {{1, 1}, {2, 1}, {3, 1}},
                                             .denominator = 2,
                                             .memory = {1, 2, 3, 4, 5},
                                             .dual = -3.0}};
        for (Route& route : routes) {
            const auto visits =
                std::ranges::count_if(route.vertices, [](int v) { return v >= 1 && v <= 3; });
            route.costs.back() += 3.0 * std::floor(static_cast<double>(visits) / 2.0);
        }
        const auto least = least_through(g, routes);
        R1CResource r1c;
        r1c.set_cuts(cuts, g.pv);
        BG bg(g.pv, Pack(g.ng<NgPathResource>(sets), std::move(r1c)),
              exact_options<BG>(mode, n_main));
        const PathBounds exact = found(bg.label_path_bounds(INF));
        CHECK(arcs_off(exact, least) == 0);
        bg.solve();
        const PathBounds b = found(bg.path_bounds());
        for (std::size_t a = 0; a < least.size(); ++a) {
            CHECK(b.through[a] <= least[a] + kTol);
            charged += least[a] > free[a] + kTol ? 1 : 0;
        }
    });
    CHECK(charged > 100);
}

TEST_CASE("Solver: path bounds between solves and eliminations (#302)") {
    each_case(8, [](Mode mode, int n_main, unsigned seed) {
        using S = Solver<NgPack>;
        Graph g(6, n_main, 18.0);
        fill_random(g, seed, mode);
        const Sets sets = make_sets(g.n, 3);
        const auto routes = all_routes(g, sets);
        const auto least = least_through(g, routes);
        const double best = std::ranges::min(least);
        S solver(g.pv, NgPack(g.ng<NgPathResource>(sets)),
                 {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                  .bidirectional = mode != Mode::Mono,
                  .symmetric = mode == Mode::Symmetric,
                  .theta = 1e6});
        solver.set_stage(Stage::Exact);
        solver.build();
        CHECK_FALSE(solver.path_bounds());
        CHECK(same(best_cost(solver.solve()), best));
        CHECK(solver.path_bounds());

        const PathBounds exact = found(solver.label_path_bounds(2.0));
        CHECK(arcs_off(exact, least) == 0);
        CHECK(solver.exact_complete());
        // Past the gap those labels cover, elimination labels again.
        solver.eliminate_arcs(8.0);
        solver.fix_buckets(8.0);
        const PathBounds b = found(solver.path_bounds());
        CHECK(b.valid_below >= 8.0);
        CHECK(too_high(b, routes, 8.0) == 0);
        const PathBounds again = found(solver.label_path_bounds(8.0));
        CHECK(arcs_off(again, least) == 0);

        // New costs: nothing until they are labelled, no solve needed.
        std::vector<double> dearer = g.cost;
        for (double& c : dearer) {
            c += 1.0;
        }
        solver.reset_elimination();
        solver.update_arc_costs(dearer);
        CHECK_FALSE(solver.path_bounds());
        std::vector<Route> repriced = routes;
        for (Route& route : repriced) {
            for (std::size_t k = 0; k < route.costs.size(); ++k) {
                route.costs[k] += static_cast<double>(k);
            }
        }
        const PathBounds fresh = found(solver.label_path_bounds(INF));
        CHECK(arcs_off(fresh, least_through(g, repriced)) == 0);
        CHECK(too_high(fresh, repriced) == 0);
    });
}
