// Options::cross_join in bidirectional mode (#357), as test_cross_join.cpp has
// it in symmetric mode.
//
// Here a path has one orientation, its forward label below the midpoint and a
// backward one past it. So with dominance off the paths returned show both
// mistakes there are: an arc across the midpoint that neither labelling nor the
// join takes, and one that both take. The engine drops repeats only where an
// arc has several jump arcs out of a bucket; elsewhere the joins are counted
// too, one a path.

#include "never_dominates.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <random>
#include <ranges>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace bgspprc;
using keep_all::NeverDominates;

namespace {

using NgPack = ResourcePack<NgPathResource>;
using KeepAllPack = ResourcePack<NgPathResource, NeverDominates>;
using Load = std::array<double, 2>;

std::size_t idx(int i) {
    return static_cast<std::size_t>(i);
}

/// An s-t instance: the source is vertex 0 and the sink n - 1. An arc and the
/// one back cost and consume differently, and each vertex has its own windows.
struct Instance {
    int n = 0;
    int n_main = 1;
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> use, lb, ub;
    std::vector<std::vector<int>> arc;  // [i][j], -1 for none
    std::vector<std::vector<int>> ng;

    Instance(int n_vertices, int n_resources, Load horizon)
        : n(n_vertices),
          n_main(n_resources),
          arc(idx(n_vertices), std::vector<int>(idx(n_vertices), -1)),
          ng(idx(n_vertices)) {
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(idx(n), 0.0);
            ub[r].assign(idx(n), horizon[r]);
        }
    }

    void add_arc(int i, int j, double c, double use0, double use1 = 0.0) {
        arc[idx(i)][idx(j)] = static_cast<int>(from.size());
        from.push_back(i);
        to.push_back(j);
        cost.push_back(c);
        use[0].push_back(use0);
        use[1].push_back(use1);
    }

    void fill_ng() {
        for (int v = 1; v + 1 < n; ++v) {
            for (int u = 1; u + 1 < n; ++u) {
                ng[idx(v)].push_back(u);
            }
        }
    }

    [[nodiscard]] int n_arcs() const { return static_cast<int>(from.size()); }

    [[nodiscard]] NgPathResource ng_resource() const {
        return {n, n_arcs(), from.data(), to.data(), ng};
    }

    /// The forward load at j of a path that is at `load` before arc a.
    [[nodiscard]] Load after(const Load& load, int a) const {
        Load out{};
        for (std::size_t r = 0; r < 2; ++r) {
            out[r] = std::max(load[r] + use[r][idx(a)], lb[r][idx(to[idx(a)])]);
        }
        return out;
    }

    /// The backward load at i of a path that is at `load` after arc a.
    [[nodiscard]] Load before(const Load& load, int a) const {
        Load out{};
        for (std::size_t r = 0; r < 2; ++r) {
            out[r] = std::min(load[r] - use[r][idx(a)], ub[r][idx(from[idx(a)])]);
        }
        return out;
    }

    [[nodiscard]] bool fits(const Load& load, int v) const {
        for (std::size_t r = 0; std::cmp_less(r, n_main); ++r) {
            if (over_window(load[r], ub[r][idx(v)])) {
                return false;
            }
        }
        return true;
    }
};

/// An instance's view with the arrays it borrows from it.
struct View {
    std::array<const double*, 2> use{}, lb{}, ub{};
    ProblemView pv;

    explicit View(const Instance& in) {
        for (std::size_t r = 0; r < 2; ++r) {
            use[r] = in.use[r].data();
            lb[r] = in.lb[r].data();
            ub[r] = in.ub[r].data();
        }
        pv.n_vertices = in.n;
        pv.source = 0;
        pv.sink = in.n - 1;
        pv.n_arcs = in.n_arcs();
        pv.arc_from = in.from.data();
        pv.arc_to = in.to.data();
        pv.arc_base_cost = in.cost.data();
        pv.n_resources = in.n_main;
        pv.n_main_resources = in.n_main;
        pv.arc_resource = use.data();
        pv.vertex_lb = lb.data();
        pv.vertex_ub = ub.data();
    }
    View(const View&) = delete;
    View& operator=(const View&) = delete;
};

struct Shape {
    int n_main = 1;
    bool full_ng = true;   // only elementary paths
    bool tenths = false;   // loads and windows a tenth as large, so they round
    bool windows = false;  // half the customers get a window, many open late
    bool zeros = false;    // a third of the arcs consume nothing; only with full_ng
};

/// Random arcs with small whole loads, so that many paths reach the midpoint
/// exactly.
Instance random_instance(int seed, const Shape& shape) {
    const double unit = shape.tenths ? 10.0 : 1.0;
    std::mt19937 rng(static_cast<unsigned>(seed));
    auto pick = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
    const int n = pick(5, 7);
    const std::array<int, 2> horizon = {2 * pick(9, 20), 2 * pick(9, 20)};
    Instance in(n, shape.n_main, {horizon[0] / unit, horizon[1] / unit});
    for (int v = 1; shape.windows && v + 1 < n; ++v) {
        for (std::size_t r = 0; r < 2; ++r) {
            if (pick(0, 1) == 0) {
                const int opens = pick(0, 3 * horizon[r] / 4);
                in.lb[r][idx(v)] = opens / unit;
                in.ub[r][idx(v)] = pick(opens, horizon[r]) / unit;
            }
        }
    }
    for (int i = 0; i + 1 < n; ++i) {
        for (int j = 1; j < n; ++j) {
            const bool needed = i == 0 && j == 1;  // no graph without an arc out
            if (i == j || (!needed && pick(0, 9) == 0)) {
                continue;
            }
            auto use = [&] { return shape.zeros && pick(0, 2) == 0 ? 0.0 : 2 * pick(1, 7) / unit; };
            const double use0 = use();
            in.add_arc(i, j, pick(-50, 50), use0, use());
        }
    }
    if (shape.full_ng) {
        in.fill_ng();
    } else {
        for (int v = 1; v + 1 < n; ++v) {
            for (int u = 1; u + 1 < n; ++u) {
                if (u == v || pick(0, 2) == 0) {
                    in.ng[idx(v)].push_back(u);
                }
            }
        }
    }
    return in;
}

struct Found {
    int times = 0;
    double cost = 0.0;
};
using Paths = std::map<std::vector<int>, Found>;  // by vertices

template <typename Path>
Paths paths_of(const std::vector<Path>& paths) {
    Paths out;
    for (const auto& p : paths) {
        Found& f = out[p.vertices];
        ++f.times;
        f.cost = p.reduced_cost;
    }
    return out;
}

double best(const Paths& paths) {
    double b = INF;
    for (const auto& [v, f] : paths) {
        b = std::min(b, f.cost);
    }
    return b;
}

/// Whether two costs are the same, both INF for no path included.
bool same_cost(double a, double b) {
    return a == b || std::abs(a - b) < 1e-6;
}

bool each_once(const Paths& paths) {
    return std::ranges::all_of(paths, [](const auto& p) { return p.second.times == 1; });
}

bool same_paths(const Paths& a, const Paths& b) {
    return std::ranges::equal(a, b, [](const auto& x, const auto& y) {
        return x.first == y.first && same_cost(x.second.cost, y.second.cost);
    });
}

/// Whether each path is one of `all`, at its cost there.
bool among(const Paths& paths, const Paths& all) {
    return std::ranges::all_of(paths, [&](const auto& p) {
        const auto it = all.find(p.first);
        return it != all.end() && same_cost(it->second.cost, p.second.cost);
    });
}

Paths within(const Paths& paths, double gap) {
    Paths out;
    std::ranges::copy_if(paths, std::inserter(out, out.end()),
                         [&](const auto& p) { return p.second.cost < gap; });
    return out;
}

void extend_walk(const Instance& in, std::vector<int>& walk, double cost, const Load& load,
                 Paths& out) {
    const int v = walk.back();
    if (v == in.n - 1) {
        out[walk] = {.times = 1, .cost = cost};
        return;
    }
    for (int j = 1; j < in.n; ++j) {
        const int a = in.arc[idx(v)][idx(j)];
        if (a < 0 || std::ranges::contains(walk, j)) {
            continue;
        }
        const Load next = in.after(load, a);
        if (!in.fits(next, j)) {
            continue;
        }
        walk.push_back(j);
        extend_walk(in, walk, cost + in.cost[idx(a)], next, out);
        walk.pop_back();
    }
}

/// Every elementary path.
Paths brute_force(const Instance& in) {
    Paths out;
    std::vector<int> walk{0};
    extend_walk(in, walk, 0.0, {0.0, 0.0}, out);
    return out;
}

struct Solved {
    Paths paths;
    int64_t joins = 0;
    int64_t created = 0;
    bool exact = false;
    bool complete = false;  // enumeration_complete()
    bool active = false;
};

template <typename BG>
Solved solve_on(BG& bg) {
    Solved out;
    out.paths = paths_of(bg.solve());
    out.joins = bg.path_candidates();
    out.created = bg.labels_created();
    out.exact = bg.exact_complete();
    out.complete = bg.enumeration_complete();
    out.active = bg.cross_join_active();
    return out;
}

template <typename Options>
void set_bidirectional(Options& o, bool cross) {
    o.theta = 1e9;
    o.bidirectional = true;
    o.stage = Stage::Exact;
    o.cross_join = cross;
}

/// One solve in bidirectional mode, Stage::Exact unless `set`, called with the
/// options, says otherwise.
template <typename Pack, typename Set, typename Exec = SequentialExecutor>
Solved solve(const Instance& in, const Pack& pack, bool cross, Set set, Exec exec = {}) {
    const View view(in);
    typename BucketGraph<Pack, Exec>::Options o;
    set_bidirectional(o, cross);
    set(o);
    BucketGraph<Pack, Exec> bg(view.pv, pack, o, std::move(exec));
    bg.build();
    return solve_on(bg);
}

constexpr auto kAsIs = [](auto&) {};

TEST_CASE("cross_join bidir: the paths without it and of a brute force, each once (#357)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    std::size_t paths = 0;
    auto run = [&]<typename Exec>(Exec exec, Shape shape) {
        CAPTURE(shape.tenths, shape.windows, shape.zeros);
        const double unit = shape.tenths ? 10.0 : 1.0;
        for (shape.n_main = 1; shape.n_main <= 2; ++shape.n_main) {
            for (int seed = 0; seed < 100; ++seed) {
                shape.full_ng = shape.zeros || seed % 2 == 0;
                const Instance in = random_instance(seed, shape);
                const KeepAllPack pack(in.ng_resource(), NeverDominates{});
                for (const double step : {1.0 / unit, 7.0 / unit}) {
                    for (const double mid_frac : {0.0, 0.3, 0.5, 0.7}) {
                        CAPTURE(shape.n_main, seed, step, mid_frac);
                        const bool from_backward = seed % 4 < 2;  // #376
                        auto set = [&](auto& o) {
                            o.bucket_steps = {step, shape.n_main == 2 ? step : 0.0};
                            o.mid_frac = mid_frac;
                            o.completion_from_backward = from_backward;
                        };
                        const Solved off = solve(in, pack, false, set, exec);
                        const Solved on = solve(in, pack, true, set, exec);
                        CHECK(off.exact);
                        CHECK(on.exact);
                        CHECK_FALSE(off.active);
                        CHECK(on.active);
                        CHECK(each_once(off.paths));
                        CHECK(each_once(on.paths));
                        CHECK(same_paths(on.paths, off.paths));
                        CHECK(std::cmp_equal(on.joins, on.paths.size()));
                        if (shape.full_ng) {
                            CHECK(same_paths(on.paths, brute_force(in)));
                        }
                        // That bound counts the joins of either mode, so one may
                        // prune a label the other keeps.
                        CHECK((from_backward || on.created <= off.created));
                        created_off += off.created;
                        created_on += on.created;
                        paths += on.paths.size();
                    }
                }
            }
        }
    };
    run(SequentialExecutor{}, {});
    run(SequentialExecutor{}, {.tenths = true});
    run(SequentialExecutor{}, {.windows = true});
    run(SequentialExecutor{}, {.tenths = true, .windows = true});
    run(SequentialExecutor{}, {.windows = true, .zeros = true});
    run(StdThreadExecutor{}, {});
    run(StdThreadExecutor{}, {.tenths = true, .windows = true});
    CHECK(paths > 0);
    CHECK(created_on < created_off);
}

TEST_CASE("cross_join bidir: keeps the best path under dominance, with fewer labels (#357)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    auto run = [&]<typename Exec>(Exec exec) {
        for (int seed = 0; seed < 200; ++seed) {
            const Shape shape{.n_main = 1 + seed / 2 % 2,
                              .full_ng = seed % 2 == 0,
                              .tenths = seed % 3 == 0,
                              .windows = seed % 5 < 3};
            const Instance in = random_instance(seed, shape);
            const NgPack pack(in.ng_resource());
            const double opt = best(solve(in, pack, false, kAsIs, exec).paths);
            if (shape.full_ng) {
                CHECK(same_cost(opt, best(brute_force(in))));
            }
            for (const int max_paths : {0, 1, 3}) {
                for (const bool prune : {false, true}) {
                    for (const bool drop : {false, true}) {
                        CAPTURE(seed, max_paths, prune, drop);
                        auto set = [&](auto& o) {
                            o.max_paths = max_paths;
                            o.completion_prune = prune;
                            o.arrival_prune = prune;
                            o.drop_below_midpoint = drop;
                            // The prune only bites below a cutoff near the optimum.
                            o.theta = prune && opt < INF ? opt + 5.0 : 1e9;
                        };
                        const Solved off = solve(in, pack, false, set, exec);
                        const Solved on = solve(in, pack, true, set, exec);
                        CHECK(on.active);
                        CHECK(on.exact);
                        CHECK(each_once(on.paths));
                        CHECK(same_cost(best(on.paths), opt));
                        CHECK((max_paths == 0 || std::cmp_less_equal(on.paths.size(), max_paths)));
                        created_off += off.created;
                        created_on += on.created;
                    }
                }
            }
        }
    };
    run(SequentialExecutor{});
    run(StdThreadExecutor{});
    CHECK(created_on < created_off);
}

// Vertex 2 opens past the midpoint, so the arc into it crosses whatever the
// label before it has consumed: the join must not start at the buckets just
// below the midpoint, where labels that cross by their load alone are.
TEST_CASE("cross_join bidir: a path taken past the midpoint by a late window is kept (#357)") {
    Instance in(4, 1, {100.0, 0.0});
    for (int i = 0; i < 3; ++i) {
        in.add_arc(i, i + 1, -1.0, 10.0);
    }
    in.lb[0][2] = 60.0;
    in.fill_ng();
    const NgPack pack(in.ng_resource());
    for (const bool cross : {false, true}) {
        for (const double step : {5.0, 100.0}) {
            CAPTURE(cross, step);
            const Solved s = solve(in, pack, cross, [&](auto& o) { o.bucket_steps = {step, 0.0}; });
            CHECK(s.exact);
            CHECK(s.active == cross);
            CHECK(each_once(s.paths));
            CHECK(same_cost(best(s.paths), -3.0));
        }
    }
}

// A label a cap left unextended is joined across every arc, not only those
// that cross the midpoint, as without the option.
TEST_CASE("cross_join bidir: labels a cap left are joined below the midpoint too (#357)") {
    enum class Cap : std::uint8_t { SccLabels, EnumLabels, MaxPaths };
    SECTION("no arc crosses: the same paths as without it") {
        Instance in(6, 1, {1000.0, 0.0});
        for (int i = 0; i < 5; ++i) {
            for (int j = 1; j < 6; ++j) {
                if (i != j) {
                    in.add_arc(i, j, -1.0 - (i * j), 1.0);
                }
            }
        }
        in.fill_ng();
        const KeepAllPack pack(in.ng_resource(), NeverDominates{});
        const std::size_t all = brute_force(in).size();
        for (const Cap kind : {Cap::SccLabels, Cap::EnumLabels, Cap::MaxPaths}) {
            std::size_t joined = 0;
            for (int cap = 1; cap <= 40; ++cap) {
                CAPTURE(static_cast<int>(kind), cap);
                auto set = [&](auto& o) {
                    if (kind == Cap::SccLabels) {
                        o.max_scc_labels = cap;
                        return;
                    }
                    o.stage = Stage::Enumerate;
                    (kind == Cap::EnumLabels ? o.max_enum_labels : o.max_paths) = cap;
                };
                const Solved off = solve(in, pack, false, set);
                const Solved on = solve(in, pack, true, set);
                CHECK(on.active);
                CHECK(on.exact == off.exact);
                CHECK(on.complete == off.complete);
                CHECK(on.created == off.created);
                CHECK(on.joins == off.joins);
                CHECK(each_once(on.paths));
                CHECK(same_paths(on.paths, off.paths));
                joined += on.paths.size() < all ? on.paths.size() : 0;
            }
            CHECK(joined > 0);
        }
    }
    SECTION("some do: every path returned is one, and once") {
        int cut = 0;
        for (int seed = 0; seed < 200; ++seed) {
            const Instance in =
                random_instance(seed, {.n_main = 1 + seed % 2, .windows = seed % 4 < 2});
            const KeepAllPack pack(in.ng_resource(), NeverDominates{});
            const Paths all = brute_force(in);
            for (const Cap kind : {Cap::SccLabels, Cap::EnumLabels}) {
                for (const int cap : {1, 3, 6, 12, 25}) {
                    CAPTURE(seed, static_cast<int>(kind), cap);
                    const Solved on = solve(in, pack, true, [&](auto& o) {
                        // A bucket per vertex, so most labels are in one SCC,
                        // which the cap counts by.
                        o.bucket_steps = {100.0, seed % 2 == 1 ? 100.0 : 0.0};
                        if (kind == Cap::SccLabels) {
                            o.max_scc_labels = cap;
                        } else {
                            o.stage = Stage::Enumerate;
                            o.max_enum_labels = cap;
                        }
                    });
                    CHECK(each_once(on.paths));
                    CHECK(among(on.paths, all));
                    const bool whole = kind == Cap::SccLabels ? on.exact : on.complete;
                    if (whole) {
                        CHECK(same_paths(on.paths, all));
                    }
                    cut += whole ? 0 : 1;
                }
            }
        }
        CHECK(cut > 100);
    }
}

TEST_CASE("cross_join bidir: an enumeration returns the paths it does without it (#357)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    int cut = 0;
    int whole = 0;  // complete, with a max_paths set and a path to return
    auto run = [&]<typename Exec>(Exec exec) {
        for (int seed = 0; seed < 120; ++seed) {
            const Shape shape{.n_main = 1 + seed / 2 % 2,
                              .full_ng = seed % 2 == 0,
                              .tenths = seed % 3 == 0,
                              .windows = seed % 5 < 3};
            const Instance in = random_instance(seed, shape);
            const NgPack pack(in.ng_resource());
            auto options = [&](double theta, int max_paths) {
                return [=](auto& o) {
                    o.stage = Stage::Enumerate;
                    o.theta = theta;
                    o.max_paths = max_paths;
                    o.mid_frac = seed % 7 < 3 ? 0.0 : 0.4;
                };
            };
            const Paths every = solve(in, pack, false, options(1e9, 0), exec).paths;
            if (shape.full_ng) {
                CHECK(same_paths(every, brute_force(in)));
            }
            const double opt = every.empty() ? 0.0 : best(every);
            for (const double theta : {1e9, opt + 30.5, opt + 5.5}) {
                const Paths want = within(every, theta);
                const int n = static_cast<int>(want.size());
                for (const int max_paths : {0, 1, n / 2, n, n + 1}) {
                    CAPTURE(seed, theta, max_paths);
                    const Solved off = solve(in, pack, false, options(theta, max_paths), exec);
                    const Solved on = solve(in, pack, true, options(theta, max_paths), exec);
                    CHECK(on.active);
                    CHECK(on.complete == off.complete);
                    CHECK(each_once(on.paths));
                    CHECK(among(on.paths, want));
                    CHECK(on.created <= off.created);
                    created_off += off.created;
                    created_on += on.created;
                    if (max_paths == 0) {
                        CHECK(on.complete);
                        CHECK(on.joins == n);
                    }
                    if (on.complete) {
                        CHECK(same_paths(on.paths, want));
                        whole += max_paths > 0 && n > 0 ? 1 : 0;
                    } else {
                        CHECK(std::cmp_less_equal(on.paths.size(), max_paths));
                        ++cut;
                    }
                }
            }
        }
    };
    run(SequentialExecutor{});
    run(StdThreadExecutor{});
    CHECK(cut > 0);
    CHECK(whole > 0);
    CHECK(created_on < created_off);
}

// The injection and the join must not both take a warm label across the
// midpoint, nor both leave it. With mid_frac 0 the midpoint has moved since the
// warm labels were made, and so has which arcs cross it.
TEST_CASE("cross_join bidir: a warm-started solve returns what a cold one does (#357)") {
    int moved = 0;
    auto run = [&]<typename Exec>(Exec exec) {
        for (int seed = 0; seed < 100; ++seed) {
            const Instance in = random_instance(seed, {.n_main = 1 + seed / 2 % 2,
                                                       .full_ng = seed % 2 == 0,
                                                       .tenths = seed % 3 == 0,
                                                       .windows = seed % 5 < 3});
            std::mt19937 rng(static_cast<unsigned>(seed));
            std::vector<double> cost = in.cost;
            std::ranges::generate(cost,
                                  [&] { return std::uniform_int_distribution<int>(-50, 50)(rng); });
            Instance later = in;
            later.cost = cost;
            for (const Stage from : {Stage::Heuristic1, Stage::Exact, Stage::Enumerate}) {
                for (const double fraction : {0.3, 1.0}) {
                    CAPTURE(seed, static_cast<int>(from), fraction);
                    auto check = [&]<typename Pack>(const Pack& pack) {
                        const View view(in);
                        typename BucketGraph<Pack, Exec>::Options o;
                        set_bidirectional(o, true);
                        o.stage = from;
                        o.mid_frac = seed % 4 < 3 ? 0.0 : 0.5;
                        BucketGraph<Pack, Exec> bg(view.pv, pack, o, exec);
                        bg.build();
                        (void)bg.solve();
                        const double mid = bg.labelled_midpoint();
                        bg.save_warm_labels(fraction);
                        bg.update_arc_costs(cost.data());
                        bg.set_stage(Stage::Exact);
                        const Solved warm = solve_on(bg);
                        moved += bg.labelled_midpoint() == mid ? 0 : 1;
                        const Solved cold = solve(later, pack, false, kAsIs, exec);
                        CHECK(warm.active);
                        CHECK(warm.exact);
                        CHECK(each_once(warm.paths));
                        if constexpr (std::is_same_v<Pack, KeepAllPack>) {
                            CHECK(same_paths(warm.paths, cold.paths));
                        } else {
                            CHECK(same_cost(best(warm.paths), best(cold.paths)));
                        }
                    };
                    check(KeepAllPack(in.ng_resource(), NeverDominates{}));
                    check(NgPack(in.ng_resource()));
                }
            }
        }
    };
    run(SequentialExecutor{});
    run(StdThreadExecutor{});
    CHECK(moved > 0);
}

/// The bucket of vertex v that a load lies in: a vertex's last bucket along a
/// resource is closed, every other one open above.
template <typename BG>
int bucket_at(const BG& bg, const Instance& in, int v, const Load& load) {
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        const Bucket& b = bg.bucket(bi);
        bool inside = b.vertex == v;
        for (std::size_t r = 0; inside && std::cmp_less(r, in.n_main); ++r) {
            const double ub = in.ub[r][idx(v)];
            inside = (b.lb[r] <= load[r] || b.lb[r] <= in.lb[r][idx(v)]) &&
                     (load[r] < b.ub[r] || (b.ub[r] >= ub && !over_window(load[r], ub)));
        }
        if (inside) {
            return bi;
        }
    }
    return -1;
}

/// What a graph lacks of a path in one direction: the buckets its loads lie in
/// that are fixed, and its arcs missing at the bucket the path takes them from.
struct Lost {
    int buckets = 0;
    int arcs = 0;
};

template <typename BG>
void add_lost(const BG& bg, const Instance& in, const std::vector<int>& path, Direction dir,
              Lost& lost) {
    const bool forward = dir == Direction::Forward;
    std::vector<int> walk = path;
    Load load{};
    if (!forward) {
        std::ranges::reverse(walk);
        load = {in.ub[0].back(), in.ub[1].back()};
    }
    for (std::size_t i = 0; i < walk.size(); ++i) {
        const int bi = bucket_at(bg, in, walk[i], load);
        REQUIRE(bi >= 0);
        lost.buckets += bg.is_bucket_fixed(bi) ? 1 : 0;
        if (i + 1 == walk.size()) {
            break;
        }
        const int a = forward ? in.arc[idx(walk[i])][idx(walk[i + 1])]
                              : in.arc[idx(walk[i + 1])][idx(walk[i])];
        const auto arcs = bg.bucket_arcs(bi, dir);
        lost.arcs +=
            std::ranges::any_of(arcs, [&](const BucketArc& ba) { return ba.arc_id == a; }) ? 0 : 1;
        load = forward ? in.after(load, a) : in.before(load, a);
    }
}

/// The jump arcs of a graph, in both directions.
struct Jumps {
    int64_t backward = 0;
    bool several = false;  // some arc has more than one out of a bucket
};

template <typename BG>
Jumps jumps_of(const BG& bg) {
    Jumps out;
    for (const Direction dir : {Direction::Forward, Direction::Backward}) {
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            std::vector<int> arcs;
            for (const JumpArc& ja : bg.jump_arcs(bi, dir)) {
                out.several = out.several || std::ranges::contains(arcs, ja.arc_id);
                arcs.push_back(ja.arc_id);
            }
            out.backward += dir == Direction::Backward ? std::ssize(arcs) : 0;
        }
    }
    return out;
}

/// Whether there are bounds, and no arc's is over the cost of a path that uses it.
bool bounds_hold(const std::optional<PathBounds>& bounds, const Instance& in, const Paths& paths) {
    if (!bounds) {
        return false;
    }
    return std::ranges::all_of(paths, [&](const auto& p) {
        const std::vector<int>& v = p.first;
        for (std::size_t i = 0; i + 1 < v.size(); ++i) {
            const int a = in.arc[idx(v[i])][idx(v[i + 1])];
            if (bounds->through[idx(a)] > p.second.cost + 1e-6) {
                return false;
            }
        }
        return true;
    });
}

enum class Eliminate : std::uint8_t { No, ByBounds, ByLabels };

// Past the midpoint such a solve has no forward label at all, so c_best there
// is INF: read as proof it would rule out buckets that a path within the gap
// passes. Every path of the brute force is looked up, in both directions, and
// label_path_bounds(), which labels every load, has to allow each. With
// mid_frac 0 the midpoint moves between the rounds, so elimination reads
// labels made for another midpoint than the next solve's.
TEST_CASE("cross_join bidir: elimination and fixing keep every path within the gap (#357)") {
    int64_t fixed = 0;
    int64_t eliminated = 0;
    int64_t backward_jumps = 0;
    int64_t joined_by_jumps = 0;  // solves whose joins were counted, with backward jump arcs
    int moved = 0;
    auto run = [&]<typename Pack, typename Exec>(const Pack& pack, Exec exec, const Instance& in,
                                                 const Paths& all, bool fix, Eliminate eliminate,
                                                 auto set) {
        const View view(in);
        const double opt = best(all);
        typename BucketGraph<Pack, Exec>::Options o;
        set_bidirectional(o, true);
        set(o);
        BucketGraph<Pack, Exec> bg(view.pv, pack, o, std::move(exec));
        bg.build();
        double mid = bg.labelled_midpoint();
        int round = 0;
        for (const double over : {20.5, 0.5, 0.5}) {
            CAPTURE(over);
            const double gap = opt + over;
            const Jumps jumps = jumps_of(bg);
            const Solved s = solve_on(bg);
            CHECK(s.active);
            CHECK(s.exact);
            CHECK(each_once(s.paths));
            if (!jumps.several) {  // else the engine may join a path twice, and drops one
                CHECK(std::cmp_equal(s.joins, s.paths.size()));
                joined_by_jumps += jumps.backward > 0 && s.joins > 0 ? 1 : 0;
            }
            CHECK(same_cost(best(s.paths), opt));
            if constexpr (std::is_same_v<Pack, KeepAllPack>) {
                CHECK(same_paths(within(s.paths, gap), within(all, gap)));
            }
            moved += round++ > 0 && bg.labelled_midpoint() != mid ? 1 : 0;
            mid = bg.labelled_midpoint();
            REQUIRE(bg.bounds_cover_gap(gap));
            if (fix) {
                bg.fix_buckets(gap);
            }
            if (eliminate == Eliminate::ByBounds) {
                bg.eliminate_arcs(gap);
            } else if (eliminate == Eliminate::ByLabels) {
                bg.eliminate_arcs_label_based(gap);
            }
            Lost forward;
            Lost backward;
            for (const auto& [path, f] : within(all, gap)) {
                add_lost(bg, in, path, Direction::Forward, forward);
                add_lost(bg, in, path, Direction::Backward, backward);
            }
            CHECK(forward.buckets == 0);
            CHECK(forward.arcs == 0);
            CHECK(backward.buckets == 0);
            CHECK(backward.arcs == 0);
            backward_jumps += jumps_of(bg).backward;
            bg.set_theta(gap);
        }
        CHECK(same_cost(best(solve_on(bg).paths), opt));
        CHECK(bounds_hold(bg.label_path_bounds(opt + 0.5), in, within(all, opt + 0.5)));
        bg.set_stage(Stage::Enumerate);
        CHECK(same_paths(solve_on(bg).paths, within(all, opt + 0.5)));
        fixed += bg.n_fixed_buckets();
        eliminated += bg.eliminated_bucket_arcs();
    };
    for (int seed = 0; seed < 48; ++seed) {
        const Shape shape{
            .n_main = 1 + seed % 2, .tenths = seed % 3 == 0, .windows = seed / 2 % 2 == 0};
        const Instance in = random_instance(seed, shape);
        const Paths all = brute_force(in);
        if (all.empty()) {
            continue;
        }
        const NgPack dominating(in.ng_resource());
        const KeepAllPack keeping(in.ng_resource(), NeverDominates{});
        for (const double whole_step : {1.0, 2.0, 7.0}) {
            const double step = shape.tenths ? whole_step / 10.0 : whole_step;
            for (const bool no_jump_arcs : {false, true}) {
                for (const auto& [fix, eliminate] :
                     {std::pair(true, Eliminate::No), std::pair(false, Eliminate::ByBounds),
                      std::pair(false, Eliminate::ByLabels), std::pair(true, Eliminate::ByBounds),
                      std::pair(true, Eliminate::ByLabels)}) {
                    for (const double mid_frac : {0.0, 0.6}) {
                        for (const bool drop : {false, true}) {
                            CAPTURE(seed, step, no_jump_arcs, fix, static_cast<int>(eliminate),
                                    mid_frac, drop);
                            auto set = [&](auto& o) {
                                o.bucket_steps = {step, shape.n_main == 2 ? step : 0.0};
                                o.no_jump_arcs = no_jump_arcs;
                                o.mid_frac = mid_frac;
                                o.drop_below_midpoint = drop;
                            };
                            run(dominating, SequentialExecutor{}, in, all, fix, eliminate, set);
                            run(keeping, SequentialExecutor{}, in, all, fix, eliminate, set);
                            if (seed % 8 == 0) {
                                run(dominating, StdThreadExecutor{}, in, all, fix, eliminate, set);
                            }
                        }
                    }
                }
            }
        }
    }
    CHECK(fixed > 0);
    CHECK(eliminated > 0);
    CHECK(backward_jumps > 0);
    CHECK(joined_by_jumps > 0);
    CHECK(moved > 0);
}

TEST_CASE("cross_join bidir: no effect in the heuristic stages or forward only (#357)") {
    for (int seed = 0; seed < 30; ++seed) {
        CAPTURE(seed);
        Instance in = random_instance(seed, {.windows = seed % 2 == 0});
        const NgPack pack(in.ng_resource());
        auto check_same = [&](Stage stage) {
            CAPTURE(static_cast<int>(stage));
            auto set = [&](auto& o) { o.stage = stage; };
            const Solved off = solve(in, pack, false, set);
            const Solved on = solve(in, pack, true, set);
            CHECK_FALSE(on.active);
            CHECK(on.created == off.created);
            CHECK(each_once(on.paths));
            CHECK(same_paths(on.paths, off.paths));
        };
        check_same(Stage::Heuristic1);
        check_same(Stage::Heuristic2);
        // An arc that gives some of resource 0 back: labelled forward only
        // (#271), so nothing is joined.
        in.use[0][0] = -1.0;
        check_same(Stage::Exact);
        check_same(Stage::Enumerate);
    }
}

TEST_CASE("cross_join bidir: refused in mono mode and with some options (#357)") {
    const Instance in = random_instance(0, {});
    const View view(in);
    const NgPack pack(in.ng_resource());
    using BG = BucketGraph<NgPack>;
    using S = Solver<NgPack>;

    BG::Options o;
    set_bidirectional(o, true);
    CHECK_NOTHROW(BG(view.pv, pack, o));
    o.bidirectional = false;
    CHECK_THROWS_AS(BG(view.pv, pack, o), std::invalid_argument);
    o.bidirectional = true;
    o.join_dominance = true;
    CHECK_THROWS_AS(BG(view.pv, pack, o), std::invalid_argument);
    o.join_dominance = false;
    o.balance_midpoint = true;
    CHECK_THROWS_AS(BG(view.pv, pack, o), std::invalid_argument);

    S::Options so;
    so.bidirectional = true;
    so.cross_join = true;
    CHECK_NOTHROW(S(view.pv, pack, so));
    so.bidirectional = false;
    CHECK_THROWS_AS(S(view.pv, pack, so), std::invalid_argument);
}

}  // namespace
