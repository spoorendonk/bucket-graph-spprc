// Joins across the arc that crosses the midpoint (#333): Options::cross_join.
//
// A symmetric exact solve or enumeration leaves out the forward label past the
// midpoint and joins the label below it across the arc instead. Labelling and the join
// must agree on which arcs those are: an arc neither takes loses a tour, and
// one both take joins it twice. With dominance off nothing hides the first, so
// there the tours returned are compared with those of a solve without the
// option and with a brute force's. The second never shows in them, as the
// engine drops a repeat, so there the joins are counted too.

#include "approx.h"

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
#include <numeric>
#include <optional>
#include <random>
#include <ranges>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

/// No label dominates another, so a solve keeps every one.
struct NeverDominates {
    struct State {};
    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return {}; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*v*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*v*/, State /*a*/,
                                         State /*b*/) const {
        return INF;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*v*/, State /*a*/,
                                            State /*b*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

using NgPack = ResourcePack<NgPathResource>;
using KeepAllPack = ResourcePack<NgPathResource, NeverDominates>;

/// A symmetric instance: the depot is vertex 0, the windows of a resource are
/// alike at every vertex, and both arcs of an edge cost and consume the same.
struct Instance {
    int n = 0;
    int n_main = 1;
    std::array<double, 2> cap{};
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> load;
    std::vector<std::vector<int>> arc;  // [i][j], -1 for none
    std::vector<std::vector<int>> ng;
    std::vector<double> opens;  // resource 0's lower bounds, empty for 0 everywhere

    Instance(int n_vertices, int n_resources, std::array<double, 2> capacity)
        : n(n_vertices),
          n_main(n_resources),
          cap(capacity),
          arc(static_cast<std::size_t>(n_vertices),
              std::vector<int>(static_cast<std::size_t>(n_vertices), -1)),
          ng(static_cast<std::size_t>(n_vertices)) {}

    void add_edge(int i, int j, double c, double load0, double load1 = 0.0) {
        for (const auto& [u, v] : {std::pair(i, j), std::pair(j, i)}) {
            arc[static_cast<std::size_t>(u)][static_cast<std::size_t>(v)] =
                static_cast<int>(from.size());
            from.push_back(u);
            to.push_back(v);
            cost.push_back(c);
            load[0].push_back(load0);
            load[1].push_back(load1);
        }
    }

    void fill_ng() {
        for (int v = 1; v < n; ++v) {
            for (int u = 1; u < n; ++u) {
                ng[static_cast<std::size_t>(v)].push_back(u);
            }
        }
    }

    [[nodiscard]] int n_arcs() const { return static_cast<int>(from.size()); }

    [[nodiscard]] NgPathResource ng_resource() const {
        return {n, n_arcs(), from.data(), to.data(), ng};
    }
};

/// An instance's view with the arrays it borrows.
struct View {
    std::array<std::vector<double>, 2> lb, ub;
    std::array<const double*, 2> res{}, vlb{}, vub{};
    ProblemView pv;

    explicit View(const Instance& in) {
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(static_cast<std::size_t>(in.n), 0.0);
            ub[r].assign(static_cast<std::size_t>(in.n), in.cap[r]);
            res[r] = in.load[r].data();
            vlb[r] = lb[r].data();
            vub[r] = ub[r].data();
        }
        std::ranges::copy(in.opens, lb[0].begin());
        pv.n_vertices = in.n;
        pv.source = 0;
        pv.sink = 0;
        pv.n_arcs = in.n_arcs();
        pv.arc_from = in.from.data();
        pv.arc_to = in.to.data();
        pv.arc_base_cost = in.cost.data();
        pv.n_resources = in.n_main;
        pv.n_main_resources = in.n_main;
        pv.arc_resource = res.data();
        pv.vertex_lb = vlb.data();
        pv.vertex_ub = vub.data();
    }
    View(const View&) = delete;
    View& operator=(const View&) = delete;
};

/// Random edges and even loads, so that many tours reach the midpoint
/// exactly. With `full_ng` only elementary tours are feasible. With `tenths`
/// every load and capacity is a tenth of that, so loads round, at the midpoint
/// and at the capacity too. With `zeros` half the customers consume nothing, so
/// some edges do not either: only with `full_ng`, or a walk could lap them.
Instance random_instance(int seed, int n_main, bool full_ng, bool tenths = false,
                         bool zeros = false) {
    const double unit = tenths ? 10.0 : 1.0;
    std::mt19937 rng(static_cast<unsigned>(seed));
    auto pick = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
    const int n = pick(4, 7);
    std::array<std::vector<int>, 2> demand;
    std::array<double, 2> cap{};
    for (std::size_t r = 0; r < 2; ++r) {
        demand[r].assign(static_cast<std::size_t>(n), 0);
        for (std::size_t v = 1; v < demand[r].size(); ++v) {
            demand[r][v] = zeros && pick(0, 1) == 0 ? 0 : 2 * pick(3, 9);
        }
        cap[r] = 2 * pick(9, 20) / unit;
    }
    Instance in(n, n_main, cap);
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            if (i > 0 && pick(0, 9) == 0) {
                continue;
            }
            auto half = [&](std::size_t r) {
                return (demand[r][static_cast<std::size_t>(i)] +
                        demand[r][static_cast<std::size_t>(j)]) /
                       2.0 / unit;
            };
            in.add_edge(i, j, pick(-50, 50), half(0), half(1));
        }
    }
    if (full_ng) {
        in.fill_ng();
    } else {
        for (int v = 1; v < n; ++v) {
            for (int u = 1; u < n; ++u) {
                if (u == v || pick(0, 2) == 0) {
                    in.ng[static_cast<std::size_t>(v)].push_back(u);
                }
            }
        }
    }
    return in;
}

/// 0 - 1 - 2 - 3 - 4 - 5 - 0, consuming 0.1 0.2 0.3 0.3 0.2 0.1 of 1.2: both
/// halves of the tour reach the middle at 0.6000000000000001.
Instance tenths_instance() {
    Instance in(6, 1, {1.2, 0.0});
    const std::array<double, 6> load = {0.1, 0.2, 0.3, 0.3, 0.2, 0.1};
    for (int i = 0; i < 6; ++i) {
        in.add_edge(i, (i + 1) % 6, -1.0, load[static_cast<std::size_t>(i)]);
    }
    in.fill_ng();
    return in;
}

struct Tour {
    int times = 0;
    double cost = 0.0;
};
using Tours = std::map<std::vector<int>, Tour>;  // by vertices

template <typename Path>
Tours tours_of(const std::vector<Path>& paths) {
    Tours out;
    for (const auto& p : paths) {
        Tour& t = out[p.vertices];
        ++t.times;
        t.cost = p.reduced_cost;
    }
    return out;
}

double best(const Tours& tours) {
    double b = INF;
    for (const auto& [v, t] : tours) {
        b = std::min(b, t.cost);
    }
    return b;
}

bool each_once(const Tours& tours) {
    return std::ranges::all_of(tours, [](const auto& t) { return t.second.times == 1; });
}

bool same_tours(const Tours& a, const Tours& b) {
    return std::ranges::equal(a, b, [](const auto& x, const auto& y) {
        return x.first == y.first && std::abs(x.second.cost - y.second.cost) < 1e-6;
    });
}

Tours within(const Tours& tours, double gap) {
    Tours out;
    std::ranges::copy_if(tours, std::inserter(out, out.end()),
                         [&](const auto& t) { return t.second.cost < gap; });
    return out;
}

/// Whether the tours cost what the first k of the sorted costs do.
bool cheapest(const Tours& tours, const std::vector<double>& costs, int k) {
    std::vector<double> got;
    for (const auto& [v, t] : tours) {
        got.push_back(t.cost);
    }
    std::ranges::sort(got);
    return std::ranges::equal(got, costs | std::views::take(k),
                              [](double x, double y) { return std::abs(x - y) < 1e-6; });
}

/// Every elementary tour, in the orientation the engine returns.
void extend_walk(const Instance& in, std::vector<int>& walk, double cost,
                 std::array<double, 2> load, Tours& out) {
    const int v = walk.back();
    auto step = [&](int j) -> int {  // the arc to j, -1 when there is none or it does not fit
        const int a = in.arc[static_cast<std::size_t>(v)][static_cast<std::size_t>(j)];
        if (a < 0) {
            return -1;
        }
        for (std::size_t r = 0; std::cmp_less(r, in.n_main); ++r) {
            if (over_window(load[r] + in.load[r][static_cast<std::size_t>(a)], in.cap[r])) {
                return -1;
            }
        }
        return a;
    };
    if (v != 0) {
        if (const int a = step(0); a >= 0) {
            std::vector<int> tour = walk;
            tour.push_back(0);
            const std::vector<int> back(tour.rbegin(), tour.rend());
            out[std::min(tour, back)] = {.times = 1,
                                         .cost = cost + in.cost[static_cast<std::size_t>(a)]};
        }
    }
    for (int j = 1; j < in.n; ++j) {
        const int a = step(j);
        if (a < 0 || std::ranges::contains(walk, j)) {
            continue;
        }
        const auto ua = static_cast<std::size_t>(a);
        walk.push_back(j);
        extend_walk(in, walk, cost + in.cost[ua],
                    {load[0] + in.load[0][ua], load[1] + in.load[1][ua]}, out);
        walk.pop_back();
    }
}

Tours brute_force(const Instance& in) {
    Tours out;
    std::vector<int> walk{0};
    extend_walk(in, walk, 0.0, {0.0, 0.0}, out);
    return out;
}

template <typename Pack>
BucketGraph<Pack>::Options symmetric_options(bool cross) {
    typename BucketGraph<Pack>::Options o;
    o.theta = 1e9;
    o.bidirectional = true;
    o.symmetric = true;
    o.stage = Stage::Exact;
    o.cross_join = cross;
    return o;
}

/// The joins that make each tour once: one per orientation, so a single one
/// for a tour that reads the same both ways, as a single customer's does.
int64_t joins_of(const Tours& tours) {
    int64_t joins = 0;
    for (const auto& [v, t] : tours) {
        joins += std::ranges::equal(v, v | std::views::reverse) ? 1 : 2;
    }
    return joins;
}

struct Solved {
    Tours tours;
    int64_t joins = 0;  // before repeats are dropped; all of them with max_paths 0
    int64_t created = 0;
    bool exact = false;
    bool complete = false;  // enumeration_complete()
    bool active = false;
};

template <typename Pack, typename Exec = SequentialExecutor>
Solved solve(const Instance& in, const Pack& pack,
             const typename BucketGraph<Pack>::Options& options, Exec exec = {}) {
    const View view(in);
    typename BucketGraph<Pack, Exec>::Options o;
    o.bucket_steps = options.bucket_steps;
    o.max_paths = options.max_paths;
    o.theta = options.theta;
    o.bidirectional = options.bidirectional;
    o.symmetric = options.symmetric;
    o.stage = options.stage;
    o.max_scc_labels = options.max_scc_labels;
    o.max_enum_labels = options.max_enum_labels;
    o.mid_frac = options.mid_frac;
    o.completion_prune = options.completion_prune;
    o.cross_join = options.cross_join;
    o.join_skip_extended = options.join_skip_extended;
    BucketGraph<Pack, Exec> bg(view.pv, pack, o, std::move(exec));
    bg.build();
    Solved out;
    out.tours = tours_of(bg.solve());
    out.joins = bg.path_candidates();
    out.created = bg.labels_created();
    out.exact = bg.exact_complete();
    out.complete = bg.enumeration_complete();
    out.active = bg.cross_join_active();
    return out;
}

TEST_CASE("cross_join: the tours without it and of a brute force, each once (#333)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    std::size_t tours = 0;
    auto run = [&]<typename Exec>(Exec exec, bool tenths, bool zeros) {
        CAPTURE(tenths);
        CAPTURE(zeros);
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 150; ++seed) {
                for (const double step : {tenths ? 0.1 : 1.0, tenths ? 0.7 : 7.0}) {
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    CAPTURE(step);
                    const bool full_ng = zeros || seed % 2 == 0;
                    const Instance in = random_instance(seed, n_main, full_ng, tenths, zeros);
                    const KeepAllPack pack(in.ng_resource(), NeverDominates{});
                    auto options = [&](bool cross) {
                        auto o = symmetric_options<KeepAllPack>(cross);
                        o.bucket_steps = {step, n_main == 2 ? step : 0.0};
                        // Both say the middle.
                        o.mid_frac = seed % 4 < 2 ? 0.5 : 0.0;
                        return o;
                    };
                    const Solved off = solve(in, pack, options(false), exec);
                    const Solved on = solve(in, pack, options(true), exec);
                    CHECK(off.exact);
                    CHECK(on.exact);
                    CHECK(on.active);
                    CHECK(each_once(off.tours));
                    CHECK(each_once(on.tours));
                    CHECK(same_tours(on.tours, off.tours));
                    CHECK(on.joins == off.joins);
                    CHECK(on.joins == joins_of(on.tours));
                    if (full_ng) {
                        CHECK(same_tours(on.tours, brute_force(in)));
                    }
                    CHECK(on.created <= off.created);
                    created_off += off.created;
                    created_on += on.created;
                    tours += on.tours.size();
                }
            }
        }
    };
    run(SequentialExecutor{}, false, false);
    run(StdThreadExecutor{}, false, false);
    run(SequentialExecutor{}, true, false);
    run(SequentialExecutor{}, false, true);
    run(SequentialExecutor{}, true, true);
    CHECK(tours > 0);
    // About a quarter fewer. The bound leaves room, as the instances differ by
    // standard library: std::uniform_int_distribution is not the same in each.
    CHECK(5 * created_on < 4 * created_off);
}

TEST_CASE("cross_join: keeps the best tour under dominance, with fewer labels (#333)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 300; ++seed) {
            for (const int max_paths : {0, 1, 3}) {
                for (const bool prune : {false, true}) {
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    CAPTURE(max_paths);
                    CAPTURE(prune);
                    const Instance in = random_instance(seed, n_main, seed % 2 == 0);
                    const NgPack pack(in.ng_resource());
                    auto options = [&](bool cross) {
                        auto o = symmetric_options<NgPack>(cross);
                        o.max_paths = max_paths;
                        o.completion_prune = prune;
                        return o;
                    };
                    const Solved off = solve(in, pack, options(false));
                    // The prune only bites below a cutoff near the optimum.
                    auto on_options = options(true);
                    if (prune) {
                        on_options.theta = best(off.tours) + 5.0;
                    }
                    const Solved on = solve(in, pack, on_options);
                    CHECK(on.exact);
                    CHECK(each_once(on.tours));
                    CHECK(std::abs(best(on.tours) - best(off.tours)) < 1e-6);
                    if (max_paths > 0) {
                        CHECK(std::cmp_less_equal(on.tours.size(), max_paths));
                    }
                    if (!prune) {
                        created_off += off.created;
                        created_on += on.created;
                    }
                }
            }
        }
    }
    CHECK(created_on < created_off);
}

// Asked exactly, "past the midpoint" is true of both halves: neither label is
// made, each would wait for the other as its partner, and the tour is lost.
TEST_CASE("cross_join: a tour whose halves both round past the middle is kept (#333)") {
    const Instance in = tenths_instance();
    REQUIRE(0.1 + 0.2 + 0.3 > 1.2 / 2);
    const NgPack pack(in.ng_resource());
    for (const bool cross : {false, true}) {
        CAPTURE(cross);
        const Solved s = solve(in, pack, symmetric_options<NgPack>(cross));
        CHECK(s.exact);
        CHECK(std::abs(best(s.tours) + 6.0) < 1e-9);
        CHECK(each_once(s.tours));
    }
}

// A window that opens past the midpoint raises both halves of a tour past it,
// though the join takes them (60 + 60 <= 60 + 100): as above, neither may be
// left to wait for the other.
TEST_CASE("cross_join: a tour raised past the middle by a late window is kept (#333)") {
    Instance in(4, 1, {100.0, 0.0});
    for (int i = 0; i < 4; ++i) {
        in.add_edge(i, (i + 1) % 4, -1.0, 10.0);
    }
    in.opens = {0.0, 0.0, 60.0, 0.0};
    in.fill_ng();
    const NgPack pack(in.ng_resource());
    for (const bool cross : {false, true}) {
        CAPTURE(cross);
        const Solved s = solve(in, pack, symmetric_options<NgPack>(cross));
        CHECK(s.exact);
        CHECK(s.active == cross);
        CHECK(std::abs(best(s.tours) + 4.0) < 1e-9);
        CHECK(each_once(s.tours));
    }
}

// A label a cap left unextended is joined across every arc, not only those
// that cross the midpoint, as without the option.
TEST_CASE("cross_join: labels a cap left are joined below the midpoint too (#333)") {
    SECTION("no arc crosses: the same tours as without it") {
        Instance in(5, 1, {1000.0, 0.0});
        for (int i = 0; i < 5; ++i) {
            for (int j = i + 1; j < 5; ++j) {
                in.add_edge(i, j, -1.0, 1.0);
            }
        }
        in.fill_ng();
        const KeepAllPack pack(in.ng_resource(), NeverDominates{});
        const std::size_t all = brute_force(in).size();
        std::size_t joined = 0;
        for (int cap = 1; cap <= 40; ++cap) {
            CAPTURE(cap);
            auto options = [&](bool cross) {
                auto o = symmetric_options<KeepAllPack>(cross);
                o.max_scc_labels = cap;
                return o;
            };
            const Solved off = solve(in, pack, options(false));
            const Solved on = solve(in, pack, options(true));
            CHECK(on.exact == off.exact);
            CHECK(on.created == off.created);
            CHECK(each_once(on.tours));
            CHECK(same_tours(on.tours, off.tours));
            if (!on.exact && on.tours.size() < all) {
                joined += on.tours.size();
            }
        }
        CHECK(joined > 0);
    }
    SECTION("some do: every tour returned is one, and once") {
        int cut = 0;
        for (int seed = 0; seed < 200; seed += 2) {
            const Instance in = random_instance(seed, 1, true);
            const KeepAllPack pack(in.ng_resource(), NeverDominates{});
            const Tours all = brute_force(in);
            for (const int cap : {1, 3, 6, 12, 25}) {
                CAPTURE(seed);
                CAPTURE(cap);
                auto o = symmetric_options<KeepAllPack>(true);
                o.max_scc_labels = cap;
                // A bucket per vertex, so most labels are in one SCC, which
                // the cap counts by.
                o.bucket_steps = {in.cap[0], 0.0};
                const Solved on = solve(in, pack, o);
                cut += on.exact ? 0 : 1;
                CHECK(each_once(on.tours));
                // At most: the cap may leave only one orientation's labels.
                CHECK(on.joins <= joins_of(on.tours));
                CHECK(std::ranges::all_of(on.tours, [&](const auto& t) {
                    const auto it = all.find(t.first);
                    return it != all.end() && std::abs(it->second.cost - t.second.cost) < 1e-6;
                }));
            }
        }
        CHECK(cut > 100);
    }
}

// Its join takes extended labels across the arcs that cross, so there
// join_skip_extended must do nothing; without it the option skips labels no
// arc joins. With dominance off a join lost shows in their number.
TEST_CASE("join_skip_extended: the same joins with cross_join and without (#349)") {
    int cut = 0;
    for (int seed = 0; seed < 200; ++seed) {
        const Instance in = random_instance(seed, 1 + seed / 2 % 2, true, seed % 2 == 1);
        const KeepAllPack pack(in.ng_resource(), NeverDominates{});
        for (const bool cross : {false, true}) {
            for (const int cap : {3, 12, 500000}) {
                CAPTURE(seed, cross, cap);
                auto o = symmetric_options<KeepAllPack>(cross);
                o.max_scc_labels = cap;
                if (seed % 3 != 0) {
                    o.bucket_steps = in.cap;  // a bucket per vertex
                }
                const Solved off = solve(in, pack, o);
                o.join_skip_extended = true;
                const Solved on = solve(in, pack, o);
                CHECK(on.active == cross);
                CHECK(on.joins == off.joins);
                CHECK(same_tours(on.tours, off.tours));
                cut += !off.exact && !off.tours.empty() ? 1 : 0;
            }
        }
    }
    CHECK(cut > 100);
}

// An enumeration has no dominance, so the tours, the joins and what it says of
// itself are all as without the option. max_paths cuts it in one of two places.
// In the selection, both return the max_paths cheapest tours. In the labelling,
// at so many labels back at the depot, the option may return fewer: a label left
// unextended one arc before its half of a tour is long enough has a partner past
// the midpoint without the option, and none with it.
TEST_CASE("cross_join: an enumeration returns the tours it does without it (#356)") {
    int64_t created_off = 0;
    int64_t created_on = 0;
    int cut_labelling = 0;
    int cut_selection = 0;
    int whole = 0;  // complete, with a max_paths set and a tour to return
    auto run = [&]<typename Exec>(Exec exec, bool tenths, bool zeros) {
        CAPTURE(tenths);
        CAPTURE(zeros);
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 60; ++seed) {
                CAPTURE(n_main);
                CAPTURE(seed);
                const bool full_ng = zeros || seed % 2 == 0;
                const Instance in = random_instance(seed, n_main, full_ng, tenths, zeros);
                const NgPack pack(in.ng_resource());
                auto options = [&](bool cross, double theta, int max_paths) {
                    auto o = symmetric_options<NgPack>(cross);
                    o.stage = Stage::Enumerate;
                    o.theta = theta;
                    o.max_paths = max_paths;
                    const double step = (seed % 4 < 2 ? 1.0 : 7.0) / (tenths ? 10.0 : 1.0);
                    o.bucket_steps = {step, n_main == 2 ? step : 0.0};
                    // No effect with cross_join, here too (#349).
                    o.join_skip_extended = seed % 3 == 0;
                    return o;
                };
                const Solved every = solve(in, pack, options(false, 1e9, 0), exec);
                const double opt = every.tours.empty() ? 0.0 : best(every.tours);
                for (const double theta : {1e9, opt + 30.5, opt + 5.5}) {
                    CAPTURE(theta);
                    const Tours want = within(full_ng ? brute_force(in) : every.tours, theta);
                    const int n = static_cast<int>(want.size());
                    const int64_t all_off = solve(in, pack, options(false, theta, 0), exec).created;
                    const int64_t all_on = solve(in, pack, options(true, theta, 0), exec).created;
                    std::vector<double> costs;
                    for (const auto& [v, t] : want) {
                        costs.push_back(t.cost);
                    }
                    std::ranges::sort(costs);
                    for (const int max_paths : {0, 1, n / 2, n, n + 1, (2 * n) + 1}) {
                        CAPTURE(max_paths);
                        const Solved off = solve(in, pack, options(false, theta, max_paths), exec);
                        const Solved on = solve(in, pack, options(true, theta, max_paths), exec);
                        CHECK(on.active);
                        CHECK(on.complete == off.complete);
                        CHECK(on.exact == off.exact);
                        CHECK(each_once(on.tours));
                        CHECK(on.created <= off.created);
                        created_off += off.created;
                        created_on += on.created;
                        if (max_paths == 0) {
                            CHECK(on.complete);
                            CHECK(on.joins == off.joins);
                            CHECK(on.joins == joins_of(on.tours));
                        }
                        if (on.complete) {
                            CHECK(same_tours(on.tours, want));
                            CHECK(same_tours(on.tours, off.tours));
                            whole += max_paths > 0 && n > 0 ? 1 : 0;
                        } else if (on.created == all_on && off.created == all_off) {
                            // Of tours that cost the same either may come back.
                            CHECK(cheapest(on.tours, costs, max_paths));
                            CHECK(cheapest(off.tours, costs, max_paths));
                            ++cut_selection;
                        } else {
                            CHECK(on.tours.size() <= off.tours.size());
                            CHECK(std::ranges::all_of(on.tours, [&](const auto& t) {
                                const auto it = want.find(t.first);
                                return it != want.end() &&
                                       std::abs(it->second.cost - t.second.cost) < 1e-6;
                            }));
                            ++cut_labelling;
                        }
                    }
                }
            }
        }
    };
    run(SequentialExecutor{}, false, false);
    run(StdThreadExecutor{}, false, false);
    run(SequentialExecutor{}, true, false);
    run(SequentialExecutor{}, true, true);
    CHECK(cut_labelling > 0);
    CHECK(cut_selection > 0);
    CHECK(whole > 0);
    CHECK(created_on < created_off);
}

// max_enum_labels and max_paths leave labels unextended below the midpoint
// without setting label_cap_hit(), and the join has to take them across every
// arc all the same.
TEST_CASE("cross_join: labels an enumeration cap left are joined too (#356)") {
    SECTION("no arc crosses: the same tours as without it") {
        Instance in(5, 1, {1000.0, 0.0});
        for (int i = 0; i < 5; ++i) {
            for (int j = i + 1; j < 5; ++j) {
                in.add_edge(i, j, -1.0, 1.0);
            }
        }
        in.fill_ng();
        const NgPack pack(in.ng_resource());
        const std::size_t all = brute_force(in).size();
        std::size_t joined = 0;
        for (int cap = 1; cap <= 40; ++cap) {
            CAPTURE(cap);
            auto options = [&](bool cross) {
                auto o = symmetric_options<NgPack>(cross);
                o.stage = Stage::Enumerate;
                o.max_enum_labels = cap;
                return o;
            };
            const Solved off = solve(in, pack, options(false));
            const Solved on = solve(in, pack, options(true));
            CHECK(on.complete == off.complete);
            CHECK(on.created == off.created);
            CHECK(on.joins == off.joins);
            CHECK(same_tours(on.tours, off.tours));
            if (!on.complete && on.tours.size() < all) {
                joined += on.tours.size();
            }
        }
        CHECK(joined > 0);
    }
    SECTION("no arc crosses, and max_paths cuts the labelling: the same tours too") {
        // Labelling stops at a count of tours, before the join: the labels it
        // left are below the midpoint, and only the join closes their tours.
        Instance in(5, 1, {1000.0, 0.0});
        for (int i = 0; i < 5; ++i) {
            for (int j = i + 1; j < 5; ++j) {
                in.add_edge(i, j, -1.0 - (i * j), 1.0);
            }
        }
        in.fill_ng();
        const NgPack pack(in.ng_resource());
        auto options = [&](bool cross, int max_paths) {
            auto o = symmetric_options<NgPack>(cross);
            o.stage = Stage::Enumerate;
            o.max_paths = max_paths;
            return o;
        };
        const int64_t uncut = solve(in, pack, options(false, 0)).created;
        int cut = 0;
        for (int max_paths = 1; max_paths <= 40; ++max_paths) {
            CAPTURE(max_paths);
            const Solved off = solve(in, pack, options(false, max_paths));
            const Solved on = solve(in, pack, options(true, max_paths));
            CHECK(on.complete == off.complete);
            CHECK(on.created == off.created);
            CHECK(on.joins == off.joins);
            CHECK(same_tours(on.tours, off.tours));
            cut += off.created < uncut ? 1 : 0;
        }
        CHECK(cut > 0);
    }
    SECTION("some do: complete wherever it is without the option") {
        int cut = 0;
        for (int seed = 0; seed < 100; seed += 2) {
            const Instance in = random_instance(seed, 1, true);
            const NgPack pack(in.ng_resource());
            const Tours all = brute_force(in);
            for (const int cap : {1, 3, 6, 12, 25, 50, 100}) {
                CAPTURE(seed);
                CAPTURE(cap);
                auto options = [&](bool cross) {
                    auto o = symmetric_options<NgPack>(cross);
                    o.stage = Stage::Enumerate;
                    o.max_enum_labels = cap;
                    return o;
                };
                const Solved off = solve(in, pack, options(false));
                const Solved on = solve(in, pack, options(true));
                CHECK((on.complete || !off.complete));
                CHECK(on.joins <= joins_of(on.tours));
                CHECK(std::ranges::all_of(on.tours,
                                          [&](const auto& t) { return all.contains(t.first); }));
                if (on.complete) {
                    CHECK(same_tours(on.tours, all));
                } else {
                    ++cut;
                }
            }
        }
        CHECK(cut > 50);
    }
}

/// Where the warm labels come from.
enum class WarmFrom : std::uint8_t { Heuristic, Exact, Enumerate, Bounds };

/// Solves `in` on a graph warm-started from a solve of `before`, which has the
/// same arcs and loads, but other costs and maybe another capacity.
template <typename Pack>
Solved solve_warm(const Instance& before, const Instance& in, const Pack& pack,
                  const typename BucketGraph<Pack>::Options& options, WarmFrom from,
                  double fraction) {
    View view(before);
    BucketGraph<Pack> bg(view.pv, pack, options);
    bg.build();
    bg.set_theta(1e9);
    if (from == WarmFrom::Bounds) {
        bg.label_bounds(1e9);  // labels past the midpoint too, whatever the option
    } else {
        Stage stage = Stage::Enumerate;
        if (from == WarmFrom::Heuristic) {
            stage = Stage::Heuristic1;
        } else if (from == WarmFrom::Exact) {
            stage = Stage::Exact;
        }
        bg.set_stage(stage);
        (void)bg.solve();
    }
    bg.save_warm_labels(fraction);
    if (in.cap != before.cap) {
        for (std::size_t r = 0; r < 2; ++r) {
            std::ranges::fill(view.ub[r], in.cap[r]);
        }
        bg.build();
    }
    bg.update_arc_costs(in.cost.data());
    bg.set_stage(Stage::Exact);
    bg.set_theta(options.theta);
    Solved out;
    out.tours = tours_of(bg.solve());
    out.joins = bg.path_candidates();
    out.created = bg.labels_created();
    out.exact = bg.exact_complete();
    out.active = bg.cross_join_active();
    return out;
}

// The injection and the join must not both take a warm label across the
// midpoint, nor must both leave it: with dominance off either shows, in the
// joins or in the tours. Where the injection alone takes it, only the labels
// show it: then a warm solve makes more than a cold one, and else as many.
TEST_CASE("cross_join: a warm-started solve returns what a cold one does (#356)") {
    int moved = 0;  // the capacity, and with it the midpoint, changed in between
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 100; ++seed) {
            const bool tenths = seed % 3 == 0;
            const Instance before = random_instance(seed, n_main, seed % 2 == 0, tenths);
            Instance in = before;
            std::mt19937 rng(static_cast<unsigned>(seed));
            for (std::size_t a = 0; a < in.cost.size(); a += 2) {
                in.cost[a] = in.cost[a + 1] = std::uniform_int_distribution<int>(-50, 50)(rng);
            }
            if (seed % 4 >= 2) {
                in.cap[0] += (seed % 8 >= 4 ? 6.0 : -6.0) / (tenths ? 10.0 : 1.0);
                ++moved;
            }
            const KeepAllPack keeping(in.ng_resource(), NeverDominates{});
            const NgPack dominating(in.ng_resource());
            const Solved every = solve(in, keeping, symmetric_options<KeepAllPack>(false));
            const double opt = best(every.tours);
            const Solved cold = solve(in, keeping, symmetric_options<KeepAllPack>(true));
            for (const WarmFrom from :
                 {WarmFrom::Heuristic, WarmFrom::Exact, WarmFrom::Enumerate, WarmFrom::Bounds}) {
                for (const double fraction : {0.3, 1.0}) {
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    CAPTURE(static_cast<int>(from));
                    CAPTURE(fraction);
                    const Solved warm = solve_warm(
                        before, in, keeping, symmetric_options<KeepAllPack>(true), from, fraction);
                    CHECK(warm.active);
                    CHECK(warm.exact);
                    CHECK(same_tours(warm.tours, every.tours));
                    CHECK(warm.joins == every.joins);
                    CHECK(warm.created == cold.created);

                    if (every.tours.empty()) {
                        continue;
                    }
                    for (const bool prune : {false, true}) {
                        CAPTURE(prune);
                        auto o = symmetric_options<NgPack>(true);
                        o.max_paths = 1;
                        o.completion_prune = prune;
                        if (prune) {
                            o.theta = opt + 5.0;
                        }
                        const Solved s = solve_warm(before, in, dominating, o, from, fraction);
                        CHECK(s.exact);
                        CHECK(std::abs(best(s.tours) - opt) < 1e-6);
                    }
                }
            }
        }
    }
    CHECK(moved > 0);
}

TEST_CASE("cross_join: no effect in the heuristic stages or forward only (#333)") {
    for (int seed = 0; seed < 30; ++seed) {
        CAPTURE(seed);
        Instance in = random_instance(seed, 1, seed % 2 == 0);
        const NgPack pack(in.ng_resource());
        auto check_same = [&](Stage stage) {
            CAPTURE(static_cast<int>(stage));
            auto off = symmetric_options<NgPack>(false);
            off.stage = stage;
            auto on = off;
            on.cross_join = true;
            const Solved a = solve(in, pack, off);
            const Solved b = solve(in, pack, on);
            CHECK_FALSE(b.active);
            CHECK(b.created == a.created);
            CHECK(each_once(b.tours));
            CHECK(same_tours(a.tours, b.tours));
        };
        check_same(Stage::Heuristic1);
        check_same(Stage::Heuristic2);
        if (seed % 2 == 0) {
            // An edge that gives some of resource 0 back: labelled forward
            // only (#271), so nothing is joined.
            in.load[0][0] = in.load[0][1] = -1.0;
            check_same(Stage::Exact);
            check_same(Stage::Enumerate);
        }
    }
}

TEST_CASE("cross_join: refused outside symmetric mode and with some options (#333)") {
    const Instance in = random_instance(0, 1, true);
    const View view(in);
    const NgPack pack(in.ng_resource());
    using BG = BucketGraph<NgPack>;
    using S = Solver<NgPack>;

    auto o = symmetric_options<NgPack>(true);
    CHECK_NOTHROW(BG(view.pv, pack, o));
    o.join_dominance = true;
    CHECK_THROWS_AS(BG(view.pv, pack, o), std::invalid_argument);
    o.join_dominance = false;
    o.balance_midpoint = true;
    CHECK_THROWS_AS(BG(view.pv, pack, o), std::invalid_argument);

    S::Options so;
    so.symmetric = true;
    so.cross_join = true;
    CHECK_NOTHROW(S(view.pv, pack, so));
    so.join_dominance = true;
    CHECK_THROWS_AS(S(view.pv, pack, so), std::invalid_argument);

    ProblemView split = view.pv;  // any other vertex as the sink
    split.sink = in.n - 1;
    for (const bool bidirectional : {false, true}) {
        BG::Options asym;
        asym.bidirectional = bidirectional;
        asym.cross_join = true;
        CHECK_THROWS_AS(BG(split, pack, asym), std::invalid_argument);
    }

    CHECK_FALSE(BG::Options{}.cross_join);
    CHECK_FALSE(S::Options{}.cross_join);
}

/// The bucket of vertex v that a load lies in: a vertex's last bucket along a
/// resource is closed, every other one open above.
template <typename BG>
int bucket_at(const BG& bg, const Instance& in, int v, const std::array<double, 2>& load) {
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        const Bucket& b = bg.bucket(bi);
        bool inside = b.vertex == v;
        for (std::size_t r = 0; inside && std::cmp_less(r, in.n_main); ++r) {
            inside =
                b.lb[r] <= load[r] &&
                (load[r] < b.ub[r] || (b.ub[r] >= in.cap[r] && !over_window(load[r], in.cap[r])));
        }
        if (inside) {
            return bi;
        }
    }
    return -1;
}

enum class Eliminate : std::uint8_t { No, ByBounds, ByLabels };

/// What a graph lacks of a tour, in either orientation: the buckets on it that
/// are fixed, and its arcs missing at the bucket the tour takes them from.
struct Lost {
    int buckets = 0;
    int arcs = 0;
};

template <typename BG>
Lost lost_of(const BG& bg, const Instance& in, std::vector<int> tour) {
    Lost lost;
    for (int orientation = 0; orientation < 2; ++orientation) {
        std::array<double, 2> load{};
        for (std::size_t i = 0; i < tour.size(); ++i) {
            const int bi = bucket_at(bg, in, tour[i], load);
            REQUIRE(bi >= 0);
            lost.buckets += bg.is_bucket_fixed(bi) ? 1 : 0;
            if (i + 1 == tour.size()) {
                break;
            }
            const int a =
                in.arc[static_cast<std::size_t>(tour[i])][static_cast<std::size_t>(tour[i + 1])];
            const auto arcs = bg.bucket_arcs(bi, Direction::Forward);
            lost.arcs +=
                std::ranges::any_of(arcs, [&](const BucketArc& ba) { return ba.arc_id == a; }) ? 0
                                                                                               : 1;
            for (std::size_t r = 0; r < 2; ++r) {
                load[r] += in.load[r][static_cast<std::size_t>(a)];
            }
        }
        std::ranges::reverse(tour);
    }
    return lost;
}

/// Whether there are bounds, and no arc's is over the cost of a tour that uses it.
bool bounds_hold(const std::optional<PathBounds>& bounds, const Instance& in, const Tours& tours) {
    if (!bounds) {
        return false;
    }
    const auto& through = bounds->through;
    return std::ranges::all_of(tours, [&](const auto& t) {
        const std::vector<int>& v = t.first;
        for (std::size_t i = 0; i + 1 < v.size(); ++i) {
            const auto from = static_cast<std::size_t>(v[i]);
            const auto to = static_cast<std::size_t>(v[i + 1]);
            for (const int a : {in.arc[from][to], in.arc[to][from]}) {
                if (through[static_cast<std::size_t>(a)] > t.second.cost + 1e-6) {
                    return false;
                }
            }
        }
        return true;
    });
}

/// Lower the capacity of resource 0 to the best tour's load.
void fill_with_best_tour(Instance& in) {
    const Tours all = brute_force(in);
    const auto it = std::ranges::min_element(all, {}, [](const auto& t) { return t.second.cost; });
    double load = 0.0;
    for (std::size_t i = 0; i + 1 < it->first.size(); ++i) {
        const auto from = static_cast<std::size_t>(it->first[i]);
        const auto to = static_cast<std::size_t>(it->first[i + 1]);
        load += in.load[0][static_cast<std::size_t>(in.arc[from][to])];
    }
    in.cap[0] = load;
}

// After such a solve no label stands past the midpoint, so c_best there is
// that of the buckets below, or INF: read as proof it rules out buckets that a
// tour within the gap passes. A further solve with the option, an enumeration
// too, need not show that, as its join never enters those buckets. So every
// tour of the brute force is looked up, and label_path_bounds(), which labels
// every load, has to allow each (#355). Without the option a solve has no label
// two arcs and more past the midpoint either, so the same is asked there (#358).
TEST_CASE("cross_join: elimination and fixing keep every tour within the gap (#355)") {
    int64_t fixed = 0;
    int64_t eliminated = 0;
    int64_t jumps = 0;
    int full = 0;  // instances whose best tour uses the whole capacity
    auto run = [&]<typename Pack>(const Pack& pack, const Instance& in, const Tours& all,
                                  BucketGraph<Pack>::Options o, bool fix, Eliminate eliminate) {
        const View view(in);
        const double opt = best(all);
        BucketGraph<Pack> bg(view.pv, pack, o);
        bg.build();
        for (const double over : {20.5, 0.5, 0.5}) {
            CAPTURE(over);
            const double gap = opt + over;
            const Tours tours = tours_of(bg.solve());
            CHECK(bg.exact_complete());
            CHECK(each_once(tours));
            CHECK(std::abs(best(tours) - opt) < 1e-6);
            if constexpr (std::is_same_v<Pack, KeepAllPack>) {
                CHECK(same_tours(within(tours, gap), within(all, gap)));
            }
            REQUIRE(bg.bounds_cover_gap(gap));
            if (fix) {
                bg.fix_buckets(gap);
            }
            if (eliminate == Eliminate::ByBounds) {
                bg.eliminate_arcs(gap);
            } else if (eliminate == Eliminate::ByLabels) {
                bg.eliminate_arcs_label_based(gap);
            }
            Lost lost;
            for (const auto& [tour, t] : within(all, gap)) {
                const Lost of_tour = lost_of(bg, in, tour);
                lost.buckets += of_tour.buckets;
                lost.arcs += of_tour.arcs;
            }
            CHECK(lost.buckets == 0);
            CHECK(lost.arcs == 0);
            bg.set_theta(gap);
        }
        CHECK(std::abs(best(tours_of(bg.solve())) - opt) < 1e-6);
        CHECK(bounds_hold(bg.label_path_bounds(opt + 0.5), in, within(all, opt + 0.5)));
        bg.set_stage(Stage::Enumerate);
        CHECK(same_tours(tours_of(bg.solve()), within(all, opt + 0.5)));
        fixed += bg.n_fixed_buckets();
        eliminated += bg.eliminated_bucket_arcs();
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            jumps += std::ssize(bg.jump_arcs(bi, Direction::Forward));
        }
    };
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 24; ++seed) {
            const bool tenths = seed % 3 == 0;
            Instance in = random_instance(seed, n_main, true, tenths);
            if (seed % 2 == 0) {
                fill_with_best_tour(in);
                ++full;
            }
            const Tours all = brute_force(in);
            const NgPack dominating(in.ng_resource());
            const KeepAllPack keeping(in.ng_resource(), NeverDominates{});
            for (const double whole_step : {1.0, 2.0, 7.0}) {
                const double step = tenths ? whole_step / 10.0 : whole_step;
                for (const bool no_jump_arcs : {false, true}) {
                    for (const auto& [fix, eliminate] :
                         {std::pair(true, Eliminate::No), std::pair(false, Eliminate::ByBounds),
                          std::pair(false, Eliminate::ByLabels),
                          std::pair(true, Eliminate::ByBounds),
                          std::pair(true, Eliminate::ByLabels)}) {
                        for (const bool cross : {false, true}) {
                            CAPTURE(n_main);
                            CAPTURE(seed);
                            CAPTURE(step);
                            CAPTURE(no_jump_arcs);
                            CAPTURE(fix);
                            CAPTURE(static_cast<int>(eliminate));
                            CAPTURE(cross);
                            auto o = symmetric_options<NgPack>(cross);
                            o.bucket_steps = {step, n_main == 2 ? step : 0.0};
                            o.no_jump_arcs = no_jump_arcs;
                            run(dominating, in, all, o, fix, eliminate);
                            auto k = symmetric_options<KeepAllPack>(cross);
                            k.bucket_steps = o.bucket_steps;
                            k.no_jump_arcs = no_jump_arcs;
                            run(keeping, in, all, k, fix, eliminate);
                        }
                    }
                }
            }
        }
    }
    CHECK(full > 0);
    CHECK(fixed > 0);
    CHECK(eliminated > 0);
    CHECK(jumps > 0);
}

// Each edge of the ring costs -1 and consumes 2 of 10, so load 8 opens the
// bucket [8, 9), whose mirror [1, 2) does not hold the 2 of the way back.
TEST_CASE("symmetric fixing leaves the best tour its path bounds (#358)") {
    Instance in(5, 1, {10.0, 0.0});
    for (int i = 0; i < 5; ++i) {
        in.add_edge(i, (i + 1) % 5, -1.0, 2.0);
    }
    in.fill_ng();
    const View view(in);
    for (const bool cross : {false, true}) {
        CAPTURE(cross);
        auto o = symmetric_options<NgPack>(cross);
        o.bucket_steps = {1.0, 0.0};
        BucketGraph<NgPack> bg(view.pv, NgPack(in.ng_resource()), o);
        bg.build();
        CHECK(best(tours_of(bg.solve())) == approx(-5.0));
        CHECK(bg.fix_buckets(-4.5) > 0);
        const auto bounds = bg.label_path_bounds(-4.5);
        CHECK((bounds &&
               std::ranges::all_of(bounds->through, [](double c) { return c == approx(-5.0); })));
    }
}

// In tenths a tour's backward load may round into the bucket under the one its
// forward load is in. label_path_bounds() labels backward too, so fixing must
// leave that bucket open to it (#358).
TEST_CASE("symmetric fixing keeps the path bounds of loads in tenths (#358)") {
    int64_t fixed = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 150; ++seed) {
            Instance in = random_instance(seed, n_main, true, true);
            fill_with_best_tour(in);
            const Tours all = brute_force(in);
            const double opt = best(all);
            const View view(in);
            const NgPack pack(in.ng_resource());
            for (const double step : {0.1, 0.2}) {
                for (const double over : {0.5, 20.5}) {
                    for (const bool cross : {false, true}) {
                        CAPTURE(n_main);
                        CAPTURE(seed);
                        CAPTURE(step);
                        CAPTURE(over);
                        CAPTURE(cross);
                        auto o = symmetric_options<NgPack>(cross);
                        o.bucket_steps = {step, n_main == 2 ? step : 0.0};
                        BucketGraph<NgPack> bg(view.pv, pack, o);
                        bg.build();
                        (void)bg.solve();
                        fixed += bg.fix_buckets(opt + over);
                        CHECK(bounds_hold(bg.label_path_bounds(opt + over), in,
                                          within(all, opt + over)));
                    }
                }
            }
        }
    }
    CHECK(fixed > 0);
}

// Elimination reads no label past the midpoint, which an enumeration with the
// option does not make (#356), and labels at a larger gap as ever, though the
// stage in force is Stage::Exact again.
TEST_CASE("cross_join: elimination after an enumeration is as without it (#333)") {
    int could = 0;
    for (int seed = 0; seed < 40; ++seed) {
        CAPTURE(seed);
        const Instance in = random_instance(seed, 1, true);
        const View view(in);
        const NgPack pack(in.ng_resource());
        auto gone = [&](bool cross) {
            Solver<NgPack>::Options o;
            o.symmetric = true;
            o.theta = 1e9;
            o.cross_join = cross;
            Solver<NgPack> solver(view.pv, pack, o);
            solver.build();
            solver.set_stage(Stage::Exact);
            const double opt = best(tours_of(solver.solve()));
            (void)solver.enumerate(opt + 1.0);
            CHECK(solver.exact_complete());
            solver.eliminate_arcs(opt + 20.0);
            return solver.eliminated_bucket_arcs();
        };
        const int64_t without = gone(false);
        CHECK(gone(true) == without);
        could += without > 0 ? 1 : 0;
    }
    CHECK(could > 20);
}

// label_path_bounds() is Stage::Exact as well, but labels every load, so it
// leaves no arc out: neither before a solve set a midpoint nor after one.
TEST_CASE("cross_join: labelled path bounds are those without it (#333)") {
    for (int seed = 0; seed < 40; ++seed) {
        CAPTURE(seed);
        const Instance in = random_instance(seed, 1 + (seed % 2), true);
        const View view(in);
        const NgPack pack(in.ng_resource());
        BucketGraph<NgPack> plain(view.pv, pack, symmetric_options<NgPack>(false));
        plain.build();
        const auto want = plain.label_path_bounds(1e9);
        REQUIRE(want.has_value());

        BucketGraph<NgPack> bg(view.pv, pack, symmetric_options<NgPack>(true));
        bg.build();
        for (const bool solved : {false, true}) {
            CAPTURE(solved);
            if (solved) {
                (void)bg.solve();
                // The bounds elimination works with, not least costs (#355).
                CHECK(bounds_hold(bg.path_bounds(), in, brute_force(in)));
            }
            const auto got = bg.label_path_bounds(1e9);
            REQUIRE(got.has_value());
            CHECK(bg.labels_created() == plain.labels_created());
            const bool same = got && want && got->through == want->through;
            CHECK(same);
            CHECK(bg.bounds_cover_gap(1e9));
        }
    }
}

TEST_CASE("cross_join: an exact solve of a graph with arcs missing keeps the optimum (#355)") {
    using BG = BucketGraph<NgPack>;
    for (int seed = 0; seed < 40; seed += 2) {
        CAPTURE(seed);
        const Instance in = random_instance(seed, 1, true);
        const View view(in);
        const NgPack pack(in.ng_resource());
        const double opt = best(brute_force(in));
        BG bg(view.pv, pack, symmetric_options<NgPack>(true));
        auto solves = [&] {
            CHECK(std::abs(best(tours_of(bg.solve())) - opt) < 1e-6);
            CHECK(bg.exact_complete());
        };

        // Eliminated and fixed on label_bounds(), which labels as without the
        // option.
        bg.build();
        bg.label_bounds(opt + 1.0);
        BG plain(view.pv, pack, symmetric_options<NgPack>(false));
        plain.build();
        plain.label_bounds(opt + 1.0);
        CHECK(bg.labels_created() == plain.labels_created());
        CHECK(bg.bounds_cover_gap(opt + 1.0));
        for (BG* g : {&bg, &plain}) {
            g->eliminate_arcs(opt + 1.0);
            g->fix_buckets(opt + 1.0);
        }
        CHECK(bg.eliminated_bucket_arcs() > 0);
        CHECK(bg.eliminated_bucket_arcs() == plain.eliminated_bucket_arcs());
        CHECK(bg.n_fixed_buckets() == plain.n_fixed_buckets());
        solves();
        bg.reset_elimination();
        solves();

        // Under a filter with one interval per arc, over every load.
        const auto n_arcs = static_cast<std::size_t>(view.pv.n_arcs);
        std::vector<int> begin(n_arcs + 1);
        std::ranges::iota(begin, 0);
        const std::vector<double> lo(n_arcs, -1e9);
        const std::vector<double> hi(n_arcs, 1e9);
        const ArcIntervals all{.begin = begin, .lo = lo, .hi = hi};
        bg.set_bucket_arc_filter(BucketArcFilter{.forward = all, .backward = all});
        for (int round = 0; round < 3; ++round) {
            CAPTURE(round);
            solves();
            bg.fix_buckets(opt + 1.0);
            bg.eliminate_arcs(opt + 1.0);
        }
    }
}

}  // namespace
