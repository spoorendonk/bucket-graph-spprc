// The caller's bucket arc filter (#288): BucketGraph::set_bucket_arc_filter.
//
// A filter keeps arc a in a bucket only when one of a's intervals meets the
// bucket's range of the first main resource. The search is then a relaxation
// of "every arc taken at a load its intervals allow" (forward at the tail,
// and in a bidirectional search backward at the head too), inside the whole
// arcs. A brute force over all walks checks that the optimum lies between
// the two, and equals the whole-arc optimum when the filter admits a route
// attaining it.

#include "approx.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>

using namespace bgspprc;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

/// A random instance: source 0, sink n - 1, integer loads in [0, Q] at
/// every vertex. No arc enters the source or leaves the sink.
struct Instance {
    int n = 0;
    double Q = 0;
    std::vector<int> from, to;
    std::vector<double> cost, load;
    std::vector<double> lb, ub;
    const double* res[1] = {};
    const double* vlb[1] = {};
    const double* vub[1] = {};
    ProblemView pv;

    Instance(int n_vertices, double capacity, std::mt19937& rng) : n(n_vertices), Q(capacity) {
        std::uniform_int_distribution<int> load_d(1, 4);
        std::uniform_int_distribution<int> cost_d(-6, 4);
        std::bernoulli_distribution has_arc(0.45);
        for (int i = 0; i < n - 1; ++i) {
            for (int j = 1; j < n; ++j) {
                if (i != j && has_arc(rng)) {
                    from.push_back(i);
                    to.push_back(j);
                    cost.push_back(cost_d(rng));
                    load.push_back(load_d(rng));
                }
            }
        }
        lb.assign(n, 0.0);
        ub.assign(n, Q);
        res[0] = load.data();
        vlb[0] = lb.data();
        vub[0] = ub.data();
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = res;
        pv.vertex_lb = vlb;
        pv.vertex_ub = vub;
        pv.n_main_resources = 1;
    }

    [[nodiscard]] int n_arcs() const { return static_cast<int>(from.size()); }
};

/// Intervals per arc, owning the arrays an ArcIntervals borrows.
struct OwnedIntervals {
    std::vector<int> begin;
    std::vector<double> lo, hi;

    explicit OwnedIntervals(const std::vector<std::vector<std::pair<double, double>>>& per_arc) {
        begin.push_back(0);
        for (const auto& list : per_arc) {
            for (const auto& [l, h] : list) {
                lo.push_back(l);
                hi.push_back(h);
            }
            begin.push_back(static_cast<int>(lo.size()));
        }
    }

    [[nodiscard]] ArcIntervals view() const { return {.begin = begin, .lo = lo, .hi = hi}; }

    [[nodiscard]] bool allows(int a, double q) const {
        for (int k = begin[a]; k < begin[a + 1]; ++k) {
            if (lo[k] <= q && q <= hi[k]) {
                return true;
            }
        }
        return false;
    }
};

using Intervals = std::vector<std::vector<std::pair<double, double>>>;

/// Random closed intervals within [0, Q], at multiples of 0.5.
Intervals random_intervals(const Instance& inst, std::mt19937& rng) {
    std::uniform_int_distribution<int> count_d(0, 2);
    std::uniform_int_distribution<int> half_d(0, static_cast<int>(2 * inst.Q));
    Intervals out(inst.n_arcs());
    for (auto& list : out) {
        for (int k = count_d(rng); k > 0; --k) {
            double a = 0.5 * half_d(rng);
            double b = 0.5 * half_d(rng);
            list.emplace_back(std::min(a, b), std::max(a, b));
        }
    }
    return out;
}

/// Every walk from the source to the sink within the load window: its cost,
/// and whether it respects fw (each arc at the load at its tail) and bw
/// (each arc at Q less the load after its head). Calls f(cost, arcs, fw_ok,
/// bw_ok).
template <typename F>
void for_each_route(const Instance& inst, const OwnedIntervals* fw, const OwnedIntervals* bw, F f) {
    std::vector<int> arcs;
    const auto visit = [&](auto&& self, int v, double q, double c) -> void {
        if (v == inst.n - 1) {
            bool fw_ok = true;
            bool bw_ok = true;
            double at = 0;
            double total = q;
            for (int a : arcs) {
                if (fw != nullptr && !fw->allows(a, at)) {
                    fw_ok = false;
                }
                at += inst.load[a];
                // The load after the head is total - at; a backward label
                // there holds Q less it.
                if (bw != nullptr && !bw->allows(a, inst.Q - (total - at))) {
                    bw_ok = false;
                }
            }
            f(c, arcs, fw_ok, bw_ok);
            return;
        }
        for (int a = 0; a < inst.n_arcs(); ++a) {
            if (inst.from[a] != v || q + inst.load[a] > inst.Q) {
                continue;
            }
            arcs.push_back(a);
            self(self, inst.to[a], q + inst.load[a], c + inst.cost[a]);
            arcs.pop_back();
        }
    };
    visit(visit, 0, 0.0, 0.0);
}

struct Optima {
    double whole = kInf;   // over every route
    double strict = kInf;  // over the routes the filter allows exactly
    std::vector<int> whole_route;
};

Optima brute_force(const Instance& inst, const OwnedIntervals& fw, const OwnedIntervals& bw,
                   bool bidir) {
    Optima o;
    for_each_route(inst, &fw, &bw,
                   [&](double c, const std::vector<int>& arcs, bool fw_ok, bool bw_ok) {
                       if (c < o.whole) {
                           o.whole = c;
                           o.whole_route = arcs;
                       }
                       if (fw_ok && (!bidir || bw_ok)) {
                           o.strict = std::min(o.strict, c);
                       }
                   });
    return o;
}

struct Result {
    double best = kInf;
    std::vector<std::vector<int>> routes;
    int64_t labels = 0;
    int64_t non_dominated = 0;
};

/// The paths' least cost, after checking each is a route of the instance at
/// its cost.
template <class Graph>
Result solve(Graph& bg, const Instance& inst) {
    Result r;
    for (const auto& p : bg.solve()) {
        double c = 0;
        double q = 0;
        int v = 0;
        for (int a : p.arcs) {
            REQUIRE(inst.from[a] == v);
            v = inst.to[a];
            q += inst.load[a];
            c += inst.cost[a];
        }
        REQUIRE(v == inst.n - 1);
        REQUIRE(q <= inst.Q);
        CHECK(p.reduced_cost == approx(c));
        r.best = std::min(r.best, c);
        r.routes.push_back(p.arcs);
    }
    std::ranges::sort(r.routes);
    r.labels = bg.labels_created();
    r.non_dominated = bg.non_dominated_labels();
    return r;
}

BucketGraph<EmptyPack>::Options options(double step, bool bidir, bool no_jump) {
    return {
        .bucket_steps = {step, 1.0}, .theta = 1e9, .bidirectional = bidir, .no_jump_arcs = no_jump};
}

/// One round of elimination, by bounds or by labels, and fixing at the gap,
/// in either order.
void cut(BucketGraph<EmptyPack>& bg, double gap, bool fix_first, bool by_labels = false) {
    if (fix_first) {
        bg.fix_buckets(gap);
    }
    if (by_labels) {
        bg.eliminate_arcs_label_based(gap);
    } else {
        bg.eliminate_arcs(gap);
    }
    if (!fix_first) {
        bg.fix_buckets(gap);
    }
}

/// Widens fw and bw so that the route keeps every arc at its own loads.
void admit(const Instance& inst, const std::vector<int>& route, Intervals& fw, Intervals& bw) {
    double total = 0;
    for (int a : route) {
        total += inst.load[a];
    }
    double at = 0;
    for (int a : route) {
        fw[a].emplace_back(at, at);
        at += inst.load[a];
        bw[a].emplace_back(inst.Q - (total - at), inst.Q - (total - at));
    }
}

}  // namespace

TEST_CASE("bucket arc filter: optimum between whole arcs and the strict lists") {
    std::mt19937 rng(288);
    int checked = 0;
    int strictly_between = 0;
    for (int trial = 0; trial < 60; ++trial) {
        const int n = 5 + (trial % 3);
        const double Q = 8 + (trial % 5);
        Instance inst(n, Q, rng);
        if (inst.n_arcs() == 0) {
            continue;
        }
        Intervals fw_iv = random_intervals(inst, rng);
        Intervals bw_iv = random_intervals(inst, rng);
        for (const double step : {1.0, 2.5, 3.0}) {
            for (const bool bidir : {false, true}) {
                for (const bool no_jump : {false, true}) {
                    CAPTURE(trial);
                    CAPTURE(step);
                    CAPTURE(bidir);
                    CAPTURE(no_jump);
                    const OwnedIntervals fw(fw_iv);
                    const OwnedIntervals bw(bw_iv);
                    const Optima o = brute_force(inst, fw, bw, bidir);

                    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, options(step, bidir, no_jump));
                    bg.set_bucket_arc_filter(
                        BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                    bg.build();
                    const Result r = solve(bg, inst);
                    if (o.whole == kInf) {
                        CHECK(r.best == kInf);
                        continue;
                    }
                    CHECK(r.best >= o.whole - 1e-9);
                    CHECK(r.best <= o.strict + 1e-9);
                    ++checked;
                    if (o.whole < r.best && r.best < o.strict) {
                        ++strictly_between;
                    }

                    // reset_elimination lays the arcs again and filters them
                    // again: the same search.
                    bg.reset_elimination();
                    CHECK(solve(bg, inst).routes == r.routes);
                }
            }
        }
    }
    CHECK(checked > 100);
    // The filter cuts some searches below the whole arcs' optimum.
    CHECK(strictly_between > 0);
}

TEST_CASE("bucket arc filter: the completion prune keeps the best route allowed (#318)") {
    // The prune reads the bounds over the filtered arcs. At a theta above it
    // the best route on the lists stays, after elimination and fixing too
    // (there checked against the brute force alone). Wide intervals, so
    // that labels have ways on that cost too much.
    std::mt19937 rng(3180);
    int checked = 0;
    std::array<int64_t, 2> labels_saved{};
    // Labels early_completion_prune saves on top of the prune (#374), and the
    // jump arcs its graphs had.
    std::array<int64_t, 2> saved_early{};
    std::array<int64_t, 2> jumps_early{};
    // Labels completion_from_backward saves on top of both (#376).
    int64_t saved_partner = 0;
    for (int trial = 0; trial < 150; ++trial) {
        const Instance inst(6 + (trial % 3), 9 + (trial % 4), rng);
        Intervals fw_iv(inst.n_arcs());
        Intervals bw_iv(inst.n_arcs());
        // About half start at 0, the load an arc out of the source is taken at.
        const int q = static_cast<int>(inst.Q);
        std::uniform_int_distribution<int> half_d(-q, q);
        for (auto* list : {&fw_iv, &bw_iv}) {
            for (auto& intervals : *list) {
                const double a = 0.5 * std::max(0, half_d(rng));
                intervals.emplace_back(a, a + (0.6 * inst.Q));
            }
        }
        const OwnedIntervals fw(fw_iv);
        const OwnedIntervals bw(bw_iv);
        for (const bool bidir : {false, true}) {
            const Optima o = brute_force(inst, fw, bw, bidir);
            if (o.strict == kInf) {
                continue;
            }
            for (const double step : {1.0, 2.5, 3.0}) {
                for (const bool no_jump : {false, true}) {
                    CAPTURE(trial);
                    CAPTURE(step);
                    CAPTURE(bidir);
                    CAPTURE(no_jump);
                    auto opts = options(step, bidir, no_jump);
                    opts.theta = o.strict + 0.5;
                    opts.completion_prune = false;
                    opts.completion_from_backward = false;
                    BucketGraph<EmptyPack> plain(inst.pv, EmptyPack{}, opts);
                    opts.completion_prune = true;
                    opts.early_completion_prune = false;
                    BucketGraph<EmptyPack> pruned(inst.pv, EmptyPack{}, opts);
                    opts.early_completion_prune = true;
                    BucketGraph<EmptyPack> early(inst.pv, EmptyPack{}, opts);
                    opts.completion_from_backward = true;
                    BucketGraph<EmptyPack> partner(inst.pv, EmptyPack{}, opts);
                    for (auto* g : {&plain, &pruned, &early, &partner}) {
                        g->set_bucket_arc_filter(
                            BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                        g->build();
                    }
                    ++checked;
                    const Result u = solve(plain, inst);
                    for (int round = 0; round < 3; ++round) {
                        CAPTURE(round);
                        const Result p = solve(pruned, inst);
                        CHECK(p.best >= o.whole - 1e-9);
                        CHECK(p.best <= o.strict + 1e-9);
                        if (round == 0) {
                            // Forward only, a label's bound covers every way
                            // on it has. A join's backward half and its arc
                            // need not be on the forward lists, so a cheaper
                            // route the lists refuse may go bidirectionally.
                            CHECK(p.best >= u.best - 1e-9);
                            if (!bidir) {
                                CHECK(p.best == approx(u.best));
                            }
                            // Fewer labels in all, not in each search: a
                            // label pruned may have dominated one at a bucket
                            // with no way on, whose bound INF never prunes.
                            labels_saved[static_cast<std::size_t>(bidir)] += u.labels - p.labels;
                        }
                        jumps_early[static_cast<std::size_t>(bidir)] += early.n_jump_arcs();
                        const Result e = solve(early, inst);
                        CHECK(e.best >= o.whole - 1e-9);
                        CHECK(e.best <= o.strict + 1e-9);
                        if (!bidir) {
                            CHECK(e.best == approx(p.best));
                        }
                        saved_early[static_cast<std::size_t>(bidir)] += p.labels - e.labels;
                        const Result b = solve(partner, inst);
                        CHECK(b.best >= o.whole - 1e-9);
                        CHECK(b.best <= o.strict + 1e-9);
                        if (round == 0) {
                            // What it drops is in no path under theta the join
                            // could make, by the filter or not.
                            CHECK(b.best <= e.best + 1e-9);
                        }
                        saved_partner += e.labels - b.labels;
                        cut(partner, opts.theta, round % 2 == 0);
                        cut(pruned, opts.theta, round % 2 == 0);
                        cut(early, opts.theta, round % 2 == 0);
                    }
                }
            }
        }
    }
    CHECK(checked > 300);
    CHECK(saved_partner > 0);
    for (const std::size_t k : {0, 1}) {
        CAPTURE(k);
        CHECK(labels_saved[k] > 0);
        CHECK(saved_early[k] > 0);
        CHECK(jumps_early[k] > 0);
    }
}

TEST_CASE("bucket arc filter: the early prune counts a jump arc once (#374)") {
    // One route, 0 -> 1 -> 2 -> 3 -> 4, of cost -2 under a theta of 0. Its two
    // middle arcs cost 10 each and are allowed only at a load the label does
    // not have: forward 1 -> 2 at vertex 1, backward 2 -> 3 at vertex 3. So
    // the label takes a jump arc, and the jump bucket's own bound has the
    // arc's 10 in it: added to the arc's cost it would make the sum 8 and lose
    // the route in both directions, as no arc joins 1 to 3.
    const int from[] = {0, 1, 2, 3};
    const int to[] = {1, 2, 3, 4};
    const double cost[] = {-11, 10, 10, -11};
    const double load[] = {1, 1, 1, 1};
    const double lb[] = {0, 0, 0, 0, 0};
    const double ub[] = {20, 20, 20, 20, 20};
    const double* res[] = {load};
    const double* vlb[] = {lb};
    const double* vub[] = {ub};
    ProblemView pv;
    pv.n_vertices = 5;
    pv.source = 0;
    pv.sink = 4;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = res;
    pv.vertex_lb = vlb;
    pv.vertex_ub = vub;
    pv.n_main_resources = 1;

    const std::vector<std::pair<double, double>> any{{0.0, 20.0}};
    const OwnedIntervals fw(Intervals{any, {{6.0, 9.0}}, any, any});
    const OwnedIntervals bw(Intervals{any, any, {{11.0, 14.0}}, any});
    for (const bool bidir : {false, true}) {
        for (const bool early : {false, true}) {
            CAPTURE(bidir);
            CAPTURE(early);
            auto opts = options(5.0, bidir, false);
            opts.theta = 0;
            opts.early_completion_prune = early;
            BucketGraph<EmptyPack> bg(pv, EmptyPack{}, opts);
            bg.set_bucket_arc_filter(BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
            bg.build();
            CHECK(bg.n_jump_arcs() > 0);
            const auto paths = bg.solve();
            REQUIRE(!paths.empty());
            CHECK(paths[0].arcs == std::vector<int>{0, 1, 2, 3});
            CHECK(paths[0].reduced_cost == approx(-2.0));
        }
    }
}

TEST_CASE("bucket arc filter: a concurrent build filters both directions as a sequential one") {
    // concurrent_setup lays and filters the backward arcs on its own path of
    // build() (#257), on a parallel executor.
    std::mt19937 rng(2884);
    int bw_dropped = 0;
    for (int trial = 0; trial < 20; ++trial) {
        Instance inst(6, 10, rng);
        const OwnedIntervals fw(random_intervals(inst, rng));
        const OwnedIntervals bw(random_intervals(inst, rng));
        const BucketArcFilter filter{.forward = fw.view(), .backward = bw.view()};
        for (const bool no_jump : {false, true}) {
            CAPTURE(trial);
            CAPTURE(no_jump);
            BucketGraph<EmptyPack> seq(inst.pv, EmptyPack{}, options(2.0, true, no_jump));
            seq.set_bucket_arc_filter(filter);
            seq.build();
            using Concurrent = BucketGraph<EmptyPack, StdThreadExecutor>;
            Concurrent con(inst.pv, EmptyPack{},
                           Concurrent::Options{.bucket_steps = {2.0, 1.0},
                                               .theta = 1e9,
                                               .bidirectional = true,
                                               .no_jump_arcs = no_jump,
                                               .concurrent_setup = true});
            con.set_bucket_arc_filter(filter);
            con.build();
            BucketGraph<EmptyPack> plain(inst.pv, EmptyPack{}, options(2.0, true, no_jump));
            plain.build();
            CHECK(con.n_bucket_arcs() == seq.n_bucket_arcs());
            CHECK(con.n_jump_arcs() == seq.n_jump_arcs());
            for (int bi = 0; bi < seq.n_buckets(); ++bi) {
                for (const Direction dir : {Direction::Forward, Direction::Backward}) {
                    const auto a = seq.bucket_arcs(bi, dir);
                    const auto b = con.bucket_arcs(bi, dir);
                    CHECK(std::ranges::equal(a, b, {}, &BucketArc::arc_id, &BucketArc::arc_id));
                    if (dir == Direction::Backward &&
                        !std::ranges::equal(a, plain.bucket_arcs(bi, dir), {}, &BucketArc::arc_id,
                                            &BucketArc::arc_id)) {
                        ++bw_dropped;
                    }
                }
            }
            CHECK(solve(con, inst).routes == solve(seq, inst).routes);
        }
    }
    CHECK(bw_dropped > 0);  // the filter dropped backward arcs
}

namespace {

/// lb[0] of vertex 1's buckets that hold arc a in direction dir, sorted.
std::vector<double> keeping(const BucketGraph<EmptyPack>& bg, int a, Direction dir) {
    std::vector<double> out;
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        const Bucket& b = bg.buckets()[bi];
        if (b.vertex == 1 && std::ranges::any_of(bg.bucket_arcs(bi, dir), [a](const BucketArc& ba) {
                return ba.arc_id == a;
            })) {
            out.push_back(b.lb[0]);
        }
    }
    std::ranges::sort(out);
    return out;
}

}  // namespace

TEST_CASE("bucket arc filter: a bucket keeps an arc when an interval meets its range") {
    // Source 0, vertex 1, sink 2; arcs 0 -> 1 and 1 -> 2 consume 1 of the
    // load in window [0, 6], at step 2: vertex 1's buckets start at 0, 2 and
    // 4, the last closed at 6. Arc 1 is filtered forward (at its tail) and arc
    // 0 backward (at its head), both at vertex 1. A second main resource
    // splits each load bucket in two, which the filter does not read.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {-1, -1};
    double load[] = {1, 1};
    double time[] = {1, 1};
    double lb[] = {0, 0, 0};
    double ub[] = {6, 6, 6};
    double tlb[] = {0, 0, 0};
    double tub[] = {4, 4, 4};
    const double* res[] = {load, time};
    const double* vlb[] = {lb, tlb};
    const double* vub[] = {ub, tub};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 2;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.arc_resource = res;
    pv.vertex_lb = vlb;
    pv.vertex_ub = vub;

    struct Case {
        double lo, hi;
        std::vector<double> kept;  // lb[0] of the load buckets keeping the arc
    };
    const Case cases[] = {
        // hi at the second bucket's lb
        {.lo = 0.0, .hi = 2.0, .kept = {0.0, 2.0}},
        // inside one bucket
        {.lo = 1.0, .hi = 1.5, .kept = {0.0}},
        // inside one bucket, from its lb
        {.lo = 2.0, .hi = 3.99, .kept = {2.0}},
        // lo at the second bucket's ub, which is open
        {.lo = 4.0, .hi = 4.0, .kept = {4.0}},
        // lo at the last bucket's ub, which is closed
        {.lo = 6.0, .hi = 6.0, .kept = {4.0}},
        // past every bucket
        {.lo = 6.5, .hi = 9.0, .kept = {}},
        // before every bucket
        {.lo = -3.0, .hi = -1.0, .kept = {}},
        {.lo = -1.0, .hi = 9.0, .kept = {0.0, 2.0, 4.0}},
    };
    const Intervals all(2, {{-1e9, 1e9}});
    for (const int n_main : {1, 2}) {
        CAPTURE(n_main);
        pv.n_resources = n_main;
        pv.n_main_resources = n_main;
        const auto copies = [n_main](const std::vector<double>& lbs) {
            std::vector<double> out;
            for (const double l : lbs) {
                out.insert(out.end(), static_cast<std::size_t>(n_main), l);
            }
            return out;
        };
        const BucketGraph<EmptyPack>::Options opts{
            .bucket_steps = {2.0, 2.0}, .theta = 1e9, .bidirectional = true};
        BucketGraph<EmptyPack> plain(pv, EmptyPack{}, opts);
        plain.build();
        REQUIRE(keeping(plain, 1, Direction::Forward) == copies({0.0, 2.0, 4.0}));
        REQUIRE(keeping(plain, 0, Direction::Backward) == copies({0.0, 2.0, 4.0}));
        for (const Case& c : cases) {
            CAPTURE(c.lo);
            CAPTURE(c.hi);
            Intervals fw_iv = all;
            Intervals bw_iv = all;
            fw_iv[1] = {{c.lo, c.hi}};
            bw_iv[0] = {{c.lo, c.hi}};
            const OwnedIntervals fw(fw_iv);
            const OwnedIntervals bw(bw_iv);
            BucketGraph<EmptyPack> bg(pv, EmptyPack{}, opts);
            bg.set_bucket_arc_filter(BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
            bg.build();
            CHECK(keeping(bg, 1, Direction::Forward) == copies(c.kept));
            CHECK(keeping(bg, 0, Direction::Backward) == copies(c.kept));
            // The arcs it does not filter stay everywhere.
            CHECK(keeping(bg, 0, Direction::Forward) == keeping(plain, 0, Direction::Forward));
            CHECK(keeping(bg, 1, Direction::Backward) == keeping(plain, 1, Direction::Backward));
        }
    }
}

TEST_CASE("bucket arc filter: a filter admitting an optimal route loses nothing") {
    std::mt19937 rng(2881);
    int checked = 0;
    int eliminated = 0;
    for (int trial = 0; trial < 60; ++trial) {
        Instance inst(5 + (trial % 3), 8 + (trial % 5), rng);
        if (inst.n_arcs() == 0) {
            continue;
        }
        const OwnedIntervals none(Intervals(inst.n_arcs()));
        const Optima whole = brute_force(inst, none, none, false);
        if (whole.whole == kInf) {
            continue;
        }
        Intervals fw_iv = random_intervals(inst, rng);
        Intervals bw_iv = random_intervals(inst, rng);
        admit(inst, whole.whole_route, fw_iv, bw_iv);
        const OwnedIntervals fw(fw_iv);
        const OwnedIntervals bw(bw_iv);
        for (const double step : {1.0, 2.5, 3.0}) {
            for (const bool bidir : {false, true}) {
                for (const bool no_jump : {false, true}) {
                    CAPTURE(trial);
                    CAPTURE(step);
                    CAPTURE(bidir);
                    CAPTURE(no_jump);
                    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, options(step, bidir, no_jump));
                    bg.set_bucket_arc_filter(
                        BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                    bg.build();
                    CHECK(solve(bg, inst).best == approx(whole.whole));
                    ++checked;
                    // Nor does any round of elimination and fixing within the
                    // gap: the next one reads bounds over what the last left.
                    for (const int way : {0, 1, 2, 3}) {
                        const bool fix_first = way % 2 == 0;
                        const bool by_labels = way >= 2;
                        if (by_labels && !bidir) {
                            continue;  // the same as by bounds
                        }
                        bg.reset_elimination();
                        CHECK(solve(bg, inst).best == approx(whole.whole));
                        for (int round = 0; round < 3; ++round) {
                            CAPTURE(fix_first);
                            CAPTURE(by_labels);
                            CAPTURE(round);
                            cut(bg, whole.whole + 0.5, fix_first, by_labels);
                            eliminated += static_cast<int>(bg.eliminated_bucket_arcs() > 0);
                            CHECK(solve(bg, inst).best == approx(whole.whole));
                        }
                    }
                }
            }
        }
    }
    CHECK(checked > 100);
    CHECK(eliminated > 100);
}

TEST_CASE("bucket arc filter: a filter allowing everything changes nothing") {
    std::mt19937 rng(2882);
    for (int trial = 0; trial < 20; ++trial) {
        Instance inst(6, 10, rng);
        const OwnedIntervals all(Intervals(inst.n_arcs(), {{-1e9, 1e9}}));
        for (const bool bidir : {false, true}) {
            for (const bool no_jump : {false, true}) {
                CAPTURE(trial);
                CAPTURE(bidir);
                CAPTURE(no_jump);
                BucketGraph<EmptyPack> plain(inst.pv, EmptyPack{}, options(2.0, bidir, no_jump));
                plain.build();
                const Result a = solve(plain, inst);

                BucketGraph<EmptyPack> filtered(inst.pv, EmptyPack{}, options(2.0, bidir, no_jump));
                filtered.set_bucket_arc_filter(
                    BucketArcFilter{.forward = all.view(), .backward = all.view()});
                filtered.build();
                const Result b = solve(filtered, inst);
                CHECK(b.routes == a.routes);
                CHECK(b.labels == a.labels);
                CHECK(b.non_dominated == a.non_dominated);
                CHECK(filtered.n_bucket_arcs() == plain.n_bucket_arcs());
                CHECK(filtered.n_jump_arcs() == 0);
            }
        }
    }
}

TEST_CASE("bucket arc filter: setting, clearing and refusing") {
    std::mt19937 rng(2883);
    Instance inst(6, 10, rng);
    REQUIRE(inst.n_arcs() > 0);
    const OwnedIntervals empty(Intervals(inst.n_arcs()));

    BucketGraph<EmptyPack> plain(inst.pv, EmptyPack{}, options(2.0, true, false));
    plain.build();
    const Result whole = solve(plain, inst);

    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, options(2.0, true, false));
    bg.build();
    bg.set_bucket_arc_filter(BucketArcFilter{.forward = empty.view(), .backward = empty.view()});
    // The next solve builds with it: no arc is allowed, so no path.
    CHECK(bg.solve().empty());
    CHECK(bg.eliminated_bucket_arcs() == 0);  // counts only the engine's own
    bg.set_bucket_arc_filter(std::nullopt);
    CHECK_FALSE(bg.bucket_arc_filter().has_value());
    CHECK(solve(bg, inst).routes == whole.routes);

    SECTION("malformed intervals are refused, keeping the filter") {
        const OwnedIntervals all(Intervals(inst.n_arcs(), {{-1e9, 1e9}}));
        bg.set_bucket_arc_filter(BucketArcFilter{.forward = all.view(), .backward = all.view()});
        OwnedIntervals bad(Intervals(inst.n_arcs()));
        bad.begin.pop_back();
        CHECK_THROWS_AS(bg.set_bucket_arc_filter(
                            BucketArcFilter{.forward = bad.view(), .backward = empty.view()}),
                        std::invalid_argument);
        OwnedIntervals reversed(Intervals(inst.n_arcs()));
        reversed.begin.back() = 1;
        reversed.lo = {2.0};
        reversed.hi = {1.0};
        CHECK_THROWS_AS(bg.set_bucket_arc_filter(
                            BucketArcFilter{.forward = empty.view(), .backward = reversed.view()}),
                        std::invalid_argument);
        OwnedIntervals nan_iv(Intervals(inst.n_arcs()));
        nan_iv.begin.back() = 1;
        nan_iv.lo = {std::nan("")};
        nan_iv.hi = {1.0};
        CHECK_THROWS_AS(bg.set_bucket_arc_filter(
                            BucketArcFilter{.forward = nan_iv.view(), .backward = empty.view()}),
                        std::invalid_argument);
        OwnedIntervals short_lo(Intervals(inst.n_arcs()));
        short_lo.begin.back() = 1;
        short_lo.hi = {1.0};
        CHECK_THROWS_AS(bg.set_bucket_arc_filter(
                            BucketArcFilter{.forward = short_lo.view(), .backward = empty.view()}),
                        std::invalid_argument);
        const auto& kept = bg.bucket_arc_filter();
        REQUIRE(kept.has_value());
        if (kept.has_value()) {
            CHECK(kept->forward.lo.data() == all.lo.data());
            CHECK(kept->backward.lo.data() == all.lo.data());
        }
    }
}

namespace {

/// A random symmetric instance: the depot 0 is source and sink, and each
/// joined pair has arcs both ways at one cost and load, two pairs of them
/// (parallel arcs) now and then.
struct SymmetricInstance {
    int n = 0;
    double Q = 0;
    std::vector<int> from, to;
    std::vector<double> cost, load, lb, ub;
    const double* res[1] = {};
    const double* vlb[1] = {};
    const double* vub[1] = {};
    ProblemView pv;

    SymmetricInstance(int n_vertices, double capacity, std::mt19937& rng)
        : n(n_vertices), Q(capacity) {
        std::uniform_int_distribution<int> load_d(1, 4);
        std::uniform_int_distribution<int> cost_d(-6, 4);
        std::uniform_int_distribution<int> pairs_d(0, 9);
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const int d = pairs_d(rng);
                const int pairs = d == 0 ? 2 : static_cast<int>(d < 7);
                for (int k = 0; k < pairs; ++k) {
                    const double c = cost_d(rng);
                    const double q = load_d(rng);
                    from.insert(from.end(), {i, j});
                    to.insert(to.end(), {j, i});
                    cost.insert(cost.end(), 2, c);
                    load.insert(load.end(), 2, q);
                }
            }
        }
        lb.assign(n, 0.0);
        ub.assign(n, Q);
        res[0] = load.data();
        vlb[0] = lb.data();
        vub[0] = ub.data();
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = 0;
        pv.n_arcs = n_arcs();
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = res;
        pv.vertex_lb = vlb;
        pv.vertex_ub = vub;
        pv.n_main_resources = 1;
    }

    [[nodiscard]] int n_arcs() const { return static_cast<int>(from.size()); }
};

/// The least cost of a depot tour (the depot first and last only), over all of
/// them and over those that take each arc at a load fw allows at its tail and
/// bw allows at its head (Q less the load after it).
Optima tour_optima(const SymmetricInstance& inst, const OwnedIntervals& fw,
                   const OwnedIntervals& bw) {
    Optima o;
    std::vector<int> arcs;
    const auto visit = [&](auto&& self, int v, double q, double c) -> void {
        if (v == 0 && !arcs.empty()) {
            bool allowed = true;
            double at = 0;
            for (const int a : arcs) {
                allowed = allowed && fw.allows(a, at);
                at += inst.load[a];
                allowed = allowed && bw.allows(a, inst.Q - (q - at));
            }
            if (c < o.whole) {
                o.whole = c;
                o.whole_route = arcs;
            }
            if (allowed) {
                o.strict = std::min(o.strict, c);
            }
            return;
        }
        for (int a = 0; a < inst.n_arcs(); ++a) {
            if (inst.from[a] == v && q + inst.load[a] <= inst.Q) {
                arcs.push_back(a);
                self(self, inst.to[a], q + inst.load[a], c + inst.cost[a]);
                arcs.pop_back();
            }
        }
    };
    visit(visit, 0, 0.0, 0.0);
    return o;
}

/// The paths' least cost, each a tour at its cost.
double solve_tours(BucketGraph<EmptyPack>& bg, const SymmetricInstance& inst) {
    double best = kInf;
    for (const auto& p : bg.solve()) {
        double c = 0;
        double q = 0;
        int v = 0;
        for (const int a : p.arcs) {
            REQUIRE(inst.from[a] == v);
            v = inst.to[a];
            c += inst.cost[a];
            q += inst.load[a];
        }
        REQUIRE(v == 0);
        REQUIRE(q <= inst.Q);
        CHECK(p.reduced_cost == approx(c));
        best = std::min(best, c);
    }
    return best;
}

}  // namespace

TEST_CASE("bucket arc filter: symmetric mode keeps every route the lists allow (#317)") {
    // Forward and backward lists unrelated to each other, so that a route's
    // reverse is kept by the mirrored intervals alone.
    std::mt19937 rng(317);
    int checked = 0;
    int above_whole = 0;
    int after_elimination = 0;
    int64_t labels_saved = 0;
    int64_t saved_early = 0;  // by early_completion_prune on top of that (#374)
    for (int trial = 0; trial < 80; ++trial) {
        const SymmetricInstance inst(4 + (trial % 2), 7 + (trial % 4), rng);
        if (inst.n_arcs() == 0) {
            continue;
        }
        Intervals fw_iv(inst.n_arcs());
        Intervals bw_iv(inst.n_arcs());
        std::uniform_int_distribution<int> half_d(0, static_cast<int>(2 * inst.Q));
        for (auto* list : {&fw_iv, &bw_iv}) {
            for (auto& intervals : *list) {
                const double a = 0.5 * half_d(rng);
                const double b = 0.5 * half_d(rng);
                intervals.emplace_back(std::min(a, b), std::max(a, b));
            }
        }
        if (trial % 2 == 0) {
            // The optimal tour at its own loads.
            const OwnedIntervals none(Intervals(inst.n_arcs()));
            const auto best = tour_optima(inst, none, none).whole_route;
            double total = 0;
            for (const int a : best) {
                total += inst.load[a];
            }
            double at = 0;
            for (const int a : best) {
                fw_iv[a].emplace_back(at, at);
                at += inst.load[a];
                bw_iv[a].emplace_back(inst.Q - (total - at), inst.Q - (total - at));
            }
        }
        const OwnedIntervals fw(fw_iv);
        const OwnedIntervals bw(bw_iv);
        const Optima o = tour_optima(inst, fw, bw);
        for (const double step : {1.0, 2.5, 3.0}) {
            for (const auto& [bidir, cross] :
                 {std::pair(false, false), std::pair(true, false), std::pair(true, true)}) {
                for (const bool no_jump : {false, true}) {
                    CAPTURE(trial);
                    CAPTURE(step);
                    CAPTURE(bidir);
                    CAPTURE(cross);
                    CAPTURE(no_jump);
                    auto opts = options(step, bidir, no_jump);
                    opts.symmetric = true;
                    opts.cross_join = cross;  // #355
                    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
                    bg.set_bucket_arc_filter(
                        BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                    bg.build();
                    const double best = solve_tours(bg, inst);
                    if (o.whole == kInf) {
                        CHECK(best == kInf);
                        continue;
                    }
                    CHECK(best >= o.whole - 1e-9);
                    CHECK(best <= o.strict + 1e-9);
                    ++checked;
                    above_whole += static_cast<int>(best > o.whole);
                    if (o.strict == kInf) {
                        continue;
                    }
                    // Elimination and fixing read both directions' tables: at a
                    // gap above the best allowed tour it stays.
                    for (const bool fix_first : {true, false}) {
                        bg.reset_elimination();
                        CHECK(solve_tours(bg, inst) == approx(best));
                        // More than one round: each reads bounds over the arcs
                        // the one before left.
                        for (int round = 0; round < 3; ++round) {
                            CAPTURE(fix_first);
                            CAPTURE(round);
                            cut(bg, o.strict + 0.5, fix_first);
                            after_elimination += static_cast<int>(bg.eliminated_bucket_arcs() > 0);
                            const double again = solve_tours(bg, inst);
                            CHECK(again >= o.whole - 1e-9);
                            CHECK(again <= o.strict + 1e-9);
                        }
                    }
                    // The completion prune (#318) reads the forward bounds
                    // alone, for a tour's second half too, as a forward label
                    // of its reverse: the mirrored table covers both.
                    opts.theta = o.strict + 0.5;
                    opts.completion_prune = false;
                    BucketGraph<EmptyPack> plain(inst.pv, EmptyPack{}, opts);
                    opts.completion_prune = true;
                    opts.early_completion_prune = false;
                    BucketGraph<EmptyPack> pruned(inst.pv, EmptyPack{}, opts);
                    opts.early_completion_prune = true;
                    BucketGraph<EmptyPack> early(inst.pv, EmptyPack{}, opts);
                    for (auto* g : {&plain, &pruned, &early}) {
                        g->set_bucket_arc_filter(
                            BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                        g->build();
                    }
                    const double unpruned = solve_tours(plain, inst);
                    for (int round = 0; round < 3; ++round) {
                        CAPTURE(round);
                        const double again = solve_tours(pruned, inst);
                        CHECK(again >= o.whole - 1e-9);
                        CHECK(again <= o.strict + 1e-9);
                        if (round == 0) {
                            CHECK(again >= unpruned - 1e-9);
                            labels_saved += plain.labels_created() - pruned.labels_created();
                        }
                        const double asked = solve_tours(early, inst);
                        CHECK(asked >= o.whole - 1e-9);
                        CHECK(asked <= o.strict + 1e-9);
                        saved_early += pruned.labels_created() - early.labels_created();
                        cut(pruned, opts.theta, round % 2 == 0);
                        cut(early, opts.theta, round % 2 == 0);
                    }
                }
            }
        }
    }
    CHECK(checked > 100);
    CHECK(above_whole > 0);
    CHECK(after_elimination > 0);
    CHECK(labels_saved > 0);
    CHECK(saved_early > 0);
}

TEST_CASE("bucket arc filter: symmetric mode mirrors the other direction's intervals") {
    // Depot 0 and vertex 1, window [0, 6] at step 2: vertex 1's buckets start
    // at 0, 2 and 4. Arc 0 is (0, 1) and arc 1, (1, 0), its arc back. At
    // vertex 1 arc 1 reads forward and arc 0 backward.
    int from[] = {0, 1};
    int to[] = {1, 0};
    double cost[] = {-1, -1};
    double load[] = {1, 1};
    double lb[] = {0, 0};
    double ub[] = {6, 6};
    const double* res[] = {load};
    const double* vlb[] = {lb};
    const double* vub[] = {ub};
    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 2;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = res;
    pv.vertex_lb = vlb;
    pv.vertex_ub = vub;
    pv.n_main_resources = 1;

    const Intervals none(2);
    struct Case {
        Intervals fw, bw;
        std::vector<double> kept;  // lb of vertex 1's buckets with arc 1 forward
    };
    const Case cases[] = {
        {.fw = {{}, {{0.5, 1.0}}}, .bw = none, .kept = {0.0}},
        // [0.5, 1] at arc 0's head, mirrored: [5, 5.5]
        {.fw = none, .bw = {{{0.5, 1.0}}, {}}, .kept = {4.0}},
        {.fw = {{}, {{0.5, 1.0}}}, .bw = {{{0.5, 1.0}}, {}}, .kept = {0.0, 4.0}},
        // Lists read at the depot say nothing here.
        {.fw = {{{0.0, 6.0}}, {}}, .bw = {{}, {{0.0, 6.0}}}, .kept = {}},
    };
    for (const Case& c : cases) {
        const OwnedIntervals fw(c.fw);
        const OwnedIntervals bw(c.bw);
        BucketGraph<EmptyPack> bg(
            pv, EmptyPack{},
            {.bucket_steps = {2.0, 1.0}, .theta = 1e9, .bidirectional = true, .symmetric = true});
        bg.set_bucket_arc_filter(BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
        bg.build();
        CHECK(keeping(bg, 1, Direction::Forward) == c.kept);
        // Backward, arc 0 keeps the mirrored buckets.
        std::vector<double> mirrored;
        mirrored.reserve(c.kept.size());
        for (const double l : c.kept) {
            mirrored.push_back(4.0 - l);
        }
        std::ranges::sort(mirrored);
        // The backward arcs are laid when something needs them (#372).
        bg.set_stage(Stage::Exact);
        bg.solve();
        REQUIRE(bg.path_bounds().has_value());
        CHECK(keeping(bg, 0, Direction::Backward) == mirrored);
    }
}

TEST_CASE("bucket arc filter: the arcs laid are those left of all, in their order (#372)") {
    std::mt19937 rng(372);
    int refused = 0;
    int laid = 0;
    for (int trial = 0; trial < 30; ++trial) {
        const SymmetricInstance inst(5, 9, rng);
        Intervals fw_iv(inst.n_arcs());
        Intervals bw_iv(inst.n_arcs());
        std::uniform_int_distribution<int> half_d(0, static_cast<int>(2 * inst.Q));
        for (auto* list : {&fw_iv, &bw_iv}) {
            for (auto& intervals : *list) {
                const double a = 0.5 * half_d(rng);
                const double b = 0.5 * half_d(rng);
                intervals.emplace_back(std::min(a, b), std::max(a, b));
            }
        }
        const OwnedIntervals fw(fw_iv);
        const OwnedIntervals bw(bw_iv);
        for (const bool symmetric : {false, true}) {
            CAPTURE(trial, symmetric);
            auto opts = options(2.5, true, false);
            opts.symmetric = symmetric;
            BucketGraph<EmptyPack> all(inst.pv, EmptyPack{}, opts);
            BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
            bg.set_bucket_arc_filter(BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
            for (auto* graph : {&all, &bg}) {
                graph->set_stage(Stage::Exact);
                graph->build();
                // Counted before the backward side is laid, and after.
                const auto n = graph->n_bucket_arcs();
                graph->solve();
                REQUIRE(graph->path_bounds().has_value());
                CHECK(graph->n_bucket_arcs() == n);
                CHECK(graph->eliminated_bucket_arcs() == 0);
            }
            // Whether one of the intervals meets the bucket's loads.
            const auto meets = [&](const auto& intervals, const Bucket& b, bool mirrored) {
                return std::ranges::any_of(intervals, [&](const auto& iv) {
                    const double lo = mirrored ? inst.Q - iv.second : iv.first;
                    const double hi = mirrored ? inst.Q - iv.first : iv.second;
                    return hi >= b.lb[0] && (lo < b.ub[0] || (lo <= b.ub[0] && b.ub[0] >= inst.Q));
                });
            };
            for (const Direction dir : {Direction::Forward, Direction::Backward}) {
                const auto& own = dir == Direction::Forward ? fw_iv : bw_iv;
                const auto& other = dir == Direction::Forward ? bw_iv : fw_iv;
                REQUIRE(all.n_buckets() == bg.n_buckets());
                for (int bi = 0; bi < all.n_buckets(); ++bi) {
                    std::vector<std::pair<int, int>> expected;
                    for (const auto& ba : all.bucket_arcs(bi, dir)) {
                        bool allowed = meets(own[ba.arc_id], all.bucket(bi), false);
                        for (int a = 0; a < inst.n_arcs() && symmetric; ++a) {
                            allowed = allowed || (inst.from[a] == inst.to[ba.arc_id] &&
                                                  inst.to[a] == inst.from[ba.arc_id] &&
                                                  meets(other[a], all.bucket(bi), true));
                        }
                        if (allowed) {
                            expected.emplace_back(ba.arc_id, ba.to_bucket);
                        }
                        refused += allowed ? 0 : 1;
                    }
                    std::vector<std::pair<int, int>> found;
                    for (const auto& ba : bg.bucket_arcs(bi, dir)) {
                        found.emplace_back(ba.arc_id, ba.to_bucket);
                    }
                    CHECK(found == expected);
                    laid += static_cast<int>(found.size());
                }
            }
        }
    }
    CHECK(refused > 100);
    CHECK(laid > 100);
}

TEST_CASE("bucket arc filter: a backward side laid late has the solve's costs (#372)") {
    // The caller overwrites its costs in place after the solve: the backward
    // bucket and jump arcs label_path_bounds() then lays and labels over must
    // not take them, as the forward ones do not.
    std::mt19937 rng(3720);
    std::size_t jumps = 0;
    for (int trial = 0; trial < 10; ++trial) {
        const SymmetricInstance inst(5, 9, rng);
        Intervals fw_iv(inst.n_arcs());
        std::uniform_int_distribution<int> low_d(0, 4);
        for (auto& intervals : fw_iv) {
            const double low = low_d(rng);
            intervals.emplace_back(low, low + 5.0);
        }
        const OwnedIntervals iv(fw_iv);
        std::vector<double> costs = inst.cost;
        for (double& c : costs) {
            c -= 0.5;  // unlike the base costs
        }
        const std::vector<double> solved_at = costs;
        auto opts = options(2.5, true, false);
        opts.symmetric = true;
        BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
        bg.set_bucket_arc_filter(BucketArcFilter{.forward = iv.view(), .backward = iv.view()});
        bg.set_stage(Stage::Exact);
        bg.update_arc_costs(costs.data());
        bg.build();
        bg.solve();
        std::ranges::fill(costs, 1e3);
        CHECK(bg.label_path_bounds(5.0).has_value());
        for (const Direction dir : {Direction::Forward, Direction::Backward}) {
            CAPTURE(trial, dir);
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                for (const auto& ba : bg.bucket_arcs(bi, dir)) {
                    CHECK(ba.cost == solved_at[ba.arc_id]);
                }
                for (const auto& ja : bg.jump_arcs(bi, dir)) {
                    CHECK(ja.cost == solved_at[ja.arc_id]);
                }
            }
        }
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            jumps += bg.jump_arcs(bi, Direction::Backward).size();
        }
    }
    CHECK(jumps > 0);
}

TEST_CASE("bucket arc filter: A+ counts the backward jump arcs of symmetric mode (#372)") {
    // Parallel edges between the depot and one customer. The lists keep the
    // lowest and the highest of four buckets a vertex, so each direction has
    // two bucket arcs and two jump arcs per edge and vertex: 8 with the
    // backward jump arcs and 6 without, either side of A+'s 10000 a vertex.
    constexpr int64_t kArcs = 2800;  // two an edge
    std::mt19937 rng(3721);
    SymmetricInstance inst(2, 10.0, rng);
    inst.from.clear();
    inst.to.clear();
    while (inst.n_arcs() < kArcs) {
        inst.from.insert(inst.from.end(), {0, 1});
        inst.to.insert(inst.to.end(), {1, 0});
    }
    inst.cost.assign(kArcs, 1.0);  // no path below theta: A+ is asked
    inst.load.assign(kArcs, 1.0);
    inst.res[0] = inst.load.data();
    inst.pv.n_arcs = inst.n_arcs();
    inst.pv.arc_from = inst.from.data();
    inst.pv.arc_to = inst.to.data();
    inst.pv.arc_base_cost = inst.cost.data();
    const OwnedIntervals iv(Intervals(kArcs, {{0.0, 2.0}, {8.0, 10.0}}));
    const BucketArcFilter filter{.forward = iv.view(), .backward = iv.view()};

    auto opts = options(2.5, true, false);
    opts.symmetric = true;
    opts.theta = -1e-6;
    opts.completion_prune = false;  // else too few checks to refine
    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
    bg.set_bucket_arc_filter(filter);
    bg.set_stage(Stage::Exact);
    bg.build();
    bg.lay_filtered_backward();  // nothing before a solve
    CHECK(bg.non_fixed_arc_count() == 6 * kArcs);
    CHECK(bg.solve().empty());
    CHECK(bg.non_fixed_arc_count() == 6 * kArcs);
    // The ratio A+ asks for first.
    CHECK(bg.dominance_checks() > 500 * bg.non_dominated_labels());
    bg.lay_filtered_backward();
    CHECK(bg.non_fixed_arc_count() == 8 * kArcs);

    Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                             {.bucket_steps = opts.bucket_steps,
                              .bidirectional = true,
                              .symmetric = true,
                              .theta = opts.theta,
                              .completion_prune = false});
    solver.set_bucket_arc_filter(filter);
    solver.set_stage(Stage::Exact);
    solver.build();
    const double xi = solver.xi();
    CHECK(solver.solve().empty());
    CHECK(solver.exact_complete());
    CHECK(solver.xi() == xi);  // over the 10000: no refinement
}

TEST_CASE("bucket arc filter: a route under the capacity survives repeated elimination (#317)") {
    // One route, 0 A B C D 0, of load 9 under Q = 10, each arc listed at
    // exactly the route's own loads. So a backward label reads every arc a
    // load of 1 above the forward one, two buckets on: past the midpoint the
    // bound on the route's cost up to a forward bucket must look there.
    const int ends[][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 0}};
    const double loads[] = {1, 1.5, 3, 3, 0.5};
    const double costs[] = {10, 0, -30, 0, 10};
    constexpr double kQ = 10;
    constexpr double kTotal = 9;
    for (const auto& [symmetric, cross] : {std::pair(true, false), std::pair(true, true),
                                           std::pair(false, false), std::pair(false, true)}) {
        // Symmetric: the depot is both ends and each arc has its arc back.
        // Else vertex 5 is the sink.
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> cost;
        std::vector<double> load;
        Intervals fw_iv;
        Intervals bw_iv;
        double at = 0;
        for (int k = 0; k < 5; ++k) {
            const int i = ends[k][0];
            const int j = !symmetric && k == 4 ? 5 : ends[k][1];
            const double after = kTotal - at - loads[k];
            from.push_back(i);
            to.push_back(j);
            fw_iv.push_back({{at, at}});
            bw_iv.push_back({{kQ - after, kQ - after}});
            if (symmetric) {
                from.push_back(j);
                to.push_back(i);
                fw_iv.push_back({{after, after}});
                bw_iv.push_back({{kQ - at, kQ - at}});
            }
            cost.resize(from.size(), costs[k]);
            load.resize(from.size(), loads[k]);
            at += loads[k];
        }
        const int n = symmetric ? 5 : 6;
        const std::vector<double> lb(n, 0.0);
        const std::vector<double> ub(n, kQ);
        const double* res[] = {load.data()};
        const double* vlb[] = {lb.data()};
        const double* vub[] = {ub.data()};
        ProblemView pv;
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = symmetric ? 0 : 5;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = res;
        pv.vertex_lb = vlb;
        pv.vertex_ub = vub;
        pv.n_main_resources = 1;
        const OwnedIntervals fw(fw_iv);
        const OwnedIntervals bw(bw_iv);
        for (const bool no_jump : {false, true}) {
            for (const int way : {0, 1, 2, 3}) {
                const bool fix = way % 2 == 1;
                const bool by_labels = way >= 2;
                CAPTURE(symmetric);
                CAPTURE(cross);
                CAPTURE(no_jump);
                CAPTURE(fix);
                CAPTURE(by_labels);
                auto opts = options(0.5, true, no_jump);
                opts.symmetric = symmetric;
                opts.cross_join = cross;  // #355, #357
                BucketGraph<EmptyPack> bg(pv, EmptyPack{}, opts);
                bg.set_bucket_arc_filter(
                    BucketArcFilter{.forward = fw.view(), .backward = bw.view()});
                bg.build();
                for (int round = 0; round < 4; ++round) {
                    CAPTURE(round);
                    const auto paths = bg.solve();
                    REQUIRE(!paths.empty());
                    CHECK(paths.front().reduced_cost == approx(-10));
                    if (fix) {
                        bg.fix_buckets(0);
                    }
                    if (by_labels) {
                        bg.eliminate_arcs_label_based(0);
                    } else {
                        bg.eliminate_arcs(0);
                    }
                }
            }
        }
    }
}
