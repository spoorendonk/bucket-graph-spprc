// The interrupt a solve polls (#325): set_interrupt().
//
// A solve is stopped at each of the polls it makes, one solve per poll, by an
// interrupt that is true only that once: what stops the rest of it is the
// engine's own latch. Whatever it was doing then, the paths it returns are
// feasible and priced right, it claims nothing, and the next solve is the one
// a new graph would make.

#include "approx.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/dynamic_ng.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/resources/standard.h>
#include <bgspprc/solver.h>
#include <bit>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

using NgPack = ResourcePack<NgPathResource>;

/// An interval of zero: a poll at every look, the same ones on every run. At the
/// default these short solves would poll at their start only.
constexpr std::chrono::steady_clock::duration kEveryLook{0};

/// The candidates a stopped solve sorts, twice that in symmetric mode
/// (BucketGraph's kUnpolledPaths).
constexpr std::int64_t kStoppedCandidates = 4096;

/// True at the `at`-th poll only; 0 is never.
struct StopAt {
    int at = 0;
    std::atomic<int> polls{0};

    bool operator()() { return polls.fetch_add(1) + 1 == at; }
};

/// Throws at the `at`-th poll.
struct ThrowAt {
    int at = 0;
    std::atomic<int> polls{0};

    bool operator()() {
        if (polls.fetch_add(1) + 1 == at) {
            throw std::runtime_error("poll");
        }
        return false;
    }
};

/// Customers 1..n and a depot, all joined, with the same cost and loads both
/// ways: the depot is vertex 0, and outside symmetric mode n + 1 is the sink.
struct Graph {
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> load, lb, ub;
    std::array<const double*, 2> res{}, vlb{}, vub{};
    std::vector<std::vector<int>> ng;
    ProblemView pv;

    Graph(int n_customers, double cap, int n_main, bool symmetric, unsigned seed = 7) {
        std::mt19937 rng(seed);
        const int depots = symmetric ? 1 : 2;
        const auto n = static_cast<std::size_t>(n_customers) + static_cast<std::size_t>(depots);
        std::uniform_real_distribution<double> price(-40.0, 40.0);
        std::uniform_int_distribution<int> demand(1, 4);
        std::array<std::vector<double>, 2> d;
        for (auto& dr : d) {
            dr.assign(n, 0.0);
            for (int v = 1; v <= n_customers; ++v) {
                dr[static_cast<std::size_t>(v)] = 2.0 * demand(rng);
            }
        }
        const int sink = symmetric ? 0 : n_customers + 1;
        auto add = [&](int i, int j, double c) {
            from.push_back(i);
            to.push_back(j);
            cost.push_back(c);
            for (std::size_t r = 0; r < 2; ++r) {
                load[r].push_back(
                    (d[r][static_cast<std::size_t>(i)] + d[r][static_cast<std::size_t>(j)]) / 2.0);
            }
        };
        for (int i = 1; i <= n_customers; ++i) {
            const double c = price(rng);
            add(0, i, c);
            add(i, sink, c);
            for (int j = i + 1; j <= n_customers; ++j) {
                const double e = price(rng);
                add(i, j, e);
                add(j, i, e);
            }
        }
        ng.resize(n);
        for (int v = 1; v <= n_customers; ++v) {
            for (int k = 0; k < 5; ++k) {  // itself and the next four
                ng[static_cast<std::size_t>(v)].push_back(1 + (v - 1 + k) % n_customers);
            }
        }
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(n, 0.0);
            ub[r].assign(n, cap);
            res[r] = load[r].data();
            vlb[r] = lb[r].data();
            vub[r] = ub[r].data();
        }
        pv.n_vertices = static_cast<int>(n);
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.n_main_resources = n_main;
        pv.arc_resource = res.data();
        pv.vertex_lb = vlb.data();
        pv.vertex_ub = vub.data();
    }
    ~Graph() = default;
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;
    Graph(Graph&&) = delete;
    Graph& operator=(Graph&&) = delete;

    [[nodiscard]] NgPathResource ng_sets() const {
        return {pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, ng};
    }
    [[nodiscard]] NgPack pack() const { return NgPack{ng_sets()}; }
};

/// Counts the pairs of labels the join tests: first in its pack, it is asked
/// about each. side_join_bound asks about a whole bucket, but only the
/// resources that relax for the join, which this does not.
struct PairCount {
    using State = char;
    std::atomic<std::int64_t>* pairs;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc_id*/) const {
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
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*s_fw*/,
                                            State /*s_bw*/) const {
        pairs->fetch_add(1, std::memory_order_relaxed);
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};
static_assert(!RelaxesForJoin<PairCount>);

template <typename Paths>
std::set<std::pair<double, std::vector<int>>> cost_and_arcs(const Paths& paths) {
    std::set<std::pair<double, std::vector<int>>> result;
    for (const auto& p : paths) {
        result.emplace(p.reduced_cost, p.arcs);
    }
    return result;
}

/// Each path is feasible, costs what it says and less than theta, and comes once.
template <typename Engine, typename Paths>
void check_paths(const Engine& engine, const Paths& paths, double theta) {
    int wrong = 0;  // one check for all: a solve may return thousands
    for (const auto& p : paths) {
        const auto c = engine.cost_of(p.arcs);
        const bool right = c.has_value() && p.reduced_cost == approx(c->reduced_cost) &&
                           p.original_cost == approx(c->original_cost) && p.reduced_cost < theta;
        wrong += right ? 0 : 1;
    }
    CHECK(wrong == 0);
    CHECK(cost_and_arcs(paths).size() == paths.size());
}

/// The polls to stop at, of the `n` an unstopped solve makes: each, or of many
/// the first and last ones and some between, closer together towards both ends:
/// one phase may have most of the polls, labelling (a poll per 32 labels), the
/// join (one per arc it scans) or the building of paths (one each, after the first 4096).
/// Labelling has few of them once completion_prune drops labels (#371), and steps of n / 16
/// missed it, hence n / 32.
std::vector<int> stops(int n) {
    std::vector<int> at;
    const int step = std::max(1, n / 32);
    for (int k = 1; k <= n; ++k) {
        if (k <= 8 || k > n - 8 || k % step == 0 || std::has_single_bit(static_cast<unsigned>(k)) ||
            std::has_single_bit(static_cast<unsigned>(n - k))) {
            at.push_back(k);
        }
    }
    return at;
}

struct Seen {
    int polls = 0;            // of an unstopped solve
    bool in_labels = false;   // a stop left out labels, and not all of them
    bool in_join = false;     // a stop left out joins, and not all of them
    bool with_paths = false;  // a stopped solve returned a path
};

/// Stops `make()`'s solve at each of its polls (stops()).
template <typename Make>
Seen check_stopped_solves(const Make& make) {
    Seen seen;
    auto fresh = make();
    const double theta = 1e9;
    const auto expected = cost_and_arcs(fresh->solve());
    REQUIRE(!expected.empty());
    REQUIRE(fresh->exact_complete());
    REQUIRE_FALSE(fresh->interrupted());
    REQUIRE(fresh->bounds_cover_gap(-1e6));
    const auto labels = fresh->labels_created();
    const auto checks = fresh->dominance_checks();
    const auto joins = fresh->path_candidates();

    // Set and never true: the same solve.
    StopAt never;
    {
        auto bg = make();
        bg->set_interrupt(Interrupt::of(never), kEveryLook);
        CHECK(cost_and_arcs(bg->solve()) == expected);
        CHECK(bg->labels_created() == labels);
        CHECK(bg->dominance_checks() == checks);
        CHECK(bg->path_candidates() == joins);
        CHECK(bg->exact_complete());
        CHECK_FALSE(bg->interrupted());
    }
    seen.polls = never.polls;

    for (const int at : stops(seen.polls)) {
        CAPTURE(at);
        auto bg = make();
        const double mid = bg->midpoint();
        StopAt stop{.at = at};
        bg->set_interrupt(Interrupt::of(stop), kEveryLook);
        const auto paths = bg->solve();
        CHECK(bg->interrupted());
        check_paths(*bg, paths, theta);
        seen.with_paths = seen.with_paths || !paths.empty();
        seen.in_labels =
            seen.in_labels || (bg->labels_created() > 2 && bg->labels_created() < labels);
        // A stop after the join cuts what it found too, but not below this (#383).
        seen.in_join =
            seen.in_join || (bg->labels_created() == labels && bg->path_candidates() > 0 &&
                             bg->path_candidates() < std::min(joins, kStoppedCandidates));

        CHECK_FALSE(bg->exact_complete());
        CHECK_FALSE(bg->bounds_cover_gap(-1e6));
        CHECK_FALSE(bg->bounds_cover_gap(-1e6, true));
        CHECK_FALSE(bg->path_bounds().has_value());
        // At a gap every path exceeds, so a proof would eliminate.
        bg->eliminate_arcs(-1e6);
        bg->eliminate_arcs_label_based(-1e6);
        CHECK(bg->fix_buckets(-1e6) == 0);
        CHECK(bg->eliminated_bucket_arcs() == 0);
        CHECK(bg->midpoint() == mid);
        bg->save_warm_labels(1.0);  // none: one would add to those created next

        bg->set_interrupt({});
        CHECK(cost_and_arcs(bg->solve()) == expected);
        CHECK(bg->labels_created() == labels);
        CHECK(bg->dominance_checks() == checks);
        CHECK(bg->exact_complete());
        CHECK(bg->enumeration_complete());
        CHECK(bg->bounds_cover_gap(-1e6));
        CHECK_FALSE(bg->interrupted());
    }
    return seen;
}

/// A new graph's maker, its pack `pack` and its options those `tune` sets.
template <typename Pack, typename Exec, typename Tune>
auto maker_with(const Graph& g, const Pack& pack, Tune tune, Exec exec) {
    return [&g, pack, tune, exec] {
        using BG = BucketGraph<Pack, Exec>;
        typename BG::Options o;
        o.bucket_steps = {4.0, 4.0};
        o.theta = 1e9;
        o.stage = Stage::Exact;
        tune(o);
        auto bg = std::make_unique<BG>(g.pv, pack, o, exec);
        bg->build();
        return bg;
    };
}

/// The same with the graph's ng sets alone.
template <typename Exec = SequentialExecutor, typename Tune>
auto maker(const Graph& g, Tune tune, Exec exec = {}) {
    return maker_with(g, g.pack(), tune, exec);
}

/// Calls `run` with each executor.
void with_executors(auto&& run) {
    {
        CAPTURE("sequential");
        run(SequentialExecutor{});
    }
    {
        CAPTURE("StdThreadExecutor");
        run(StdThreadExecutor{});
    }
    {
        CAPTURE("ThreadPoolExecutor");
        ThreadPool pool(3);
        run(ThreadPoolExecutor(pool));
    }
}

TEST_CASE("Interrupt: a mono solve stopped at any poll leaves nothing behind (#325)") {
    for (int n_main = 1; n_main <= 2; ++n_main) {
        CAPTURE(n_main);
        const Graph g(n_main == 1 ? 28 : 20, n_main == 1 ? 60.0 : 44.0, n_main, false);
        for (const bool prune : {false, true}) {
            CAPTURE(prune);
            const Seen seen =
                check_stopped_solves(maker(g, [&](auto& o) { o.completion_prune = prune; }));
            CHECK(seen.in_labels);
            CHECK(seen.with_paths);
        }
    }
}

TEST_CASE("Interrupt: a bidirectional solve stopped at any poll leaves nothing behind (#325)") {
    // Not a loop: a section in one runs in its first turn only.
    const int n_main = GENERATE(1, 2);
    CAPTURE(n_main);
    const Graph g(n_main == 1 ? 28 : 14, n_main == 1 ? 32.0 : 28.0, n_main, false);
    auto check = [&](auto tune) {
        with_executors([&](auto exec) {
            const Seen seen = check_stopped_solves(maker(
                g,
                [&](auto& o) {
                    o.bidirectional = true;
                    tune(o);
                },
                exec));
            CHECK(seen.polls >= 20);
            CHECK(seen.in_labels);
            CHECK(seen.in_join);
            CHECK(seen.with_paths);
        });
    };
    SECTION("plain") {
        check([](auto& /*o*/) {});
    }
    SECTION("balance_midpoint") {
        check([](auto& o) { o.balance_midpoint = true; });
    }
    SECTION("join_dominance") {
        check([](auto& o) { o.join_dominance = true; });
    }
    // On in "plain" (#347).
    SECTION("no cross_join") {
        check([](auto& o) { o.cross_join = false; });
    }
    SECTION("no cross_join, join_skip_extended") {
        check([](auto& o) {
            o.cross_join = false;
            o.join_skip_extended = true;
        });
    }
}

TEST_CASE(
    "Interrupt: a join with side_join_bound stopped at any poll leaves nothing behind (#325)") {
    // The bound needs a resource outside the grid that relaxes for the join,
    // which the ng sets do not: here a limit on a path's arcs.
    using Pack = ResourcePack<PairCount, NgPathResource, StandardResource>;
    static_assert(Pack::relaxes_for_join);
    const Graph g(20, 32.0, 1, false);
    const auto n = static_cast<std::size_t>(g.pv.n_vertices);
    const std::vector<double> hops(static_cast<std::size_t>(g.pv.n_arcs), 1.0);
    const std::vector<double> least(n, 0.0);
    const std::vector<double> most(n, 5.0);
    with_executors([&](auto exec) {
        std::array<std::int64_t, 2> pairs{};  // tested in one solve, by the option
        for (const bool side : {false, true}) {
            CAPTURE(side);
            std::atomic<std::int64_t> count{0};
            const Pack pack{PairCount{&count}, g.ng_sets(),
                            StandardResource(hops.data(), least.data(), most.data(), g.pv.source,
                                             g.pv.sink, g.pv.n_arcs)};
            auto make = maker_with(
                g, pack,
                [side](auto& o) {
                    o.bidirectional = true;
                    o.side_join_bound = side;
                },
                exec);
            make()->solve();
            pairs[side ? 1 : 0] = count;
            const Seen seen = check_stopped_solves(make);
            CHECK(seen.polls >= 20);
            CHECK(seen.in_labels);
            CHECK(seen.in_join);
            CHECK(seen.with_paths);
        }
        CHECK(pairs[1] < pairs[0]);  // the bound skipped some
    });
}

TEST_CASE("Interrupt: a join that keeps few paths stops too (#325)") {
    const Graph g(28, 60.0, 1, false);
    for (const bool share : {false, true}) {
        CAPTURE(share);
        with_executors([&](auto exec) {
            // With a shared bound the joins left out depend on the threads,
            // the paths do not (#361).
            auto make = maker(
                g,
                [&](auto& o) {
                    o.bidirectional = true;
                    o.max_paths = 5;
                    o.shared_join_bound = share;
                },
                exec);
            auto fresh = make();
            StopAt never;
            fresh->set_interrupt(Interrupt::of(never), kEveryLook);
            const auto expected = fresh->solve();
            REQUIRE(expected.size() == 5);
            CHECK(never.polls >= 8);
            for (const int at : stops(never.polls)) {
                CAPTURE(at);
                auto bg = make();
                StopAt stop{.at = at};
                bg->set_interrupt(Interrupt::of(stop), kEveryLook);
                const auto paths = bg->solve();
                check_paths(*bg, paths, 1e9);
                CHECK(paths.size() <= 5);
                // With threads and a shared bound the count of polls varies.
                CHECK(bg->interrupted() == (stop.polls >= at));
                CHECK(bg->exact_complete() == !bg->interrupted());
                bg->set_interrupt({});
                const auto again = bg->solve();
                CHECK(std::ranges::equal(again, expected, [](const auto& x, const auto& y) {
                    return x.reduced_cost == y.reduced_cost && x.arcs == y.arcs;
                }));
                CHECK(bg->exact_complete());
            }
        });
    }
}

TEST_CASE("Interrupt: a solve stopped in or after the join sorts only a few candidates (#383)") {
    for (const bool symmetric : {false, true}) {
        CAPTURE(symmetric);
        const Graph g(28, 60.0, 1, symmetric);
        const std::int64_t copies = symmetric ? 2 : 1;
        with_executors([&](auto exec) {
            for (const int built : {0, 50}) {
                CAPTURE(built);
                auto make = maker(
                    g,
                    [&](auto& o) {
                        o.bidirectional = true;
                        o.symmetric = symmetric;
                        o.max_built_paths = built;
                        o.prune_to_built_paths = false;
                    },
                    exec);
                auto fresh = make();
                StopAt never;
                fresh->set_interrupt(Interrupt::of(never), kEveryLook);
                fresh->solve();
                const std::int64_t most = copies * (built > 0 ? built : kStoppedCandidates);
                REQUIRE(fresh->path_candidates() > 2 * most);
                // The building of the paths polls once a candidate past the
                // first 4096, and all other polls come before the sort.
                const int building =
                    built > 0 ? 0 : static_cast<int>(fresh->path_candidates() - kStoppedCandidates);
                const int before_sort = never.polls - building;
                REQUIRE(before_sort > 20);
                std::vector<int> all_stops = stops(before_sort);
                if (building > 0) {
                    all_stops.push_back(before_sort + 1);
                    all_stops.push_back(never.polls);
                }
                int cut = 0;  // stops that left joins out of the sort
                for (const int at : all_stops) {
                    CAPTURE(at);
                    auto bg = make();
                    StopAt stop{.at = at};
                    bg->set_interrupt(Interrupt::of(stop), kEveryLook);
                    const auto paths = bg->solve();
                    CHECK(bg->interrupted());
                    check_paths(*bg, paths, 1e9);
                    if (at <= before_sort) {
                        CHECK(bg->path_candidates() <= most);
                        cut += bg->path_candidates() == most ? 1 : 0;
                        CHECK(paths.size() <= static_cast<std::size_t>(built > 0 ? built : most));
                    } else {
                        CHECK(bg->path_candidates() == fresh->path_candidates());
                    }
                }
                CHECK(cut > 3);
            }
        });
    }
}

TEST_CASE("Interrupt: a symmetric solve stopped at any poll leaves nothing behind (#325)") {
    const Graph g(28, 32.0, 1, true);
    for (const bool cross : {false, true}) {
        CAPTURE(cross);
        with_executors([&](auto exec) {
            const Seen seen = check_stopped_solves(maker(
                g,
                [&](auto& o) {
                    o.bidirectional = true;
                    o.symmetric = true;
                    o.cross_join = cross;
                },
                exec));
            CHECK(seen.polls >= 20);
            CHECK(seen.in_labels);
            CHECK(seen.in_join);
            CHECK(seen.with_paths);
        });
    }
}

TEST_CASE("Interrupt: a stopped enumeration is not complete (#325)") {
    for (const auto& [bidir, cross] :
         {std::pair{false, false}, std::pair{true, false}, std::pair{true, true}}) {
        CAPTURE(bidir, cross);
        const Graph g(cross ? 11 : 9, cross ? 22.0 : 18.0, 1, cross);
        auto tune = [&, b = bidir, c = cross](auto& o) {
            o.bidirectional = b;
            o.symmetric = c;
            o.cross_join = c;
            o.stage = Stage::Enumerate;
        };
        const Seen seen = check_stopped_solves(maker(g, tune));
        CHECK(seen.polls >= 20);
        CHECK(seen.in_labels);
        CHECK(seen.with_paths);

        auto bg = maker(g, tune)();
        StopAt stop{.at = seen.polls / 2};
        bg->set_interrupt(Interrupt::of(stop), kEveryLook);
        bg->solve();
        CHECK(bg->interrupted());
        CHECK_FALSE(bg->enumeration_complete());
    }
}

TEST_CASE("Interrupt: one thread's stop is asked for once, then latched (#325)") {
    const Graph g(28, 60.0, 1, false);
    for (const bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = maker(g, [&](auto& o) { o.bidirectional = bidir; });
        for (const int at : {1, 2, 6}) {
            CAPTURE(at);
            auto bg = make();
            StopAt stop{.at = at};
            bg->set_interrupt(Interrupt::of(stop), kEveryLook);
            bg->solve();
            CHECK(bg->interrupted());
            CHECK(stop.polls == at);
            // Kept: the next solve asks again, and is not stopped.
            bg->solve();
            CHECK(stop.polls > at);
            CHECK_FALSE(bg->interrupted());
            CHECK(bg->exact_complete());
        }
    }
}

TEST_CASE("Interrupt: polls are the given time apart, but for one at each solve's start (#325)") {
    const Graph g(28, 60.0, 1, false);
    with_executors([&](auto exec) {
        for (const bool bidir : {false, true}) {
            CAPTURE(bidir);
            auto make = maker(g, [&](auto& o) { o.bidirectional = bidir; }, exec);
            auto fresh = make();
            const auto expected = cost_and_arcs(fresh->solve());

            // Longer than any solve here takes.
            auto bg = make();
            StopAt never;
            bg->set_interrupt(Interrupt::of(never), std::chrono::hours(1));
            CHECK(cost_and_arcs(bg->solve()) == expected);
            CHECK(never.polls == 1);
            CHECK(cost_and_arcs(bg->solve()) == expected);
            CHECK(never.polls == 2);

            // Shorter than the work between two clock reads, each of which
            // polls then: fewer than the looks, and the first ones are close
            // enough together that one stops the labelling.
            StopAt looks;
            bg->set_interrupt(Interrupt::of(looks), kEveryLook);
            bg->solve();
            StopAt stop{.at = 3};
            bg->set_interrupt(Interrupt::of(stop), std::chrono::nanoseconds(1));
            check_paths(*bg, bg->solve(), 1e9);
            CHECK(bg->interrupted());
            CHECK_FALSE(bg->exact_complete());
            CHECK(bg->labels_created() < fresh->labels_created());
            StopAt reads;
            bg->set_interrupt(Interrupt::of(reads), std::chrono::nanoseconds(1));
            CHECK(cost_and_arcs(bg->solve()) == expected);
            CHECK(reads.polls >= 3);
            CHECK(reads.polls < looks.polls);
        }
    });
}

/// Costs nothing, and says when the join has begun.
struct JoinSeen {
    using State = int;
    std::atomic<bool>* seen = nullptr;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*vertex*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State /*a*/,
                                         State /*b*/) const {
        return 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*fw*/,
                                            State /*bw*/) const {
        seen->store(true, std::memory_order_relaxed);
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

TEST_CASE("Interrupt: a join of fewer arcs than labelling's last stride reads the clock (#325)") {
    const Graph g(28, 60.0, 1, false);
    with_executors([&](auto exec) {
        using Pack = ResourcePack<NgPathResource, JoinSeen>;
        using BG = BucketGraph<Pack, decltype(exec)>;
        std::atomic<bool> joining = false;
        typename BG::Options o;
        o.bucket_steps = {1.0, 1.0};  // many cheap looks, for a long stride
        o.theta = 1e9;
        o.stage = Stage::Exact;
        o.bidirectional = true;
        BG bg(g.pv,
              Pack{NgPathResource(g.pv.n_vertices, g.pv.n_arcs, g.pv.arc_from, g.pv.arc_to, g.ng),
                   JoinSeen{&joining}},
              o, exec);
        bg.build();
        auto stop = [&] { return joining.load(std::memory_order_relaxed); };
        bg.set_interrupt(Interrupt::of(stop), std::chrono::nanoseconds(1));
        const auto paths = bg.solve();
        CHECK(joining);
        CHECK(bg.interrupted());
        CHECK_FALSE(bg.exact_complete());
        check_paths(bg, paths, o.theta);
        const auto cut = bg.path_candidates();
        bg.set_interrupt({});
        CHECK_FALSE(bg.solve().empty());
        CHECK(cut < bg.path_candidates());
    });
}

TEST_CASE("Interrupt: a poll that throws leaves the solve as a resource's throw does (#325)") {
    const Graph g(28, 32.0, 1, false);
    with_executors([&](auto exec) {
        auto make = maker(g, [](auto& o) { o.bidirectional = true; }, exec);
        auto fresh = make();
        StopAt never;
        fresh->set_interrupt(Interrupt::of(never), kEveryLook);
        const auto expected = cost_and_arcs(fresh->solve());
        for (const int at : stops(never.polls)) {
            CAPTURE(at);
            auto bg = make();
            ThrowAt poll{.at = at};
            bg->set_interrupt(Interrupt::of(poll), kEveryLook);
            CHECK_THROWS_AS(bg->solve(), std::runtime_error);
            CHECK_FALSE(bg->interrupted());
            CHECK_FALSE(bg->exact_complete());
            bg->set_interrupt({});
            CHECK(cost_and_arcs(bg->solve()) == expected);
            CHECK(bg->exact_complete());
        }
    });
}

TEST_CASE("Interrupt: a stop keeps what the caller eliminated, fixed and saved before (#325)") {
    const Graph g(28, 32.0, 1, false);
    auto make = maker(g, [](auto& o) { o.bidirectional = true; });
    auto bg = make();
    double least = INF;
    for (const auto& p : bg->solve()) {
        least = std::min(least, p.reduced_cost);
    }
    const double gap = least + 5.0;
    bg->eliminate_arcs(gap);
    bg->fix_buckets(gap);
    const auto eliminated = bg->eliminated_bucket_arcs();
    const int fixed = bg->n_fixed_buckets();
    REQUIRE(eliminated > 0);
    bg->save_warm_labels(0.5);
    StopAt never;
    bg->set_interrupt(Interrupt::of(never), kEveryLook);
    const auto expected = cost_and_arcs(bg->solve());
    const auto labels = bg->labels_created();
    for (const int at : stops(never.polls)) {
        CAPTURE(at);
        StopAt stop{.at = at};
        bg->set_interrupt(Interrupt::of(stop), kEveryLook);
        bg->solve();
        CHECK(bg->interrupted());
        CHECK(bg->eliminated_bucket_arcs() == eliminated);
        CHECK(bg->n_fixed_buckets() == fixed);
        bg->set_interrupt({});
        CHECK(cost_and_arcs(bg->solve()) == expected);
        CHECK(bg->labels_created() == labels);
    }
}

TEST_CASE("Interrupt: a stop is seen while warm labels go in (#325)") {
    const Graph g(20, 44.0, 2, false);
    auto bg = maker(g, [](auto& /*o*/) {})();
    bg->solve();
    REQUIRE(bg->non_dominated_labels() > 5000);
    bg->save_warm_labels(1.0);
    const auto expected = cost_and_arcs(bg->solve());
    const auto labels = bg->labels_created();
    REQUIRE(labels > 5000);
    // One poll at the solve's start and one after each warm label, so this one
    // comes with a part of them in, and labelling only after all of them.
    StopAt stop{.at = 1000};
    bg->set_interrupt(Interrupt::of(stop), kEveryLook);
    check_paths(*bg, bg->solve(), 1e9);
    CHECK(bg->interrupted());
    CHECK(bg->labels_created() > 1);
    CHECK(bg->labels_created() < 5000);
    bg->set_interrupt({});
    CHECK(cost_and_arcs(bg->solve()) == expected);
    CHECK(bg->labels_created() == labels);
    CHECK(bg->exact_complete());
}

TEST_CASE("Interrupt: a stopped label_path_bounds returns none (#325)") {
    const Graph g(20, 44.0, 2, false);
    for (const bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = maker(g, [&](auto& o) { o.bidirectional = bidir; });
        int labelled = 0;  // stops that came with every label made
        StopAt never;
        auto fresh = make();
        fresh->set_interrupt(Interrupt::of(never), kEveryLook);
        const auto expected = fresh->label_path_bounds(1e9);
        REQUIRE(expected.has_value());
        CHECK_FALSE(fresh->interrupted());
        CHECK(never.polls >= 20);
        for (const int at : stops(never.polls)) {
            CAPTURE(at);
            auto bg = make();
            StopAt stop{.at = at};
            bg->set_interrupt(Interrupt::of(stop), kEveryLook);
            CHECK_FALSE(bg->label_path_bounds(1e9).has_value());
            CHECK(bg->interrupted());
            CHECK_FALSE(bg->exact_complete());
            CHECK_FALSE(bg->path_bounds().has_value());
            // At the first poll nothing is labelled yet.
            CHECK((bg->labels_created() > 0) == (at > 1));
            labelled += bg->labels_created() == fresh->labels_created() ? 1 : 0;
            bg->set_interrupt({});
            const auto again = bg->label_path_bounds(1e9);
            REQUIRE(again.has_value());
            const bool same = again && expected && again->through == expected->through;
            CHECK(same);
        }
        // One is the poll between labelling and the join; more are in the join.
        CHECK(labelled > 1);
    }
}

TEST_CASE("Interrupt: a stopped solve does not advance the Solver's stage (#325)") {
    const Graph g(12, 26.0, 1, false);
    // No path costs less, so each solve would move on to the next stage.
    Solver<NgPack> solver(g.pv, g.pack(), {.bucket_steps = {4.0, 4.0}, .theta = -1e6});
    solver.build();
    auto stopped = [] { return true; };
    for (const Stage stage : {Stage::Heuristic1, Stage::Heuristic2, Stage::Exact}) {
        REQUIRE(solver.current_stage() == stage);
        solver.set_interrupt(Interrupt::of(stopped), kEveryLook);
        CHECK(solver.solve().empty());
        CHECK(solver.interrupted());
        CHECK_FALSE(solver.exact_complete());
        CHECK(solver.current_stage() == stage);
        solver.set_interrupt({});
        CHECK(solver.solve().empty());
        CHECK_FALSE(solver.interrupted());
    }
    CHECK(solver.exact_complete());

    solver.set_interrupt(Interrupt::of(stopped), kEveryLook);
    solver.enumerate(0.0);
    CHECK(solver.interrupted());
    CHECK_FALSE(solver.enumeration_complete());
    CHECK_FALSE(solver.exact_complete());
    CHECK(solver.theta() == -1e6);
    solver.build();
    CHECK_FALSE(solver.interrupted());
}

TEST_CASE("Interrupt: an elimination whose labelling is stopped does nothing (#325)") {
    const Graph g(28, 32.0, 1, false);
    // Labels pruned at theta, so elimination at a larger gap labels first.
    auto make = [&] {
        auto solver =
            std::make_unique<Solver<NgPack>>(g.pv, g.pack(),
                                             Solver<NgPack>::Options{.bucket_steps = {4.0, 4.0},
                                                                     .bidirectional = true,
                                                                     .theta = -1e6,
                                                                     .completion_prune = true});
        solver->build();
        solver->set_stage(Stage::Exact);
        CHECK(solver->solve().empty());
        REQUIRE(solver->exact_complete());
        return solver;
    };
    double least = INF;
    {
        auto solver = make();
        solver->set_theta(1e9);
        for (const auto& p : solver->solve()) {
            least = std::min(least, p.reduced_cost);
        }
    }
    const double gap = least + 5.0;
    StopAt never;
    auto fresh = make();
    fresh->set_interrupt(Interrupt::of(never), kEveryLook);
    fresh->eliminate_arcs(gap);
    const auto expected = fresh->eliminated_bucket_arcs();
    REQUIRE(expected > 0);
    REQUIRE(never.polls > 0);
    for (const int at : stops(never.polls)) {
        CAPTURE(at);
        auto solver = make();
        StopAt stop{.at = at};
        solver->set_interrupt(Interrupt::of(stop), kEveryLook);
        solver->eliminate_arcs(gap);
        CHECK(solver->eliminated_bucket_arcs() == 0);
        // The next call labels again, not stopped now.
        solver->eliminate_arcs(gap);
        CHECK(solver->eliminated_bucket_arcs() == expected);
    }
}

TEST_CASE("Interrupt: solve_dynamic_ng ends when a solve is stopped (#325)") {
    const Graph g(12, 26.0, 1, false);
    using Pack = ResourcePack<NgSetResource<1>>;
    for (const bool cutoff : {false, true}) {
        CAPTURE(cutoff);
        auto run = [&](Interrupt interrupt) {
            std::vector<std::vector<int>> sets(static_cast<std::size_t>(g.pv.n_vertices));
            Solver<Pack> solver(g.pv,
                                Pack(NgSetResource<1>(g.pv.n_vertices, g.pv.n_arcs, g.pv.arc_from,
                                                      g.pv.arc_to, sets)),
                                {.bucket_steps = {4.0, 4.0}, .max_paths = 1, .theta = 1e9});
            solver.build();
            solver.set_stage(Stage::Exact);
            solver.set_interrupt(interrupt, kEveryLook);
            auto res = solve_dynamic_ng(solver, sets, {.elementary_cutoff = cutoff});
            CHECK(solver.interrupted() == (res.status == DynamicNgStatus::Interrupted));
            CHECK(solver.theta() == 1e9);
            check_paths(solver, res.paths, 1e9);
            return res;
        };
        StopAt never;
        const auto full = run(Interrupt::of(never));
        REQUIRE(full.status == DynamicNgStatus::Elementary);
        REQUIRE(full.rounds > 1);
        int last = 0;
        for (const int at : stops(never.polls)) {
            CAPTURE(at);
            StopAt stop{.at = at};
            const auto res = run(Interrupt::of(stop));
            CHECK(res.status == DynamicNgStatus::Interrupted);
            CHECK(res.rounds >= last);
            CHECK(res.rounds <= full.rounds);
            last = res.rounds;
        }
        CHECK(last == full.rounds);
    }
}

}  // namespace
