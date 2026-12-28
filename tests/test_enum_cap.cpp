// The path cap of one enumeration (#381): max_enum_paths. Under it an
// enumeration returns every path below the gap or none, stops gathering joins
// at the cap, over all threads together, and does not join labels a cap cut.

#include "in_order_chunks.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

enum class Mode : std::uint8_t { Mono, Bidirectional, Symmetric };
constexpr std::array<Mode, 3> kModes = {Mode::Mono, Mode::Bidirectional, Mode::Symmetric};

/// Joins a thread may gather past the cap (BucketGraph's kJoinBatch).
constexpr std::int64_t kBatch = 256;

/// A complete graph, both ways at one cost and load, with a depot at vertex 0
/// and, outside symmetric mode, a sink of its own. Loads are whole.
struct Graph {
    std::vector<int> from, to;
    std::vector<double> cost, load, lb, ub;
    std::array<const double*, 1> res{}, vlb{}, vub{};
    ProblemView pv;

    Graph(int n_customers, double capacity, Mode mode, unsigned seed) {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> price(-10.0, 10.0);
        std::uniform_int_distribution<int> demand(1, 3);
        const int sink = mode == Mode::Symmetric ? 0 : n_customers + 1;
        for (int i = 0; i <= n_customers; ++i) {
            for (int j = i + 1; j <= n_customers; ++j) {
                const double c = price(rng);
                const double d = demand(rng);
                for (const auto& [u, v] : {std::pair(i, j), std::pair(j, i)}) {
                    from.push_back(u);
                    to.push_back(v == 0 ? sink : v);
                    cost.push_back(c);
                    load.push_back(d);
                }
            }
        }
        const auto n = static_cast<std::size_t>(std::max(n_customers, sink)) + 1;
        lb.assign(n, 0.0);
        ub.assign(n, capacity);
        res = {load.data()};
        vlb = {lb.data()};
        vub = {ub.data()};
        pv.n_vertices = static_cast<int>(n);
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.n_main_resources = 1;
        pv.arc_resource = res.data();
        pv.vertex_lb = vlb.data();
        pv.vertex_ub = vub.data();
    }
    ~Graph() = default;
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;
    Graph(Graph&&) = delete;
    Graph& operator=(Graph&&) = delete;
};

template <typename Exec = SequentialExecutor>
Solver<EmptyPack, Exec>::Options options(Mode mode) {
    return {.bucket_steps = {2.0, 0.0},
            .bidirectional = mode != Mode::Mono,
            .symmetric = mode == Mode::Symmetric};
}

/// A solver built at Stage::Exact; a Solver does not move, so a type of its own.
template <typename Exec>
struct BuiltSolver : Solver<EmptyPack, Exec> {
    using Base = Solver<EmptyPack, Exec>;
    BuiltSolver(const Graph& g, Base::Options o, Exec exec)
        : Base(g.pv, EmptyPack{}, o, std::move(exec)) {
        this->set_stage(Stage::Exact);
        this->build();
    }
};

template <typename Exec = SequentialExecutor>
BuiltSolver<Exec> make_solver(const Graph& g, typename Solver<EmptyPack, Exec>::Options o,
                              Exec exec = {}) {
    return BuiltSolver<Exec>(g, o, std::move(exec));
}

template <typename Paths>
void check_same(const Paths& got, const Paths& want) {
    REQUIRE(got.size() == want.size());
    for (std::size_t i = 0; i < want.size(); ++i) {
        CAPTURE(i);
        REQUIRE(got[i].arcs == want[i].arcs);
        REQUIRE(got[i].reduced_cost == want[i].reduced_cost);
        REQUIRE(got[i].original_cost == want[i].original_cost);
    }
}

/// A gap with thousands of paths below it, in every mode.
constexpr double kWideGap = 5.0;

}  // namespace

TEST_CASE("max_enum_paths returns every path up to the cap and none past it (#381)") {
    for (const Mode mode : kModes) {
        for (unsigned seed = 0; seed < 6; ++seed) {
            CAPTURE(static_cast<int>(mode), seed);
            const Graph g(5, 12.0, mode, seed);
            auto solver = make_solver(g, options(mode));
            const auto all = solver.enumerate(kWideGap);
            REQUIRE(solver.enumeration_complete());
            REQUIRE(all.size() > 3);
            const auto n = static_cast<int>(all.size());
            const auto candidates = solver.path_candidates();
            // One solver, the cap set between enumerations.
            for (const int cap : {n, 1, n - 1, n + 1, n / 2, 0}) {
                CAPTURE(cap, n);
                solver.set_max_enum_paths(cap);
                CHECK(solver.max_enum_paths() == cap);
                const auto got = solver.enumerate(kWideGap);
                const bool fits = cap == 0 || cap >= n;
                CHECK(solver.enumeration_complete() == fits);
                CHECK(solver.exact_complete() == fits);
                if (fits) {
                    check_same(got, all);
                    CHECK(solver.path_candidates() == candidates);
                } else {
                    CHECK(got.empty());
                }
            }
        }
    }
}

TEST_CASE("max_enum_paths bounds what the join gathers, over all threads (#381)") {
    ThreadPool four(4);
    for (const Mode mode : {Mode::Bidirectional, Mode::Symmetric}) {
        const Graph g(6, 12.0, mode, 3);  // some 80,000 joins of a few thousand labels
        const std::int64_t copies = mode == Mode::Symmetric ? 2 : 1;
        auto check = [&](auto exec) {
            using Exec = decltype(exec);
            // The join has no more chunks than arcs.
            const std::int64_t chunks = std::min(exec.n_threads(), g.pv.n_arcs);
            CAPTURE(static_cast<int>(mode), chunks);
            auto solver = make_solver<Exec>(g, options<Exec>(mode), exec);
            const auto all = solver.enumerate(kWideGap);
            REQUIRE(solver.enumeration_complete());
            const std::int64_t joined = solver.path_candidates();
            // Caps the forward labels at the sink do not pass by themselves.
            for (const int cap : {1000, 3000}) {
                CAPTURE(cap, joined);
                solver.set_max_enum_paths(cap);
                CHECK(solver.enumerate(kWideGap).empty());
                CHECK_FALSE(solver.enumeration_complete());
                CHECK_FALSE(solver.label_cap_hit());
                const std::int64_t most = (copies * cap) + (chunks * kBatch);
                REQUIRE(joined > 4 * most);  // or the bound would say little
                CHECK(solver.path_candidates() > copies * cap);
                CHECK(solver.path_candidates() <= most);
            }
            // The cut is the result's alone where the join made it.
            solver.set_max_enum_paths(static_cast<int>(all.size()));
            check_same(solver.enumerate(kWideGap), all);
            CHECK(solver.enumeration_complete());
        };
        check(SequentialExecutor{});
        check(ThreadPoolExecutor(four));
        check(StdThreadExecutor{});
        check(InOrderChunksExecutor{});
    }
}

TEST_CASE("Under max_enum_paths a cut labelling is not joined (#381)") {
    for (const Mode mode : kModes) {
        CAPTURE(static_cast<int>(mode));
        const Graph g(6, 14.0, mode, 1);
        auto o = options(mode);
        o.max_enum_labels = 500;
        auto solver = make_solver(g, o);
        // By default the paths found so far come back.
        CHECK_FALSE(solver.enumerate(kWideGap).empty());
        CHECK_FALSE(solver.enumeration_complete());
        CHECK(solver.path_candidates() > 0);
        // The cap is far from reached: what cut it is max_enum_labels.
        solver.set_max_enum_paths(1'000'000'000);
        CHECK(solver.enumerate(kWideGap).empty());
        CHECK_FALSE(solver.enumeration_complete());
        CHECK(solver.path_candidates() == 0);
    }
}

TEST_CASE("max_enum_paths stops a monodirectional labelling (#381)") {
    const Graph g(5, 12.0, Mode::Mono, 3);
    auto solver = make_solver(g, options(Mode::Mono));
    REQUIRE(solver.enumerate(kWideGap).size() > 10000);
    const auto labels = solver.labels_created();
    solver.set_max_enum_paths(10);
    CHECK(solver.enumerate(kWideGap).empty());
    CHECK_FALSE(solver.enumeration_complete());
    CHECK(solver.path_candidates() == 0);
    CHECK(solver.labels_created() < labels);
}

TEST_CASE("Of max_paths and max_enum_paths the smaller caps an enumeration (#381)") {
    for (const Mode mode : kModes) {
        CAPTURE(static_cast<int>(mode));
        const Graph g(5, 12.0, mode, 2);
        auto solver = make_solver(g, options(mode));
        const auto all = solver.enumerate(kWideGap);
        const auto n = static_cast<int>(all.size());
        REQUIRE(n > 3);
        for (const auto& [paths, enum_paths] :
             {std::pair(n - 1, n + 5), std::pair(n + 5, n - 1), std::pair(n, n + 5),
              std::pair(n + 5, n), std::pair(n - 1, 0)}) {
            CAPTURE(paths, enum_paths, n);
            solver.set_max_paths(paths);
            solver.set_max_enum_paths(enum_paths);
            const auto got = solver.enumerate(kWideGap);
            if (std::min(paths, enum_paths) == n) {
                check_same(got, all);
                CHECK(solver.enumeration_complete());
            } else {
                CHECK_FALSE(solver.enumeration_complete());
                CHECK(got.empty() == (enum_paths > 0));  // max_paths alone keeps some
            }
        }
    }
}

TEST_CASE("max_enum_paths leaves the other stages alone (#381)") {
    // Two solvers make the same calls, one with a cap of a single path: only
    // the enumeration differs, and nothing before or after it.
    for (const Mode mode : kModes) {
        for (unsigned seed = 0; seed < 4; ++seed) {
            CAPTURE(static_cast<int>(mode), seed);
            const Graph g(5, 12.0, mode, seed);
            auto plain = make_solver(g, options(mode));
            auto o = options(mode);
            o.max_enum_paths = 1;
            auto capped = make_solver(g, o);
            auto same_solve = [&](Stage stage) {
                CAPTURE(static_cast<int>(stage));
                plain.set_stage(stage);
                capped.set_stage(stage);
                const auto want = plain.solve();
                check_same(capped.solve(), want);
                CHECK(capped.exact_complete() == plain.exact_complete());
                CHECK(capped.labels_created() == plain.labels_created());
                CHECK(capped.dominance_checks() == plain.dominance_checks());
                CHECK(capped.path_candidates() == plain.path_candidates());
                return want.size();
            };
            plain.set_theta(kWideGap);
            capped.set_theta(kWideGap);
            for (const int built : {0, 2}) {
                plain.set_max_built_paths(built);
                capped.set_max_built_paths(built);
                same_solve(Stage::Heuristic1);
                CHECK(same_solve(Stage::Exact) > 1);
                CHECK(plain.enumerate(kWideGap).size() > 1);
                CHECK(capped.enumerate(kWideGap).empty());
                CHECK_FALSE(capped.enumeration_complete());
                same_solve(Stage::Exact);
                same_solve(Stage::Heuristic2);
            }
        }
    }
}

TEST_CASE("An interrupt stops an enumeration under max_enum_paths (#381)") {
    struct StopAt {
        int at = 0;
        int polls = 0;
        bool operator()() { return ++polls == at; }
    };
    for (const Mode mode : kModes) {
        CAPTURE(static_cast<int>(mode));
        const Graph g(5, 12.0, mode, 2);
        auto solver = make_solver(g, options(mode));
        const auto all = solver.enumerate(kWideGap);
        solver.set_max_enum_paths(static_cast<int>(all.size()));
        int stopped = 0;
        for (int at = 1;; at += 7) {
            CAPTURE(at);
            StopAt stop{.at = at};
            solver.set_interrupt(Interrupt::of(stop), std::chrono::steady_clock::duration{0});
            const auto got = solver.enumerate(kWideGap);
            if (!solver.interrupted()) {
                check_same(got, all);
                CHECK(solver.enumeration_complete());
                break;
            }
            ++stopped;
            CHECK(got.empty());
            CHECK_FALSE(solver.enumeration_complete());
        }
        CHECK(stopped > 5);
    }
}

TEST_CASE("max_enum_paths refuses a negative cap and keeps the old one (#381)") {
    const Graph g(4, 10.0, Mode::Bidirectional, 0);
    CHECK_THROWS_AS(BucketGraph<EmptyPack>(g.pv, EmptyPack{}, {.max_enum_paths = -1}),
                    std::invalid_argument);
    CHECK_THROWS_AS(Solver<EmptyPack>(g.pv, EmptyPack{}, {.max_enum_paths = -1}),
                    std::invalid_argument);
    auto solver = make_solver(g, options(Mode::Bidirectional));
    REQUIRE(solver.enumerate(kWideGap).size() > 1);
    solver.set_max_enum_paths(1);
    CHECK_THROWS_AS(solver.set_max_enum_paths(-1), std::invalid_argument);
    CHECK(solver.max_enum_paths() == 1);
    CHECK(solver.enumerate(kWideGap).empty());
}
