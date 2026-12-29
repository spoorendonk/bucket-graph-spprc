// The bound on the joins a pricing solve gathers (#383): max_join_candidates.
// Up to it nothing changes. Past it a solve with a limit on its paths returns
// the same ones, and one without the cheapest, and says so by paths_cut().
// What the join holds is measured in test_join_memory.cpp.

#include "in_order_chunks.h"
#include "join_instance.h"
#include "never_dominates.h"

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
#include <memory>
#include <random>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace bgspprc;
using join_instance::Graph;
using join_instance::Mode;

namespace {

using KeepAllPack = ResourcePack<keep_all::NeverDominates>;

/// Paths of cost 2 and below: a cutoff between two costs.
constexpr double kTheta = 2.5;

template <typename Exec = SequentialExecutor>
using Engine = BucketGraph<KeepAllPack, Exec>;

std::int64_t copies(Mode mode) {
    return mode == Mode::Symmetric ? 2 : 1;
}

/// A built engine that keeps every join under kTheta but for what `tune` sets.
template <typename Exec, typename Tune>
std::unique_ptr<Engine<Exec>> make(const Graph& g, Mode mode, Exec exec, Tune tune) {
    typename Engine<Exec>::Options o{
        .bucket_steps = {2.0, g.pv.n_main_resources == 2 ? 2.0 : 0.0},
        .prune_to_built_paths = false,
        .theta = kTheta,
        .bidirectional = mode != Mode::Mono,
        .symmetric = mode == Mode::Symmetric,
        .stage = Stage::Exact,
    };
    tune(o);
    auto bg = std::make_unique<Engine<Exec>>(g.pv, KeepAllPack(keep_all::NeverDominates{}), o,
                                             std::move(exec));
    bg->build();
    return bg;
}

/// `got` is the first n paths of `all`, alike to the bit.
template <typename Paths, typename AllPaths>
void check_first(const Paths& got, const AllPaths& all, std::size_t n) {
    REQUIRE(got.size() == n);
    REQUIRE(n <= all.size());
    for (std::size_t i = 0; i < n; ++i) {
        CAPTURE(i);
        REQUIRE(got[i].arcs == all[i].arcs);
        REQUIRE(got[i].reduced_cost == all[i].reduced_cost);
        REQUIRE(got[i].original_cost == all[i].original_cost);
    }
}

/// How many joins a solve gathers, by the largest bound it is past: there a
/// solve for one path sorts that path's candidates alone.
std::size_t count_joins(const Graph& g, Mode mode) {
    auto past = [&](std::size_t bound) {
        auto bg = make(g, mode, SequentialExecutor{}, [&](auto& o) {
            o.max_built_paths = 1;
            o.max_join_candidates = bound;
        });
        bg->solve();
        return bg->path_candidates() == copies(mode);
    };
    REQUIRE(past(1));
    std::size_t lo = 1;  // past this
    std::size_t hi = 1U << 20U;
    REQUIRE_FALSE(past(hi));
    while (hi - lo > 1) {
        const std::size_t mid = lo + ((hi - lo) / 2);
        (past(mid) ? lo : hi) = mid;
    }
    return hi;
}

/// Calls `run` with executors of 1, 2 and 4 threads.
void with_executors(auto&& run) {
    ThreadPool two(2);
    ThreadPool four(4);
    run(SequentialExecutor{});
    run(ThreadPoolExecutor(two));
    run(ThreadPoolExecutor(four));
    run(StdThreadExecutor{});
    run(InOrderChunksExecutor{});
}

/// Calls `run` with instances of thousands of joins, and their number.
void with_instances(auto&& run) {
    for (const Mode mode : {Mode::Bidirectional, Mode::Symmetric}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (unsigned seed = 0; seed < 2; ++seed) {
                CAPTURE(static_cast<int>(mode), n_main, seed);
                const Graph g(5, n_main == 1 ? 16.0 : 18.0, n_main, mode, seed);
                const std::size_t joins = count_joins(g, mode);
                CAPTURE(joins);
                REQUIRE(joins > 4000);  // so that chunks turn to heaps on the way
                run(g, mode, joins);
            }
        }
    }
}

}  // namespace

TEST_CASE("Up to max_join_candidates joins nothing changes (#383)") {
    with_instances([](const Graph& g, Mode mode, std::size_t joins) {
        auto plain =
            make(g, mode, SequentialExecutor{}, [](auto& o) { o.max_join_candidates = 0; });
        const auto all = plain->solve();
        CHECK_FALSE(plain->paths_cut());
        with_executors([&](auto exec) {
            CAPTURE(exec.n_threads());
            for (const std::size_t bound : {joins, joins + 1}) {
                CAPTURE(bound);
                auto bg = make(g, mode, exec, [&](auto& o) { o.max_join_candidates = bound; });
                check_first(bg->solve(), all, all.size());
                CHECK(bg->path_candidates() == plain->path_candidates());
                CHECK_FALSE(bg->paths_cut());
                CHECK(bg->exact_complete());
            }
            // One join more than the bound is past it, at any thread count.
            auto bg = make(g, mode, exec, [&](auto& o) {
                o.max_built_paths = 1;
                o.max_join_candidates = joins - 1;
            });
            check_first(bg->solve(), all, 1);
            CHECK(bg->path_candidates() == copies(mode));
        });
    });
}

TEST_CASE("Past max_join_candidates a limit returns the paths it did (#383)") {
    int cut_ties = 0;  // limits that fall between two paths of one cost
    with_instances([&](const Graph& g, Mode mode, std::size_t joins) {
        const auto all = make(g, mode, SequentialExecutor{}, [](auto& o) {
                             o.max_join_candidates = 0;
                         })->solve();
        with_executors([&](auto exec) {
            for (const std::size_t bound : {std::size_t{1}, std::size_t{700}, joins / 2}) {
                for (const int k : {1, 7, 100, 1000}) {
                    CAPTURE(exec.n_threads(), bound, k);
                    const auto n = static_cast<std::size_t>(k);
                    REQUIRE(all.size() > n);
                    cut_ties += all[n - 1].reduced_cost == all[n].reduced_cost ? 1 : 0;
                    auto bg = make(g, mode, exec, [&](auto& o) {
                        o.max_built_paths = k;
                        o.max_join_candidates = bound;
                    });
                    check_first(bg->solve(), all, n);
                    CHECK(bg->path_candidates() == copies(mode) * k);
                    CHECK_FALSE(bg->paths_cut());
                    CHECK(bg->exact_complete());
                }
            }
        });
    });
    CHECK(cut_ties > 50);
}

TEST_CASE("Past max_join_candidates a solve without a limit returns the cheapest (#383)") {
    with_instances([](const Graph& g, Mode mode, std::size_t joins) {
        const auto all = make(g, mode, SequentialExecutor{}, [](auto& o) {
                             o.max_join_candidates = 0;
                         })->solve();
        with_executors([&](auto exec) {
            for (const std::size_t bound : {std::size_t{1}, std::size_t{700}, joins / 4}) {
                CAPTURE(exec.n_threads(), bound);
                auto bg = make(g, mode, exec, [&](auto& o) { o.max_join_candidates = bound; });
                const auto got = bg->solve();
                CHECK(bg->path_candidates() == copies(mode) * static_cast<std::int64_t>(bound));
                // Both orientations of a tour are joins, but one path.
                CHECK(got.size() >= bound);
                CHECK((mode == Mode::Symmetric || got.size() == bound));
                CHECK(got.size() < all.size());
                check_first(got, all, got.size());
                CHECK(bg->paths_cut());
                CHECK(bg->exact_complete());
            }
            // Just past the bound, symmetric mode keeps every join all the same.
            CAPTURE(exec.n_threads());
            const bool symmetric = mode == Mode::Symmetric;
            auto bg = make(g, mode, exec, [&](auto& o) { o.max_join_candidates = joins - 1; });
            check_first(bg->solve(), all, symmetric ? all.size() : joins - 1);
            CHECK(bg->paths_cut() == !symmetric);
        });
    });
}

TEST_CASE("Past a large max_join_candidates 65536 paths come back (#383)") {
    const Graph g(5, 20.0, 1, Mode::Bidirectional, 0);
    auto unbounded = [](auto& o) { o.max_join_candidates = 0; };
    const auto all = make(g, Mode::Bidirectional, SequentialExecutor{}, unbounded)->solve();
    REQUIRE(all.size() > 100000);
    ThreadPool four(4);
    auto check = [&](auto exec) {
        auto bg =
            make(g, Mode::Bidirectional, exec, [](auto& o) { o.max_join_candidates = 70000; });
        check_first(bg->solve(), all, 65536);
        CHECK(bg->paths_cut());
    };
    check(SequentialExecutor{});
    check(ThreadPoolExecutor(four));
}

TEST_CASE("max_join_candidates where a path is joined many times says what it cuts (#383)") {
    // Two jump arcs of one arc, after elimination on a 2D grid, find a path
    // twice (#164): the cheapest M joins may then hold fewer than M paths.
    int repeated = 0;  // instances whose joins hold a path twice
    int short_of = 0;  // solves that returned fewer paths than their limit
    for (const Mode mode : {Mode::Bidirectional, Mode::Symmetric}) {
        for (unsigned draw = 0; draw < 16; ++draw) {
            const unsigned seed = draw / 2;
            const double gap = draw % 2 == 0 ? -6.5 : -4.5;
            CAPTURE(static_cast<int>(mode), seed, gap);
            const Graph g(5, 13.0, 2, mode, seed);
            // Other costs than those of the elimination, or theta prunes both.
            // Alike both ways, as symmetric mode needs.
            std::vector<double> later(g.cost);
            std::mt19937 rng(seed);
            for (std::size_t a = 0; a < later.size(); a += 2) {
                later[a] -= static_cast<double>(rng() % 3);
                later[a + 1] = later[a];
            }
            auto solve = [&](auto exec, int k, std::size_t bound) {
                auto bg = make(g, mode, exec, [&](auto& o) {
                    o.bucket_steps = {1.5, 1.0};
                    o.max_built_paths = k;
                    o.max_join_candidates = bound;
                });
                bg->solve();
                REQUIRE(bg->exact_complete());
                bg->eliminate_arcs(gap);
                bg->update_arc_costs(later.data());
                auto paths = bg->solve();
                REQUIRE(bg->exact_complete());
                return std::pair{std::move(paths),
                                 std::pair{bg->paths_cut(), bg->path_candidates()}};
            };
            const auto [all, whole] = solve(SequentialExecutor{}, 0, 0);
            CHECK_FALSE(whole.first);
            if (all.size() < 400) {
                continue;
            }
            repeated += whole.second > copies(mode) * static_cast<std::int64_t>(all.size()) ? 1 : 0;
            with_executors([&](auto exec) {
                for (const int k : {0, 1, 290}) {
                    CAPTURE(exec.n_threads(), k);
                    const auto [got, said] = solve(exec, k, 300);
                    const std::size_t want = k == 0 ? all.size() : static_cast<std::size_t>(k);
                    REQUIRE(got.size() <= want);
                    check_first(got, all, got.size());
                    CHECK(said.first == (got.size() < want));
                    short_of += k > 0 && got.size() < want ? 1 : 0;
                }
            });
        }
    }
    CHECK(repeated > 0);
    CHECK(short_of > 0);
}

TEST_CASE("max_join_candidates leaves other joins alone (#383)") {
    // One that keeps only max_paths already, an enumeration, and no join at all.
    for (const Mode mode : {Mode::Mono, Mode::Bidirectional, Mode::Symmetric}) {
        CAPTURE(static_cast<int>(mode));
        const Graph g(5, 10.0, 1, mode, 3);
        auto same = [&](auto tune) {
            auto plain = make(g, mode, SequentialExecutor{}, [&](auto& o) {
                tune(o);
                o.max_join_candidates = 0;
            });
            auto bounded = make(g, mode, SequentialExecutor{}, [&](auto& o) {
                tune(o);
                o.max_join_candidates = 1;
            });
            const auto want = plain->solve();
            REQUIRE(want.size() > 1);
            check_first(bounded->solve(), want, want.size());
            CHECK(bounded->path_candidates() == plain->path_candidates());
            CHECK(bounded->enumeration_complete() == plain->enumeration_complete());
            CHECK_FALSE(bounded->paths_cut());
        };
        same([](auto& o) { o.max_paths = 20; });
        same([](auto& o) {
            o.max_built_paths = 20;
            o.prune_to_built_paths = true;
        });
        same([](auto& o) { o.stage = Stage::Enumerate; });
        same([](auto& o) {
            o.stage = Stage::Enumerate;
            o.max_enum_paths = 1'000'000;
        });
        if (mode == Mode::Mono) {
            same([](auto& /*o*/) {});
        }
    }
}

TEST_CASE("paths_cut() speaks of the last solve alone (#383)") {
    CHECK(BucketGraph<EmptyPack>::Options{}.max_join_candidates == std::size_t{1} << 24U);
    CHECK(Solver<EmptyPack>::Options{}.max_join_candidates == std::size_t{1} << 24U);

    const Graph g(5, 12.0, 1, Mode::Bidirectional, 0);
    Solver<KeepAllPack> solver(g.pv, KeepAllPack(keep_all::NeverDominates{}),
                               {.bucket_steps = {2.0, 0.0},
                                .prune_to_built_paths = false,
                                .max_join_candidates = 500,
                                .theta = kTheta});
    solver.build();
    solver.set_stage(Stage::Exact);
    CHECK_FALSE(solver.paths_cut());
    auto cut = [&] {
        CHECK(solver.solve().size() == 500);
        CHECK(solver.paths_cut());
        CHECK(solver.exact_complete());
    };
    cut();
    solver.set_max_built_paths(5);
    CHECK(solver.solve().size() == 5);
    CHECK_FALSE(solver.paths_cut());
    solver.set_max_built_paths(0);
    cut();
    CHECK(solver.enumerate(kTheta).size() > 500);
    CHECK(solver.enumeration_complete());
    CHECK_FALSE(solver.paths_cut());
    cut();
    auto fail = []() -> bool { throw std::runtime_error("poll"); };
    solver.set_interrupt(Interrupt::of(fail), std::chrono::steady_clock::duration{0});
    CHECK_THROWS_AS(solver.solve(), std::runtime_error);
    CHECK_FALSE(solver.paths_cut());
    solver.set_interrupt({});
    cut();
    solver.build();
    CHECK_FALSE(solver.paths_cut());
}
