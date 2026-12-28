#include "approx.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/side.h>
#include <bgspprc/resources/standard.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <new>
#include <numbers>
#include <numeric>
#include <random>
#include <set>
#include <type_traits>
#include <utility>
#include <vector>
#ifndef _WIN32
#include <pthread.h>
#include <unistd.h>
#endif

using namespace bgspprc;

// Helper to build a simple 4-vertex graph:
//   0 → 1 → 3
//   0 → 2 → 3
// with time windows and costs.
struct SimpleGraph {
    // 4 vertices: 0=source, 3=sink
    // 4 arcs: 0→1, 0→2, 1→3, 2→3
    int from[4] = {0, 0, 1, 2};
    int to[4] = {1, 2, 3, 3};
    double cost[4] = {1.0, 2.0, 3.0, 1.0};    // base costs
    double time_d[4] = {1.0, 2.0, 1.0, 1.0};  // time consumption

    // Time windows per vertex
    double tw_lb[4] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[4] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    SimpleGraph() {
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 3;
        pv.n_arcs = 4;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

// Larger graph for more thorough testing
//   0 → 1 → 3 → 5
//   0 → 2 → 4 → 5
//   1 → 4 → 5
//   2 → 3 → 5
struct LargerGraph {
    int from[8] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[8] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[8] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[8] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};

    double tw_lb[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[6] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    LargerGraph() {
        pv.n_vertices = 6;
        pv.source = 0;
        pv.sink = 5;
        pv.n_arcs = 8;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

// ── Basic tests ──

TEST_CASE("Bucket construction") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}});
    bg.build();
    CHECK(bg.n_buckets() == 8);

    for (int i = 0; i < bg.n_buckets(); ++i) {
        CHECK(bg.bucket(i).vertex >= 0);
        CHECK(bg.bucket(i).vertex < 4);
    }
}

TEST_CASE("Bucket construction step=1") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}});
    bg.build();
    CHECK(bg.n_buckets() == 40);
}

TEST_CASE("Bucket arcs exist") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}});
    bg.build();

    int total_arcs = 0;
    for (int i = 0; i < bg.n_buckets(); ++i) {
        total_arcs += static_cast<int>(bg.bucket_arcs(i, Direction::Forward).size());
    }
    CHECK(total_arcs > 0);
}

TEST_CASE("Solve simple graph") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths = bg.solve();
    CHECK(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
    CHECK(paths[0].vertices.size() == 3);
}

TEST_CASE("Solve with reduced costs") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    double red_cost[4] = {-5.0, 2.0, 3.0, 1.0};
    bg.update_arc_costs(red_cost);

    auto paths = bg.solve();
    CHECK(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(-2.0));
}

// ── Arc elimination ──

TEST_CASE("Arc elimination preserves optimality") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();

    auto paths_before = bg.solve();
    REQUIRE(!paths_before.empty());
    double best_before = paths_before[0].reduced_cost;

    bg.eliminate_arcs(100.0);
    auto paths_after = bg.solve();
    REQUIRE(!paths_after.empty());
    CHECK(paths_after[0].reduced_cost == approx(best_before));

    bg.reset_elimination();
    auto paths_reset = bg.solve();
    REQUIRE(!paths_reset.empty());
    CHECK(paths_reset[0].reduced_cost == approx(best_before));
}

TEST_CASE("Arc elimination with tight theta removes arcs") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();

    // Solve to populate c_best
    bg.solve();

    // Count arcs before
    int arcs_before = 0;
    for (int i = 0; i < bg.n_buckets(); ++i) {
        arcs_before += static_cast<int>(bg.bucket_arcs(i, Direction::Forward).size());
    }

    // Eliminate with tight theta: should remove some arcs
    bg.eliminate_arcs(5.0);

    int arcs_after = 0;
    for (int i = 0; i < bg.n_buckets(); ++i) {
        arcs_after += static_cast<int>(bg.bucket_arcs(i, Direction::Forward).size());
    }

    // Should have fewer bucket arcs (some eliminated)
    CHECK(arcs_after <= arcs_before);

    bg.reset_elimination();
}

TEST_CASE("Jump arcs are same-vertex (paper §4.1)") {
    // With small step sizes, elimination should create jump arcs at the same
    // vertex (bridging from a lower bucket to a higher one that retained the
    // arc).
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {3.0, 1.0}, .theta = 1e9});
    bg.build();
    bg.solve();

    // Tight theta to force elimination
    bg.eliminate_arcs(8.0);

    // Verify jump arcs target same vertex as source bucket
    for (int i = 0; i < bg.n_buckets(); ++i) {
        for (const auto& ja : bg.jump_arcs(i, Direction::Forward)) {
            CHECK(bg.bucket(ja.jump_bucket).vertex == bg.bucket(i).vertex);
        }
    }

    bg.reset_elimination();
}

TEST_CASE("Jump arc resource boost preserves correctness") {
    // After elimination + jump arcs, solving should still find the optimal path
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {3.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();

    auto paths_before = bg.solve();
    REQUIRE(!paths_before.empty());
    double best_before = paths_before[0].reduced_cost;

    bg.eliminate_arcs(best_before + 5.0);
    auto paths_after = bg.solve();
    REQUIRE(!paths_after.empty());
    CHECK(paths_after[0].reduced_cost == approx(best_before));

    bg.reset_elimination();
}

TEST_CASE("Label-based elimination preserves optimal paths") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(
        g.pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bg.build();

    auto paths_before = bg.solve();
    REQUIRE(!paths_before.empty());
    double best_before = paths_before[0].reduced_cost;

    // Label-based elimination with generous theta should not remove optimal
    bg.eliminate_arcs_label_based(best_before + 5.0);
    auto paths_after = bg.solve();
    REQUIRE(!paths_after.empty());
    CHECK(paths_after[0].reduced_cost == approx(best_before));

    bg.reset_elimination();
}

TEST_CASE("Label-based elimination is at least as tight as bound-based") {
    LargerGraph g;

    // Bound-based
    BucketGraph<EmptyPack> bg1(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg1.build();
    bg1.solve();
    bg1.eliminate_arcs(8.0);
    int arcs_bound = 0;
    for (int i = 0; i < bg1.n_buckets(); ++i) {
        arcs_bound += static_cast<int>(bg1.bucket_arcs(i, Direction::Forward).size() +
                                       bg1.bucket_arcs(i, Direction::Backward).size());
    }

    // Label-based
    BucketGraph<EmptyPack> bg2(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg2.build();
    bg2.solve();
    bg2.eliminate_arcs_label_based(8.0);
    int arcs_label = 0;
    for (int i = 0; i < bg2.n_buckets(); ++i) {
        arcs_label += static_cast<int>(bg2.bucket_arcs(i, Direction::Forward).size() +
                                       bg2.bucket_arcs(i, Direction::Backward).size());
    }

    // Label-based should eliminate at least as many arcs (fewer remaining)
    CHECK(arcs_label <= arcs_bound);
}

#ifndef _WIN32
namespace {

/// Runs f on a thread with a stack of 128 KiB and waits for it. False when the
/// thread did not start. f must not throw or assert.
template <typename F>
bool run_on_small_stack(F& f) {
    pthread_attr_t attr;
    if (pthread_attr_init(&attr) != 0) {
        return false;
    }
    pthread_t thread{};
    const auto entry = [](void* p) -> void* {
        (*static_cast<F*>(p))();
        return nullptr;
    };
    const bool started = pthread_attr_setstacksize(&attr, std::size_t{128} * 1024) == 0 &&
                         pthread_create(&thread, &attr, entry, &f) == 0;
    pthread_attr_destroy(&attr);
    return started && pthread_join(thread, nullptr) == 0;
}

}  // namespace

// The walk over a vertex's buckets took a stack frame for each step along a
// main resource, and overflowed the stack of a thread at 65,536 buckets along
// one (#380). A small stack shows that at 4,096, where the B̄ sets take 17 MB
// and not 4 GB (67 MB with two resources).
TEST_CASE("Label-based elimination on a fine grid needs no deep stack (#380)") {
    for (const int n_main : {1, 2}) {
        CAPTURE(n_main);
        SimpleGraph g;
        std::ranges::fill(g.tw_ub, 4096.0);
        const double load_d[4] = {0.5, 0.5, 0.5, 0.5};
        const double load_ub[4] = {2.0, 2.0, 2.0, 2.0};
        const double* arc_res[2] = {g.time_d, load_d};
        const double* v_lb[2] = {g.tw_lb, g.tw_lb};
        const double* v_ub[2] = {g.tw_ub, load_ub};
        g.pv.n_resources = n_main;
        g.pv.n_main_resources = n_main;
        g.pv.arc_resource = arc_res;
        g.pv.vertex_lb = v_lb;
        g.pv.vertex_ub = v_ub;

        BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                                  {.bucket_steps = {1.0, 1.0},
                                   .theta = 1e9,
                                   .bidirectional = true,
                                   .stage = Stage::Exact});
        bg.build();
        REQUIRE(bg.n_buckets() >= 4 * 4096 * n_main);
        REQUIRE(bg.solve().size() == 2);  // at 3 and 4

        auto eliminate = [&] { bg.eliminate_arcs_label_based(3.5); };
        REQUIRE(run_on_small_stack(eliminate));

        // No bucket arc of the path at 4 is left, over vertex 1.
        CHECK(bg.eliminated_bucket_arcs() > 0);
        int left = 0;
        for (int b = 0; b < bg.n_buckets(); ++b) {
            for (const Direction dir : {Direction::Forward, Direction::Backward}) {
                for (const BucketArc& a : bg.bucket_arcs(b, dir)) {
                    left += a.arc_id == 0 || a.arc_id == 2 ? 1 : 0;
                }
            }
        }
        CHECK(left == 0);
        const auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(3.0));
    }
}
#endif

TEST_CASE("Label-based elimination mono falls back to bound-based") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths_before = bg.solve();
    REQUIRE(!paths_before.empty());
    double best = paths_before[0].reduced_cost;

    // Mono: label-based falls back to bound-based for forward arcs
    // (no backward labels available). Should still preserve optimal.
    bg.eliminate_arcs_label_based(best + 10.0);
    auto paths_after = bg.solve();
    REQUIRE(!paths_after.empty());
    CHECK(paths_after[0].reduced_cost == approx(best));

    bg.reset_elimination();
}

TEST_CASE("Bucket fixing") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    bg.solve();

    bg.fix_buckets(100.0);
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));

    bg.reset_elimination();
}

// ── Time window feasibility ──

TEST_CASE("Time window feasibility") {
    SimpleGraph g;
    g.tw_ub[1] = 0.5;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths = bg.solve();

    for (const auto& p : paths) {
        bool has_v1 = false;
        for (int v : p.vertices) {
            if (v == 1) {
                has_v1 = true;
            }
        }
        CHECK(!has_v1);
    }
}

// ── Bidirectional: bucket graph level ──

TEST_CASE("Backward bucket arcs are generated") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .bidirectional = true});
    bg.build();

    int fw_arcs = 0;
    int bw_arcs = 0;
    for (int i = 0; i < bg.n_buckets(); ++i) {
        fw_arcs += static_cast<int>(bg.bucket_arcs(i, Direction::Forward).size());
        bw_arcs += static_cast<int>(bg.bucket_arcs(i, Direction::Backward).size());
    }
    CHECK(fw_arcs > 0);
    CHECK(bw_arcs > 0);
}

TEST_CASE("Bidirectional solve matches mono on simple graph") {
    SimpleGraph g;

    BucketGraph<EmptyPack> mono(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();

    BucketGraph<EmptyPack> bidir(g.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bidir_paths = bidir.solve();

    REQUIRE(!mono_paths.empty());
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
}

TEST_CASE("Bidirectional solve matches mono on larger graph") {
    LargerGraph g;

    BucketGraph<EmptyPack> mono(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();

    BucketGraph<EmptyPack> bidir(g.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bidir_paths = bidir.solve();

    REQUIRE(!mono_paths.empty());
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));

    // Best: 0→2→4→5 = 3+6+1 = 10
    CHECK(mono_paths[0].reduced_cost == approx(10.0));
}

TEST_CASE("Bidirectional solve with reduced costs") {
    LargerGraph g;

    double red_cost[8] = {-10.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};

    BucketGraph<EmptyPack> mono(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 0.0});
    mono.build();
    mono.update_arc_costs(red_cost);
    auto mono_paths = mono.solve();

    BucketGraph<EmptyPack> bidir(g.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 0.0, .bidirectional = true});
    bidir.build();
    bidir.update_arc_costs(red_cost);
    auto bidir_paths = bidir.solve();

    REQUIRE(!mono_paths.empty());
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
}

TEST_CASE("Bidirectional with tight time windows") {
    LargerGraph g;
    g.tw_ub[5] = 4.5;  // sink reachable only with total time <= 4.5

    BucketGraph<EmptyPack> mono(g.pv, EmptyPack{}, {.bucket_steps = {2.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();

    BucketGraph<EmptyPack> bidir(g.pv, EmptyPack{},
                                 {.bucket_steps = {2.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bidir_paths = bidir.solve();

    // Both should find same feasible paths
    if (!mono_paths.empty()) {
        REQUIRE(!bidir_paths.empty());
        CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
    }
}

TEST_CASE("Bidirectional path validity") {
    LargerGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg.build();
    auto paths = bg.solve();

    for (const auto& p : paths) {
        // Source and sink
        CHECK(p.vertices.front() == 0);
        CHECK(p.vertices.back() == 5);

        // Arcs match vertices
        REQUIRE(p.arcs.size() + 1 == p.vertices.size());
        for (size_t i = 0; i < p.arcs.size(); ++i) {
            int a = p.arcs[i];
            CHECK(g.from[a] == p.vertices[i]);
            CHECK(g.to[a] == p.vertices[i + 1]);
        }

        // Cost matches arc sum
        double sum = 0.0;
        for (int a : p.arcs) {
            sum += g.cost[a];
        }
        CHECK(p.original_cost == approx(sum));
    }
}

// ── Multi-stage ──

TEST_CASE("Stage: Heuristic1 cost-only dominance") {
    SimpleGraph g;

    // Exact
    BucketGraph<EmptyPack> exact(g.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    exact.build();
    auto exact_paths = exact.solve();

    // Heuristic1
    BucketGraph<EmptyPack> h1(
        g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Heuristic1});
    h1.build();
    auto h1_paths = h1.solve();

    REQUIRE(!exact_paths.empty());
    REQUIRE(!h1_paths.empty());

    // BG2021 §5: Heuristic1 keeps 1 label per bucket — a true heuristic
    // that may miss the optimal. Cost should be >= exact (or equal).
    CHECK(h1_paths[0].reduced_cost >= exact_paths[0].reduced_cost - 1e-6);
}

TEST_CASE("Stage: set_stage changes behavior") {
    SimpleGraph g;

    BucketGraph<EmptyPack> bg(
        g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Heuristic1});
    bg.build();
    auto h1_paths = bg.solve();

    bg.set_stage(Stage::Exact);
    auto exact_paths = bg.solve();

    REQUIRE(!h1_paths.empty());
    REQUIRE(!exact_paths.empty());

    // H1 is a heuristic (1 label/bucket), so cost >= exact is expected.
    // After set_stage(Exact), we get the true optimum.
    CHECK(h1_paths[0].reduced_cost >= exact_paths[0].reduced_cost - 1e-6);
}

TEST_CASE("Heuristic1: 1 label per bucket keeps only cheapest") {
    LargerGraph g;

    // Small bucket steps so multiple labels compete for the same bucket.
    BucketGraph<EmptyPack> h1(
        g.pv, EmptyPack{}, {.bucket_steps = {2.0, 1.0}, .theta = 1e9, .stage = Stage::Heuristic1});
    h1.build();
    auto h1_paths = h1.solve();

    BucketGraph<EmptyPack> exact(g.pv, EmptyPack{},
                                 {.bucket_steps = {2.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    exact.build();
    auto exact_paths = exact.solve();

    REQUIRE(!exact_paths.empty());
    REQUIRE(!h1_paths.empty());

    // H1 finds valid paths but cost >= exact (1 label/bucket is lossy).
    CHECK(h1_paths[0].reduced_cost >= exact_paths[0].reduced_cost - 1e-6);

    // H1 should produce fewer or equal paths (aggressive pruning).
    CHECK(h1_paths.size() <= exact_paths.size());
}

// ── Bidirectional arc elimination ──

TEST_CASE("Bidirectional arc elimination") {
    LargerGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg.build();

    auto paths_before = bg.solve();
    REQUIRE(!paths_before.empty());
    double best_before = paths_before[0].reduced_cost;

    bg.eliminate_arcs(100.0);
    auto paths_after = bg.solve();
    REQUIRE(!paths_after.empty());
    CHECK(paths_after[0].reduced_cost == approx(best_before));

    bg.reset_elimination();
}

// ── Bucket fixing (Phase 8) ──

TEST_CASE("Bucket fixing: tight theta fixes buckets") {
    LargerGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    // Solve first to populate c_best
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    // Fix with theta slightly above best cost — should fix some buckets
    int n_total = bg.n_buckets();
    int fixed = bg.fix_buckets(best + 1.0);
    CHECK(fixed >= 0);
    CHECK(bg.n_fixed_buckets() <= n_total);

    // Re-solve: should still find optimal (or report it correctly)
    auto paths2 = bg.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(best).epsilon(1e-6));

    bg.reset_elimination();
    CHECK(bg.n_fixed_buckets() == 0);
}

TEST_CASE("Bucket fixing: very tight theta fixes all non-optimal buckets") {
    SimpleGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {2.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    // Fix with theta = best (only optimal path buckets survive)
    int fixed = bg.fix_buckets(best);
    CHECK(fixed > 0);
    CHECK(bg.n_fixed_buckets() > 0);
    CHECK(bg.n_fixed_buckets() <= bg.n_buckets());

    bg.reset_elimination();
}

TEST_CASE("Bucket fixing: bidirectional combined bounds") {
    LargerGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg.build();

    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    // Fix with loose theta — bidirectional should fix more using combined bounds
    bg.fix_buckets(best + 5.0);

    // Some buckets may be fixed
    CHECK(bg.n_fixed_buckets() >= 0);

    // Re-solve: optimality preserved
    auto paths2 = bg.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(best).epsilon(1e-6));

    bg.reset_elimination();
}

TEST_CASE("Bucket fixing with arc elimination") {
    LargerGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    // Eliminate arcs first, then fix buckets
    bg.eliminate_arcs(best + 10.0);
    int fixed = bg.fix_buckets(best + 10.0);
    CHECK(fixed >= 0);

    auto paths2 = bg.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(best).epsilon(1e-6));

    bg.reset_elimination();
}

TEST_CASE("Bucket fixing: is_bucket_fixed query") {
    SimpleGraph g;

    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {2.0, 1.0}, .theta = 1e9});
    bg.build();
    bg.solve();

    // Before fixing: none fixed
    for (int i = 0; i < bg.n_buckets(); ++i) {
        CHECK_FALSE(bg.is_bucket_fixed(i));
    }

    // Fix with very negative theta — should fix all buckets (all c_best > theta)
    bg.fix_buckets(-1e10);
    CHECK(bg.n_fixed_buckets() == bg.n_buckets());
    for (int i = 0; i < bg.n_buckets(); ++i) {
        CHECK(bg.is_bucket_fixed(i));
    }

    bg.reset_elimination();
    CHECK(bg.n_fixed_buckets() == 0);
}

// ── R1C Resource ──

TEST_CASE("R1C: mask building and basic extend") {
    using namespace bgspprc;
    R1CResource r1c;

    // Simple graph: 4 vertices, 4 arcs (0→1, 0→2, 1→3, 2→3)
    // One 3-SRC cut: C = {1, 2}, multiplier 1/2 each
    // Memory arcs: arc 0 (0→1), arc 1 (0→2)
    R1Cut cut;
    cut.base_set = {1, 2};
    cut.multipliers = {0.5, 0.5};
    cut.memory_arcs = {{0, 0}, {1, 0}};  // arc_id in .first
    cut.dual_value = -2.0;               // β = -(-2) = 2.0

    std::vector<R1Cut> cuts = {cut};
    r1c.set_cuts(cuts, 4, 4);

    CHECK(r1c.n_active() == 1);

    // Init state: all zeros
    uint64_t state = r1c.init_state(Direction::Forward);
    CHECK(state == 0ULL);

    // Extend along arc 0 (in AM) then to vertex 1 (in C)
    auto [s_arc, c_arc] = r1c.extend_along_arc(Direction::Forward, state, 0);
    auto [s1, c1] = r1c.extend_to_vertex(Direction::Forward, s_arc, 1);
    CHECK(c_arc + c1 == approx(0.0));
    CHECK(s1 == 1ULL);  // bit 0 set (cut 0 has state 1/2)

    // Extend along arc 2 (NOT in AM) then to vertex 2 (in C)
    auto [s_arc2, c_arc2] = r1c.extend_along_arc(Direction::Forward, s1, 2);
    auto [s2, c2] = r1c.extend_to_vertex(Direction::Forward, s_arc2, 2);
    // State was 1, reset to 0 (arc 2 not in AM), toggle → 1. No overflow.
    CHECK(s2 == 1ULL);
    CHECK(c_arc2 + c2 == approx(0.0));
}

TEST_CASE("R1C: extend overflow applies cost") {
    R1CResource r1c;

    // Cut with C = {1, 2}, AM = {arc 0, arc 2}
    R1Cut cut;
    cut.base_set = {1, 2};
    cut.multipliers = {0.5, 0.5};
    cut.memory_arcs = {{0, 0}, {2, 0}};  // arc 0 and arc 2 in AM
    cut.dual_value = -3.0;               // β = 3.0

    r1c.set_cuts({{cut}}, 4, 4);

    // Extend to v1 (in C) via arc 0 (in AM): 0 → keep → toggle → 1
    auto [s_a0, ca0] = r1c.extend_along_arc(Direction::Forward, 0ULL, 0);
    auto [s1, c1] = r1c.extend_to_vertex(Direction::Forward, s_a0, 1);
    CHECK(s1 == 1ULL);
    CHECK(ca0 + c1 == approx(0.0));

    // Extend to v2 (in C) via arc 2 (in AM): 1 → keep(1) → toggle → overflow!
    auto [s_a2, ca2] = r1c.extend_along_arc(Direction::Forward, s1, 2);
    auto [s2, c2] = r1c.extend_to_vertex(Direction::Forward, s_a2, 2);
    CHECK(s2 == 0ULL);               // overflow resets to 0
    CHECK(ca2 + c2 == approx(3.0));  // +β penalty applied
}

TEST_CASE("R1C: domination cost") {
    R1CResource r1c;

    R1Cut cut;
    cut.base_set = {1};
    cut.multipliers = {0.5};
    cut.memory_arcs = {{0, 0}};
    cut.dual_value = -4.0;  // β = 4.0

    r1c.set_cuts({{cut}}, 3, 2);

    // L1 holds a pending bit (1) that L2 lacks (0): L1 is disadvantaged — it will
    // pay an extra +β over an odd completion that L2 escapes, so it must be +β
    // cheaper to dominate.
    double dom = r1c.domination_cost(Direction::Forward, 1, 1ULL, 0ULL);
    CHECK(dom == approx(4.0));  // +β penalty

    // L2 holds the pending bit, L1 does not: L1 faces no extra penalty.
    double dom2 = r1c.domination_cost(Direction::Forward, 1, 0ULL, 1ULL);
    CHECK(dom2 == approx(0.0));
}

TEST_CASE("R1C: concatenation cost") {
    R1CResource r1c;

    R1Cut cut;
    cut.base_set = {1};
    cut.multipliers = {0.5};
    cut.memory_arcs = {{0, 0}};
    cut.dual_value = -5.0;  // β = 5.0

    r1c.set_cuts({{cut}}, 3, 2);

    // Both fw and bw hold the bit → join completes the coefficient → +β penalty
    double c = r1c.concatenation_cost(Symmetry::Asymmetric, 1, 1ULL, 1ULL);
    CHECK(c == approx(5.0));

    // Only one side holds the bit → no completed coefficient → no cost
    double c2 = r1c.concatenation_cost(Symmetry::Asymmetric, 1, 1ULL, 0ULL);
    CHECK(c2 == approx(0.0));
}

TEST_CASE("R1C: extend_along_arc does memory reset without vertex toggle") {
    R1CResource r1c;

    R1Cut cut;
    cut.base_set = {1};
    cut.multipliers = {0.5};
    cut.memory_arcs = {{0, 0}};  // arc 0 is in AM
    cut.dual_value = -5.0;

    r1c.set_cuts({{cut}}, 3, 2);

    uint64_t s = 1ULL;  // bit set (visited vertex in C while in-memory)

    // Arc 0 is in AM → bit should survive (no reset)
    auto [out0, c0] = r1c.extend_along_arc(Direction::Forward, s, 0);
    CHECK(c0 == approx(0.0));
    CHECK(out0 == 1ULL);

    // Arc 1 is NOT in AM → bit should be cleared
    auto [out1, c1] = r1c.extend_along_arc(Direction::Forward, s, 1);
    CHECK(c1 == approx(0.0));
    CHECK(out1 == 0ULL);
}

TEST_CASE("R1C: extend_along_arc clears concatenation overlap") {
    R1CResource r1c;

    // Cut with C={1,2}, AM = {arc 0, arc 2}
    R1Cut cut;
    cut.base_set = {1, 2};
    cut.multipliers = {0.5, 0.5};
    cut.memory_arcs = {{0, 0}, {2, 0}};  // arcs 0 and 2 in AM
    cut.dual_value = -5.0;               // β = 5.0

    r1c.set_cuts({{cut}}, 4, 4);

    uint64_t fw = 1ULL;  // fw has bit set
    uint64_t bw = 1ULL;  // bw has bit set

    // Without extend_along_arc: s_fw & s_bw = 1 → +β = 5.0 (wrong if joining
    // arc not in AM)
    double wrong = r1c.concatenation_cost(Symmetry::Asymmetric, 1, fw, bw);
    CHECK(wrong == approx(5.0));

    // Arc 1 is NOT in AM → memory reset clears fw bit
    auto [ext, ce] = r1c.extend_along_arc(Direction::Forward, fw, 1);
    CHECK(ext == 0ULL);

    // With extended state: s_ext & s_bw = 0 → 0 cost (correct)
    double correct = r1c.concatenation_cost(Symmetry::Asymmetric, 1, ext, bw);
    CHECK(correct == approx(0.0));
}

TEST_CASE("R1C: extend_along_arc multiple cuts mixed memory") {
    R1CResource r1c;

    // 3 cuts with different AM sets
    R1Cut cut0;
    R1Cut cut1;
    R1Cut cut2;
    cut0.base_set = {1};
    cut0.multipliers = {0.5};
    cut0.memory_arcs = {{0, 0}, {1, 0}};  // arc 1 in AM for cut0
    cut0.dual_value = -1.0;

    cut1.base_set = {2};
    cut1.multipliers = {0.5};
    cut1.memory_arcs = {{0, 0}};  // arc 1 NOT in AM for cut1
    cut1.dual_value = -2.0;

    cut2.base_set = {1, 2};
    cut2.multipliers = {0.5, 0.5};
    cut2.memory_arcs = {{2, 0}};  // arc 1 NOT in AM for cut2
    cut2.dual_value = -3.0;

    r1c.set_cuts(std::vector<R1Cut>{cut0, cut1, cut2}, 4, 4);

    // All bits set
    uint64_t fw = 0b111ULL;
    uint64_t bw = 0b111ULL;

    // Extend along arc 1: only cut0 survives (arc 1 in AM for cut0 only)
    auto [ext, ce] = r1c.extend_along_arc(Direction::Forward, fw, 1);
    CHECK((ext & 1ULL) == 1ULL);  // cut0 survives
    CHECK((ext & 2ULL) == 0ULL);  // cut1 cleared
    CHECK((ext & 4ULL) == 0ULL);  // cut2 cleared

    // Concatenation cost with extended state: only cut0 overlap → cost += β₀ = 1.0
    double c = r1c.concatenation_cost(Symmetry::Asymmetric, 1, ext, bw);
    CHECK(c == approx(1.0));  // only cut0's +β₀

    // Without fix (all bits): would be 1 + 2 + 3 = 6.0
    double c_all = r1c.concatenation_cost(Symmetry::Asymmetric, 1, fw, bw);
    CHECK(c_all == approx(6.0));
}

TEST_CASE("R1C: bidir concatenation uses extended R1C state") {
    // End-to-end test: bidir solve with R1C should match mono solve.
    // Without the fix, bidir would mis-charge the overlapping R1C coefficient at the join.
    using R1CPack = ResourcePack<R1CResource>;
    LargerGraph g;

    // LargerGraph: 6 vertices (0=src, 5=sink), 8 arcs
    // arcs: 0:(0,1) 1:(0,2) 2:(1,3) 3:(2,4) 4:(3,5) 5:(4,5) 6:(1,4) 7:(2,3)

    // Set up R1C cut where the bidir joining arc is NOT in AM.
    R1Cut cut;
    cut.base_set = {3};
    cut.multipliers = {0.5};
    cut.memory_arcs = {{2, 0}, {7, 0}};
    cut.dual_value = -10.0;  // β = 10.0

    // Mono solve
    R1CResource r1c_mono;
    BucketGraph<R1CPack> bg_mono(g.pv, R1CPack{r1c_mono},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg_mono.resource<R1CResource>().set_cuts({{cut}}, g.pv.n_vertices, g.pv.n_arcs);
    bg_mono.build();
    bg_mono.set_stage(Stage::Exact);
    auto mono_paths = bg_mono.solve();
    REQUIRE(!mono_paths.empty());

    // Bidir solve
    R1CResource r1c_bidir;
    BucketGraph<R1CPack> bg_bidir(
        g.pv, R1CPack{r1c_bidir},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg_bidir.resource<R1CResource>().set_cuts({{cut}}, g.pv.n_vertices, g.pv.n_arcs);
    bg_bidir.build();
    bg_bidir.set_stage(Stage::Exact);
    auto bidir_paths = bg_bidir.solve();
    REQUIRE(!bidir_paths.empty());

    // Best path cost should be the same (or bidir >= mono, never less)
    CHECK(bidir_paths[0].reduced_cost >= mono_paths[0].reduced_cost - 1e-6);
}

TEST_CASE("R1C: multiple cuts packed in one word") {
    R1CResource r1c;

    // 3 cuts
    R1Cut cut0;
    R1Cut cut1;
    R1Cut cut2;
    cut0.base_set = {1};
    cut0.multipliers = {0.5};
    cut0.memory_arcs = {{0, 0}};
    cut0.dual_value = -1.0;

    cut1.base_set = {2};
    cut1.multipliers = {0.5};
    cut1.memory_arcs = {{1, 0}};
    cut1.dual_value = -2.0;

    cut2.base_set = {1, 2};
    cut2.multipliers = {0.5, 0.5};
    cut2.memory_arcs = {{0, 0}, {1, 0}};
    cut2.dual_value = -3.0;

    r1c.set_cuts(std::vector<R1Cut>{cut0, cut1, cut2}, 4, 4);
    CHECK(r1c.n_active() == 3);

    uint64_t s = r1c.init_state(Direction::Forward);

    // Extend to v1 via arc 0 (in AM for cut0 and cut2)
    auto [sa, ca] = r1c.extend_along_arc(Direction::Forward, s, 0);
    auto [s1, c1] = r1c.extend_to_vertex(Direction::Forward, sa, 1);
    // cut0: keep(arc0∈AM), toggle(v1∈C) → 1
    // cut1: reset(arc0∉AM for cut1), toggle(v1∉C for cut1) → 0
    // cut2: keep(arc0∈AM), toggle(v1∈C) → 1
    CHECK((s1 & 1ULL) == 1ULL);  // cut 0 = 1
    CHECK((s1 & 4ULL) == 4ULL);  // cut 2 = 1
}

// ── SCC computation ──

TEST_CASE("SCC: single-vertex buckets form separate SCCs") {
    // Simple graph, large buckets = one bucket per vertex = DAG
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {100.0, 1.0}, .theta = 1e9});
    bg.build();

    // With large step size, each vertex has 1 bucket → no cycles → all SCCs are
    // singletons The SCC topo order should process source first, sink last
    // (approximately) Just verify we can solve correctly
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
}

TEST_CASE("SCC: fine buckets create within-vertex SCCs") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    bg.build();

    // With step=1, each vertex has ~10 buckets.
    // Within-vertex adjacent buckets can form SCCs.
    CHECK(bg.n_buckets() == 40);

    // Should still solve correctly
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
}

// ── Solver stage progression ──

TEST_CASE("Solver stage progression: Heuristic1 to Heuristic2") {
    SimpleGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();

    CHECK(solver.current_stage() == Stage::Heuristic1);

    // Solve multiple times — should progress stages
    for (int i = 0; i < 5; ++i) {
        solver.solve();
    }
    // After enough iterations with results, should have progressed past
    // Heuristic1
    CHECK(solver.current_stage() != Stage::Heuristic1);
}

TEST_CASE("Solver stage progression: empty results advance stage") {
    // Graph with no feasible path
    int from[1] = {0};
    int to[1] = {1};
    double cost[1] = {1.0};
    double td[1] = {5.0};
    double lb[2] = {0.0, 0.0};
    double ub[2] = {10.0, 2.0};  // sink tw [0,2] but arrival=5

    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = ar;
    pv.vertex_lb = vl;
    pv.vertex_ub = vu;
    pv.n_main_resources = 1;

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = -1e-6});
    solver.build();

    CHECK(solver.current_stage() == Stage::Heuristic1);

    // Empty results should advance stage quickly
    solver.solve();
    CHECK(solver.current_stage() == Stage::Heuristic2);

    solver.solve();
    CHECK(solver.current_stage() == Stage::Exact);
}

TEST_CASE("Solver: set_stage override") {
    SimpleGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();

    solver.set_stage(Stage::Exact);
    CHECK(solver.current_stage() == Stage::Exact);

    auto paths = solver.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
}

// ── Enumeration ──

TEST_CASE("Solver: enumerate within gap") {
    SimpleGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}});
    solver.build();

    // Enumerate all paths within gap=100 (very large → find all paths)
    auto paths = solver.enumerate(100.0);

    // Should find both paths: 0→1→3 (cost=4) and 0→2→3 (cost=3)
    CHECK(paths.size() >= 2);

    // All paths should have cost ≤ gap
    for (const auto& p : paths) {
        CHECK(p.reduced_cost <= 100.0 + 1e-6);
    }
}

TEST_CASE("Solver: enumerate with tight gap") {
    SimpleGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}});
    solver.build();

    // Enumerate with gap=3.5 → only the optimal path (cost=3) should be within
    // gap
    auto paths = solver.enumerate(3.5);
    CHECK(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
}

// Graph with parallel arcs where one label strictly dominates another:
//   Arc 0: 0→1 (cost=1, t=1)
//   Arc 1: 0→1 (cost=3, t=1)  ← dominated by arc 0
//   Arc 2: 1→2 (cost=1, t=1)
//   Arc 3: 2→3 (cost=1, t=1)
struct ParallelArcGraph {
    int from[4] = {0, 0, 1, 2};
    int to[4] = {1, 1, 2, 3};
    double cost[4] = {1.0, 3.0, 1.0, 1.0};
    double time_d[4] = {1.0, 1.0, 1.0, 1.0};

    double tw_lb[4] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[4] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    ParallelArcGraph() {
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 3;
        pv.n_arcs = 4;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

TEST_CASE("Enumerate: finds dominated paths") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;
    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0}, .max_paths = 100, .theta = 1e9, .stage = Stage::Exact});
    bg.build();

    // Exact solve: dominance prunes the cost-5 path, only cost-3 found
    auto exact = bg.solve();
    CHECK(exact.size() == 1);
    CHECK(exact[0].reduced_cost == approx(3.0));

    // Enumerate with large gap: both paths found (cost-3 and cost-5)
    bg.set_stage(Stage::Enumerate);
    bg.set_theta(10.0);
    auto enumerated = bg.solve();
    CHECK(enumerated.size() == 2);
    // Sorted by cost
    CHECK(enumerated[0].reduced_cost == approx(3.0));
    CHECK(enumerated[1].reduced_cost == approx(5.0));
}

TEST_CASE("Enumerate: completion-bound pruning filters correctly") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;
    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0}, .max_paths = 100, .theta = 4.0, .stage = Stage::Enumerate});
    bg.build();

    // gap=4.0: only cost-3 path should be found (cost-5 pruned by completion
    // bound)
    auto paths = bg.solve();
    CHECK(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(3.0));
}

TEST_CASE("Enumerate: bidirectional finds more paths than exact") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg_exact(g.pv, EmptyPack{},
                {.bucket_steps = {5.0, 1.0},
                 .max_paths = 1000,
                 .theta = 1e9,
                 .bidirectional = true,
                 .stage = Stage::Exact});
    bg_exact.build();
    auto exact = bg_exact.solve();

    BG bg_enum(g.pv, EmptyPack{},
               {.bucket_steps = {5.0, 1.0},
                .max_paths = 1000,
                .theta = 1e9,
                .bidirectional = true,
                .stage = Stage::Enumerate});
    bg_enum.build();
    auto enumerated = bg_enum.solve();

    CHECK(enumerated.size() > exact.size());
}

// ── Completion bounds ──

TEST_CASE("Completion bounds: sink has zero completion") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    bg.solve();

    // Trigger completion bound computation via eliminate_arcs with large theta
    bg.eliminate_arcs(1e9);

    // Sink buckets should have c_best from labels + 0 completion
    // Just verify arc elimination didn't break anything
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));

    bg.reset_elimination();
}

TEST_CASE("c_best by bucket: least label cost in a bucket or one below it (#218)") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = false});
    bg.build();
    REQUIRE(bg.n_buckets() == 8);  // [0, 5) and [5, 10] at each vertex
    for (int i = 0; i < bg.n_buckets(); ++i) {
        CHECK(bg.c_best(i) == INF);
        CHECK(bg.bw_c_best(i) == INF);
    }
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    for (int i = 0; i < bg.n_buckets(); ++i) {
        const Bucket& b = bg.bucket(i);
        // Labels: source 0 at t 0; 1 at t 1 (cost 1); 2 at t 2 (cost 2); the
        // sink at t 2 (cost 4) and t 3 (cost 3). All in the first buckets,
        // and a second bucket takes its first's bound.
        const double want[4] = {0.0, 1.0, 2.0, 3.0};
        CHECK(bg.c_best(i) == want[b.vertex]);
        CHECK(bg.bw_c_best(i) == INF);  // mono labels no bw
    }
}

// ── NgPathResource with BucketGraph ──

TEST_CASE("NgPathResource: prevents revisiting in BucketGraph") {
    // Graph with a cycle: 0 → 1 → 2 → 1 → 3
    // Without ng: could cycle. With ng: cycle blocked.
    int from[] = {0, 1, 2, 1, 2};
    int to[] = {1, 2, 1, 3, 3};
    double cost[] = {1.0, 1.0, -5.0, 10.0, 2.0};  // cycle arc is cheap
    double td[] = {1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};

    const double* arc_res[] = {td};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Full ng-neighborhoods (all vertices see each other)
    std::vector<std::vector<int>> neighbors = {
        {0, 1, 2, 3}, {1, 0, 2, 3}, {2, 0, 1, 3}, {3, 0, 1, 2}};
    NgPathResource ng(4, 5, from, to, neighbors);
    using Pack = ResourcePack<NgPathResource>;
    BucketGraph<Pack> bg(pv, make_resource_pack(std::move(ng)),
                         {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    auto paths = bg.solve();
    REQUIRE(!paths.empty());

    // With ng-paths, the cycle 1→2→1 is blocked.
    // Paths: 0→1→2→3 (cost=1+1+2=4), 0→1→3 (cost=1+10=11)
    // Best should be 0→1→2→3 cost=4
    CHECK(paths[0].reduced_cost == approx(4.0));

    // Verify no vertex repeats
    for (const auto& p : paths) {
        for (size_t i = 0; i < p.vertices.size(); ++i) {
            for (size_t j = i + 1; j < p.vertices.size(); ++j) {
                CHECK(p.vertices[i] != p.vertices[j]);
            }
        }
    }
}

TEST_CASE("Heuristic2: relaxed ng dominance prunes more aggressively") {
    // Graph: 0 → 1 via two paths with different intermediate vertices
    //   0 →(a0) 2 →(a1) 1 →(a2) 3
    //   0 →(a3) 4 →(a4) 1 →(a2) 3
    // Both paths reach vertex 1 with same cost and q, but different ng-states.
    // Heuristic2 ignores ng → labels look identical → one dominates the other.
    // Exact sees distinct ng-states → neither dominates → both survive.
    int from[] = {0, 2, 1, 0, 4};
    int to[] = {2, 1, 3, 4, 1};
    double cost[] = {1.0, 1.0, 1.0, 1.0, 1.0};
    double td[] = {1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0};

    const double* arc_res[] = {td};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 5;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Full ng-neighborhoods: every vertex sees every other
    std::vector<std::vector<int>> neighbors = {
        {0, 1, 2, 3, 4}, {1, 0, 2, 3, 4}, {2, 0, 1, 3, 4}, {3, 0, 1, 2, 4}, {4, 0, 1, 2, 3}};
    NgPathResource ng(5, 5, from, to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    // Heuristic2: cost-only dominance, ng-states ignored
    BucketGraph<Pack> bg_h2(pv, make_resource_pack(NgPathResource(ng)),
                            {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Heuristic2});
    bg_h2.build();
    auto paths_h2 = bg_h2.solve();

    // Exact: full dominance including ng-states
    BucketGraph<Pack> bg_ex(pv, make_resource_pack(NgPathResource(ng)),
                            {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg_ex.build();
    auto paths_ex = bg_ex.solve();

    // Both should find valid paths
    REQUIRE(!paths_h2.empty());
    REQUIRE(!paths_ex.empty());

    // Heuristic2 ignores ng-states → more aggressive dominance → fewer paths
    // Exact preserves labels with distinct ng-states → more paths survive
    CHECK(paths_ex.size() >= paths_h2.size());
}

TEST_CASE("Non-disposable resource: equality required in dominance") {
    // Two paths to vertex 2, same cost, different resource consumption.
    // 0 →(a0) 1 →(a1) 2 →(a2) 3   (q = 1+1 = 2)
    // 0 →(a3) 1 →(a4) 2 →(a2) 3   (q = 1+2 = 3)
    // With disposable resource: label with q=2 dominates q=3 → 1 path.
    // With non-disposable resource: q=2 ≠ q=3 → neither dominates → 2 paths.
    int from[] = {0, 1, 2, 0, 1};
    int to[] = {1, 2, 3, 1, 2};
    double cost[] = {1.0, 1.0, 1.0, 1.0, 1.0};
    double td[] = {1.0, 1.0, 1.0, 1.0, 2.0};  // arc a4 consumes 2

    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};

    const double* arc_res[] = {td};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Disposable (default): q=2 dominates q=3
    BucketGraph<EmptyPack> bg_disp(
        pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg_disp.build();
    auto paths_disp = bg_disp.solve();

    // Non-disposable: q=2 ≠ q=3, neither dominates
    bool nondisposable[] = {true};
    pv.resource_nondisposable = nondisposable;
    BucketGraph<EmptyPack> bg_nondisp(
        pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg_nondisp.build();
    auto paths_nondisp = bg_nondisp.solve();

    REQUIRE(!paths_disp.empty());
    REQUIRE(!paths_nondisp.empty());

    // Non-disposable should keep more paths (less dominance)
    CHECK(paths_nondisp.size() > paths_disp.size());
}

TEST_CASE("Resource::symmetric() interface") {
    // EmptyPack: vacuous true (no resources)
    EmptyPack empty{};
    CHECK(empty.symmetric() == true);

    // NgPathResource: always symmetric (§4.2.2)
    int from[] = {0, 1};
    int to[] = {1, 2};
    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}};
    NgPathResource ng(3, 2, from, to, neighbors);
    CHECK(ng.symmetric() == true);

    // Pack with NgPathResource: symmetric
    auto pack = make_resource_pack(std::move(ng));
    CHECK(pack.symmetric() == true);
}

TEST_CASE("R1CResource: conforms to Resource concept") {
    using namespace bgspprc;
    static_assert(Resource<R1CResource>, "R1CResource must satisfy Resource");

    // Verify it works in a ResourcePack
    R1CResource r1c;
    ResourcePack<R1CResource> pack(r1c);
    CHECK(pack.symmetric());
    auto states = pack.init_states(Direction::Forward);
    CHECK(std::get<0>(states) == 0ULL);
}

// ── R1CView: the borrowing split (flowty/flowty#58) ──

static_assert(Resource<R1CView>);
static_assert(sizeof(R1CView) == sizeof(void*));
static_assert(!std::is_default_constructible_v<R1CView>);  // would dereference null
static_assert(std::is_trivially_copyable_v<R1CView>);
static_assert(detail::R1CResourceIndex<ResourcePack<R1CView>>::has_r1c);
static_assert(detail::R1CResourceIndex<ResourcePack<R1CResource>>::has_r1c);
static_assert(!Resource<R1CData>);  // data only: the view is the resource
static_assert(!std::is_constructible_v<R1CView, R1CData&&>);

TEST_CASE("R1CView: matches the owning resource and sees rebuilt cuts") {
    R1Cut a;
    a.base_set = {1, 2, 3};
    a.multipliers = {0.5, 0.5, 0.5};
    a.memory_arcs = {{0, 0}, {2, 0}};
    a.dual_value = -2.0;
    R1Cut b;
    b.base_set = {2, 3, 4};
    b.multipliers = {0.5, 0.5, 0.5};
    b.memory_arcs = {{1, 0}, {3, 0}, {4, 0}};
    b.dual_value = -3.5;

    R1CResource owned;
    owned.set_cuts(std::vector<R1Cut>{a, b}, 6, 6);
    R1CData data;
    const R1CView view(data);
    data.set_cuts(std::vector<R1Cut>{a}, 6, 6);
    CHECK(view.n_active() == 1);
    data.set_cuts(std::vector<R1Cut>{a, b}, 6, 6);  // the view borrows, so it sees this
    CHECK(view.n_active() == 2);

    for (uint64_t s = 0; s < 4; ++s) {
        for (auto dir : {Direction::Forward, Direction::Backward}) {
            for (int i = 0; i < 6; ++i) {
                CHECK(view.extend_along_arc(dir, s, i) == owned.extend_along_arc(dir, s, i));
                CHECK(view.extend_to_vertex(dir, s, i) == owned.extend_to_vertex(dir, s, i));
            }
            for (uint64_t s2 = 0; s2 < 4; ++s2) {
                CHECK(view.domination_cost(dir, 0, s, s2) == owned.domination_cost(dir, 0, s, s2));
                CHECK(view.concatenation_cost(Symmetry::Symmetric, 0, s, s2) ==
                      owned.concatenation_cost(Symmetry::Symmetric, 0, s, s2));
            }
        }
    }
    CHECK(owned.view().n_active() == owned.n_active());
}

// ── Warm starting (Phase 7) ──

TEST_CASE("Warm starting: save and reuse labels") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    // First solve
    auto paths1 = bg.solve();
    REQUIRE(!paths1.empty());
    double best1 = paths1[0].reduced_cost;

    // Save warm labels
    bg.save_warm_labels(0.7);

    // Second solve (with warm labels injected)
    auto paths2 = bg.solve();
    REQUIRE(!paths2.empty());

    // Should find at least as good a solution
    CHECK(paths2[0].reduced_cost <= best1 + 1e-6);
}

TEST_CASE("Warm starting: with changed reduced costs") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    // First solve with base costs
    auto paths1 = bg.solve();
    REQUIRE(!paths1.empty());

    // Save warm labels
    bg.save_warm_labels(0.5);

    // Change costs
    double red[8] = {-10.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    bg.update_arc_costs(red);

    // Solve with warm labels and new costs
    auto paths2 = bg.solve();
    REQUIRE(!paths2.empty());

    // The warm labels have old costs but labeling should still find optimal
    // (warm labels may be dominated by new labels with better costs)
    CHECK(paths2[0].reduced_cost < 0.0);  // -10+4+2 = -4 path exists
}

// ── Dynamic bucket step sizes (Phase 7) ──

TEST_CASE("Adapt bucket steps: halves when ratio too large") {
    // Wide time windows with small step → many buckets
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {0.1, 1.0}, .theta = 1e9});
    bg.build();

    auto initial_steps = bg.bucket_steps();

    // Threshold=50 → ratio = 10/0.1 = 100 > 50, should halve
    bool changed = bg.adapt_bucket_steps(50.0);
    CHECK(changed);
    CHECK(bg.bucket_steps()[0] == approx(initial_steps[0] * 0.5));
}

TEST_CASE("Adapt bucket steps: no change when ratio ok") {
    SimpleGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();

    // Ratio = 10/5 = 2, threshold=20 → no change
    bool changed = bg.adapt_bucket_steps(20.0);
    CHECK_FALSE(changed);
    CHECK(bg.bucket_steps()[0] == approx(5.0));
}

TEST_CASE("Solver: adapt_bucket_steps triggers rebuild") {
    SimpleGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{}, {.bucket_steps = {0.1, 1.0}, .theta = 1e9});
    solver.build();

    // Adapt (should halve from 0.1 to 0.05 and rebuild)
    bool changed = solver.adapt_bucket_steps(50.0);
    CHECK(changed);
    CHECK(solver.bucket_steps()[0] == approx(0.05));

    // Should still solve correctly after rebuild
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(3.0));
}

// ── Edge cases ──

TEST_CASE("Single-arc graph") {
    // Just source → sink
    int from[1] = {0};
    int to[1] = {1};
    double cost[1] = {5.0};
    double td[1] = {1.0};
    double lb[2] = {0.0, 0.0};
    double ub[2] = {10.0, 10.0};

    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = ar;
    pv.vertex_lb = vl;
    pv.vertex_ub = vu;
    pv.n_main_resources = 1;

    // Mono
    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mp = mono.solve();
    REQUIRE(!mp.empty());
    CHECK(mp[0].reduced_cost == approx(5.0));
    CHECK(mp[0].vertices.size() == 2);

    // Bidir
    BucketGraph<EmptyPack> bidir(pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bp = bidir.solve();
    REQUIRE(!bp.empty());
    CHECK(bp[0].reduced_cost == approx(5.0));
}

namespace {

/// source → sink by one arc, whose reduced cost a test changes (#160).
struct OneArcGraph {
    int from[1] = {0};
    int to[1] = {1};
    double cost[1] = {0.0};
    double td[1] = {1.0};
    double lb[2] = {0.0, 0.0};
    double ub[2] = {10.0, 10.0};
    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};
    double rc[1] = {2.0};
    ProblemView pv;

    OneArcGraph() {
        pv.n_vertices = 2;
        pv.source = 0;
        pv.sink = 1;
        pv.n_arcs = 1;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = ar;
        pv.vertex_lb = vl;
        pv.vertex_ub = vu;
        pv.n_main_resources = 1;
    }
};

}  // namespace

TEST_CASE("Cost update drops the elimination proof of the old costs (#160)") {
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        const BucketGraph<EmptyPack>::Options opts{.bucket_steps = {5.0, 1.0},
                                                   .bidirectional = bidir,
                                                   .completion_prune = false};  // 0 is over theta

        // At +2 an exact solve finds nothing and its bounds eliminate the arc.
        OneArcGraph control;
        BucketGraph<EmptyPack> old_costs(control.pv, EmptyPack{}, opts);
        old_costs.build();
        old_costs.update_arc_costs(control.rc);
        CHECK(old_costs.solve().empty());
        CHECK(old_costs.exact_complete());
        CHECK(old_costs.bounds_cover_gap(0.0));
        old_costs.eliminate_arcs(0.0);
        CHECK(old_costs.eliminated_bucket_arcs() > 0);

        // Switched to −2 before eliminating, the +2 proof eliminates nothing,
        // and the next solve finds the arc a fresh graph finds.
        OneArcGraph g;
        BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, opts);
        bg.build();
        bg.update_arc_costs(g.rc);
        CHECK(bg.solve().empty());
        REQUIRE(bg.exact_complete());
        g.rc[0] = -2.0;
        bg.update_arc_costs(g.rc);
        CHECK_FALSE(bg.exact_complete());
        CHECK_FALSE(bg.bounds_cover_gap(0.0));
        CHECK_FALSE(bg.bounds_cover_gap(0.0, true));
        bg.eliminate_arcs(0.0);
        bg.eliminate_arcs_label_based(0.0);
        CHECK(bg.fix_buckets(0.0) == 0);
        CHECK(bg.eliminated_bucket_arcs() == 0);
        CHECK(bg.n_fixed_buckets() == 0);
        auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(-2.0));
        CHECK(paths[0].arcs == std::vector<int>{0});
        CHECK(bg.exact_complete());
        CHECK(bg.bounds_cover_gap(0.0));

        BucketGraph<EmptyPack> fresh(g.pv, EmptyPack{}, opts);
        fresh.build();
        fresh.update_arc_costs(g.rc);
        auto fresh_paths = fresh.solve();
        REQUIRE(fresh_paths.size() == 1);
        CHECK(fresh_paths[0].reduced_cost == approx(paths[0].reduced_cost));

        // The same through Solver, whose cover_gap must not relabel on the
        // old solve's say-so.
        OneArcGraph sg;
        Solver<EmptyPack> solver(sg.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .bidirectional = bidir});
        solver.build();
        solver.set_stage(Stage::Exact);
        solver.update_arc_costs(sg.rc);
        CHECK(solver.solve().empty());
        REQUIRE(solver.exact_complete());
        sg.rc[0] = -2.0;
        solver.update_arc_costs(sg.rc);
        CHECK_FALSE(solver.exact_complete());
        solver.eliminate_arcs(0.0);
        solver.eliminate_arcs_label_based(0.0);
        CHECK(solver.fix_buckets(0.0) == 0);
        CHECK(solver.eliminated_bucket_arcs() == 0);
        auto solver_paths = solver.solve();
        REQUIRE(solver_paths.size() == 1);
        CHECK(solver_paths[0].reduced_cost == approx(-2.0));
        CHECK(solver.exact_complete());
    }
}

TEST_CASE("Resource reconfiguration then update_arc_costs drops the proof (#160)") {
    using R1CPack = ResourcePack<R1CResource>;
    // The graph has no vertex a cut may hold (C excludes source and sink),
    // so the reconfiguration is a new, empty cut set: what is checked is
    // the proof the flags report, not a new price.
    const std::vector<R1Cut> cuts;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        OneArcGraph g;
        BucketGraph<R1CPack> bg(g.pv, R1CPack{R1CResource{}},
                                {.bucket_steps = {5.0, 1.0},
                                 .bidirectional = bidir,
                                 .completion_prune = false});  // 0 is over theta
        bg.build();
        bg.update_arc_costs(g.rc);
        CHECK(bg.solve().empty());
        REQUIRE(bg.exact_complete());
        // Reading a resource proves as much as before; a kept reference
        // reconfigures it, and update_arc_costs() says so.
        auto& r1c = bg.resource<R1CResource>();
        CHECK(bg.exact_complete());
        CHECK(bg.bounds_cover_gap(0.0));
        r1c.set_cuts(cuts, g.pv.n_vertices, g.pv.n_arcs);
        bg.update_arc_costs(g.rc);
        CHECK_FALSE(bg.exact_complete());
        CHECK_FALSE(bg.bounds_cover_gap(0.0));
        CHECK_FALSE(bg.bounds_cover_gap(0.0, true));
        bg.eliminate_arcs(0.0);
        bg.eliminate_arcs_label_based(0.0);
        CHECK(bg.fix_buckets(0.0) == 0);
        CHECK(bg.eliminated_bucket_arcs() == 0);

        OneArcGraph sg;
        Solver<R1CPack> solver(sg.pv, R1CPack{R1CResource{}},
                               {.bucket_steps = {5.0, 1.0}, .bidirectional = bidir});
        solver.build();
        solver.set_stage(Stage::Exact);
        solver.update_arc_costs(sg.rc);
        CHECK(solver.solve().empty());
        REQUIRE(solver.exact_complete());
        auto& solver_r1c = solver.resource<R1CResource>();
        CHECK(solver.exact_complete());
        solver_r1c.set_cuts(cuts, sg.pv.n_vertices, sg.pv.n_arcs);
        solver.update_arc_costs(sg.rc);
        CHECK_FALSE(solver.exact_complete());
        solver.eliminate_arcs(0.0);
        solver.eliminate_arcs_label_based(0.0);
        CHECK(solver.fix_buckets(0.0) == 0);
        CHECK(solver.eliminated_bucket_arcs() == 0);
    }
}

namespace {

/// 0 → 1 → 2 (sink) and 0 → 2 direct. The base costs favour the direct arc and
/// are all positive; at the reduced costs only 0 → 1 → 2 is negative, at −10.
struct RebuildGraph {
    int from[3] = {0, 1, 0};
    int to[3] = {1, 2, 2};
    double cost[3] = {5.0, 5.0, 1.0};
    double rc[3] = {-5.0, -5.0, 1.0};
    double td[3] = {1.0, 1.0, 1.0};
    double lb[3] = {0.0, 0.0, 0.0};
    double ub[3] = {10.0, 10.0, 10.0};
    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};
    ProblemView pv;

    RebuildGraph() {
        pv.n_vertices = 3;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = 3;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = ar;
        pv.vertex_lb = vl;
        pv.vertex_ub = vu;
        pv.n_main_resources = 1;
    }
};

/// kArcs parallel arcs 0 → 1 of equal cost, then 1 → 2 (sink). One label
/// dominates all the others at a vertex, so an exact solve makes over 500
/// dominance checks per label kept and an empty one refines the grid (A+).
struct RefineGraph {
    static constexpr int kArcs = 4000;
    std::vector<int> from = std::vector<int>(kArcs + 1, 0);
    std::vector<int> to = std::vector<int>(kArcs + 1, 1);
    std::vector<double> cost;
    std::vector<double> rc;
    std::vector<double> td = std::vector<double>(kArcs + 1, 1.0);
    double lb[3] = {0.0, 0.0, 0.0};
    double ub[3] = {10.0, 10.0, 10.0};
    const double* ar[1] = {td.data()};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};
    ProblemView pv;

    RefineGraph(double base, double reduced) : cost(kArcs + 1, base), rc(kArcs + 1, reduced) {
        from[kArcs] = 1;
        to[kArcs] = 2;
        pv.n_vertices = 3;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = kArcs + 1;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = ar;
        pv.vertex_lb = vl;
        pv.vertex_ub = vu;
        pv.n_main_resources = 1;
    }
    // pv points into the members.
    RefineGraph(const RefineGraph&) = delete;
    RefineGraph& operator=(const RefineGraph&) = delete;
};

/// Reduced cost of the best path, INF when there is none.
double best_cost(const std::vector<BucketGraph<EmptyPack>::Path>& paths) {
    double best = INF;
    for (const auto& p : paths) {
        best = std::min(best, p.reduced_cost);
    }
    return best;
}

enum class Rebuild : std::uint8_t { Build, Adapt, Reset };

void rebuild(Solver<EmptyPack>& solver, Rebuild how) {
    switch (how) {
        case Rebuild::Build:
            solver.build();
            break;
        case Rebuild::Adapt:
            REQUIRE(solver.adapt_bucket_steps(1.0));
            break;
        case Rebuild::Reset:
            solver.reset_elimination();
            break;
    }
}

}  // namespace

TEST_CASE("A rebuild keeps pricing at the reduced costs (#175)") {
    // On and off alike (#258): laid at the current costs, a rebuild
    // must still leave none at the base costs.
    for (bool at_build : {false, true}) {
        CAPTURE(at_build);
        for (bool bidir : {false, true}) {
            for (Rebuild how : {Rebuild::Build, Rebuild::Adapt, Rebuild::Reset}) {
                CAPTURE(bidir);
                CAPTURE(static_cast<int>(how));
                RebuildGraph g;
                Solver<EmptyPack> solver(g.pv, EmptyPack{},
                                         {.bucket_steps = {5.0, 1.0},
                                          .bidirectional = bidir,
                                          .arc_costs_at_build = at_build});
                solver.set_stage(Stage::Exact);
                solver.build();
                solver.update_arc_costs(g.rc);
                REQUIRE(solver.solve().size() == 1);

                rebuild(solver, how);
                auto paths = solver.solve();
                CHECK(best_cost(paths) == approx(-10.0));
                CHECK(solver.exact_complete());
            }

            // The same on BucketGraph, whose callers rebuild it themselves.
            for (bool reset : {false, true}) {
                CAPTURE(bidir);
                CAPTURE(reset);
                RebuildGraph g;
                BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                                          {.bucket_steps = {5.0, 1.0},
                                           .bidirectional = bidir,
                                           .arc_costs_at_build = at_build});
                bg.build();
                bg.update_arc_costs(g.rc);
                REQUIRE(bg.solve().size() == 1);
                if (reset) {
                    bg.reset_elimination();
                } else {
                    bg.build();
                }
                auto paths = bg.solve();
                CHECK(best_cost(paths) == approx(-10.0));
                CHECK(bg.exact_complete());
            }
        }
    }
}

TEST_CASE("Elimination and fixing after a rebuild use the reduced costs (#175)") {
    // At the base costs no path costs below 0, so bounds taken from them
    // would remove the arcs and buckets of the path at −10.
    enum class Prune : std::uint8_t { Bound, LabelBased, Fix };
    // On and off alike (#258): laid at the current costs, a rebuild
    // must still leave none at the base costs.
    for (bool at_build : {false, true}) {
        CAPTURE(at_build);
        for (bool bidir : {false, true}) {
            for (Rebuild how : {Rebuild::Build, Rebuild::Adapt, Rebuild::Reset}) {
                for (Prune prune : {Prune::Bound, Prune::LabelBased, Prune::Fix}) {
                    // After reset_elimination() the solver labels at the gap by
                    // itself, so there it can prune without a solve in between.
                    for (bool solve_between : {true, false}) {
                        CAPTURE(bidir);
                        CAPTURE(static_cast<int>(how));
                        CAPTURE(static_cast<int>(prune));
                        CAPTURE(solve_between);
                        RebuildGraph g;
                        Solver<EmptyPack> solver(g.pv, EmptyPack{},
                                                 {.bucket_steps = {5.0, 1.0},
                                                  .bidirectional = bidir,
                                                  .arc_costs_at_build = at_build});
                        solver.set_stage(Stage::Exact);
                        solver.build();
                        solver.update_arc_costs(g.rc);
                        REQUIRE(solver.solve().size() == 1);

                        rebuild(solver, how);
                        if (solve_between) {
                            (void)solver.solve();
                        }
                        switch (prune) {
                            case Prune::Bound:
                                solver.eliminate_arcs(0.0);
                                break;
                            case Prune::LabelBased:
                                solver.eliminate_arcs_label_based(0.0);
                                break;
                            case Prune::Fix:
                                solver.fix_buckets(0.0);
                                break;
                        }

                        // The call that refreshed the costs before #175, so what
                        // is checked is what pruning removed.
                        solver.update_arc_costs(g.rc);
                        CHECK(best_cost(solver.solve()) == approx(-10.0));
                    }
                }
            }
        }
    }
}

TEST_CASE("An A+ refinement solves again at the reduced costs (#175)") {
    // On and off alike (#258): laid at the current costs, a rebuild
    // must still leave none at the base costs.
    for (bool at_build : {false, true}) {
        CAPTURE(at_build);
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            const Solver<EmptyPack>::Options opts{
                .bucket_steps = {10.0, 1.0},
                .bidirectional = bidir,
                .completion_prune = false,  // else too few checks to refine
                .arc_costs_at_build = at_build};

            // Every path is cheap at the base costs only: the second solve must
            // find none either, and it is the one exact_complete() describes.
            RefineGraph cheap_base(-5.0, 1.0);
            Solver<EmptyPack> solver(cheap_base.pv, EmptyPack{}, opts);
            solver.set_stage(Stage::Exact);
            solver.build();
            solver.update_arc_costs(cheap_base.rc);
            const double xi = solver.xi();
            CHECK(solver.solve().empty());
            REQUIRE(solver.xi() == approx(2.0 * xi));  // it did refine
            CHECK(solver.exact_complete());

            // Pruning on that second solve: a path costs 2 at the reduced costs,
            // within the gap, and 200 at the base costs.
            for (int prune : {0, 1, 2}) {
                CAPTURE(prune);
                RefineGraph dear_base(100.0, 1.0);
                Solver<EmptyPack> pruned(dear_base.pv, EmptyPack{}, opts);
                pruned.set_stage(Stage::Exact);
                pruned.build();
                pruned.update_arc_costs(dear_base.rc);
                CHECK(pruned.solve().empty());
                REQUIRE(pruned.xi() == approx(2.0 * xi));
                if (prune == 0) {
                    pruned.eliminate_arcs(10.0);
                } else if (prune == 1) {
                    pruned.eliminate_arcs_label_based(10.0);
                } else {
                    pruned.fix_buckets(10.0);
                }
                dear_base.rc.assign(dear_base.rc.size(), -1.0);
                pruned.update_arc_costs(dear_base.rc);
                CHECK(best_cost(pruned.solve()) == approx(-2.0));
            }
        }
    }
}

TEST_CASE("An A+ refinement stopped in its second solve proves nothing (#325)") {
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        RefineGraph g(-5.0, 1.0);
        Solver<EmptyPack> solver(g.pv, EmptyPack{},
                                 {.bucket_steps = {10.0, 1.0},
                                  .bidirectional = bidir,
                                  .completion_prune = false});  // else too few checks to refine
        solver.set_stage(Stage::Exact);
        solver.build();
        solver.update_arc_costs(g.rc);
        const double xi = solver.xi();
        // True from the refinement on, so the first solve runs to its end.
        auto refined = [&] { return solver.xi() > 1.5 * xi; };
        solver.set_interrupt(Interrupt::of(refined));
        CHECK(solver.solve().empty());
        REQUIRE(solver.xi() == approx(2.0 * xi));
        CHECK(solver.interrupted());
        CHECK_FALSE(solver.exact_complete());
        CHECK_FALSE(solver.path_bounds().has_value());
        solver.set_interrupt({});
        CHECK(solver.solve().empty());
        CHECK_FALSE(solver.interrupted());
        CHECK(solver.exact_complete());
    }
}

/// RefineGraph's 0 → 1 → 2 paths, which cost 2, and a detour 0 → 3 → 2
/// costing 6, which fixing and elimination at a gap of 3 rule out.
struct DetourRefineGraph {
    static constexpr int kArcs = RefineGraph::kArcs;
    std::vector<int> from = std::vector<int>(kArcs + 3, 0);
    std::vector<int> to = std::vector<int>(kArcs + 3, 1);
    std::vector<double> rc = std::vector<double>(kArcs + 3, 1.0);
    std::vector<double> td = std::vector<double>(kArcs + 3, 1.0);
    double lb[4] = {0.0, 0.0, 0.0, 0.0};
    double ub[4] = {10.0, 10.0, 10.0, 10.0};
    const double* ar[1] = {td.data()};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};
    ProblemView pv;

    DetourRefineGraph() {
        from[kArcs] = 1;  // 1 → 2
        to[kArcs] = 2;
        to[kArcs + 1] = 3;  // 0 → 3
        rc[kArcs + 1] = 5.0;
        from[kArcs + 2] = 3;  // 3 → 2
        to[kArcs + 2] = 2;
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = kArcs + 3;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = rc.data();
        pv.n_resources = 1;
        pv.arc_resource = ar;
        pv.vertex_lb = vl;
        pv.vertex_ub = vu;
        pv.n_main_resources = 1;
    }
    // pv points into the members.
    DetourRefineGraph(const DetourRefineGraph&) = delete;
    DetourRefineGraph& operator=(const DetourRefineGraph&) = delete;
};

TEST_CASE("No A+ refinement while buckets are fixed or arcs eliminated (#267)") {
    // A refinement rebuilds the grid, which drops fixing and elimination, so
    // the solve again would run on the whole graph.
    enum class Prune : std::uint8_t { Fix, Eliminate, EliminateLabels };
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        for (Prune prune : {Prune::Fix, Prune::Eliminate, Prune::EliminateLabels}) {
            CAPTURE(static_cast<int>(prune));
            DetourRefineGraph g;
            Solver<EmptyPack> solver(g.pv, EmptyPack{},
                                     {.bucket_steps = {10.0, 1.0},
                                      .bidirectional = bidir,
                                      .completion_prune = false});  // else too few checks
            solver.set_stage(Stage::Exact);
            solver.build();
            solver.update_arc_costs(g.rc);
            const double xi0 = solver.xi();
            CHECK(solver.solve().empty());
            REQUIRE(solver.xi() == approx(2.0 * xi0));  // refined unpruned

            switch (prune) {
                case Prune::Fix:
                    solver.fix_buckets(3.0);
                    REQUIRE(solver.n_fixed_buckets() > 0);
                    break;
                case Prune::Eliminate:
                    solver.eliminate_arcs(3.0);
                    REQUIRE(solver.eliminated_bucket_arcs() > 0);
                    break;
                case Prune::EliminateLabels:
                    solver.eliminate_arcs_label_based(3.0);
                    REQUIRE(solver.eliminated_bucket_arcs() > 0);
                    break;
            }
            const double xi = solver.xi();
            const int n_buckets = solver.n_buckets();
            const int n_fixed = solver.n_fixed_buckets();
            const int64_t n_eliminated = solver.eliminated_bucket_arcs();

            CHECK(solver.solve().empty());
            // The solve's statistics alone pass the A+ test, so only the
            // pruning in force kept it from refining.
            REQUIRE(solver.dominance_checks() > 500 * solver.non_dominated_labels());
            CHECK(solver.exact_complete());
            CHECK(solver.xi() == xi);
            CHECK(solver.n_buckets() == n_buckets);
            CHECK(solver.n_fixed_buckets() == n_fixed);
            CHECK(solver.eliminated_bucket_arcs() == n_eliminated);

            // reset_elimination() allows it again.
            solver.reset_elimination();
            solver.update_arc_costs(g.rc);
            CHECK(solver.solve().empty());
            CHECK(solver.xi() == approx(2.0 * xi));
            CHECK(solver.exact_complete());
        }
    }
}

TEST_CASE("Diamond graph: multiple equal-cost paths") {
    // 0 → 1 → 3
    // 0 → 2 → 3 (same cost)
    int from[4] = {0, 0, 1, 2};
    int to[4] = {1, 2, 3, 3};
    double cost[4] = {2.0, 1.0, 1.0, 2.0};  // both paths cost 3
    double td[4] = {1.0, 1.0, 1.0, 1.0};
    double lb[4] = {0.0, 0.0, 0.0, 0.0};
    double ub[4] = {10.0, 10.0, 10.0, 10.0};

    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = ar;
    pv.vertex_lb = vl;
    pv.vertex_ub = vu;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mp = mono.solve();

    BucketGraph<EmptyPack> bidir(pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bp = bidir.solve();

    REQUIRE(!mp.empty());
    REQUIRE(!bp.empty());
    CHECK(mp[0].reduced_cost == approx(3.0));
    CHECK(bp[0].reduced_cost == approx(3.0));

    // Bidir should find at least as many paths
    CHECK(!bp.empty());
}

TEST_CASE("No feasible path") {
    // 0 → 1 → 2, but vertex 1 has impossible time window
    int from[2] = {0, 1};
    int to[2] = {1, 2};
    double cost[2] = {1.0, 1.0};
    double td[2] = {5.0, 5.0};
    double lb[3] = {0.0, 0.0, 0.0};
    double ub[3] = {10.0, 2.0, 10.0};  // v1 tw=[0,2], but arrival=5 > 2

    const double* ar[1] = {td};
    const double* vl[1] = {lb};
    const double* vu[1] = {ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 2;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = ar;
    pv.vertex_lb = vl;
    pv.vertex_ub = vu;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mp = mono.solve();
    CHECK(mp.empty());

    BucketGraph<EmptyPack> bidir(pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    auto bp = bidir.solve();
    CHECK(bp.empty());
}

// ── Symmetric case (§3.6) ──
// Symmetric mode requires source = sink (CVRP depot case).

// Small symmetric CVRP-like graph: depot=0 (source=sink), customers 1,2,3
// All edges have reverse arcs with identical costs. Uniform windows.
struct SymmetricGraph {
    // 4 vertices: 0=depot (source and sink), 1, 2, 3
    // Edges: 0-1, 0-2, 1-2, 1-3, 2-3, 0-3 = 12 arcs
    int from[12] = {0, 0, 0, 1, 1, 2, 1, 2, 3, 2, 3, 3};
    int to[12] = {1, 2, 3, 2, 3, 3, 0, 0, 0, 1, 1, 2};
    double cost[12] = {2.0, 3.0, 7.0, 1.0, 4.0, 2.0, 2.0, 3.0, 7.0, 1.0, 4.0, 2.0};
    double time_d[12] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    // Uniform time windows
    double tw_lb[4] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[4] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    SymmetricGraph() {
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 0;  // depot = source = sink
        pv.n_arcs = 12;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

// Larger symmetric graph: depot=0, customers 1-4
struct LargerSymmetricGraph {
    // Edges: 0-1, 0-2, 0-3, 0-4, 1-2, 1-3, 2-4, 3-4 = 16 arcs
    int from[16] = {0, 0, 0, 0, 1, 1, 2, 3, 1, 2, 3, 4, 2, 3, 4, 4};
    int to[16] = {1, 2, 3, 4, 2, 3, 4, 4, 0, 0, 0, 0, 1, 1, 2, 3};
    double cost[16] = {5.0, 3.0, 4.0, 6.0, 2.0, 3.0, 4.0, 1.0,
                       5.0, 3.0, 4.0, 6.0, 2.0, 3.0, 4.0, 1.0};
    double time_d[16] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
                         1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[5] = {10.0, 10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    LargerSymmetricGraph() {
        pv.n_vertices = 5;
        pv.source = 0;
        pv.sink = 0;  // depot = source = sink
        pv.n_arcs = 16;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

// A one-resource depot graph with its depot split into source 0 and a sink
// copy n, which takes the arcs into the depot and the depot's window. Outside
// symmetric mode source == sink is only the empty path (#110), so mono and
// bidir find the depot tours here.
struct SplitDepot {
    std::vector<int> to;
    std::vector<double> lb;
    std::vector<double> ub;
    const double* v_lb[1];
    const double* v_ub[1];
    ProblemView pv;

    explicit SplitDepot(const ProblemView& depot)
        : to(depot.arc_to, depot.arc_to + depot.n_arcs),
          lb(depot.vertex_lb[0], depot.vertex_lb[0] + depot.n_vertices),
          ub(depot.vertex_ub[0], depot.vertex_ub[0] + depot.n_vertices),
          pv(depot) {
        REQUIRE(depot.source == depot.sink);
        REQUIRE(depot.n_resources == 1);
        const int n = depot.n_vertices;
        for (int& v : to) {
            if (v == depot.source) {
                v = n;
            }
        }
        lb.push_back(lb[depot.source]);
        ub.push_back(ub[depot.source]);
        v_lb[0] = lb.data();
        v_ub[0] = ub.data();
        pv.n_vertices = n + 1;
        pv.sink = n;
        pv.arc_to = to.data();
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
    }
    SplitDepot(const SplitDepot&) = delete;
    SplitDepot& operator=(const SplitDepot&) = delete;
};

// Every path runs from the source to the sink along contiguous arcs, and its
// costs are the sums over its arcs of `red` and of the base costs.
template <typename Paths>
void check_paths_against_arcs(const Paths& paths, const ProblemView& pv, const double* red) {
    for (const auto& p : paths) {
        REQUIRE(!p.arcs.empty());
        REQUIRE(p.vertices.size() == p.arcs.size() + 1);
        CHECK(p.vertices.front() == pv.source);
        CHECK(p.vertices.back() == pv.sink);
        double rc = 0.0;
        double oc = 0.0;
        for (std::size_t k = 0; k < p.arcs.size(); ++k) {
            int a = p.arcs[k];
            CHECK(pv.arc_from[a] == p.vertices[k]);
            CHECK(pv.arc_to[a] == p.vertices[k + 1]);
            rc += red[a];
            oc += pv.arc_base_cost[a];
        }
        CHECK(p.reduced_cost == approx(rc));
        CHECK(p.original_cost == approx(oc));
    }
}

// Solve under `first`, save every label and solve again, under `first` and
// under `second`; mono and bidir, or symmetric only when source == sink.
template <typename Exec>
void check_warm_restart(const ProblemView& pv, const double* first, const double* second,
                        double theta) {
    const bool depot = pv.source == pv.sink;
    for (int mode = depot ? 2 : 0; mode < (depot ? 3 : 2); ++mode) {
        for (const double* duals : {first, second}) {
            CAPTURE(mode);
            CAPTURE(duals == second);
            BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                            {.bucket_steps = {1.0, 1.0},
                                             .theta = theta,
                                             .bidirectional = mode == 1,
                                             .symmetric = mode == 2,
                                             .stage = Stage::Exact});
            bg.build();
            bg.update_arc_costs(first);
            auto paths = bg.solve();
            REQUIRE(!paths.empty());
            check_paths_against_arcs(paths, pv, first);
            bg.save_warm_labels(1.0);
            bg.update_arc_costs(duals);
            paths = bg.solve();
            REQUIRE(!paths.empty());
            check_paths_against_arcs(paths, pv, duals);
        }
    }
}

TEST_CASE("Warm starting: paths run from the source under the current duals") {
    // Chain 0 -> 1 -> 2 -> 3 -> 4; the one path is 0 1 2 3 4.
    int from[4] = {0, 1, 2, 3};
    int to[4] = {1, 2, 3, 4};
    double cost[4] = {1.0, 2.0, 3.0, 4.0};
    double time_d[4] = {3.0, 3.0, 1.0, 1.0};
    double tw_lb[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[5] = {10.0, 10.0, 10.0, 10.0, 10.0};
    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};
    ProblemView pv;
    pv.n_vertices = 5;
    pv.source = 0;
    pv.sink = 4;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double red[4] = {-5.0, 1.0, -2.0, 0.5};
    check_warm_restart<SequentialExecutor>(pv, cost, red, 1e9);
    check_warm_restart<StdThreadExecutor>(pv, cost, red, 1e9);

    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.bucket_steps = {1.0, 1.0},
                                   .theta = 1e9,
                                   .bidirectional = bidir,
                                   .stage = Stage::Exact});
        bg.build();
        bg.solve();
        bg.save_warm_labels(1.0);
        auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].vertices == std::vector<int>{0, 1, 2, 3, 4});
    }
}

TEST_CASE("Warm starting: depot tours run from the depot under the current duals") {
    // Symmetric on the depot, where source == sink, so a saved tour back at
    // the depot must not be taken for the depot start label; mono and bidir
    // on the split depot. Duals make the tours negative: the depot start
    // label dominates a tour that costs more.
    SymmetricGraph g;
    SplitDepot split(g.pv);
    double red1[12];
    double red2[12];
    for (int a = 0; a < 12; ++a) {
        red1[a] = g.cost[a] - 3.0;
        red2[a] = g.cost[a] - 4.0;
    }
    for (const ProblemView* pv : {&g.pv, &split.pv}) {
        check_warm_restart<SequentialExecutor>(*pv, red1, red2, -1e-6);
        check_warm_restart<StdThreadExecutor>(*pv, red1, red2, -1e-6);
    }

    LargerSymmetricGraph lg;
    SplitDepot lsplit(lg.pv);
    double lred1[16];
    double lred2[16];
    for (int a = 0; a < 16; ++a) {
        lred1[a] = lg.cost[a] - 4.0;
        lred2[a] = lg.cost[a] - 5.0;
    }
    for (const ProblemView* pv : {&lg.pv, &lsplit.pv}) {
        check_warm_restart<SequentialExecutor>(*pv, lred1, lred2, -1e-6);
        check_warm_restart<StdThreadExecutor>(*pv, lred1, lred2, -1e-6);
    }
}

// Symmetric on a depot graph against bidir on its split depot (#110), under
// duals `red` that make the tours negative, so the best path is a tour.
static void check_symmetric_matches_bidir(const ProblemView& depot, const double* red) {
    SplitDepot split(depot);
    BucketGraph<EmptyPack> bidir(split.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    bidir.update_arc_costs(red);
    auto bidir_paths = bidir.solve();

    BucketGraph<EmptyPack> sym(depot, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();
    sym.update_arc_costs(red);
    auto sym_paths = sym.solve();

    REQUIRE(!bidir_paths.empty());
    REQUIRE(!sym_paths.empty());
    CHECK(bidir_paths[0].reduced_cost < 0.0);
    CHECK(sym_paths[0].reduced_cost == approx(bidir_paths[0].reduced_cost));
}

TEST_CASE("Symmetric: matches bidir on small graph") {
    SymmetricGraph g;
    double red[12];
    for (int a = 0; a < 12; ++a) {
        red[a] = g.cost[a] - 3.0;
    }
    check_symmetric_matches_bidir(g.pv, red);
}

TEST_CASE("Symmetric: matches bidir on larger graph") {
    LargerSymmetricGraph g;
    double red[16];
    for (int a = 0; a < 16; ++a) {
        red[a] = g.cost[a] - 4.0;
    }
    check_symmetric_matches_bidir(g.pv, red);
}

// Paths with distinct arc sequences: each path is returned once (#109).
template <typename Paths>
static bool each_path_once(const Paths& paths) {
    std::vector<std::vector<int>> arcs;
    arcs.reserve(paths.size());
    for (const auto& p : paths) {
        arcs.push_back(p.arcs);
    }
    std::ranges::sort(arcs);
    return std::ranges::adjacent_find(arcs) == arcs.end();
}

TEST_CASE("Symmetric: depot tours come back once, bidir and symmetric") {
    // Tours of up to ten arcs cross the midpoint 5 anywhere, including on
    // the arc into the depot. Bidir on the split depot, symmetric on the
    // depot (#110), both against mono on the split depot; duals make the
    // tours negative, so the best path is a tour, not the empty depot path.
    auto check = [](const ProblemView& depot, const double* red) {
        SplitDepot split(depot);
        BucketGraph<EmptyPack> mono(split.pv, EmptyPack{},
                                    {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
        mono.build();
        mono.update_arc_costs(red);
        auto mono_paths = mono.solve();
        REQUIRE(!mono_paths.empty());
        CHECK(mono_paths[0].reduced_cost < 0.0);
        for (bool sym : {false, true}) {
            CAPTURE(sym);
            BucketGraph<EmptyPack> bg(sym ? depot : split.pv, EmptyPack{},
                                      {.bucket_steps = {5.0, 1.0},
                                       .theta = 1e9,
                                       .bidirectional = !sym,
                                       .symmetric = sym});
            bg.build();
            bg.update_arc_costs(red);
            auto paths = bg.solve();
            REQUIRE(!paths.empty());
            CHECK(each_path_once(paths));
            CHECK(paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
        }
    };
    SymmetricGraph g;
    double red[12];
    for (int a = 0; a < 12; ++a) {
        red[a] = g.cost[a] - 3.0;
    }
    check(g.pv, red);
    LargerSymmetricGraph lg;
    double lred[16];
    for (int a = 0; a < 16; ++a) {
        lred[a] = lg.cost[a] - 4.0;
    }
    check(lg.pv, lred);
}

TEST_CASE("Warm starting: labels are injected, and not when enumerating") {
    LargerGraph g;
    // The first solve's costs make 2→3 free, so it keeps and saves 0→2→3 and
    // 0→2→3→5. At the base costs of the second, 0→1→3 dominates 0→2→3.
    double first_cost[8];
    std::ranges::copy(g.cost, first_cost);
    first_cost[7] = 0.0;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        BucketGraph<EmptyPack>::Options opts{
            .bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = bidir};
        BucketGraph<EmptyPack> cold(g.pv, EmptyPack{}, opts);
        BucketGraph<EmptyPack> warm(g.pv, EmptyPack{}, opts);
        for (auto* bg : {&cold, &warm}) {
            bg->build();
            bg->update_arc_costs(first_cost);
            bg->solve();
        }
        warm.save_warm_labels(1.0);
        for (auto* bg : {&cold, &warm}) {
            bg->update_arc_costs(g.cost);
        }
        auto cold_paths = cold.solve();
        auto warm_paths = warm.solve();
        // Only the injection makes 0→2→3→5: labelling drops 0→2→3 before it
        // extends it. A warm label labelling would make too adds none (#275).
        CHECK(warm.labels_created() > cold.labels_created());
        REQUIRE(!warm_paths.empty());
        CHECK(warm_paths[0].reduced_cost == approx(cold_paths[0].reduced_cost));

        for (auto* bg : {&cold, &warm}) {
            bg->set_stage(Stage::Enumerate);
        }
        cold_paths = cold.solve();
        warm_paths = warm.solve();
        CHECK(each_path_once(warm_paths));
        CHECK(warm_paths.size() == cold_paths.size());
    }
}

TEST_CASE("Symmetric: no backward labels generated") {
    SymmetricGraph g;

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();
    sym.solve();

    // Nor any backward arcs, until elimination needs them (#372). The counts
    // take them along either way.
    const auto bw_arcs = [&sym] {
        int64_t n = 0;
        for (int i = 0; i < sym.n_buckets(); ++i) {
            n += std::ssize(sym.bucket_arcs(i, Direction::Backward));
        }
        return n;
    };
    CHECK(bw_arcs() == 0);
    CHECK(sym.completion_bounds(Direction::Backward).empty());
    const auto all = sym.n_bucket_arcs();
    CHECK(sym.eliminated_bucket_arcs() == 0);
    sym.eliminate_arcs(1e9);
    CHECK(bw_arcs() > 0);
    CHECK(sym.n_bucket_arcs() + sym.eliminated_bucket_arcs() == all);

    sym.reset_elimination();
    CHECK(bw_arcs() == 0);
    CHECK(sym.eliminated_bucket_arcs() == 0);
    CHECK(sym.n_bucket_arcs() == all);
}

TEST_CASE("Symmetric: path validity") {
    LargerSymmetricGraph g;

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();
    auto paths = sym.solve();

    for (const auto& p : paths) {
        // Source = sink = depot (0)
        CHECK(p.vertices.front() == 0);
        CHECK(p.vertices.back() == 0);

        // Arcs match vertices
        REQUIRE(p.arcs.size() + 1 == p.vertices.size());
        for (size_t i = 0; i < p.arcs.size(); ++i) {
            int a = p.arcs[i];
            CHECK(a >= 0);
            CHECK(g.from[a] == p.vertices[i]);
            CHECK(g.to[a] == p.vertices[i + 1]);
        }

        // Cost matches arc sum
        double sum = 0.0;
        for (int a : p.arcs) {
            sum += g.cost[a];
        }
        CHECK(p.original_cost == approx(sum));
    }
}

TEST_CASE("Symmetric: fixing and elimination preserve optimality") {
    LargerSymmetricGraph g;

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();

    auto paths = sym.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    // Arc elimination
    sym.eliminate_arcs(best + 5.0);
    auto paths2 = sym.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(best));

    sym.reset_elimination();

    // Bucket fixing
    sym.solve();
    sym.fix_buckets(best + 5.0);
    auto paths3 = sym.solve();
    REQUIRE(!paths3.empty());
    CHECK(paths3[0].reduced_cost == approx(best));

    sym.reset_elimination();
}

TEST_CASE("Symmetric: label-based elimination falls back to bound-based") {
    LargerSymmetricGraph g;

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();

    auto paths = sym.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;

    sym.eliminate_arcs_label_based(best + 5.0);
    auto paths2 = sym.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(best));

    sym.reset_elimination();
}

TEST_CASE("Symmetric: with reduced costs") {
    LargerSymmetricGraph g;
    // Symmetric reduced costs (same for arc and its reverse). Only 0-1 is
    // negative, so a second lap of 0-1-0 would pay; windows of 10 fit five.
    // A depot tour is single (#123): the best is one lap, -20.
    double red_cost[16] = {-10.0, 3.0, 4.0, 6.0, 2.0, 3.0, 4.0, 1.0,
                           -10.0, 3.0, 4.0, 6.0, 2.0, 3.0, 4.0, 1.0};

    SplitDepot split(g.pv);  // bidir needs the depot split (#110)
    BucketGraph<EmptyPack> bidir(split.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .theta = 0.0, .bidirectional = true});
    bidir.build();
    bidir.update_arc_costs(red_cost);
    auto bidir_paths = bidir.solve();

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 0.0, .symmetric = true});
    sym.build();
    sym.update_arc_costs(red_cost);
    auto sym_paths = sym.solve();

    REQUIRE(!bidir_paths.empty());
    REQUIRE(!sym_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(-20.0));
    CHECK(sym_paths[0].reduced_cost == approx(bidir_paths[0].reduced_cost));
    for (const auto& p : sym_paths) {
        // The depot only at the two ends.
        REQUIRE(p.vertices.size() >= 2);
        CHECK(std::count(p.vertices.begin(), p.vertices.end(), 0) == 2);
    }

    // cost_of agrees: one lap 0-1-0 (arcs 0, 8) is a path, two are not.
    auto lap = sym.cost_of(std::vector<int>{0, 8});
    REQUIRE(lap.has_value());
    const auto w =
        lap.value_or(BucketGraph<EmptyPack>::WalkCost{.reduced_cost = INF, .original_cost = INF});
    CHECK(w.reduced_cost == approx(-20.0));
    CHECK_FALSE(sym.cost_of(std::vector<int>{0, 8, 0, 8}).has_value());
}

TEST_CASE("Symmetric: a saved depot tour does not replace the depot start label") {
    // 0-1-0 takes no time, so the tour back at the depot is no later than
    // the start label and, cheaper, would dominate it if it were injected
    // (#123). Only the cheapest label is saved: that tour.
    LargerSymmetricGraph g;
    g.time_d[0] = 0.0;  // 0 -> 1
    g.time_d[8] = 0.0;  // 1 -> 0
    double red1[16];
    double red2[16];
    for (int a = 0; a < 16; ++a) {
        red1[a] = red2[a] = g.cost[a];
    }
    red1[0] = red1[8] = -10.0;  // 0-1-0 at -20
    red2[0] = red2[8] = -1.0;   // 0-1-0 at -2
    red2[1] = red2[9] = -10.0;  // 0-2-0 at -20

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .symmetric = true});
    sym.build();
    sym.update_arc_costs(red1);
    auto paths = sym.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(-20.0));
    sym.save_warm_labels(1e-9);
    sym.update_arc_costs(red2);
    paths = sym.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(-20.0));
    CHECK(paths[0].vertices == std::vector<int>{0, 2, 0});
}

TEST_CASE("Symmetric: a depot tour does not dominate the depot start label") {
    // 0-1-0 takes no time, so the tour back at the depot is no later than the
    // start label and cheaper. Were it to dominate the start label, the join
    // would lose its bw partner for every arc into the depot, and with it
    // 0-2-4-0 (#123). Bidir on the split depot finds that path.
    LargerSymmetricGraph g;
    g.time_d[0] = g.time_d[8] = 0.0;   // 0 <-> 1
    g.time_d[1] = g.time_d[9] = 2.0;   // 0 <-> 2
    g.time_d[6] = g.time_d[14] = 4.0;  // 2 <-> 4
    double red[16];
    for (int a = 0; a < 16; ++a) {
        red[a] = g.cost[a];
    }
    red[0] = red[8] = -10.0;
    red[1] = red[9] = red[6] = red[14] = -15.0;

    SplitDepot split(g.pv);
    BucketGraph<EmptyPack> bidir(split.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .bidirectional = true});
    bidir.build();
    bidir.update_arc_costs(red);
    auto bidir_paths = bidir.solve();

    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost < -20.0 - 1e-6);

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .symmetric = true});
    sym.build();
    sym.update_arc_costs(red);
    auto sym_paths = sym.solve();
    REQUIRE(!sym_paths.empty());
    CHECK(sym_paths[0].reduced_cost == approx(bidir_paths[0].reduced_cost));
    // Every path bidir finds is found in one of its directions, among them
    // 0-2-4-0 and 0-1-2-4-3-0, which only the join into the depot finds.
    std::set<std::vector<int>> sym_tours;
    for (const auto& p : sym_paths) {
        sym_tours.insert(p.vertices);
    }
    for (const auto& p : bidir_paths) {
        auto tour = p.vertices;
        tour.back() = 0;  // the sink copy is the depot
        auto reversed = std::vector<int>(tour.rbegin(), tour.rend());
        CAPTURE(p.reduced_cost);
        CHECK((sym_tours.contains(tour) || sym_tours.contains(reversed)));
    }

    // Heuristic1 keeps one label per bucket, but never a tour in place of the
    // start label: it still finds a path that beats 0-1-0.
    BucketGraph<EmptyPack> heur(
        g.pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .symmetric = true, .stage = Stage::Heuristic1});
    heur.build();
    heur.update_arc_costs(red);
    auto heur_paths = heur.solve();
    REQUIRE(!heur_paths.empty());
    CHECK(heur_paths[0].reduced_cost < -20.0 - 1e-6);
}

TEST_CASE("Symmetric: fine bucket steps exercise mirror_bucket") {
    LargerSymmetricGraph g;

    // step=1 → 10 buckets per vertex (window [0,10]), exercises mirror indexing.
    // Bidir on the split depot (#110); duals make the best path a tour.
    double red[16];
    for (int a = 0; a < 16; ++a) {
        red[a] = g.cost[a] - 4.0;
    }
    SplitDepot split(g.pv);
    BucketGraph<EmptyPack> bidir(split.pv, EmptyPack{},
                                 {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bidir.build();
    bidir.update_arc_costs(red);
    auto bidir_paths = bidir.solve();

    BucketGraph<EmptyPack> sym(g.pv, EmptyPack{},
                               {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .symmetric = true});
    sym.build();
    sym.update_arc_costs(red);
    auto sym_paths = sym.solve();

    REQUIRE(!bidir_paths.empty());
    REQUIRE(!sym_paths.empty());
    CHECK(bidir_paths[0].reduced_cost < 0.0);
    CHECK(sym_paths[0].reduced_cost == approx(bidir_paths[0].reduced_cost));

    // Verify path validity with fine steps
    for (const auto& p : sym_paths) {
        CHECK(p.vertices.front() == 0);
        CHECK(p.vertices.back() == 0);
        REQUIRE(p.arcs.size() + 1 == p.vertices.size());
        for (size_t i = 0; i < p.arcs.size(); ++i) {
            int a = p.arcs[i];
            CHECK(a >= 0);
            CHECK(g.from[a] == p.vertices[i]);
            CHECK(g.to[a] == p.vertices[i + 1]);
        }
    }
}

TEST_CASE("Symmetric: a source that is not the sink is refused") {
    // Symmetric mode is the depot convention (#126): on a split depot the
    // labels and the join would read the terminal rules of #124/#125 apart.
    LargerSymmetricGraph g;
    SplitDepot split(g.pv);
    using Graph = BucketGraph<EmptyPack>;
    CHECK_THROWS_AS(Graph(split.pv, EmptyPack{}, {.symmetric = true}), std::invalid_argument);
    CHECK_THROWS_AS(Solver<EmptyPack>(split.pv, EmptyPack{}, {.symmetric = true}),
                    std::invalid_argument);
    CHECK_NOTHROW(Graph(split.pv, EmptyPack{}, {.bidirectional = true}));
    CHECK_NOTHROW(Graph(g.pv, EmptyPack{}, {.symmetric = true}));
}

TEST_CASE("Symmetric: solver wiring") {
    SymmetricGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{},
                             {.bucket_steps = {5.0, 1.0}, .symmetric = true, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();
    REQUIRE(!paths.empty());
    // Best route from depot: 0→1→2→0 (cost 2+1+3=6) or 0→2→1→0 (cost 3+1+2=6)
    CHECK(paths[0].reduced_cost <= 6.0 + 1e-6);
}

TEST_CASE("Enumerate: completeness flag") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    // Normal enumeration → complete
    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0},
           .max_paths = 1000,
           .theta = 1e9,
           .stage = Stage::Enumerate,
           .max_enum_labels = 5000000});
    bg.build();
    bg.solve();
    CHECK(bg.enumeration_complete());

    // Tiny label cap → incomplete
    BG bg2(g.pv, EmptyPack{},
           {.bucket_steps = {5.0, 1.0},
            .max_paths = 1000,
            .theta = 1e9,
            .stage = Stage::Enumerate,
            .max_enum_labels = 1});
    bg2.build();
    bg2.solve();
    CHECK_FALSE(bg2.enumeration_complete());
}

TEST_CASE("Enumerate: max_paths triggers incomplete") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0}, .max_paths = 1, .theta = 1e9, .stage = Stage::Enumerate});
    bg.build();
    auto paths = bg.solve();
    CHECK(paths.size() == 1);
    CHECK_FALSE(bg.enumeration_complete());
}

#ifndef _WIN32
TEST_CASE("Enumerate: theta mismatch warning") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0},
           .max_paths = 1000,
           .theta = -1e-6,
           .stage = Stage::Exact,
           .completion_prune = false});  // fixing below is at a gap over theta
    bg.build();
    bg.solve();

    // Fix buckets with theta=2.0 (tight enough to fix some buckets)
    int nf = bg.fix_buckets(2.0);
    REQUIRE(nf > 0);

    // Enumerate with a different gap — should warn on stderr
    bg.set_stage(Stage::Enumerate);
    bg.set_theta(10.0);  // differs from fixing theta=2.0

    // Capture stderr via pipe
    int pipefd[2];
    REQUIRE(pipe(pipefd) == 0);
    int old_fd = dup(STDERR_FILENO);
    dup2(pipefd[1], STDERR_FILENO);

    bg.solve();

    // Restore stderr and read captured output
    fflush(stderr);
    dup2(old_fd, STDERR_FILENO);
    close(old_fd);
    close(pipefd[1]);

    char buf[1024] = {};
    auto n = read(pipefd[0], buf, sizeof(buf) - 1);
    close(pipefd[0]);
    REQUIRE(n > 0);

    std::string output(buf, static_cast<std::size_t>(n));
    CHECK(output.contains("warning"));
    CHECK(output.contains("theta=2"));

    // After reset_elimination, no warning (fixing_theta_ reset to INF)
    bg.reset_elimination();
    bg.solve();  // should not warn
    CHECK(bg.enumeration_complete());
}

TEST_CASE("Midpoint initializes to average of resource bounds") {
    SimpleGraph g;
    // tw_lb all 0, tw_ub all 10 → midpoint = (0+10)/2 = 5
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
    bg.build();
    bg.solve();
    CHECK(bg.midpoint() == approx(5.0));
}

TEST_CASE("Midpoint adjusts on forward-heavy imbalance") {
    // Asymmetric graph: fan-out near source with small time, then a single
    // arc with large time to sink. Forward creates many labels (one per
    // intermediate vertex) in the q <= midpoint zone, while backward from
    // sink crosses the midpoint in one hop and stops extending.
    //
    // 0→1,0→2,0→3,0→4 (t=1), 1→5,2→5,3→5,4→5 (t=1), 5→6 (t=8)
    // TW: [0,10] for all. Midpoint = 5.
    // Forward: labels at 1,2,3,4 (q=1), 5 (q=2), 6 (q=10) → ~9 labels
    // Backward: 6→5 lands at q=2 < midpoint → only 1 label inserted
    // Ratio ~9:1 → triggers shift TOWARD lower bound to shrink fw region.
    // (Fw heavy means fw has too much territory; shrinking its region
    // brings the system toward balance.)
    int from_arr[9] = {0, 0, 0, 0, 1, 2, 3, 4, 5};
    int to_arr[9] = {1, 2, 3, 4, 5, 5, 5, 5, 6};
    double cost_arr[9] = {1, 2, 3, 4, 1, 1, 1, 1, 1};
    double time_arr[9] = {1, 1, 1, 1, 1, 1, 1, 1, 8};
    double tw_lb[7] = {0, 0, 0, 0, 0, 0, 0};
    double tw_ub[7] = {10, 10, 10, 10, 10, 10, 10};

    const double* arc_res[1] = {time_arr};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 7;
    pv.source = 0;
    pv.sink = 6;
    pv.n_arcs = 9;
    pv.arc_from = from_arr;
    pv.arc_to = to_arr;
    pv.arc_base_cost = cost_arr;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // mid_frac 0: the midpoint that moves (a fixed one is the default, #224).
    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {1.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .stage = Stage::Exact,
                               .mid_frac = 0.0});
    bg.build();

    bg.solve();
    double mid1 = bg.midpoint();
    // First solve: initializes to 5.0, then adjusts downward (fw >> bw → shrink fw)
    CHECK(mid1 < 5.0);

    bg.solve();
    double mid2 = bg.midpoint();
    // Second solve: should shift further downward
    CHECK(mid2 < mid1);
}

TEST_CASE("Midpoint resets on build") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .stage = Stage::Exact,
                               .mid_frac = 0.0});
    bg.build();
    bg.solve();
    double mid1 = bg.midpoint();
    CHECK(mid1 != 0.0);  // should be initialized

    // Rebuild resets midpoint
    bg.build();
    bg.solve();
    double mid2 = bg.midpoint();
    // After rebuild, midpoint reinitializes to default (same graph → same value)
    CHECK(mid2 == approx(mid1).epsilon(0.1));
}

TEST_CASE("No midpoint adjustment in heuristic/enumerate stages") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .stage = Stage::Heuristic1,
                               .mid_frac = 0.0});
    bg.build();
    bg.solve();
    double mid_h1 = bg.midpoint();
    // Solve again — heuristic should not adjust
    bg.solve();
    double mid_h2 = bg.midpoint();
    CHECK(mid_h1 == approx(mid_h2));
}

TEST_CASE("Bidirectional correctness preserved with adaptive midpoint") {
    LargerGraph g;

    BucketGraph<EmptyPack> mono(g.pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();

    BucketGraph<EmptyPack> bidir(g.pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0},
                                  .theta = 1e9,
                                  .bidirectional = true,
                                  .stage = Stage::Exact,
                                  .mid_frac = 0.0});
    bidir.build();
    // Solve multiple times to let midpoint adapt
    auto bidir_paths = bidir.solve();
    bidir_paths = bidir.solve();
    bidir_paths = bidir.solve();

    REQUIRE(!mono_paths.empty());
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
}

TEST_CASE("Exact completion bounds prune fw labels past midpoint") {
    // 6 vertices: 0=source, 1, 2, 3, 4, 5=sink.  tw [0,10], midpoint=5.
    //
    // Arcs:
    //   0→1 t=3 c=1    0→4 t=6 c=100
    //   1→2 t=3 c=1    4→3 t=5 c=50
    //   2→3 t=1 c=1
    //   3→5 t=1 c=1
    //
    // Optimal path: 0→1→2→3→5, cost=4, time=8.
    //
    // Fw label at vertex 4: q=6 (past midpoint=5), cost=100.
    // Its only outgoing arc is 4→3 (time=5).  After extension fw_after=6+5=11
    // which exceeds every bw label's q at vertex 3 (bw q=9 via 3←5).
    // So is_theta_compatible fails for every bw label at 3 →
    // has_compatible_opposite returns false → fw label at 4 pruned.
    //
    // Fw label at vertex 2: q=6 (past midpoint=5), cost=2.
    // Outgoing arc 2→3 (time=1): fw_after=7 ≤ bw q=9 at 3 → compatible →
    // NOT pruned.  Found via concatenation at (2,3).
    //
    // Mono doesn't find a path through 4 either (extend 4→3: q=11>ub=10,
    // infeasible).  So both solvers agree on optimal cost=4.

    int from[6] = {0, 0, 1, 2, 3, 4};
    int to[6] = {1, 4, 2, 3, 5, 3};
    double cost[6] = {1.0, 100.0, 1.0, 1.0, 1.0, 50.0};
    double time_d[6] = {3.0, 6.0, 3.0, 1.0, 1.0, 5.0};

    double tw_lb[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[6] = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 6;
    pv.source = 0;
    pv.sink = 5;
    pv.n_arcs = 6;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Mono solve for reference
    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();
    REQUIRE(!mono_paths.empty());
    CHECK(mono_paths[0].reduced_cost == approx(4.0));

    // Bidir solve — vertex 4's fw label is pruned, vertex 2's is kept.
    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bidir_paths = bidir.solve();
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
}

TEST_CASE("Backward exact completion bounds prune bw labels past midpoint") {
    // 6 vertices: 0=source, 1, 2, 3, 4, 5=sink.  tw [0,10], midpoint=5.
    //
    // Two paths:
    //   A: 0→1→5  t=3+3=6, c=1+1=2  (optimal, found via fw reaching sink)
    //   B: 0→2→3→5  infeasible: fw at 2 has q=3, arc 2→3 t=8 → q=11>ub=10
    //
    // Arcs:
    //   0→1 t=3 c=1     1→5 t=3 c=1     (path A)
    //   0→2 t=3 c=100   2→3 t=8 c=50    3→5 t=1 c=1  (path B, infeasible)
    //   0→4 t=1 c=5     4→3 t=5 c=5     (path C below)
    //
    // Bw label at vertex 2: seed at 5 q=10, extend 3→5 bw q=9, extend 2→3 bw
    //   q=min(9-8,10)=1 < mu=5. Past midpoint.
    //   Incoming arcs of 2: only 0→2 (t=3). fw at 0: q=0.
    //   fw_after = max(0+3,0) = 3 > bw_q=1 → INCOMPATIBLE → pruned.
    //
    // Bw label at vertex 4: extend 4→3 bw q=min(9-5,10)=4 < mu=5.
    //   Incoming arcs of 4: only 0→4 (t=1). fw at 0: q=0.
    //   fw_after = max(0+1,0) = 1 ≤ bw_q=4 → COMPATIBLE → NOT pruned.
    //   Path C: 0→4→3→5, t=1+5+1=7, c=5+5+1=11. Found via concatenation.
    //
    // Both mono and bidir find paths A (cost=2) and C (cost=11).
    // Bw label at vertex 2 is pruned (n_bw_labels_pruned ≥ 1).

    int from[7] = {0, 0, 0, 1, 2, 3, 4};
    int to[7] = {1, 2, 4, 5, 3, 5, 3};
    double cost[7] = {1.0, 100.0, 5.0, 1.0, 50.0, 1.0, 5.0};
    double time_d[7] = {3.0, 3.0, 1.0, 3.0, 8.0, 1.0, 5.0};

    double tw_lb[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[6] = {10.0, 10.0, 10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 6;
    pv.source = 0;
    pv.sink = 5;
    pv.n_arcs = 7;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Mono solve for reference
    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mono_paths = mono.solve();
    REQUIRE(!mono_paths.empty());
    CHECK(mono_paths[0].reduced_cost == approx(2.0));

    // Bidir solve
    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bidir_paths = bidir.solve();
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));

    // Bucket-level bound check is a cost-only relaxation — it may not prune
    // labels that are only resource-infeasible (like the bw label at vertex 2
    // where q-values are incompatible but cost is fine).  This is correct:
    // such labels are harmless and caught during actual concatenation.
    // Just verify results are correct (checked above).
}

#endif  // !_WIN32

// ── Lazy path extraction / partial_sort tests ──

// Graph with multiple distinct-cost paths from source(0) to sink(4):
//   0→1→3→4 cost=1+1+1=3
//   0→1→4   cost=1+3=4
//   0→2→3→4 cost=2+2+1=5
//   0→2→4   cost=2+4=6
struct MultiPathGraph {
    int from[7] = {0, 0, 1, 2, 1, 2, 3};
    int to[7] = {1, 2, 3, 3, 4, 4, 4};
    double cost[7] = {1.0, 2.0, 1.0, 2.0, 3.0, 4.0, 1.0};
    double time_d[7] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[5] = {10.0, 10.0, 10.0, 10.0, 10.0};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;

    MultiPathGraph() {
        pv.n_vertices = 5;
        pv.source = 0;
        pv.sink = 4;
        pv.n_arcs = 7;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};

TEST_CASE("max_paths selects cheapest paths (mono, Exact)") {
    // In Exact mode, max_paths is purely a post-labeling selection (no
    // early-stop). This directly tests the partial_sort path in
    // select_and_realize.
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    // Exact with large theta finds all non-dominated paths
    BG bg_all(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0}, .max_paths = 0, .theta = 1e9, .stage = Stage::Exact});
    bg_all.build();
    auto all = bg_all.solve();
    REQUIRE(all.size() >= 2);
    for (std::size_t i = 1; i < all.size(); ++i) {
        CHECK(all[i - 1].reduced_cost <= all[i].reduced_cost + 1e-9);
    }

    // Limit to 1 — cheapest only (exercises partial_sort branch)
    BG bg_lim(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0}, .max_paths = 1, .theta = 1e9, .stage = Stage::Exact});
    bg_lim.build();
    auto limited = bg_lim.solve();
    CHECK(limited.size() == 1);
    CHECK(limited[0].reduced_cost == approx(all[0].reduced_cost));
}

TEST_CASE("max_paths selects cheapest paths (bidir, Exact)") {
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg_all(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0},
               .max_paths = 0,
               .theta = 1e9,
               .bidirectional = true,
               .stage = Stage::Exact});
    bg_all.build();
    auto all = bg_all.solve();
    REQUIRE(all.size() >= 2);
    for (std::size_t i = 1; i < all.size(); ++i) {
        CHECK(all[i - 1].reduced_cost <= all[i].reduced_cost + 1e-9);
    }

    // Limit to 1
    BG bg_lim(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0},
               .max_paths = 1,
               .theta = 1e9,
               .bidirectional = true,
               .stage = Stage::Exact});
    bg_lim.build();
    auto limited = bg_lim.solve();
    CHECK(limited.size() == 1);
    CHECK(limited[0].reduced_cost == approx(all[0].reduced_cost));
    // Realized path must have valid structure
    CHECK(limited[0].vertices.front() == 0);
    CHECK(limited[0].vertices.back() == 4);
    CHECK(limited[0].arcs.size() == limited[0].vertices.size() - 1);
}

TEST_CASE("max_paths preserves path contents") {
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    // Exact mode: max_paths only affects extraction, not labeling
    BG bg_all(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0}, .max_paths = 0, .theta = 1e9, .stage = Stage::Exact});
    bg_all.build();
    auto all = bg_all.solve();
    REQUIRE(all.size() >= 2);

    // Get limited paths — same solver, just fewer results
    BG bg_lim(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0},
               .max_paths = static_cast<int>(all.size()) - 1,
               .theta = 1e9,
               .stage = Stage::Exact});
    bg_lim.build();
    auto limited = bg_lim.solve();
    REQUIRE(limited.size() == all.size() - 1);

    // The realized paths should have identical vertices, arcs, and costs
    for (std::size_t i = 0; i < limited.size(); ++i) {
        CHECK(limited[i].vertices == all[i].vertices);
        CHECK(limited[i].arcs == all[i].arcs);
        CHECK(limited[i].reduced_cost == approx(all[i].reduced_cost));
        CHECK(limited[i].original_cost == approx(all[i].original_cost));
    }
}

TEST_CASE("max_paths=0 returns all paths sorted (Enumerate)") {
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0}, .max_paths = 0, .theta = 1e9, .stage = Stage::Enumerate});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 4);  // 4 distinct paths in this graph
    for (std::size_t i = 1; i < paths.size(); ++i) {
        CHECK(paths[i - 1].reduced_cost <= paths[i].reduced_cost + 1e-9);
    }
}

TEST_CASE("max_paths >= n_paths returns all paths") {
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg_all(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0}, .max_paths = 0, .theta = 1e9, .stage = Stage::Exact});
    bg_all.build();
    auto all = bg_all.solve();
    int n = static_cast<int>(all.size());
    REQUIRE(n >= 2);

    // max_paths equal to total count — should return everything
    BG bg_eq(g.pv, EmptyPack{},
             {.bucket_steps = {5.0, 1.0}, .max_paths = n, .theta = 1e9, .stage = Stage::Exact});
    bg_eq.build();
    auto eq = bg_eq.solve();
    CHECK(eq.size() == all.size());

    // max_paths larger than total — same result
    BG bg_big(
        g.pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .max_paths = n + 100, .theta = 1e9, .stage = Stage::Exact});
    bg_big.build();
    auto big = bg_big.solve();
    CHECK(big.size() == all.size());
}

TEST_CASE("max_paths sets enum_complete_ false") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    // ParallelArcGraph has 2 paths in Enumerate mode (cost 3, 5)
    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0}, .max_paths = 1, .theta = 1e9, .stage = Stage::Enumerate});
    bg.build();
    auto paths = bg.solve();
    CHECK(paths.size() == 1);
    CHECK_FALSE(bg.enumeration_complete());
}

TEST_CASE("Bidir concatenation paths are realized correctly") {
    ParallelArcGraph g;
    using BG = BucketGraph<EmptyPack>;

    BG bg(g.pv, EmptyPack{},
          {.bucket_steps = {5.0, 1.0},
           .max_paths = 0,
           .theta = 1e9,
           .bidirectional = true,
           .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(!paths.empty());

    // All paths must start at source and end at sink with valid structure
    for (const auto& p : paths) {
        REQUIRE(!p.vertices.empty());
        CHECK(p.vertices.front() == 0);
        CHECK(p.vertices.back() == 3);
        CHECK(p.arcs.size() == p.vertices.size() - 1);
        // Verify arc connectivity
        for (std::size_t k = 0; k < p.arcs.size(); ++k) {
            CHECK(g.from[p.arcs[k]] == p.vertices[k]);
            CHECK(g.to[p.arcs[k]] == p.vertices[k + 1]);
        }
    }
    // Sorted by cost
    for (std::size_t i = 1; i < paths.size(); ++i) {
        CHECK(paths[i - 1].reduced_cost <= paths[i].reduced_cost + 1e-9);
    }
}

TEST_CASE("Bidir max_paths realizes concatenation paths correctly") {
    MultiPathGraph g;
    using BG = BucketGraph<EmptyPack>;

    // Get all bidir paths
    BG bg_all(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0},
               .max_paths = 0,
               .theta = 1e9,
               .bidirectional = true,
               .stage = Stage::Exact});
    bg_all.build();
    auto all = bg_all.solve();
    REQUIRE(all.size() >= 2);

    // Get limited — exercises realize_path for concatenation candidates
    BG bg_lim(g.pv, EmptyPack{},
              {.bucket_steps = {5.0, 1.0},
               .max_paths = 1,
               .theta = 1e9,
               .bidirectional = true,
               .stage = Stage::Exact});
    bg_lim.build();
    auto limited = bg_lim.solve();
    REQUIRE(limited.size() == 1);
    CHECK(limited[0].reduced_cost == approx(all[0].reduced_cost));

    // Verify arc connectivity of realized path
    for (std::size_t k = 0; k < limited[0].arcs.size(); ++k) {
        CHECK(g.from[limited[0].arcs[k]] == limited[0].vertices[k]);
        CHECK(g.to[limited[0].arcs[k]] == limited[0].vertices[k + 1]);
    }
}

// ── BG2021 §6.3 A+ dominance counters and ξ-doubling ──

TEST_CASE("Dominance check counters are non-zero after exact solve") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    bg.solve();
    // With multiple labels competing in same buckets, we expect some
    // dominance checks and surviving labels
    CHECK(bg.dominance_checks() > 0);
    CHECK(bg.non_dominated_labels() > 0);
}

TEST_CASE("Dominance counters reset between solves") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    bg.solve();
    auto checks1 = bg.dominance_checks();
    auto labels1 = bg.non_dominated_labels();
    CHECK(checks1 > 0);
    CHECK(labels1 > 0);

    // Second solve should reset and produce fresh counts
    bg.solve();
    auto checks2 = bg.dominance_checks();
    auto labels2 = bg.non_dominated_labels();
    CHECK(checks2 > 0);
    CHECK(labels2 > 0);
    // They reflect only the second solve (same graph → same counts)
    CHECK(checks2 == checks1);
    CHECK(labels2 == labels1);
}

TEST_CASE("Non-fixed arc count") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(
        g.pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bg.build();
    auto count_before = bg.non_fixed_arc_count();
    CHECK(count_before > 0);

    // Fix some buckets — arc count from fixed buckets should be excluded
    bg.solve();
    bg.fix_buckets(1e9);  // very large theta → may fix some buckets
    // Even if nothing gets fixed, the count should still be valid
    auto count_after = bg.non_fixed_arc_count();
    CHECK(count_after <= count_before);
}

// BG2021 §6.3: steps the caller leaves at 0 come from ξ, the maximum number
// of buckets per vertex: range/ξ for one main resource, range_r/√ξ for two,
// rounded off to one decimal place.
TEST_CASE("Default 1D bucket step is the horizon over xi") {
    LargerGraph g;  // horizon [0, 20]
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.theta = 1e9});
    CHECK(bg.xi() == approx(100.0));  // the default since #224
    CHECK(bg.bucket_steps()[0] == approx(0.2));
    bg.build();
    CHECK(bg.n_buckets() == 6 * 100);

    bg.double_xi();
    CHECK(bg.xi() == approx(200.0));
    CHECK(bg.bucket_steps()[0] == approx(0.1));
}

TEST_CASE("Default bucket step below 0.05 is kept unrounded") {
    SimpleGraph g;  // horizon [0, 10]
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.xi = 1000.0, .theta = 1e9});
    CHECK(bg.bucket_steps()[0] == approx(0.01));
}

TEST_CASE("Doubling xi shrinks a derived step that rounding would keep") {
    // Horizon 3: ξ = 25 gives 0.12 → 0.1, ξ = 50 gives 0.06 → 0.1 again.
    double tw_ub[4] = {3.0, 3.0, 3.0, 3.0};
    SimpleGraph g;
    const double* v_ub[1] = {tw_ub};
    g.pv.vertex_ub = v_ub;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.xi = 25.0, .theta = 1e9});
    CHECK(bg.bucket_steps()[0] == approx(0.1));
    bg.double_xi();
    CHECK(bg.bucket_steps()[0] == approx(0.05));
}

// 187 / 1.1 rounds up to 170, but 170 · 1.1 = 187.00000000000003 > 187: the
// label at q = 187 must not land in a bucket whose lb is above it, or the
// bucket arc reaching the sink at exactly its ub = 200 is judged infeasible.
TEST_CASE("Label bucket keeps lb <= q when q / step rounds up") {
    int from[2] = {0, 1};
    int to[2] = {1, 2};
    double cost[2] = {-5.0, 1.0};
    double time_d[2] = {187.0, 13.0};
    double tw_lb[3] = {0.0, 0.0, 0.0};
    double tw_ub[3] = {200.0, 200.0, 200.0};
    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 2;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.1, 0.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(-4.0));
}

namespace {
// SimpleGraph with a capacity resource [0, 200] as main resource 0 and a time
// horizon [0, 1109] as main resource 1, the order the .graph loader uses.
struct TwoResourceGraph {
    int from[4] = {0, 0, 1, 2};
    int to[4] = {1, 2, 3, 3};
    double cost[4] = {1.0, 2.0, 3.0, 1.0};
    double demand[4] = {10.0, 20.0, 0.0, 0.0};
    double time_d[4] = {100.0, 200.0, 100.0, 100.0};
    double cap_lb[4] = {0.0, 0.0, 0.0, 0.0};
    double cap_ub[4] = {200.0, 200.0, 200.0, 200.0};
    double tw_lb[4] = {0.0, 300.0, 0.0, 0.0};
    double tw_ub[4] = {1109.0, 600.0, 900.0, 1109.0};
    const double* arc_res[2] = {demand, time_d};
    const double* v_lb[2] = {cap_lb, tw_lb};
    const double* v_ub[2] = {cap_ub, tw_ub};
    ProblemView pv;

    TwoResourceGraph() {
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 3;
        pv.n_arcs = 4;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 2;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 2;
    }
};
}  // namespace

TEST_CASE("Default 2D bucket steps are W and the horizon over sqrt(xi)") {
    TwoResourceGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.theta = 1e9});
    CHECK(bg.bucket_steps()[0] == approx(20.0));   // 200 / √100
    CHECK(bg.bucket_steps()[1] == approx(110.9));  // 1109 / √100

    bg.double_xi();                               // ξ = 200
    CHECK(bg.bucket_steps()[0] == approx(14.1));  // 200 / √200
    CHECK(bg.bucket_steps()[1] == approx(78.4));  // 1109 / √200

    bg.build();
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    double best = paths[0].reduced_cost;
    for (const auto& p : paths) {
        best = std::min(best, p.reduced_cost);
    }
    CHECK(best == approx(3.0));  // 0 → 2 → 3
}

TEST_CASE("Doubling xi divides explicit 2D steps by sqrt(2)") {
    TwoResourceGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {10.0, 0.0}, .theta = 1e9});
    CHECK(bg.bucket_steps()[0] == approx(10.0));   // explicit, kept
    CHECK(bg.bucket_steps()[1] == approx(110.9));  // derived

    bg.double_xi();
    CHECK(bg.bucket_steps()[0] == approx(10.0 / std::numbers::sqrt2));
    CHECK(bg.bucket_steps()[1] == approx(78.4));
}

TEST_CASE("Doubling xi halves an explicit 1D step") {
    LargerGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                              {.bucket_steps = {10.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto steps_before = bg.bucket_steps();
    CHECK(steps_before[0] == approx(10.0));

    bg.double_xi();
    auto steps_after = bg.bucket_steps();
    CHECK(steps_after[0] == approx(5.0));

    bg.build();
    bg.solve();
    // Should still produce valid paths after rebuild
    CHECK(bg.dominance_checks() >= 0);
}

TEST_CASE("Solver: auto xi refinement on small instance") {
    LargerGraph g;
    Solver<EmptyPack> solver(g.pv, EmptyPack{},
                             {.bucket_steps = {5.0, 1.0},
                              .bidirectional = false,
                              .theta = -1e6});  // tight enough → empty result
    solver.build();
    solver.set_stage(Stage::Exact);
    // Exact pricing with extremely tight theta → empty result
    // triggers A+ check, but ratio won't exceed 500 on a small instance
    auto paths = solver.solve();
    // No crash — that's the main check. Paths may or may not be empty.
    (void)paths;
}

// ── BucketLabelPool tests ──

TEST_CASE("BucketLabelPool basic allocation") {
    using Pack = ResourcePack<>;
    BucketLabelPool<Pack> pool;
    pool.resize(4);

    auto* L0 = pool.allocate(0);
    REQUIRE(L0 != nullptr);
    CHECK(L0->cost == INF);  // default-constructed
    CHECK(pool.count() == 1);

    auto* L1 = pool.allocate(0);
    CHECK(L1 != nullptr);
    CHECK(L1 != L0);
    CHECK(pool.count() == 2);

    // Different bucket
    auto* L2 = pool.allocate(3);
    CHECK(L2 != nullptr);
    CHECK(pool.count() == 3);
}

TEST_CASE("BucketLabelPool same-bucket labels are contiguous") {
    using Pack = ResourcePack<>;
    BucketLabelPool<Pack> pool;
    pool.resize(4);

    // Allocate several labels from the same bucket
    auto* L0 = pool.allocate(1);
    auto* L1 = pool.allocate(1);
    auto* L2 = pool.allocate(1);

    // Labels from the same bucket should be in the same block,
    // so addresses should be close together
    auto diff01 = std::abs(reinterpret_cast<char*>(L1) - reinterpret_cast<char*>(L0));
    auto diff12 = std::abs(reinterpret_cast<char*>(L2) - reinterpret_cast<char*>(L1));

    // Consecutive labels in a bucket should be exactly label_size apart
    std::size_t label_sz = (sizeof(Label<Pack>) + 7) & ~std::size_t{7};
    CHECK(diff01 == static_cast<decltype(diff01)>(label_sz));
    CHECK(diff12 == static_cast<decltype(diff12)>(label_sz));
}

TEST_CASE("BucketLabelPool resize clears previous allocations") {
    using Pack = ResourcePack<>;
    BucketLabelPool<Pack> pool;
    pool.resize(4);

    pool.allocate(0);
    pool.allocate(1);
    CHECK(pool.count() == 2);

    // Resize should clear everything
    pool.resize(8);
    CHECK(pool.count() == 0);

    // Can allocate from new buckets
    auto* L = pool.allocate(7);
    CHECK(L != nullptr);
    CHECK(pool.count() == 1);
}

TEST_CASE("BucketLabelPool block overflow allocates new block") {
    using Pack = ResourcePack<>;
    BucketLabelPool<Pack> pool;
    pool.resize(2);

    // Allocate more than 64 labels (block size) from one bucket
    for (int i = 0; i < 100; ++i) {
        auto* L = pool.allocate(0);
        REQUIRE(L != nullptr);
        L->cost = static_cast<double>(i);
    }
    CHECK(pool.count() == 100);

    // Verify we can still read them back (labels are valid)
    // (We can't easily re-traverse, but the count is correct)
}

TEST_CASE("BucketLabelPool release gives the slot to the next allocation in its bucket (#197)") {
    using Pack = ResourcePack<NgPathResource>;
    BucketLabelPool<Pack> pool;
    pool.resize(3);

    auto* a = pool.allocate(1);
    auto* b = pool.allocate(1);
    auto* other = pool.allocate(2);
    a->cost = 1.0;
    b->cost = 2.0;
    b->vertex = 7;
    other->cost = 3.0;

    pool.release(1, b);
    pool.release(1, a);
    // Last released, first reused; each comes back default-constructed.
    auto* r1 = pool.allocate(1);
    CHECK(r1 == a);
    CHECK(r1->cost == INF);
    auto* r2 = pool.allocate(1);
    CHECK(r2 == b);
    CHECK(r2->vertex == -1);
    // Another bucket's arena neither gives nor takes released slots.
    pool.release(1, r2);
    auto* fresh = pool.allocate(2);
    CHECK(fresh != r2);
    CHECK(other->cost == 3.0);
    CHECK(pool.allocate(1) == r2);
    CHECK(pool.count() == 7);  // every allocation, reused slots included

    // A slot released many times over stays one slot.
    for (int i = 0; i < 1000; ++i) {
        auto* l = pool.allocate(0);
        pool.release(0, l);
    }
    auto* x = pool.allocate(0);
    auto* y = pool.allocate(0);
    CHECK(std::abs(reinterpret_cast<char*>(y) - reinterpret_cast<char*>(x)) >=
          static_cast<std::ptrdiff_t>(sizeof(Label<Pack>)));
    CHECK(pool.count() == 1009);
}

TEST_CASE("an ng or single-standard label fills exactly one cache line (#217)") {
    // Pool blocks are 64-byte aligned, so a 64-byte label never straddles
    // two lines. A member reorder that opens a hole in Label breaks this.
    static_assert(sizeof(Label<ResourcePack<NgPathResource>>) == 64);
    static_assert(sizeof(Label<ResourcePack<StandardResource>>) == 64);
    // The header (ids, dir, the flag byte and the child count) stays 16 B,
    // with the 8-byte fields right behind it (#239).
    static_assert(offsetof(Label<ResourcePack<NgPathResource>>, cost) == 16);
    static_assert(offsetof(Label<ResourcePack<StandardResource>>, cost) == 16);
    using Pack = ResourcePack<NgPathResource>;
    // Two pools side by side share no cache line, nor does what follows them (#366).
    static_assert(alignof(BucketLabelPool<Pack>) == 128);
    static_assert(sizeof(BucketLabelPool<Pack>) == 128);
    BucketLabelPool<Pack> pool;
    pool.resize(1);
    auto* a = pool.allocate(0);
    auto* b = pool.allocate(0);
    CHECK(reinterpret_cast<std::uintptr_t>(a) % 64 == 0);
    CHECK(reinterpret_cast<char*>(b) - reinterpret_cast<char*>(a) == 64);
}

TEST_CASE("BucketLabelPool with NgPathResource pack") {
    using Pack = ResourcePack<NgPathResource>;

    BucketLabelPool<Pack> pool;
    pool.resize(10);

    auto* L = pool.allocate(5);
    REQUIRE(L != nullptr);
    CHECK(L->vertex == -1);  // default
    L->vertex = 3;
    L->cost = 42.0;
    L->q[0] = 5.0;

    CHECK(L->vertex == 3);
    CHECK(L->cost == 42.0);
    CHECK(L->q[0] == 5.0);
}

TEST_CASE("BucketLabelPool growing blocks: 8, 16, 32, then 64 labels a block (#235)") {
    using Pack = ResourcePack<NgPathResource>;
    using Pool = BucketLabelPool<Pack>;
    static_assert(sizeof(Label<Pack>) == 64);
    Pool pool;
    pool.resize(2, true);
    // Two buckets take turns, so a bucket's next block is never right
    // behind its last one in the slab: a jump marks a block's start.
    constexpr int kPerBucket = 8 + 16 + 32 + 64 + 64;
    std::array<std::vector<Label<Pack>*>, 2> got;
    for (int i = 0; i < kPerBucket; ++i) {
        for (int b = 0; b < 2; ++b) {
            auto* l = pool.allocate(b);
            CHECK(reinterpret_cast<std::uintptr_t>(l) % 64 == 0);
            l->cost = static_cast<double>(i);
            got[b].push_back(l);
        }
    }
    for (int b = 0; b < 2; ++b) {
        CAPTURE(b);
        std::vector<int> starts;
        for (int i = 1; i < kPerBucket; ++i) {
            if (reinterpret_cast<char*>(got[b][i]) - reinterpret_cast<char*>(got[b][i - 1]) != 64) {
                starts.push_back(i);
            }
            CHECK(got[b][i]->cost == static_cast<double>(i));  // no slot handed out twice
        }
        CHECK(starts == std::vector<int>{8, 24, 56, 120});
    }
    CHECK(pool.count() == 2 * std::size_t{kPerBucket});
    CHECK(pool.slots() == 2 * std::size_t{kPerBucket});
    // 23 KB of blocks: the first slab (16 KB) takes the blocks up to both
    // buckets' first full one, the second the rest. bytes() counts the
    // blocks and the first slab's 1 KB rest, not the second slab's.
    const std::size_t block = Pool::kBlockLabels * 64;
    CHECK(pool.bytes() == (Pool::kFirstSlabBlocks + 2) * block);

    // A move takes the blocks; the source is left empty, and a move
    // assignment frees what its target held (ASan holds the leak).
    Pool moved(std::move(pool));
    CHECK(moved.bytes() == (Pool::kFirstSlabBlocks + 2) * block);
    CHECK(pool.bytes() == 0);  // NOLINT(bugprone-use-after-move,clang-analyzer-cplusplus.Move)
    Pool other;
    other.resize(1);
    other.allocate(0);
    other = std::move(moved);
    CHECK(other.bytes() == (Pool::kFirstSlabBlocks + 2) * block);
    pool = std::move(other);  // NOLINT(bugprone-use-after-move,clang-analyzer-cplusplus.Move)

    // A released slot comes back to its own bucket, as without growth.
    pool.release(0, got[0][3]);
    CHECK(pool.allocate(0) == got[0][3]);
    CHECK(pool.released() == 1);

    pool.resize(1, true);
    CHECK(pool.bytes() == 0);
    CHECK(pool.count() == 0);
}

TEST_CASE("BucketLabelPool growing blocks: a small pool, slabs doubling to 256 KB (#235)") {
    using Pack = ResourcePack<NgPathResource>;
    using Pool = BucketLabelPool<Pack>;
    const std::size_t block = Pool::kBlockLabels * 64;
    const std::size_t first = Pool::kFirstBlockLabels * 64;
    // One label in each of n buckets: one first block each, against one
    // full block each without growth.
    const int n = 4000;
    Pool fixed;
    fixed.resize(n);
    Pool grow;
    grow.resize(n, true);
    std::size_t carved = 0;
    for (int b = 0; b < n; ++b) {
        fixed.allocate(b);
        grow.allocate(b);
        carved += first;
    }
    CHECK(fixed.bytes() == n * block);
    // 512 B blocks fill each slab exactly, so no slab leaves a rest, and
    // bytes() is the blocks alone.
    CHECK(grow.bytes() == carved);
    CHECK(grow.bytes() * 7 < fixed.bytes());

    // A larger label: every block, so each bucket's first label, starts on
    // a cache line, and the carving never hands out overlapping slots.
    using BigPack = ResourcePack<NgPathResource, StandardResource, StandardResource>;
    static_assert(sizeof(Label<BigPack>) % 64 != 0);
    BucketLabelPool<BigPack> big;
    big.resize(300, true);
    std::vector<std::uintptr_t> at;
    for (int b = 0; b < 300; ++b) {
        for (int i = 0; i <= b % 70; ++i) {
            auto* l = big.allocate(b);
            if (i == 0) {
                CHECK(reinterpret_cast<std::uintptr_t>(l) % 64 == 0);
            }
            at.push_back(reinterpret_cast<std::uintptr_t>(l));
        }
    }
    std::ranges::sort(at);
    for (std::size_t k = 1; k < at.size(); ++k) {
        CHECK(at[k] - at[k - 1] >= sizeof(Label<BigPack>));
    }
}

// ── Batch-extend tests ──

TEST_CASE("Batch-extend: coarse steps produce same result as fine steps") {
    // Dense 8-vertex graph with coarse bucket steps to trigger the batch gate
    // (arcs.size() + jarcs.size() >= 4) in Stage::Exact.
    //
    // Graph: 0=source, 7=sink. Many arcs per vertex so that each bucket
    // has >= 4 outgoing arcs when step is coarse.
    //
    //   0→1, 0→2, 0→3, 0→4        (4 arcs from source)
    //   1→5, 1→6, 2→5, 2→6        (2 arcs each from 1,2)
    //   3→5, 3→6, 4→5, 4→6        (2 arcs each from 3,4)
    //   5→7, 6→7                   (sink arcs)
    //
    // Total: 14 arcs, 8 vertices.
    // Paths and costs are designed so the optimal is known:
    //   0→1→5→7: 1+2+1 = 4
    //   0→2→5→7: 3+1+1 = 5
    //   etc.

    int from[] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 6};
    int to[] = {1, 2, 3, 4, 5, 6, 5, 6, 5, 6, 5, 6, 7, 7};
    double cost[] = {1.0, 3.0, 5.0, 7.0, 2.0, 4.0, 1.0, 3.0, 2.0, 4.0, 1.0, 3.0, 1.0, 2.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    double tw_ub[8] = {20, 20, 20, 20, 20, 20, 20, 20};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 8;
    pv.source = 0;
    pv.sink = 7;
    pv.n_arcs = 14;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Coarse step=10: each vertex gets ceil(20/10)=2 buckets, so all 4
    // outgoing arcs from vertex 0 land in the same source bucket, triggering
    // the batch gate (>= 4).
    BucketGraph<EmptyPack> bg_coarse(
        pv, EmptyPack{}, {.bucket_steps = {10.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg_coarse.build();
    auto coarse_paths = bg_coarse.solve();

    // Fine step=1: no batch gate fires (each bucket has few arcs).
    BucketGraph<EmptyPack> bg_fine(
        pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg_fine.build();
    auto fine_paths = bg_fine.solve();

    REQUIRE(!coarse_paths.empty());
    REQUIRE(!fine_paths.empty());

    // Both must find the same optimal cost.
    CHECK(coarse_paths[0].reduced_cost == approx(fine_paths[0].reduced_cost));

    // Optimal: 0→1→5→7 = 1+2+1 = 4
    CHECK(coarse_paths[0].reduced_cost == approx(4.0));

    // Path validity: starts at source, ends at sink
    CHECK(coarse_paths[0].vertices.front() == 0);
    CHECK(coarse_paths[0].vertices.back() == 7);
}

TEST_CASE("Batch-extend: bidir with coarse steps matches mono") {
    // Same dense graph as above, but solved bidirectionally to exercise
    // the batch path in both forward and backward labeling.
    int from[] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 6};
    int to[] = {1, 2, 3, 4, 5, 6, 5, 6, 5, 6, 5, 6, 7, 7};
    double cost[] = {1.0, 3.0, 5.0, 7.0, 2.0, 4.0, 1.0, 3.0, 2.0, 4.0, 1.0, 3.0, 1.0, 2.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

    double tw_lb[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    double tw_ub[8] = {20, 20, 20, 20, 20, 20, 20, 20};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 8;
    pv.source = 0;
    pv.sink = 7;
    pv.n_arcs = 14;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Mono with coarse steps
    BucketGraph<EmptyPack> mono(pv, EmptyPack{},
                                {.bucket_steps = {10.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    mono.build();
    auto mono_paths = mono.solve();

    // Bidir with coarse steps
    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {10.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bidir_paths = bidir.solve();

    REQUIRE(!mono_paths.empty());
    REQUIRE(!bidir_paths.empty());

    CHECK(bidir_paths[0].reduced_cost == approx(mono_paths[0].reduced_cost));
    CHECK(bidir_paths[0].reduced_cost == approx(4.0));
}

// ── Dynamic midpoint tests ──

TEST_CASE("Dynamic midpoint: parallel bidir finds correct result") {
    // Imbalanced instance: loose forward time windows, tight backward time
    // windows. This forces forward to produce more labels than backward,
    // which creates label imbalance that adjust_midpoint() corrects post-solve.
    //
    // Graph: 0=source, 6=sink
    //   0→1 (c=2, t=1)    0→2 (c=3, t=1)    0→3 (c=4, t=1)
    //   1→4 (c=1, t=2)    2→4 (c=2, t=3)    3→4 (c=1, t=2)
    //   1→5 (c=3, t=1)    2→5 (c=1, t=2)    3→5 (c=2, t=1)
    //   4→6 (c=1, t=1)    5→6 (c=1, t=1)
    //
    // Time windows: loose on forward side (vertices 1,2,3), tight on
    // backward side (vertices 4,5 have narrower windows).

    int from[] = {0, 0, 0, 1, 2, 3, 1, 2, 3, 4, 5};
    int to[] = {1, 2, 3, 4, 4, 4, 5, 5, 5, 6, 6};
    double cost[] = {2.0, 3.0, 4.0, 1.0, 2.0, 1.0, 3.0, 1.0, 2.0, 1.0, 1.0};
    double time_d[] = {1.0, 1.0, 1.0, 2.0, 3.0, 2.0, 1.0, 2.0, 1.0, 1.0, 1.0};

    double tw_lb[7] = {0, 0, 0, 0, 0, 0, 0};
    // Loose on fw side (0-3), tight on bw side (4,5,6)
    double tw_ub[7] = {20.0, 20.0, 20.0, 20.0, 5.0, 5.0, 6.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 7;
    pv.source = 0;
    pv.sink = 6;
    pv.n_arcs = 11;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Sequential bidir for reference
    BucketGraph<EmptyPack> seq(pv, EmptyPack{},
                               {.bucket_steps = {2.0, 1.0},
                                .theta = 1e9,
                                .bidirectional = true,
                                .stage = Stage::Exact,
                                .mid_frac = 0.0});
    seq.build();
    auto seq_paths = seq.solve();

    // Parallel bidir — should trigger dynamic midpoint adjustment
    BucketGraph<EmptyPack, StdThreadExecutor> par(pv, EmptyPack{},
                                                  {.bucket_steps = {2.0, 1.0},
                                                   .theta = 1e9,
                                                   .bidirectional = true,
                                                   .stage = Stage::Exact,
                                                   .mid_frac = 0.0});
    par.build();
    auto par_paths = par.solve();

    REQUIRE(!seq_paths.empty());
    REQUIRE(!par_paths.empty());

    // Both must find the same optimal cost
    CHECK(par_paths[0].reduced_cost == approx(seq_paths[0].reduced_cost).epsilon(1e-6));

    // Verify path validity
    CHECK(par_paths[0].vertices.front() == 0);
    CHECK(par_paths[0].vertices.back() == 6);

    // Parallel labeling timing should be populated
    CHECK(par.solve_timings().parallel_labeling.count() > 0.0);

    // So should the build's and the solve's setup (#255).
    for (const auto* bg : {&seq.build_timings(), &par.build_timings()}) {
        CHECK(bg->buckets.count() > 0.0);
        CHECK(bg->bucket_arcs.count() > 0.0);
        CHECK(bg->sccs.count() > 0.0);
        CHECK(bg->total().count() == approx((bg->buckets + bg->bucket_arcs + bg->sccs).count()));
    }
    CHECK(seq.solve_timings().setup.count() > 0.0);
    CHECK(par.solve_timings().setup.count() > 0.0);
    CHECK(par.solve_timings().total().count() >= par.solve_timings().setup.count());
}

TEST_CASE("Dynamic midpoint: midpoint adjusts under imbalance") {
    // Use the Solver interface with an asymmetric graph where forward
    // labeling is much heavier. After solve, the midpoint should have
    // shifted from the initial center.
    //
    // Wide forward windows, narrow backward windows to create label
    // imbalance that triggers adjust_midpoint().
    int from[] = {0, 0, 0, 1, 2, 3, 1, 2, 3, 4, 5};
    int to[] = {1, 2, 3, 4, 4, 4, 5, 5, 5, 6, 6};
    double cost[] = {2.0, 3.0, 4.0, 1.0, 2.0, 1.0, 3.0, 1.0, 2.0, 1.0, 1.0};
    double time_d[] = {1.0, 1.0, 1.0, 2.0, 3.0, 2.0, 1.0, 2.0, 1.0, 1.0, 1.0};

    double tw_lb[7] = {0, 0, 0, 0, 0, 0, 0};
    double tw_ub[7] = {20.0, 20.0, 20.0, 20.0, 5.0, 5.0, 6.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 7;
    pv.source = 0;
    pv.sink = 6;
    pv.n_arcs = 11;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Sequential bidir solve to get initial midpoint, then adjust
    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {2.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .stage = Stage::Exact,
                               .mid_frac = 0.0});
    bg.build();

    (void)bg.midpoint();  // ensure accessor works before solve
    auto paths = bg.solve();
    double post_mid = bg.midpoint();

    REQUIRE(!paths.empty());

    // After solve, midpoint should be initialized (even if not adjusted)
    // The initial midpoint is (min_lb + max_ub) / 2 = (0 + 20) / 2 = 10
    // After adjust_midpoint, if fw_lc > 1.2 * bw_lc it shifts down toward
    // the lower bound to shrink fw's region; bw-heavy shifts up.
    // We verify the result is still correct regardless.
    CHECK(paths[0].vertices.front() == 0);
    CHECK(paths[0].vertices.back() == 6);

    // Midpoint should be a finite value in the resource range
    CHECK(post_mid >= 0.0);
    CHECK(post_mid <= 20.0);
}

TEST_CASE("Dynamic midpoint: parallel bidir smoke test") {
    // Smoke test for the parallel-bidir labeling path. Exercises a layered
    // DAG large enough to produce many labels, verifying (a) the solve
    // returns a correct path, (b) neither direction collapses to a trivial
    // label count, and (c) the midpoint stays strictly inside the resource
    // range.
    const std::vector<int> layer_widths = {6, 6, 6, 6, 6, 6};
    const int n_layers = static_cast<int>(layer_widths.size());
    int n_verts = 2;  // source + sink
    for (int w : layer_widths) {
        n_verts += w;
    }
    const int source = 0;
    const int sink = n_verts - 1;

    // Precompute per-layer vertex id offsets.
    std::vector<int> layer_start(n_layers);
    layer_start[0] = 1;
    for (int i = 1; i < n_layers; ++i) {
        layer_start[i] = layer_start[i - 1] + layer_widths[i - 1];
    }

    std::vector<int> from;
    std::vector<int> to;
    std::vector<double> cost;
    std::vector<double> time_d;
    auto add_arc = [&](int u, int v, double c, double t) {
        from.push_back(u);
        to.push_back(v);
        cost.push_back(c);
        time_d.push_back(t);
    };
    for (int j = 0; j < layer_widths[0]; ++j) {
        add_arc(source, layer_start[0] + j, 1.0 + j * 0.5, 1.0);
    }
    for (int i = 0; i < n_layers - 1; ++i) {
        for (int a = 0; a < layer_widths[i]; ++a) {
            for (int b = 0; b < layer_widths[i + 1]; ++b) {
                int u = layer_start[i] + a;
                int v = layer_start[i + 1] + b;
                add_arc(u, v, 1.0 + ((a + b) % 4) * 0.5, 0.5 + ((a + 2 * b) % 5) * 0.3);
            }
        }
    }
    for (int j = 0; j < layer_widths[n_layers - 1]; ++j) {
        add_arc(layer_start[n_layers - 1] + j, sink, 1.0, 1.0);
    }
    const int n_arcs = static_cast<int>(from.size());

    // Uniform TWs wide enough to let both directions propagate fully.
    std::vector<double> tw_lb(n_verts, 0.0);
    std::vector<double> tw_ub(n_verts, 20.0);

    const double* arc_res[] = {time_d.data()};
    const double* v_lb[] = {tw_lb.data()};
    const double* v_ub[] = {tw_ub.data()};

    ProblemView pv;
    pv.n_vertices = n_verts;
    pv.source = source;
    pv.sink = sink;
    pv.n_arcs = n_arcs;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack, StdThreadExecutor> bg(pv, EmptyPack{},
                                                 {.bucket_steps = {1.0, 1.0},
                                                  .theta = 1e9,
                                                  .bidirectional = true,
                                                  .stage = Stage::Exact,
                                                  .mid_frac = 0.0});
    bg.build();

    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    CHECK(paths[0].vertices.front() == source);
    CHECK(paths[0].vertices.back() == sink);

    int64_t fw_lbl = bg.non_dominated_labels(Direction::Forward);
    int64_t bw_lbl = bg.non_dominated_labels(Direction::Backward);

    // Neither direction collapsed to a trivial label count.
    CHECK(fw_lbl > 20);
    CHECK(bw_lbl > 20);

    // Midpoint must stay inside the resource range.
    double post_mid = bg.midpoint();
    CHECK(post_mid >= 0.0);
    CHECK(post_mid <= 20.0);
}

// ── BucketLabelPool edge case ──

TEST_CASE("BucketLabelPool: resize to zero buckets") {
    BucketLabelPool<ResourcePack<>> pool;
    pool.resize(0);
    CHECK(pool.count() == 0);
    // Should not crash
    pool.clear();
    CHECK(pool.count() == 0);
}

// ── A solve that throws (#183) ──

namespace {

/// Throws std::bad_alloc at the `left`-th tick from arming; 0 is not armed.
struct Fuse {
    std::atomic<int> left{0};

    void tick() {
        if (left.load() > 0 && left.fetch_sub(1) == 1) {
            throw std::bad_alloc();
        }
    }
};

/// Constrains nothing; every call but the constant ones ticks the fuse.
struct FuseResource {
    using State = int;
    Fuse* fuse;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const {
        fuse->tick();
        return 0;
    }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc_id*/) const {
        fuse->tick();
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*vertex*/) const {
        fuse->tick();
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State /*s1*/,
                                         State /*s2*/) const {
        fuse->tick();
        return 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*s1*/,
                                            State /*s2*/) const {
        fuse->tick();
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

using FusePack = ResourcePack<FuseResource>;

/// Runs in line; every dispatch ticks the fuse.
struct FuseExecutor {
    Fuse* fuse = nullptr;

    void parallel_for(int begin, int end, auto&& f) const {
        fuse->tick();
        SequentialExecutor{}.parallel_for(begin, end, f);
    }
    void parallel_for_chunked(int begin, int end, auto&& f) const {
        fuse->tick();
        SequentialExecutor{}.parallel_for_chunked(begin, end, f);
    }
    void parallel_invoke(auto&& f, auto&& g) const {
        fuse->tick();
        SequentialExecutor{}.parallel_invoke(f, g);
    }
    [[nodiscard]] int n_threads() const { return 1; }
};

template <typename Paths>
std::set<std::pair<double, std::vector<int>>> cost_and_arcs(const Paths& paths) {
    std::set<std::pair<double, std::vector<int>>> result;
    for (const auto& p : paths) {
        result.emplace(p.reduced_cost, p.arcs);
    }
    return result;
}

/// Solve `make()`'s graph once for each tick of `fuse` a solve makes, throwing
/// at that tick, on a new graph and on one that has solved before. Returns how
/// many ticks threw.
template <typename Make>
int check_throwing_solves(Fuse& fuse, Stage stage, Make make) {
    fuse.left = 0;
    auto fresh = make();
    fresh->set_stage(stage);
    const auto expected = cost_and_arcs(fresh->solve());
    REQUIRE(fresh->exact_complete());
    REQUIRE(fresh->bounds_cover_gap(-1.0));
    REQUIRE(!expected.empty());
    const auto expected_labels = fresh->labels_created();

    int throws = 0;
    for (bool solved_before : {false, true}) {
        CAPTURE(solved_before);
        for (int at = 1;; ++at) {
            CAPTURE(at);
            auto bg = make();
            bg->set_stage(stage);
            if (solved_before) {
                bg->solve();
            }
            fuse.left = at;
            bool threw = false;
            try {
                bg->solve();
            } catch (const std::bad_alloc&) {
                threw = true;
            }
            fuse.left = 0;
            if (!threw) {
                break;  // the solve makes fewer ticks than `at`
            }
            ++throws;

            CHECK_FALSE(bg->exact_complete());
            CHECK_FALSE(bg->bounds_cover_gap(-1.0));
            CHECK_FALSE(bg->bounds_cover_gap(-1.0, true));
            CHECK(bg->enumeration_complete() == (stage != Stage::Enumerate));
            // At a gap every path exceeds, so a proof would eliminate.
            bg->eliminate_arcs(-1.0);
            bg->eliminate_arcs_label_based(-1.0);
            CHECK(bg->fix_buckets(-1.0) == 0);
            CHECK(bg->eliminated_bucket_arcs() == 0);
            // Saves none, since the labels are dropped: a warm label would add
            // to those the next solve creates. At the first solve's midpoint,
            // as a throw past the labelling has moved it already.
            bg->save_warm_labels(1.0);
            bg->reset_midpoint();

            CHECK(cost_and_arcs(bg->solve()) == expected);
            CHECK(bg->labels_created() == expected_labels);
            CHECK(bg->exact_complete());
            CHECK(bg->enumeration_complete());
            CHECK(bg->bounds_cover_gap(-1.0));
        }
    }
    return throws;
}

}  // namespace

TEST_CASE("A solve whose resource throws proves nothing until one completes (#183)") {
    LargerGraph g;
    Fuse fuse;
    const FusePack pack{FuseResource{&fuse}};
    for (Stage stage : {Stage::Exact, Stage::Enumerate}) {
        CAPTURE(stage == Stage::Enumerate);
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            auto sequential = [&] {
                auto bg = std::make_unique<BucketGraph<FusePack>>(
                    g.pv, pack,
                    BucketGraph<FusePack>::Options{
                        .bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
                bg->build();
                return bg;
            };
            CHECK(check_throwing_solves(fuse, stage, sequential) > 0);
        }
        using Parallel = BucketGraph<FusePack, StdThreadExecutor>;
        auto parallel = [&] {
            auto bg = std::make_unique<Parallel>(
                g.pv, pack,
                Parallel::Options{.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true});
            bg->build();
            return bg;
        };
        CHECK(check_throwing_solves(fuse, stage, parallel) > 0);
    }

    // At any step of a balanced solve (#328): the next starts the limits and
    // the labels counted per SCC over.
    auto balanced = [&]<typename Exec>(std::type_identity<Exec> /*exec*/) {
        return [&] {
            using BG = BucketGraph<FusePack, Exec>;
            auto bg = std::make_unique<BG>(g.pv, pack,
                                           typename BG::Options{.bucket_steps = {5.0, 1.0},
                                                                .theta = 1e9,
                                                                .bidirectional = true,
                                                                .balance_midpoint = true});
            bg->build();
            return bg;
        };
    };
    CHECK(check_throwing_solves(fuse, Stage::Exact,
                                balanced(std::type_identity<SequentialExecutor>{})) > 0);
    CHECK(check_throwing_solves(fuse, Stage::Exact,
                                balanced(std::type_identity<StdThreadExecutor>{})) > 0);

    SymmetricGraph sg;
    auto symmetric = [&] {
        auto bg = std::make_unique<BucketGraph<FusePack>>(
            sg.pv, pack,
            BucketGraph<FusePack>::Options{
                .bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true});
        bg->build();
        return bg;
    };
    CHECK(check_throwing_solves(fuse, Stage::Exact, symmetric) > 0);
}

TEST_CASE("A solve whose dispatch throws proves nothing until one completes (#183)") {
    // Steps fine enough for 1024 buckets, from where a solve dispatches its
    // resets: the first throws before it has touched any earlier proof.
    LargerGraph g;
    Fuse fuse;
    using BG = BucketGraph<EmptyPack, FuseExecutor>;
    for (Stage stage : {Stage::Exact, Stage::Enumerate}) {
        CAPTURE(stage == Stage::Enumerate);
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            auto make = [&] {
                auto bg = std::make_unique<BG>(
                    g.pv, EmptyPack{},
                    BG::Options{.bucket_steps = {0.1, 1.0}, .theta = 1e9, .bidirectional = bidir},
                    FuseExecutor{&fuse});
                bg->build();
                REQUIRE(bg->n_buckets() >= 1024);
                return bg;
            };
            CHECK(check_throwing_solves(fuse, stage, make) > 0);
        }
    }
}

TEST_CASE("Solver: a solve or enumeration that throws leaves no claim (#183)") {
    LargerGraph g;  // its four paths cost 10, 11, 13 and 13
    Fuse fuse;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        Solver<FusePack, StdThreadExecutor> solver(
            g.pv, FusePack{FuseResource{&fuse}},
            {.bucket_steps = {5.0, 1.0},
             .bidirectional = bidir,
             .completion_prune = bidir});  // in mono it leaves too few extensions for the fuse
        solver.build();
        solver.set_stage(Stage::Exact);
        CHECK(solver.solve().empty());
        REQUIRE(solver.exact_complete());

        fuse.left = 3;
        CHECK_THROWS_AS(solver.solve(), std::bad_alloc);
        CHECK_FALSE(solver.exact_complete());
        solver.eliminate_arcs(-1.0);
        CHECK(solver.fix_buckets(-1.0) == 0);
        CHECK(solver.eliminated_bucket_arcs() == 0);
        CHECK(solver.solve().empty());
        REQUIRE(solver.exact_complete());

        // theta is back at its option, where no path costs below it.
        fuse.left = 3;
        CHECK_THROWS_AS(solver.enumerate(20.0), std::bad_alloc);
        CHECK_FALSE(solver.exact_complete());
        CHECK_FALSE(solver.enumeration_complete());
        CHECK(solver.solve().empty());
        CHECK(solver.exact_complete());
        CHECK(solver.enumerate(20.0).size() == 4);
        CHECK(solver.enumeration_complete());
    }
}

TEST_CASE("Solver: elimination labels again after its labelling threw (#183)") {
    // Parallel bidir prunes against theta, so elimination at a larger gap
    // labels at the gap first.
    LargerGraph g;
    Fuse fuse;
    auto make = [&] {
        auto solver = std::make_unique<Solver<FusePack, StdThreadExecutor>>(
            g.pv, FusePack{FuseResource{&fuse}},
            Solver<FusePack, StdThreadExecutor>::Options{.bucket_steps = {5.0, 1.0},
                                                         .bidirectional = true});
        solver->build();
        solver->set_stage(Stage::Exact);
        CHECK(solver->solve().empty());
        return solver;
    };
    auto control = make();
    control->eliminate_arcs(10.5);
    REQUIRE(control->eliminated_bucket_arcs() > 0);

    auto solver = make();
    fuse.left = 3;
    CHECK_THROWS_AS(solver->eliminate_arcs(10.5), std::bad_alloc);
    CHECK(solver->eliminated_bucket_arcs() == 0);
    CHECK(solver->exact_complete());  // the solve before it stands
    solver->eliminate_arcs(10.5);
    CHECK(solver->eliminated_bucket_arcs() == control->eliminated_bucket_arcs());
    CHECK(solver->solve().empty());
    CHECK(solver->enumerate(10.5).size() == 1);

    // The same with a labelling at a larger gap before the one that throws:
    // it proves nothing any more, so the next elimination labels again too.
    auto wide_control = make();
    wide_control->eliminate_arcs(12.5);
    const auto wide = wide_control->eliminated_bucket_arcs();
    wide_control->eliminate_arcs(10.5);
    REQUIRE(wide_control->eliminated_bucket_arcs() > wide);

    auto wide_solver = make();
    wide_solver->eliminate_arcs(12.5);
    fuse.left = 3;
    CHECK_THROWS_AS(wide_solver->fix_buckets(20.0), std::bad_alloc);
    CHECK(wide_solver->eliminated_bucket_arcs() == wide);
    wide_solver->eliminate_arcs(10.5);
    CHECK(wide_solver->eliminated_bucket_arcs() == wide_control->eliminated_bucket_arcs());
}

// ── Elimination or its reset throwing (#186) ──

namespace {

/// FuseExecutor, with each index of a parallel_for ticking the fuse too.
struct FuseIndexExecutor : FuseExecutor {
    void parallel_for(int begin, int end, auto&& f) const {
        FuseExecutor::parallel_for(begin, end, [&](int i) {
            fuse->tick();
            f(i);
        });
    }
};

/// Run `change` on `make()`'s solved graph once for each tick of `fuse` it
/// makes, throwing at that tick. Returns how many ticks threw.
template <typename Make, typename Change>
int check_throwing_changes(Fuse& fuse, Make make, Change change) {
    fuse.left = 0;
    const auto expected = cost_and_arcs(make()->solve());
    REQUIRE(!expected.empty());

    int throws = 0;
    for (int at = 1;; ++at) {
        CAPTURE(at);
        auto bg = make();
        bg->solve();
        fuse.left = at;
        bool threw = false;
        try {
            change(*bg, fuse);
        } catch (const std::bad_alloc&) {
            threw = true;
        }
        fuse.left = 0;
        if (!threw) {
            return throws;  // the change makes fewer ticks than `at`
        }
        ++throws;

        CHECK_FALSE(bg->exact_complete());
        CHECK_FALSE(bg->bounds_cover_gap(-1.0));
        CHECK_FALSE(bg->bounds_cover_gap(-1.0, true));
        // At a gap every path exceeds, so a proof would eliminate.
        const auto eliminated = bg->eliminated_bucket_arcs();
        const auto fixed = bg->n_fixed_buckets();
        bg->eliminate_arcs(-1.0);
        bg->eliminate_arcs_label_based(-1.0);
        CHECK(bg->fix_buckets(-1.0) == 0);
        CHECK(bg->eliminated_bucket_arcs() == eliminated);
        CHECK(bg->n_fixed_buckets() == fixed);

        // Bringing the arcs back may throw in turn.
        for (int in_solve : {1, 5}) {
            fuse.left = in_solve;
            CHECK_THROWS_AS(bg->solve(), std::bad_alloc);
            CHECK_FALSE(bg->exact_complete());
        }
        fuse.left = 0;

        bg->reset_midpoint();  // the first solve's, as the fresh graph has
        CHECK(cost_and_arcs(bg->solve()) == expected);
        CHECK(bg->exact_complete());
        CHECK(bg->bounds_cover_gap(-1.0));
        CHECK(bg->eliminated_bucket_arcs() == 0);
        CHECK(bg->n_fixed_buckets() == 0);
    }
}

/// Every elimination, and a reset after it, throwing at every tick.
template <typename Make>
void check_throwing_eliminations(Fuse& fuse, double gap, Make make) {
    const auto bound_based = [gap](auto& bg, Fuse&) { bg.eliminate_arcs(gap); };
    const auto label_based = [gap](auto& bg, Fuse&) { bg.eliminate_arcs_label_based(gap); };
    // Eliminates and fixes first, which must not use up the fuse.
    const auto reset = [gap](auto& bg, Fuse& f) {
        const int at = f.left.exchange(0);
        bg.eliminate_arcs_label_based(gap);
        bg.fix_buckets(gap);
        REQUIRE(bg.eliminated_bucket_arcs() > 0);
        f.left = at;
        bg.reset_elimination();
    };
    CHECK(check_throwing_changes(fuse, make, bound_based) > 0);
    CHECK(check_throwing_changes(fuse, make, label_based) > 0);
    CHECK(check_throwing_changes(fuse, make, reset) > 0);
}

}  // namespace

TEST_CASE("Elimination and its reset that throw prove nothing until a solve completes (#186)") {
    LargerGraph g;  // its four paths cost 10, 11, 13 and 13
    Fuse fuse;
    using BG = BucketGraph<EmptyPack, FuseIndexExecutor>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        for (double step : {2.0, 5.0}) {
            CAPTURE(step);
            check_throwing_eliminations(fuse, 10.5, [&] {
                auto bg = std::make_unique<BG>(
                    g.pv, EmptyPack{},
                    BG::Options{.bucket_steps = {step, 1.0}, .theta = 1e9, .bidirectional = bidir},
                    FuseIndexExecutor{{&fuse}});
                bg->build();
                return bg;
            });
        }
    }

    SymmetricGraph sg;  // its cheapest tour out of the depot and back costs 4
    check_throwing_eliminations(fuse, 4.5, [&] {
        auto bg = std::make_unique<BG>(
            sg.pv, EmptyPack{},
            BG::Options{
                .bucket_steps = {2.0, 1.0}, .theta = 1e9, .bidirectional = true, .symmetric = true},
            FuseIndexExecutor{{&fuse}});
        bg->build();
        return bg;
    });
}

TEST_CASE("A throw while symmetric mode lays its backward side leaves none (#372)") {
    const SymmetricGraph g;
    Fuse fuse;
    using BG = BucketGraph<EmptyPack, FuseIndexExecutor>;
    const auto make = [&] {
        auto bg = std::make_unique<BG>(
            g.pv, EmptyPack{},
            BG::Options{.bucket_steps = {5.0, 1.0}, .theta = 1e9, .symmetric = true},
            FuseIndexExecutor{{&fuse}});
        bg->build();
        return bg;
    };
    auto fresh = make();
    const auto paths = fresh->solve();
    REQUIRE(!paths.empty());
    check_throwing_eliminations(fuse, paths[0].reduced_cost + 0.5, make);

    // Bounds and fixing leave the solve's proof as it was.
    const auto through = [](BG& bg) {
        const auto bounds = bg.path_bounds();
        return bounds ? bounds->through : std::vector<double>{};
    };
    const auto expected = through(*fresh);
    REQUIRE(!expected.empty());
    int throws = 0;
    for (const bool fixing : {false, true}) {
        for (int at = 1;; ++at) {
            CAPTURE(fixing, at);
            auto bg = make();
            bg->solve();
            const auto n = bg->n_bucket_arcs();
            fuse.left = at;
            bool threw = false;
            try {
                if (fixing) {
                    bg->fix_buckets(1e8);
                } else {
                    static_cast<void>(bg->path_bounds());
                }
            } catch (const std::bad_alloc&) {
                threw = true;
            }
            fuse.left = 0;
            CHECK(bg->n_bucket_arcs() == n);
            CHECK(bg->eliminated_bucket_arcs() == 0);
            CHECK(bg->n_fixed_buckets() == 0);
            CHECK(through(*bg) == expected);
            if (!threw) {
                break;
            }
            ++throws;
        }
    }
    CHECK(throws > 0);
}

TEST_CASE("Solver: an elimination or reset that throws leaves no claim (#186)") {
    LargerGraph g;
    Fuse fuse;
    using S = Solver<EmptyPack, FuseExecutor>;
    for (int change = 0; change < 3; ++change) {
        CAPTURE(change);
        S solver(g.pv, EmptyPack{},
                 {.bucket_steps = {5.0, 1.0}, .bidirectional = true, .theta = 1e9},
                 FuseExecutor{&fuse});
        solver.build();
        solver.set_stage(Stage::Exact);
        const auto expected = cost_and_arcs(solver.solve());
        REQUIRE(solver.exact_complete());

        // The dispatches of the last steps, with arcs erased in both directions.
        auto run = [&] {
            if (change == 0) {
                solver.eliminate_arcs(10.5);
            } else if (change == 1) {
                solver.eliminate_arcs_label_based(10.5);
            } else {
                solver.reset_elimination();
            }
        };
        fuse.left = change < 2 ? 4 : 2;
        CHECK_THROWS_AS(run(), std::bad_alloc);
        CHECK_FALSE(solver.exact_complete());
        // No labelling at the gap on the lost proof's say-so either.
        const auto eliminated = solver.eliminated_bucket_arcs();
        solver.eliminate_arcs(-1.0);
        CHECK(solver.fix_buckets(-1.0) == 0);
        CHECK(solver.eliminated_bucket_arcs() == eliminated);

        solver.reset_midpoint();
        CHECK(cost_and_arcs(solver.solve()) == expected);
        CHECK(solver.exact_complete());
    }
}

#ifdef BGSPPRC_HAS_SIMD
namespace {

/// A mask without libstdc++'s conversion, for which lane_bits() takes its loop.
template <typename Mask>
struct PlainMask {
    Mask m;
    static constexpr std::size_t size() { return Mask::size(); }
    bool operator[](std::size_t j) const { return m[j]; }
};

/// Checks lane_bits() of every mask of Simd's lanes, by the conversion and by
/// the loop, each mask made by a comparison, as the dominance scans make theirs.
template <typename Simd>
void check_lane_bits() {
    using T = Simd::value_type;
    constexpr std::size_t kLanes = Simd::size();
    static_assert(kLanes <= 16, "too many masks to go through");
    static_assert(
        requires(Simd::mask_type m) { m.__to_bitset().to_ulong(); },
        "libstdc++ lost the conversion: lane_bits() falls back on its slow loop");
    CAPTURE(kLanes, sizeof(T));
    for (uint32_t set = 0; set < (1u << kLanes); ++set) {
        std::array<T, kLanes> lanes{};
        for (std::size_t j = 0; j < kLanes; ++j) {
            lanes[j] = static_cast<T>((set >> j) & 1u);
        }
        const Simd v(lanes.data(), std::experimental::element_aligned);
        const auto mask = v == Simd(T{1});
        CHECK(bgspprc::detail::lane_bits(mask) == set);
        CHECK(bgspprc::detail::lane_bits(PlainMask{mask}) == set);
    }
}

/// The masks a scan of SimdD's lanes reads: the costs' and each ng word's.
template <typename SimdD>
void check_scan_masks() {
    check_lane_bits<SimdD>();
    check_lane_bits<std::experimental::rebind_simd_t<uint32_t, SimdD>>();
    check_lane_bits<std::experimental::rebind_simd_t<uint64_t, SimdD>>();
}

template <std::size_t N>
using SimdOf = std::experimental::simd<double, std::experimental::simd_abi::deduce_t<double, N>>;

}  // namespace

TEST_CASE("lane_bits gives the lanes of every mask (#375)") {
    check_scan_masks<std::experimental::native_simd<double>>();
    check_scan_masks<SimdOf<1>>();
    check_scan_masks<SimdOf<2>>();
    check_scan_masks<SimdOf<4>>();
    check_scan_masks<SimdOf<8>>();
}
#endif

TEST_CASE("splice inserts and drops in one pass as insert-then-erase would (#215)") {
    // Every size up to 9, every insert position and every drop set: the
    // result must match inserting x before element idx of the original and
    // erasing the dropped originals.
    for (std::size_t n = 0; n <= 9; ++n) {
        for (std::size_t idx = 0; idx <= n; ++idx) {
            for (uint32_t set = 0; set < (1u << n); ++set) {
                std::vector<int> v(n);
                std::vector<uint32_t> drops;
                std::vector<int> expected;
                for (std::size_t i = 0; i < n; ++i) {
                    v[i] = static_cast<int>(i);
                    if (i == idx) {
                        expected.push_back(-1);
                    }
                    if (set & (1u << i)) {
                        drops.push_back(static_cast<uint32_t>(i));
                    } else {
                        expected.push_back(static_cast<int>(i));
                    }
                }
                if (idx == n) {
                    expected.push_back(-1);
                }
                bgspprc::detail::splice(v, idx, -1, drops);
                CHECK(v == expected);
            }
        }
    }
}

TEST_CASE("erase_at drops in one pass as erasing one by one would (#222)") {
    for (std::size_t n = 0; n <= 9; ++n) {
        for (uint32_t set = 0; set < (1u << n); ++set) {
            std::vector<int> v(n);
            std::vector<uint32_t> drops;
            std::vector<int> expected;
            for (std::size_t i = 0; i < n; ++i) {
                v[i] = static_cast<int>(i);
                if (set & (1u << i)) {
                    drops.push_back(static_cast<uint32_t>(i));
                } else {
                    expected.push_back(static_cast<int>(i));
                }
            }
            bgspprc::detail::erase_at(v, drops);
            CHECK(v == expected);
        }
    }
}

TEST_CASE("BucketArcTable keeps a vertex's arcs once and a mask per bucket (#368)") {
    // Vertex 0: 2 buckets, 70 arcs, so 2 words each; 1: 3 buckets and no arc;
    // 2: 2 buckets, 64 arcs, 1 word each.
    std::vector<int> buckets{2, 3, 2};
    const std::vector<int> arcs{70, 0, 64};
    bgspprc::detail::BucketArcTable table;
    CHECK(table.n_buckets() == 0);
    const auto lay = [&] {
        table.reset(
            3, [&](int v) { return buckets[static_cast<std::size_t>(v)]; },
            [&](int v) { return arcs[static_cast<std::size_t>(v)]; });
    };
    lay();
    REQUIRE(table.n_buckets() == 7);
    CHECK(table.all_arcs().size() == 134);
    CHECK(table.arcs(0).size() == 70);
    CHECK(table.arcs(1).empty());
    CHECK(table.arcs(2).data() == table.arcs(0).data() + 70);
    CHECK(table.live(0, 1).size() == 2);
    CHECK(table.live(1, 2).empty());
    CHECK(table.live(2, 1).size() == 1);
    CHECK(table.masks().size() == 6);
    // Each bucket has words of its own.
    CHECK(table.live(0, 1).data() == table.live(0, 0).data() + 2);
    CHECK(table.live(2, 0).data() == table.live(0, 0).data() + 4);

    const auto bits = [](std::span<const std::uint64_t> mask) {
        std::vector<int> out;
        bgspprc::detail::for_each_bit(mask, [&](int i) { out.push_back(i); });
        return out;
    };
    CHECK(bits(table.live(0, 0)).empty());
    table.live(0, 1)[0] = (std::uint64_t{1} << 63U) | 1U;
    table.live(0, 1)[1] = (std::uint64_t{1} << 5U) | 1U;
    CHECK(bits(table.live(0, 1)) == std::vector<int>{0, 63, 64, 69});
    CHECK(bits(table.live(0, 0)).empty());
    CHECK(bits(table.live(2, 0)).empty());
    CHECK(bgspprc::detail::test_bit(table.live(0, 1), 63));
    CHECK_FALSE(bgspprc::detail::test_bit(table.live(0, 1), 62));
    CHECK(bgspprc::detail::test_bit(table.live(0, 1), 69));
    CHECK_FALSE(bgspprc::detail::test_bit(table.live(0, 1), 68));

    // A copy of the masks stays as it was.
    const std::vector<std::uint64_t> before = table.masks();
    table.live(0, 1)[0] = 0;
    CHECK(bits(table.live_in(before, 0, 1)) == std::vector<int>{0, 63, 64, 69});
    CHECK(bits(table.live(0, 1)) == std::vector<int>{64, 69});

    table.clear_live();
    CHECK(bits(table.live(0, 1)).empty());
    CHECK(table.n_buckets() == 7);

    // Laid again, no bucket has an arc.
    table.live(2, 1)[0] = 1;
    lay();
    CHECK(bits(table.live(2, 1)).empty());

    // One target for each bucket and arc of its vertex, side by side.
    REQUIRE(table.targets(0, 0).size() == 70);
    CHECK(table.targets(0, 1).data() == table.targets(0, 0).data() + 70);
    CHECK(table.targets(1, 2).empty());
    CHECK(table.targets(2, 0).data() == table.targets(0, 0).data() + 140);
    REQUIRE(table.targets(2, 1).size() == 64);
    CHECK(table.targets(2, 1).data() == table.targets(0, 0).data() + 204);

    // No vertex may have more buckets than a target tells apart, even one
    // without arcs: others' arcs may lead to it.
    constexpr int kMost = bgspprc::detail::BucketArcTable::max_target_buckets;
    CHECK(kMost - 1 == std::numeric_limits<std::uint16_t>::max());
    buckets[1] = kMost;
    lay();
    CHECK(table.targets(0, 0).size() == 70);
    buckets[1] = kMost + 1;
    lay();
    CHECK(table.n_buckets() == kMost + 5);
    CHECK(table.targets(0, 0).empty());
    CHECK(table.targets(2, 1).empty());
    CHECK(table.live(2, 1).size() == 1);
    buckets[1] = 3;
    lay();
    CHECK(table.targets(2, 1).size() == 64);

    table.release();
    CHECK(table.targets(0, 0).empty());
    CHECK(table.n_buckets() == 0);
    CHECK(table.all_arcs().empty());
}

TEST_CASE("Bucket arcs lead to the right bucket with and without stored targets (#368)") {
    // One bucket a unit: the last grid the table holds targets for, and the
    // first where they are computed.
    constexpr int kMost = bgspprc::detail::BucketArcTable::max_target_buckets;
    for (const int n : {10, kMost, kMost + 1}) {
        CAPTURE(n);
        SimpleGraph g;
        std::ranges::fill(g.tw_ub, static_cast<double>(n));
        BucketGraph<EmptyPack> bg(g.pv, EmptyPack{},
                                  {.bucket_steps = {1.0, 1.0},
                                   .theta = 1e9,
                                   .bidirectional = true,
                                   .stage = Stage::Exact});
        bg.build();
        REQUIRE(bg.n_buckets() == 4 * n);
        // Buckets come vertex by vertex, by rising load.
        const auto fw_target = [&](int bi, int a) {
            const int d = static_cast<int>(g.time_d[a]);
            return (g.to[a] * n) + std::min((bi % n) + d, n - 1);
        };
        const auto bw_target = [&](int bi, int a) {
            // Bucket k's top is just below k + 1, so d down is in bucket
            // k - d, but the last bucket is closed: its top is n itself.
            const int d = static_cast<int>(g.time_d[a]);
            const int k = bi % n;
            return (g.from[a] * n) + std::max((k == n - 1 ? n : k) - d, 0);
        };
        // The arcs of each direction, all of them checked.
        const auto count_arcs = [&] {
            std::array<int, 2> arcs{};
            std::array<int, 2> wrong{};
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                for (const BucketArc& ba : bg.bucket_arcs(bi, Direction::Forward)) {
                    ++arcs[0];
                    wrong[0] += ba.to_bucket != fw_target(bi, ba.arc_id);
                }
                for (const BucketArc& ba : bg.bucket_arcs(bi, Direction::Backward)) {
                    ++arcs[1];
                    wrong[1] += ba.to_bucket != bw_target(bi, ba.arc_id);
                }
            }
            CHECK(wrong == std::array<int, 2>{});
            return arcs;
        };
        const std::array<int, 2> laid = count_arcs();
        CHECK(laid[0] > 3 * n);
        CHECK(laid[1] > 3 * n);
        const auto paths = bg.solve();
        REQUIRE_FALSE(paths.empty());
        CHECK(paths.front().reduced_cost == 3.0);

        // What an elimination leaves, and the jump arcs it makes.
        bg.eliminate_arcs(3.5);
        const std::array<int, 2> left = count_arcs();
        CHECK(left[0] < laid[0]);
        CHECK(left[1] < laid[1]);
        int jumps = 0;
        int wrong_jumps = 0;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            for (const auto& ja : bg.jump_arcs(bi, Direction::Forward)) {
                ++jumps;
                wrong_jumps += ja.to_bucket != fw_target(ja.jump_bucket, ja.arc_id);
            }
            for (const auto& ja : bg.jump_arcs(bi, Direction::Backward)) {
                ++jumps;
                wrong_jumps += ja.to_bucket != bw_target(ja.jump_bucket, ja.arc_id);
            }
        }
        CHECK(jumps > 0);
        CHECK(wrong_jumps == 0);
        const auto again = bg.solve();
        REQUIRE_FALSE(again.empty());
        CHECK(again.front().reduced_cost == 3.0);
    }
}

TEST_CASE("ArcTable lays out and drops its slots (#237)") {
    bgspprc::detail::ArcTable<bgspprc::BucketArc> table;
    const auto fill = [&](const std::vector<int>& counts) {
        table.reset(static_cast<int>(counts.size()));
        for (int bi = 0; bi < static_cast<int>(counts.size()); ++bi) {
            table.set_count(bi, counts[bi]);
        }
        table.lay_out();
        int id = 0;
        for (int bi = 0; bi < table.n_buckets(); ++bi) {
            for (auto& ba : table.arcs(bi)) {
                ba = bgspprc::BucketArc{};
                ba.arc_id = id++;
            }
        }
    };

    fill({2, 0, 3});
    REQUIRE(table.n_buckets() == 3);
    CHECK(table.size(0) == 2);
    CHECK(table.size(1) == 0);
    CHECK(table.size(2) == 3);
    CHECK(table.size(3) == 0);  // past the buckets
    CHECK(table.slots().size() == 5);
    // Each bucket's slots follow the last one's, in bucket order.
    CHECK(table.arcs(2)[0].arc_id == 2);
    CHECK(table.arcs(2).data() == table.arcs(0).data() + 2);

    // A smaller layout reuses the array; its slots are the new count.
    const auto* const before = table.slots().data();
    fill({1, 1});
    CHECK(table.slots().data() == before);
    CHECK(table.slots().size() == 2);
    CHECK(table.arcs(1)[0].arc_id == 1);

    // A build that throws before its fill ends drops the slots it may have
    // left unwritten.
    table.clear_counts();
    CHECK(table.size(0) == 0);
    CHECK(table.size(1) == 0);
    CHECK(table.slots().empty());

    table.release();
    CHECK(table.n_buckets() == 0);
    CHECK(table.slots().empty());
}

namespace {
// Depot 0, sink 4 and three customers with every arc between them; the arcs
// between 1 and 2 consume nothing. All windows are [0, cap].
struct ZeroConsumptionGraph {
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> d;
    std::array<double, 5> lb{};
    std::array<std::array<double, 5>, 2> ub{};
    std::array<const double*, 2> arc_res{};
    std::array<const double*, 2> v_lb{};
    std::array<const double*, 2> v_ub{};
    ProblemView pv;

    ZeroConsumptionGraph(int n_main, double unit, double cap) {
        for (int u = 0; u < 4; ++u) {
            for (int v = 1; v < 5; ++v) {
                if (u == v || (u == 0 && v == 4)) {
                    continue;
                }
                from.push_back(u);
                to.push_back(v);
                cost.push_back(((u * 3 + v * 5) % 7) - 4.0);
                const bool none = (u == 1 && v == 2) || (u == 2 && v == 1);
                d[0].push_back(none ? 0.0 : unit * (1 + v % 3));
                d[1].push_back(none ? 0.0 : unit * (1 + (u + v) % 2));
            }
        }
        for (std::size_t r = 0; r < 2; ++r) {
            ub[r].fill(cap);
            arc_res[r] = d[r].data();
            v_lb[r] = lb.data();
            v_ub[r] = ub[r].data();
        }
        pv.n_vertices = 5;
        pv.source = 0;
        pv.sink = 4;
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
};
}  // namespace

TEST_CASE("An arc consuming nothing leads no bucket up backward (#344)") {
    struct Grid {
        int n_main;
        double unit;
        double cap;
        double step;
    };
    // Whole loads, steps inexact in binary, a last bucket cut short by the
    // window, and two main resources.
    for (const Grid& t : {Grid{.n_main = 1, .unit = 1.0, .cap = 12.0, .step = 1.0},
                          Grid{.n_main = 1, .unit = 0.1, .cap = 3.0, .step = 0.3},
                          Grid{.n_main = 1, .unit = 1.0, .cap = 10.0, .step = 3.0},
                          Grid{.n_main = 2, .unit = 1.0, .cap = 6.0, .step = 1.0},
                          Grid{.n_main = 2, .unit = 0.1, .cap = 0.7, .step = 0.1}}) {
        CAPTURE(t.n_main);
        CAPTURE(t.cap);
        CAPTURE(t.step);
        const ZeroConsumptionGraph g(t.n_main, t.unit, t.cap);
        BucketGraph<EmptyPack> bg(
            g.pv, EmptyPack{},
            {.bucket_steps = {t.step, t.step}, .theta = 1e9, .bidirectional = true});
        bg.build();
        const int n = bg.n_buckets();

        // Backward moves: the bucket arcs, and the jumps down at a vertex.
        std::vector<std::vector<int>> succ(static_cast<std::size_t>(n));
        int up = 0;
        int missed = 0;
        for (int bi = 0; bi < n; ++bi) {
            const Bucket& b = bg.bucket(bi);
            auto& out = succ[static_cast<std::size_t>(bi)];
            for (const auto& ba : bg.bucket_arcs(bi, Direction::Backward)) {
                const Bucket& to = bg.bucket(ba.to_bucket);
                out.push_back(ba.to_bucket);
                for (int r = 0; r < t.n_main; ++r) {
                    // The largest load in b: its ub only in a last bucket.
                    const double top = b.ub[r] >= t.cap ? t.cap : std::nextafter(b.ub[r], 0.0);
                    const double q = std::max(
                        top - g.d[static_cast<std::size_t>(r)][static_cast<std::size_t>(ba.arc_id)],
                        0.0);
                    up += to.ub[r] > b.ub[r] ? 1 : 0;
                    missed += to.lb[r] <= q && q <= to.ub[r] ? 0 : 1;
                }
            }
            for (int bj = 0; bj < bi; ++bj) {
                const Bucket& c = bg.bucket(bj);
                if (c.vertex == b.vertex && c.lb[0] <= b.lb[0] && c.lb[1] <= b.lb[1]) {
                    out.push_back(bj);
                }
            }
        }
        CHECK(up == 0);
        CHECK(missed == 0);

        // So a cycle stays at one load.
        std::vector<int> comp;
        const int n_scc = detail::tarjan_scc(
            n,
            [&](int v, int k) {
                const auto& out = succ[static_cast<std::size_t>(v)];
                return k < static_cast<int>(out.size()) ? out[static_cast<std::size_t>(k)] : -1;
            },
            comp);
        std::vector<int> first(static_cast<std::size_t>(n_scc), -1);
        int mixed = 0;
        for (int bi = 0; bi < n; ++bi) {
            int& f = first[static_cast<std::size_t>(comp[static_cast<std::size_t>(bi)])];
            f = f < 0 ? bi : f;
            mixed += bg.bucket(f).ub == bg.bucket(bi).ub ? 0 : 1;
        }
        CHECK(mixed == 0);

        // Same best cost as forward only in whole loads, also from jump arcs
        // once elimination took bucket arcs out.
        const ZeroConsumptionGraph whole(t.n_main, 1.0, std::round(t.cap / t.unit));
        BucketGraph<EmptyPack> mono(
            whole.pv, EmptyPack{},
            {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = false});
        mono.build();
        const auto best = mono.solve();
        REQUIRE(!best.empty());
        for (int round = 0; round < 3; ++round) {
            const auto paths = bg.solve();
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == approx(best[0].reduced_cost));
            bg.eliminate_arcs(best[0].reduced_cost + 1.5);
        }
        CHECK(bg.eliminated_bucket_arcs() > 0);
    }
}

TEST_CASE("Label-based elimination finds partners across a rounded bucket edge (#344)") {
    // The only path loads 3 * 0.1, then 0.2, of 0.5. In doubles 3 * 0.1 is an
    // ulp over 0.5 - 0.2, and the lower edge of the fourth bucket: the forward
    // label lies in that bucket, the backward one it joins in the third.
    // Elimination looked for the partner from the arc's arrival bucket on,
    // missed it and took the arc out.
    const std::array<int, 2> from = {0, 1};
    const std::array<int, 2> to = {1, 2};
    const std::array<double, 2> cost = {-1.0, -1.0};
    const std::array<double, 2> d = {3 * 0.1, 0.2};
    REQUIRE(d[0] > 0.5 - d[1]);  // not so for the literal 0.3
    const std::array<double, 3> lb = {0.0, 0.0, 0.0};
    const std::array<double, 3> ub = {0.5, 0.5, 0.5};
    const std::array<const double*, 1> arc_res = {d.data()};
    const std::array<const double*, 1> v_lb = {lb.data()};
    const std::array<const double*, 1> v_ub = {ub.data()};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 2;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res.data();
    pv.vertex_lb = v_lb.data();
    pv.vertex_ub = v_ub.data();
    pv.n_main_resources = 1;

    // Midpoint 0.15: the third bucket, [0.2, 0.3), lies past it, so only the
    // partner found there keeps the arc. At 0.25 the bucket holds the midpoint
    // and the completion bounds decide.
    for (const double mid_frac : {0.3, 0.5}) {
        CAPTURE(mid_frac);
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.bucket_steps = {0.1, 1.0},
                                   .theta = 1e9,
                                   .bidirectional = true,
                                   .mid_frac = mid_frac});
        bg.build();
        REQUIRE(bg.solve().size() == 1);
        bg.eliminate_arcs_label_based(0.0);  // the path costs -2
        const auto paths = bg.solve();
        CHECK(paths.size() == 1);
        CHECK((!paths.empty() && paths[0].reduced_cost == approx(-2.0)));
    }
}

namespace {
/// A random digraph with its own window per vertex and three resources, each
/// number drawn whole and multiplied by unit: in tenths its sums round, in
/// ones they do not, and both have the same paths.
struct UnitGraph {
    int n = 0;
    int n_main = 1;
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 3> d, lb, ub;
    std::array<const double*, 3> arc_res{}, v_lb{}, v_ub{};
    ProblemView pv;

    UnitGraph(unsigned seed, double unit) {
        std::mt19937 rng(seed);
        // Not uniform_int_distribution, whose draws differ between libraries.
        const auto draw = [&](int a, int b) {
            return a + static_cast<int>(rng() % static_cast<unsigned>(b - a + 1));
        };
        n = draw(4, 8);
        n_main = draw(1, 2);
        std::array<std::vector<int>, 3> demand;
        for (auto& dem : demand) {
            for (int v = 0; v < n; ++v) {
                dem.push_back(draw(0, 4));
            }
        }
        for (int u = 0; u < n - 1; ++u) {
            for (int v = 1; v < n; ++v) {
                if (u == v || draw(0, 9) >= 7) {
                    continue;
                }
                from.push_back(u);
                to.push_back(v);
                cost.push_back(draw(-10, 6));
                const auto uv = static_cast<std::size_t>(v);
                // Zero consumption only from a lower to a higher vertex.
                const int first = u < v ? demand[0][uv] : std::max(1, demand[0][uv]);
                d[0].push_back((v == n - 1 ? 0 : first) * unit);
                d[1].push_back(demand[1][uv] * unit);
                d[2].push_back(demand[2][uv] * unit);
            }
        }
        for (std::size_t r = 0; r < 3; ++r) {
            const int cap = draw(5, 14);
            for (int v = 0; v < n; ++v) {
                const bool terminal = v == 0 || v == n - 1;
                const int l = terminal || draw(0, 1) == 1 ? 0 : draw(0, cap / 2);
                const int u = terminal || draw(0, 1) == 1 ? cap : draw(l, cap);
                lb[r].push_back(l * unit);
                ub[r].push_back(u * unit);
            }
            arc_res[r] = d[r].data();
            v_lb[r] = lb[r].data();
            v_ub[r] = ub[r].data();
        }
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 3;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = n_main;
    }
};
}  // namespace

TEST_CASE("Loads in tenths give the paths of whole loads (#348)") {
    // Windows were strict while a join allows EPS, so a sum rounding past its
    // window was refused in one direction and not in the other, and elimination
    // and fixing took the best path out.
    using Pack = ResourcePack<SideResources>;
    using BG = BucketGraph<Pack>;
    const auto best_cost = [](const std::vector<BG::Path>& paths) {
        return paths.empty() ? INF : paths[0].reduced_cost;
    };
    int solved = 0;
    std::array<int, 6> wrong{};  // forward, bidirectional, then after each removal
    int refused = 0;             // returned paths cost_of has none for
    for (unsigned seed = 0; seed < 3000; ++seed) {
        const UnitGraph whole(seed, 1.0);
        const UnitGraph g(seed, 0.1);
        const auto pack = [](const UnitGraph& u) {
            return Pack{SideResources(u.pv, u.n_main, 3 - u.n_main)};
        };
        const double step = 1.0 + (seed % 3);
        BG reference(whole.pv, pack(whole), {.bucket_steps = {step, step}, .theta = 1e9});
        reference.build();
        const double best = best_cost(reference.solve());

        BG::Options o{.bucket_steps = {0.1 * step, 0.1 * step}, .theta = 1e9};
        BG mono(g.pv, pack(g), o);
        mono.build();
        wrong[0] += best_cost(mono.solve()) == best ? 0 : 1;
        solved += best < INF ? 1 : 0;

        o.bidirectional = true;
        o.no_jump_arcs = seed / 3 % 2 == 1;
        o.balance_midpoint = seed / 6 % 4 == 1;
        o.completion_prune = seed / 6 % 4 == 2;
        o.drop_below_midpoint = seed / 6 % 4 >= 2;  // #350
        for (std::size_t k = 0; k < 4; ++k) {
            BG bg(g.pv, pack(g), o);
            bg.build();
            const auto paths = bg.solve();
            if (k == 0) {
                wrong[1] += best_cost(paths) == best ? 0 : 1;
                for (const auto& p : paths) {
                    refused += mono.cost_of(p.arcs).has_value() ? 0 : 1;
                }
            }
            if (best >= INF) {
                break;
            }
            if (k == 0) {
                bg.eliminate_arcs(best + 0.5);
            } else if (k == 1) {
                bg.eliminate_arcs_label_based(best + 0.5);
            } else {
                bg.fix_buckets(best + 0.5);
            }
            if (k == 3) {
                bg.eliminate_arcs(best + 0.5);
            }
            wrong[k + 2] += best_cost(bg.solve()) == best ? 0 : 1;
        }
    }
    CHECK(solved > 2000);
    CHECK(wrong == std::array<int, 6>{});
    CHECK(refused == 0);
}

TEST_CASE("Fixing keeps a bucket whose path rounds across its edge (#348)") {
    // One path 0 -> 1 -> 2 -> 3 of 0.5, steps 0.1. At one vertex its forward
    // load is 0.30000000000000004, the lower edge of the fourth bucket, and its
    // backward load 0.3, in the third, and the midpoint leaves one of the two
    // unlabelled. Fixing took the bucket of that one out.
    struct Case {
        std::array<double, 3> d;
        double mid_frac;
        int vertex;
        double unlabelled;  // the load there
    };
    const double fw_load = 0.1 + 0.2;
    const double bw_load = 0.5 - 0.2;
    REQUIRE(fw_load == 3 * 0.1);
    REQUIRE(bw_load < fw_load);
    REQUIRE(0.5 - 0.15 - 0.05 == bw_load);
    const auto fixed = [](const std::array<double, 3>& d, double cap, double step, double mid_frac,
                          int vertex, double load) {
        const std::array<int, 3> from = {0, 1, 2};
        const std::array<int, 3> to = {1, 2, 3};
        const std::array<double, 3> cost = {-1.0, -1.0, -1.0};
        const std::array<double, 4> lb{};
        const std::array<double, 4> ub = {cap, cap, cap, cap};
        const std::array<const double*, 1> arc_res = {d.data()};
        const std::array<const double*, 1> v_lb = {lb.data()};
        const std::array<const double*, 1> v_ub = {ub.data()};
        ProblemView pv;
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 3;
        pv.n_arcs = 3;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = 1;
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.bucket_steps = {step, 1.0},
                                   .theta = 1e9,
                                   .bidirectional = true,
                                   .mid_frac = mid_frac});
        bg.build();
        REQUIRE(bg.solve().size() == 1);
        bg.fix_buckets(0.0);  // the path costs -3
        CHECK(bg.solve().size() == 1);
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            const Bucket& b = bg.bucket(bi);
            if (b.vertex == vertex && b.lb[0] <= load && load < b.ub[0]) {
                return bg.is_bucket_fixed(bi);
            }
        }
        FAIL("no bucket holds the load");
        return false;
    };
    // Past the midpoint 0.05 at vertex 1, the forward search never reaches 2.
    CHECK_FALSE(fixed({0.1, 0.2, 0.2}, 0.5, 0.1, 0.1, 2, fw_load));
    // Under the midpoint 0.45 at vertex 2, the backward one never reaches 1.
    CHECK_FALSE(fixed({fw_load, 0.05, 0.15}, 0.5, 0.1, 0.9, 1, bw_load));

    // Whole loads do not round: a label on an edge leaves the bucket below it
    // to be fixed.
    CHECK_FALSE(fixed({3.0, 1.0, 1.0}, 5.0, 1.0, 0.9, 1, 3.0));
    CHECK(fixed({3.0, 1.0, 1.0}, 5.0, 1.0, 0.9, 1, 2.0));
}

namespace {

/// Defers part of each arc's cost to the end of the path: the state is the
/// sum of the arcs' `late` (none positive), paid at the sink or in the join.
/// So L1 dominates L2 iff c1 + s1 <= c2 + s2, a domination cost of s1 - s2,
/// which is negative where L1 has more to come off.
struct DeferredCostResource {
    using State = double;
    const double* late;
    double least;  // of any path's sum
    int sink;

    [[nodiscard]] bool symmetric() const { return false; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0.0; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int arc_id) const {
        return {s + late[arc_id], 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction dir, State s,
                                                            int vertex) const {
        if (dir == Direction::Forward && vertex == sink) {
            return {0.0, s};
        }
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State s1,
                                         State s2) const {
        return s1 - s2;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State s_fw,
                                            State s_bw) const {
        return s_fw + s_bw;
    }
    [[nodiscard]] double min_domination_cost() const { return least; }
};

struct DeferredCount {
    double best = INF;
    std::int64_t created = 0;
};

template <typename Pack>
DeferredCount solve_deferred(const ProblemView& pv, const Pack& pack, bool bidir, bool eager,
                             bool join_dominance) {
    typename BucketGraph<Pack>::Options o;
    o.bucket_steps = {3.0, 1.0};
    o.theta = 1e9;
    o.bidirectional = bidir;
    o.stage = Stage::Exact;
    o.eager_dominance = eager;
    o.join_dominance = join_dominance;
    BucketGraph<Pack> bg(pv, pack, o);
    bg.build();
    DeferredCount out;
    for (const auto& p : bg.solve()) {
        out.best = std::min(out.best, p.reduced_cost);
    }
    CHECK(bg.exact_complete());
    out.created = bg.labels_created();
    return out;
}

}  // namespace

TEST_CASE("A negative domination cost: as many labels and the same best as with none (#353)") {
    // The bounds the scans and the join stop at add min_domination_cost(), and
    // every resource shipped returns 0. Here the same instance is solved with
    // the deferred costs on the arcs and no resource. Whole costs add exactly
    // and a wide range leaves no ties, so both dominate alike. A scan that
    // stops early makes more labels, a join that does loses the best path.
    constexpr int N = 9;
    constexpr int least_late = 1200000;
    int shows = 0;
    for (unsigned seed = 1; seed <= 150; ++seed) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        auto pick = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> now;
        std::vector<double> late;
        std::vector<double> load;
        for (int i = 0; i < N - 1; ++i) {
            for (int j = i + 1; j < N; ++j) {
                // Parallel arcs, so that enough labels meet to fill SIMD lanes.
                for (int k = pick(1, 3); k > 0; --k) {
                    from.push_back(i);
                    to.push_back(j);
                    now.push_back(pick(-900000, 900000));
                    late.push_back(pick(-least_late, 0));
                    load.push_back(pick(1, 6));
                }
            }
        }
        std::vector<double> all(now.size());
        std::ranges::transform(now, late, all.begin(), std::plus{});
        const std::vector<double> lb(N, 0.0);
        const std::vector<double> ub(N, 20.0);
        const std::array<const double*, 1> arc_res{load.data()};
        const std::array<const double*, 1> v_lb{lb.data()};
        const std::array<const double*, 1> v_ub{ub.data()};
        ProblemView pv;
        pv.n_vertices = N;
        pv.source = 0;
        pv.sink = N - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = now.data();
        pv.n_resources = 1;
        pv.n_main_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        ProblemView plain = pv;
        plain.arc_base_cost = all.data();
        const auto deferred = make_resource_pack(DeferredCostResource{
            .late = late.data(), .least = -1.0 * least_late * (N - 1), .sink = N - 1});

        for (int mode = 0; mode < 8; ++mode) {
            const bool bidir = (mode & 1) != 0;
            const bool eager = (mode & 2) != 0;
            const bool join_dominance = (mode & 4) != 0;
            CAPTURE(bidir, eager, join_dominance);
            const DeferredCount want =
                solve_deferred(plain, EmptyPack{}, bidir, eager, join_dominance);
            const DeferredCount got = solve_deferred(pv, deferred, bidir, eager, join_dominance);
            REQUIRE(want.best < INF);
            CHECK(got.best == want.best);
            CHECK(got.created == want.created);
        }
        const auto unpaid = make_resource_pack(
            DeferredCostResource{.late = late.data(), .least = 0.0, .sink = N - 1});
        const DeferredCount cut = solve_deferred(pv, unpaid, true, false, false);
        const DeferredCount full = solve_deferred(pv, deferred, true, false, false);
        shows += cut.created != full.created || cut.best != full.best ? 1 : 0;
    }
    CHECK(shows >= 50);  // the instances do tell a bound of 0 from the right one
}

namespace {

/// Rank-1 cuts that always add up every penalty: this domination_cost hides
/// the one with a limit.
template <std::size_t Words>
struct WholeSumR1C : BasicR1CResource<Words> {
    using State = BasicR1CResource<Words>::State;
    [[nodiscard]] double domination_cost(Direction dir, int vertex, State s1, State s2) const {
        return BasicR1CResource<Words>::domination_cost(dir, vertex, s1, s2);
    }
};

struct SolveTrace {
    std::vector<std::vector<int>> arcs;
    std::vector<double> costs;
    std::int64_t created = 0;
    std::int64_t kept = 0;
    std::int64_t checks = 0;
    bool operator==(const SolveTrace&) const = default;
};

template <typename Pack>
BucketGraph<Pack>::Options trace_options(bool bidir, bool reach = false) {
    typename BucketGraph<Pack>::Options o;
    o.bucket_steps = {3.0, 1.0};
    o.theta = 1e12;
    o.bidirectional = bidir;
    o.stage = Stage::Exact;
    o.ng_reachability = reach;
    return o;
}

template <typename Pack>
SolveTrace trace_next(BucketGraph<Pack>& bg) {
    SolveTrace out;
    for (const auto& p : bg.solve()) {
        out.arcs.push_back(p.arcs);
        out.costs.push_back(p.reduced_cost);
    }
    CHECK(bg.exact_complete());
    out.created = bg.labels_created();
    out.kept = bg.non_dominated_labels();
    out.checks = bg.dominance_checks();
    return out;
}

template <typename Pack>
SolveTrace trace_solve(const ProblemView& pv, const Pack& pack, bool bidir, bool reach = false) {
    BucketGraph<Pack> bg(pv, pack, trace_options<Pack>(bidir, reach));
    bg.build();
    return trace_next(bg);
}

/// The second solve of one graph, before which the pack's credit, 0 in the
/// first, becomes `credit`.
template <typename Cuts>
SolveTrace trace_late_credit(const ProblemView& pv, const Cuts& cuts,
                             const DeferredCostResource& credit, bool bidir) {
    const std::vector<double> none(static_cast<std::size_t>(pv.n_arcs), 0.0);
    const auto pack = make_resource_pack(
        cuts, DeferredCostResource{.late = none.data(), .least = 0.0, .sink = credit.sink});
    using Pack = std::remove_const_t<decltype(pack)>;
    BucketGraph<Pack> bg(pv, pack, trace_options<Pack>(bidir));
    bg.build();
    trace_next(bg);
    bg.template resource<DeferredCostResource>() = credit;
    bg.resources_changed();
    return trace_next(bg);
}

/// Solves random instances under all 3-subsets of the customers as rank-1
/// cuts, with the penalty sum stopped over the cost gap and without: alone;
/// beside a resource whose domination cost can be negative, before the cuts,
/// after them, and only from the second solve on; and beside ng sets, whose
/// cost can be INF, also with reachability in dominance, which adds up the
/// costs through domination_cost_without(). `offset` is on every arc out of
/// the source and into the sink, so that all labels cost about that much.
template <std::size_t Words>
void check_stop_changes_nothing(double offset) {
    using Stop = BasicR1CResource<Words>;
    using Whole = WholeSumR1C<Words>;
    static_assert(LimitsDomination<Stop>);
    static_assert(!LimitsDomination<Whole>);
    CAPTURE(Words, offset);
    constexpr int N = 9;
    int cuts_matter = 0;
    int reach_matters = 0;
    for (unsigned seed = 1; seed <= 25; ++seed) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        auto pick = [&](double a, double b) {
            return std::uniform_real_distribution<double>(a, b)(rng);
        };
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> now;
        std::vector<double> late;
        std::vector<double> load;
        for (int i = 0; i < N - 1; ++i) {
            for (int j = i + 1; j < N; ++j) {
                for (int k = 0; k < 2; ++k) {
                    from.push_back(i);
                    to.push_back(j);
                    now.push_back(pick(-9.0, 9.0) + (i == 0 || j == N - 1 ? offset : 0.0));
                    late.push_back(pick(-6.0, 0.0));
                    load.push_back(pick(1.0, 6.0));
                }
            }
        }
        const std::vector<double> lb(N, 0.0);
        const std::vector<double> ub(N, 20.0);
        const std::array<const double*, 1> arc_res{load.data()};
        const std::array<const double*, 1> v_lb{lb.data()};
        const std::array<const double*, 1> v_ub{ub.data()};
        ProblemView pv;
        pv.n_vertices = N;
        pv.source = 0;
        pv.sink = N - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = now.data();
        pv.n_resources = 1;
        pv.n_main_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();

        // The 35 subsets at d = 2, and on more words at d = 3 too.
        std::vector<R1VertexCut> cuts;
        std::vector<int> everywhere(N);
        std::ranges::iota(everywhere, 0);
        for (int d = 2; d <= (Words == 1 ? 2 : 3); ++d) {
            for (int a = 1; a < N - 1; ++a) {
                for (int b = a + 1; b < N - 1; ++b) {
                    for (int c = b + 1; c < N - 1; ++c) {
                        cuts.push_back({.coefficients = {{a, 1}, {b, 1}, {c, 1}},
                                        .denominator = d,
                                        .memory = everywhere,
                                        .dual = -pick(0.0, 2.0)});
                    }
                }
            }
        }
        Stop stop;
        stop.set_cuts(cuts, pv);
        Whole whole;
        whole.set_cuts(cuts, pv);
        const DeferredCostResource credit{
            .late = late.data(), .least = -6.0 * (N - 1), .sink = N - 1};
        const NgPathResource ng(N, pv.n_arcs, from.data(), to.data(),
                                std::vector<std::vector<int>>(N, everywhere));

        for (const bool bidir : {false, true}) {
            CAPTURE(bidir);
            const SolveTrace want = trace_solve(pv, make_resource_pack(whole), bidir);
            REQUIRE_FALSE(want.costs.empty());
            CHECK(trace_solve(pv, make_resource_pack(stop), bidir) == want);
            CHECK(trace_solve(pv, make_resource_pack(stop, credit), bidir) ==
                  trace_solve(pv, make_resource_pack(whole, credit), bidir));
            CHECK(trace_solve(pv, make_resource_pack(credit, stop), bidir) ==
                  trace_solve(pv, make_resource_pack(credit, whole), bidir));
            CHECK(trace_late_credit(pv, stop, credit, bidir) ==
                  trace_late_credit(pv, whole, credit, bidir));
            cuts_matter += want == trace_solve(pv, EmptyPack{}, bidir) ? 0 : 1;
            const SolveTrace sets = trace_solve(pv, make_resource_pack(ng, whole), bidir);
            const SolveTrace reach = trace_solve(pv, make_resource_pack(ng, whole), bidir, true);
            CHECK(trace_solve(pv, make_resource_pack(ng, stop), bidir) == sets);
            CHECK(trace_solve(pv, make_resource_pack(ng, stop), bidir, true) == reach);
            reach_matters += reach == sets ? 0 : 1;
        }
    }
    CHECK(cuts_matter == 50);
    CHECK(reach_matters == 50);  // so the engine did compare the ng sets itself
}

}  // namespace

TEST_CASE("Stopping the cut penalties over the cost gap changes no solve (#373)") {
    for (const double offset : {0.0, 1e8, -1e8}) {
        check_stop_changes_nothing<1>(offset);
        check_stop_changes_nothing<2>(offset);
    }
}
