#include "approx.h"
#include "in_order_chunks.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/cumulative_cost.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/resources/pickup_delivery.h>
#include <bgspprc/resources/side.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <ranges>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace bgspprc;

// ════════════════════════════════════════════════════════════════════
// Helpers
// ════════════════════════════════════════════════════════════════════

/// Compare sequential bidir and parallel bidir: same best cost and
/// same set of path arc sequences.
static void check_parallel_bidir_agree(const ProblemView& pv, double tol = 1e9, double step = 5.0) {
    BucketGraph<EmptyPack> seq(
        pv, EmptyPack{},
        {.bucket_steps = {step, 1.0}, .theta = tol, .bidirectional = true, .stage = Stage::Exact});
    seq.build();
    auto sp = seq.solve();

    BucketGraph<EmptyPack, StdThreadExecutor> par(
        pv, EmptyPack{},
        {.bucket_steps = {step, 1.0}, .theta = tol, .bidirectional = true, .stage = Stage::Exact});
    par.build();
    auto pp = par.solve();

    if (!sp.empty() && !pp.empty()) {
        CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
    } else {
        CHECK(sp.empty() == pp.empty());
    }

    // Verify all sequential paths appear in parallel results
    auto to_set = [](const auto& paths) {
        std::vector<std::vector<int>> vs;
        vs.reserve(paths.size());
        for (auto& p : paths) {
            vs.push_back(p.arcs);
        }
        std::ranges::sort(vs);
        vs.erase(std::ranges::unique(vs).begin(), vs.end());
        return vs;
    };
    auto seq_set = to_set(sp);
    auto par_set = to_set(pp);
    // Each path once (#109).
    CHECK(seq_set.size() == sp.size());
    CHECK(par_set.size() == pp.size());
    for (auto& path : seq_set) {
        CHECK(std::ranges::find(par_set, path) != par_set.end());
    }
}

/// Compare mono and bidir: same best cost, and both produce the same
/// set of path arc sequences (order-independent).
static void check_mono_bidir_agree(const ProblemView& pv, double tol = 1e9, double step = 5.0) {
    BucketGraph<EmptyPack> mono(pv, EmptyPack{},
                                {.bucket_steps = {step, 1.0}, .theta = tol, .stage = Stage::Exact});
    mono.build();
    auto mp = mono.solve();

    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {step, 1.0}, .theta = tol, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bp = bidir.solve();

    if (!mp.empty() && !bp.empty()) {
        CHECK(mp[0].reduced_cost == approx(bp[0].reduced_cost).epsilon(1e-9));
    } else {
        CHECK(mp.empty() == bp.empty());
    }

    // Verify all mono paths appear in bidir results, each
    // path once (#109). Dominance can differ between the two, so bidir may
    // return paths mono does not.
    auto to_set = [](const auto& paths) {
        std::vector<std::vector<int>> vs;
        vs.reserve(paths.size());
        for (auto& p : paths) {
            vs.push_back(p.arcs);
        }
        std::ranges::sort(vs);
        vs.erase(std::ranges::unique(vs).begin(), vs.end());
        return vs;
    };
    auto mono_set = to_set(mp);
    auto bidir_set = to_set(bp);
    CHECK(mono_set.size() == mp.size());
    CHECK(bidir_set.size() == bp.size());
    // Every mono path must appear in bidir
    for (auto& path : mono_set) {
        CHECK(std::ranges::find(bidir_set, path) != bidir_set.end());
    }
}

// ════════════════════════════════════════════════════════════════════
// 1. Single-arc graph (minimal case)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: single-arc source→sink") {
    int from[] = {0};
    int to[] = {1};
    double cost[] = {7.0};
    double time_d[] = {3.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv);

    // Also verify the actual path
    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(7.0));
    CHECK(paths[0].vertices == std::vector<int>{0, 1});
    CHECK(paths[0].arcs == std::vector<int>{0});
}

// ════════════════════════════════════════════════════════════════════
// 2. All paths infeasible (resource constraints block everything)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: all paths infeasible") {
    // Arc 0→1 needs time=15, but sink ub=10. No feasible path.
    int from[] = {0};
    int to[] = {1};
    double cost[] = {1.0};
    double time_d[] = {15.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> mono(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    mono.build();
    auto mp = mono.solve();
    CHECK(mp.empty());

    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bp = bidir.solve();
    CHECK(bp.empty());
}

TEST_CASE("Stress: multi-hop all infeasible") {
    // 0→1→2, each arc time=6, vertex ub=10. Path needs 12 > 10.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {1.0, 1.0};
    double time_d[] = {6.0, 6.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    check_mono_bidir_agree(pv);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    CHECK(bg.solve().empty());
}

// ════════════════════════════════════════════════════════════════════
// 3. Parallel arcs between same vertex pair
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: parallel arcs") {
    // 0→1 via two arcs: fast+expensive (t=2,c=10) and slow+cheap (t=5,c=1)
    // 1→2 single arc
    int from[] = {0, 0, 1};
    int to[] = {1, 1, 2};
    double cost[] = {10.0, 1.0, 1.0};
    double time_d[] = {2.0, 5.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(!paths.empty());
    // Cheap path uses slow arc: cost = 1+1 = 2
    CHECK(paths[0].reduced_cost == approx(2.0));
}

TEST_CASE("Stress: parallel arcs, tight window forces expensive arc") {
    // Same setup but sink ub=4: slow arc (t=5+1=6) infeasible, must use fast
    int from[] = {0, 0, 1};
    int to[] = {1, 1, 2};
    double cost[] = {10.0, 1.0, 1.0};
    double time_d[] = {2.0, 5.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 4.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(11.0));  // fast arc: 10+1
}

// ════════════════════════════════════════════════════════════════════
// 4. Zero-width time windows
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: zero-width time window at intermediate vertex") {
    // 0→1→2. Vertex 1 has tw=[3,3] — forced arrival at exactly 3.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {1.0, 2.0};
    double time_d[] = {2.0, 1.0};  // arrive at 1: max(0+2, 3) = 3. arrive at 2: 4.
    double tw_lb[] = {0.0, 3.0, 0.0};
    double tw_ub[] = {10.0, 3.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    check_mono_bidir_agree(pv);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(3.0));
}

TEST_CASE("Stress: zero-width window makes path infeasible") {
    // 0→1→2. Vertex 1 tw=[5,5], but arc 0→1 has t=3, so arrive at max(3,5)=5 ✓.
    // Now change to tw=[1,1]: arrive max(3,1)=3 > 1 → infeasible.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {1.0, 1.0};
    double time_d[] = {3.0, 1.0};
    double tw_lb[] = {0.0, 1.0, 0.0};
    double tw_ub[] = {10.0, 1.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    bg.build();
    CHECK(bg.solve().empty());
}

// ════════════════════════════════════════════════════════════════════
// 5. Diamond with asymmetric resources — neither path dominates
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: diamond, neither path dominates the other") {
    // 0→1→3: cost=5, time=8
    // 0→2→3: cost=6, time=4
    // Path 1 is cheaper but slower; path 2 is more expensive but faster.
    // With wide windows, both should be found (neither dominates).
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double cost[] = {2.0, 3.0, 3.0, 3.0};
    double time_d[] = {4.0, 2.0, 4.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    check_mono_bidir_agree(pv, 1e9, 1.0);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 2);
    CHECK(paths[0].reduced_cost == approx(5.0));  // cheaper path
    CHECK(paths[1].reduced_cost == approx(6.0));
}

// ════════════════════════════════════════════════════════════════════
// 6. Domination with equal cost and equal resource
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: identical labels — only one survives") {
    // Two identical parallel arcs 0→1, same cost and time.
    // Both produce identical labels at vertex 1. One should dominate the other.
    int from[] = {0, 0, 1};
    int to[] = {1, 1, 2};
    double cost[] = {5.0, 5.0, 1.0};
    double time_d[] = {3.0, 3.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    // Both arcs lead to identical labels; dominance kills one → single path
    CHECK(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(6.0));
}

// ════════════════════════════════════════════════════════════════════
// 7. Large negative reduced costs (pricing scenario)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: large negative reduced costs") {
    // Diamond: 0→1→3, 0→2→3, with very negative reduced costs.
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double base_cost[] = {1.0, 1.0, 1.0, 1.0};
    double time_d[] = {2.0, 3.0, 2.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> mono(pv, EmptyPack{},
                                {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    mono.build();

    double red_cost[] = {-1000.0, -500.0, -2000.0, -100.0};
    mono.update_arc_costs(red_cost);
    auto mp = mono.solve();
    REQUIRE(!mp.empty());
    CHECK(mp[0].reduced_cost == approx(-3000.0));  // -1000 + -2000

    BucketGraph<EmptyPack> bidir(
        pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    bidir.update_arc_costs(red_cost);
    auto bp = bidir.solve();
    REQUIRE(!bp.empty());
    CHECK(bp[0].reduced_cost == approx(mp[0].reduced_cost));
}

// ════════════════════════════════════════════════════════════════════
// 8. Concatenation at exact resource boundary
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: concatenation at exact resource midpoint") {
    // 0→1→2→3, tw [0,10]. Midpoint = 5.
    // Arc 0→1: t=3, Arc 1→2: t=2 (fw arrives at 2 with q=5 = exactly midpoint)
    // Arc 2→3: t=3
    // The concatenation at arc 1→2 should work: fw_after_arc = 3+2=5, bw at 2
    // has q=ub-3=7, and 5 ≤ 7. At exact boundary.
    int from[] = {0, 1, 2};
    int to[] = {1, 2, 3};
    double cost[] = {1.0, 1.0, 1.0};
    double time_d[] = {3.0, 2.0, 3.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv, 1e9, 1.0);
}

// ════════════════════════════════════════════════════════════════════
// 9. Negative-cost self-loop (label cap prevents infinite loop)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: ng-path blocks self-loop") {
    // Self-loop at vertex 1 with very negative cost.
    // With ng-path (v ∈ N(v)), extend_to_vertex marks v in its own
    // ng-neighborhood, so extend_along_arc detects the self-loop.
    int from[] = {0, 1, 1};
    int to[] = {1, 1, 2};
    double base_cost[] = {1.0, 1.0, 1.0};
    double time_d[] = {1.0, 0.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}};
    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    double red_cost[] = {1.0, -100.0, 1.0};
    BucketGraph<Pack> bg(pv, Pack(ng),
                         {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    bg.update_arc_costs(red_cost);
    auto paths = bg.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(2.0));  // 0→1→2, self-loop blocked
    CHECK(paths[0].vertices == std::vector<int>{0, 1, 2});
}

TEST_CASE("Stress: ng-path blocks cycle on triangle") {
    // Triangle: 0→1→2→0 with back-edge. Cycle blocked because 0 ∈ N(2).
    int from[] = {0, 1, 2, 0, 1};
    int to[] = {1, 2, 0, 3, 3};
    double base_cost[] = {1.0, 1.0, 1.0, 1.0, 5.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    std::vector<std::vector<int>> neighbors = {
        {0, 1, 2, 3}, {0, 1, 2, 3}, {0, 1, 2, 3}, {0, 1, 2, 3}};
    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    double red_cost[] = {1.0, 1.0, -100.0, 1.0, 5.0};

    // Mono
    BucketGraph<Pack> mono(pv, Pack(ng),
                           {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    mono.build();
    mono.update_arc_costs(red_cost);
    auto mp = mono.solve();
    REQUIRE(!mp.empty());
    CHECK(mp[0].reduced_cost == approx(1.0));  // 0→3

    // Bidir
    BucketGraph<Pack> bidir(
        pv, Pack(ng),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    bidir.update_arc_costs(red_cost);
    auto bp = bidir.solve();
    REQUIRE(!bp.empty());
    CHECK(bp[0].reduced_cost == approx(mp[0].reduced_cost));
}

// ════════════════════════════════════════════════════════════════════
// 10. Infeasible initial label (tests the null-ptr fix)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: infeasible source via resource returns empty") {
    // PickupDeliveryResource with source having impossible pickup demand.
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Source pickup demand = 999, capacity Q = 10 → infeasible at source
    double pickup[] = {999.0, 0.0};
    double delivery[] = {0.0, 0.0};
    PickupDeliveryResource pd(pickup, delivery, 10.0, 2);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack> bg(pv, Pack(pd), {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    CHECK(paths.empty());  // graceful empty, no crash
}

TEST_CASE("Stress: infeasible source via resource, bidir returns empty") {
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double pickup[] = {999.0, 0.0};
    double delivery[] = {0.0, 0.0};
    PickupDeliveryResource pd(pickup, delivery, 10.0, 2);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack> bg(
        pv, Pack(pd),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    CHECK(paths.empty());
}

TEST_CASE("Stress: infeasible sink in bidir returns empty") {
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Sink has impossible pickup demand
    double pickup[] = {0.0, 999.0};
    double delivery[] = {0.0, 0.0};
    PickupDeliveryResource pd(pickup, delivery, 10.0, 2);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack> bg(
        pv, Pack(pd),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    CHECK(paths.empty());
}

TEST_CASE("Parallel bidir: fixing after a solve with an infeasible sink") {
    // The parallel solve computes completion bounds before seeding, and an
    // infeasible sink returns before the bw_c_best bounds are saved; fixing
    // and elimination must not read them (#111, #118).
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double pickup[] = {0.0, 999.0};
    double delivery[] = {0.0, 0.0};
    PickupDeliveryResource pd(pickup, delivery, 10.0, 2);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack, StdThreadExecutor> bg(
        pv, Pack(pd),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bg.build();
    CHECK(bg.solve().empty());
    CHECK(bg.fix_buckets(1e9) == 0);
    bg.eliminate_arcs(1e9);
}

TEST_CASE("Sequential: fixing and elimination after a first solve with an infeasible end") {
    // A solve with an infeasible source or sink returns before computing
    // completion bounds; fixing and elimination then leave the graph as it
    // is rather than read the empty bounds (#118).
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double pickup[] = {0.0, 0.0};
    double delivery[] = {0.0, 0.0};
    bool bidir = false;
    SECTION("mono, infeasible source") {
        pickup[0] = 999.0;
    }
    SECTION("bidir, infeasible source") {
        pickup[0] = 999.0;
        bidir = true;
    }
    SECTION("bidir, infeasible sink") {
        pickup[1] = 999.0;
        bidir = true;
    }
    PickupDeliveryResource pd(pickup, delivery, 10.0, 2);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack> bg(
        pv, Pack(pd),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = bidir, .stage = Stage::Exact});
    bg.build();
    const auto arcs_before = bg.non_fixed_arc_count();
    CHECK(bg.solve().empty());
    CHECK(bg.fix_buckets(0.0) == 0);
    CHECK(bg.n_fixed_buckets() == 0);
    bg.eliminate_arcs(0.0);
    bg.eliminate_arcs_label_based(0.0);
    CHECK(bg.non_fixed_arc_count() == arcs_before);
}

TEST_CASE("Fixing after a rebuild waits for the next solve") {
    // build() replaces the grid the completion bounds were computed for.
    int from[] = {0};
    int to[] = {1};
    double base_cost[] = {1.0};
    double time_d[] = {1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<ResourcePack<>> bg(pv, ResourcePack<>{},
                                   {.bucket_steps = {5.0, 1.0}, .stage = Stage::Exact});
    bg.build();
    bg.solve();
    const auto n_before = bg.buckets().size();
    bg.double_xi();
    bg.build();
    REQUIRE(bg.buckets().size() > n_before);
    CHECK(bg.fix_buckets(-1.0) == 0);
    bg.eliminate_arcs(-1.0);
    bg.solve();
    CHECK(bg.fix_buckets(-1.0) > 0);
}

// ════════════════════════════════════════════════════════════════════
// 11. Mono vs bidir path contents match (not just cost)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: mono and bidir produce identical paths on larger graph") {
    // 6-vertex graph with multiple paths at different costs.
    //   0→1→3→5  cost=5+4+2=11, time=1+2+1=4
    //   0→2→4→5  cost=3+6+1=10, time=2+1+2=5
    //   0→1→4→5  cost=5+7+1=13, time=1+3+2=6
    //   0→2→3→5  cost=3+8+2=13, time=2+2+1=5
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    check_mono_bidir_agree(pv, 1e9, 1.0);
}

// ════════════════════════════════════════════════════════════════════
// 12. Waiting at vertex (time window lb > arrival time)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: forced waiting at vertex") {
    // 0→1→2. Arc 0→1 time=1, vertex 1 tw=[5,10]. Must wait until 5.
    // Arc 1→2 time=2. Arrive at 2: q=7.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {1.0, 1.0};
    double time_d[] = {1.0, 2.0};
    double tw_lb[] = {0.0, 5.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    check_mono_bidir_agree(pv, 1e9, 1.0);

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
    bg.build();
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(2.0));
}

// ════════════════════════════════════════════════════════════════════
// 13. Longer chain — bidir concatenation in the middle
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: long chain, bidir must concatenate in middle") {
    // 0→1→2→3→4→5, each arc cost=1, time=2. Total cost=5, time=10.
    // tw=[0,10] everywhere. Midpoint=5. Concat at arc 2→3 (fw q=6 > mid).
    constexpr int N = 6;
    constexpr int A = 5;
    int from[A];
    int to[A];
    double cost[A];
    double time_d[A];
    for (int i = 0; i < A; ++i) {
        from[i] = i;
        to[i] = i + 1;
        cost[i] = 1.0;
        time_d[i] = 2.0;
    }
    double tw_lb[N];
    double tw_ub[N];
    for (int i = 0; i < N; ++i) {
        tw_lb[i] = 0.0;
        tw_ub[i] = 10.0;
    }
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = A;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv, 1e9, 1.0);
}

// ════════════════════════════════════════════════════════════════════
// 14. Ng-path with cycle that dominance alone wouldn't catch
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: ng-path prevents revisit on triangle") {
    // Triangle: 0→1→2→0→1→3. Without ng-path, cycle 0→1→2→0 has cost=3.
    // With ng-path, 0→1→2→0 is blocked (0 revisited).
    // Only valid path: 0→1→3 (cost=1+5=6) and 0→2→1→3 (cost=2+4+5=11)
    int from[] = {0, 0, 1, 2, 1};
    int to[] = {1, 2, 2, 0, 3};
    double base_cost[] = {1.0, 2.0, 1.0, 1.0, 5.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Full neighborhoods including self: prevents revisiting any vertex
    std::vector<std::vector<int>> neighbors = {
        {0, 1, 2, 3}, {0, 1, 2, 3}, {0, 1, 2, 3}, {0, 1, 2, 3}};
    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    // Mono
    BucketGraph<Pack> mono(pv, Pack(ng),
                           {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    mono.build();
    auto mp = mono.solve();
    REQUIRE(!mp.empty());
    CHECK(mp[0].reduced_cost == approx(6.0));
    CHECK(mp[0].vertices == std::vector<int>{0, 1, 3});

    // Bidir
    BucketGraph<Pack> bidir(
        pv, Pack(ng),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bp = bidir.solve();
    REQUIRE(!bp.empty());
    CHECK(bp[0].reduced_cost == approx(6.0));
}

// ════════════════════════════════════════════════════════════════════
// 15. Tolerance exactly at best path cost
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: theta exactly at best cost excludes path") {
    // Path cost = 4.0. Tolerance < 4.0 means no paths returned.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {2.0, 2.0};
    double time_d[] = {1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    // theta = 4.0 → path with cost 4.0 NOT included (strictly <)
    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 4.0});
    bg.build();
    CHECK(bg.solve().empty());

    // theta = 4.0 + eps → included
    BucketGraph<EmptyPack> bg2(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 4.001});
    bg2.build();
    auto paths = bg2.solve();
    CHECK(paths.size() == 1);
}

// ════════════════════════════════════════════════════════════════════
// 16. Non-disposable resource (exact equality required for dominance)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: non-disposable resource with equal values allows dominance") {
    // Diamond 0→1→3, 0→2→3. Both paths have cost=2, time=5, cap=2.
    // With nondisposable cap, dominance requires exact equality on cap.
    // Both arrive at sink with identical (cost, time, cap) → one dominates.
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double cost[] = {1.0, 1.0, 1.0, 1.0};
    double time_d[] = {3.0, 5.0, 2.0, 0.0};
    double cap_d[] = {1.0, 2.0, 1.0, 0.0};  // path1: cap=1+1=2, path2: cap=2+0=2
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    double cap_lb[] = {0.0, 0.0, 0.0, 0.0};
    double cap_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d, cap_d};
    const double* v_lb[] = {tw_lb, cap_lb};
    const double* v_ub[] = {tw_ub, cap_ub};

    bool nondisposable[] = {false, true};

    ProblemView pv;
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
    pv.resource_nondisposable = nondisposable;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {5.0, 5.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    CHECK(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(2.0));
}

TEST_CASE("Stress: non-disposable resource prevents dominance") {
    // Two paths to sink with same cost but different non-disposable values.
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double cost[] = {1.0, 1.0, 1.0, 1.0};
    double time_d[] = {3.0, 5.0, 2.0, 0.0};
    double cap_d[] = {1.0, 3.0, 1.0, 0.0};  // path1: cap=2, path2: cap=3
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    double cap_lb[] = {0.0, 0.0, 0.0, 0.0};
    double cap_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d, cap_d};
    const double* v_lb[] = {tw_lb, cap_lb};
    const double* v_ub[] = {tw_ub, cap_ub};

    bool nondisposable[] = {false, true};

    ProblemView pv;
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
    pv.resource_nondisposable = nondisposable;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {5.0, 5.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();
    // Both paths cost=2 but different nondisposable resource → both survive
    CHECK(paths.size() == 2);
}

// ════════════════════════════════════════════════════════════════════
// 17. Wider stress: 10-vertex grid with many paths
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: 10-vertex layered graph, mono==bidir") {
    // Layer 0: {0}
    // Layer 1: {1, 2, 3}
    // Layer 2: {4, 5, 6}
    // Layer 3: {7, 8}
    // Layer 4: {9} (sink)
    // Full connections between adjacent layers.
    constexpr int N = 10;
    std::vector<int> vfrom;
    std::vector<int> vto;
    std::vector<double> vcost;
    std::vector<double> vtime;

    auto add_arc = [&](int f, int t, double c, double d) {
        vfrom.push_back(f);
        vto.push_back(t);
        vcost.push_back(c);
        vtime.push_back(d);
    };

    // Layer 0→1
    add_arc(0, 1, 2.0, 1.0);
    add_arc(0, 2, 3.0, 2.0);
    add_arc(0, 3, 4.0, 1.0);
    // Layer 1→2
    for (int i = 1; i <= 3; ++i) {
        for (int j = 4; j <= 6; ++j) {
            add_arc(i, j, 1.0 + (i + j) % 3, 1.0 + (i * j) % 2);
        }
    }
    // Layer 2→3
    for (int i = 4; i <= 6; ++i) {
        for (int j = 7; j <= 8; ++j) {
            add_arc(i, j, 2.0 + (i - j) % 2, 1.0);
        }
    }
    // Layer 3→4
    add_arc(7, 9, 1.0, 2.0);
    add_arc(8, 9, 3.0, 1.0);

    int A = static_cast<int>(vfrom.size());
    double tw_lb[N];
    double tw_ub[N];
    for (int i = 0; i < N; ++i) {
        tw_lb[i] = 0.0;
        tw_ub[i] = 30.0;
    }

    const double* arc_res[] = {vtime.data()};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = 9;
    pv.n_arcs = A;
    pv.arc_from = vfrom.data();
    pv.arc_to = vto.data();
    pv.arc_base_cost = vcost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_mono_bidir_agree(pv, 1e9, 2.0);
}

// ════════════════════════════════════════════════════════════════════
// CumulativeCostResource integration (Meta-Solver §5)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: CumulativeCostResource end-to-end solve") {
    // 4 vertices: 0=source, 3=sink
    // Two paths: 0→1→3 and 0→2→3
    //
    // Arc table:
    //   arc 0: 0→1, base_cost=1, time=2, travel_time=2, weight=3
    //   arc 1: 0→2, base_cost=2, time=1, travel_time=1, weight=1
    //   arc 2: 1→3, base_cost=1, time=1, travel_time=1, weight=2
    //   arc 3: 2→3, base_cost=1, time=2, travel_time=2, weight=4
    //
    // Path 0→1→3: base_cost = 1+1 = 2
    //   CCR forward: arc0: T=0+2=2, S=3*(0+2)=6, delta=6
    //                arc2: T=2+1=3, S=6+2*(2+1)=12, delta=6
    //   total cost = 2 + 12 = 14
    //
    // Path 0→2→3: base_cost = 2+1 = 3
    //   CCR forward: arc1: T=0+1=1, S=1*(0+1)=1, delta=1
    //                arc3: T=1+2=3, S=1+4*(1+2)=13, delta=12
    //   total cost = 3 + 13 = 16
    //
    // Best path: 0→1→3 with cost 14.

    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double base_cost[] = {1.0, 2.0, 1.0, 1.0};
    double time_d[] = {2.0, 1.0, 1.0, 2.0};  // main resource
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double travel_time[] = {2.0, 1.0, 1.0, 2.0};
    double weight[] = {3.0, 1.0, 2.0, 4.0};
    CumulativeCostResource ccr(travel_time, weight, /*W_max=*/10.0,
                               /*T_max=*/10.0, /*n_arcs=*/4);
    using Pack = ResourcePack<CumulativeCostResource>;

    BucketGraph<Pack> bg(pv, Pack(ccr),
                         {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(14.0).epsilon(1e-6));
    CHECK(paths[0].vertices.front() == 0);
    CHECK(paths[0].vertices.back() == 3);
}

TEST_CASE("Stress: CumulativeCostResource bidir agrees with mono") {
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double base_cost[] = {1.0, 2.0, 1.0, 1.0};
    double time_d[] = {2.0, 1.0, 1.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double travel_time[] = {2.0, 1.0, 1.0, 2.0};
    double weight[] = {3.0, 1.0, 2.0, 4.0};
    CumulativeCostResource ccr(travel_time, weight, 10.0, 10.0, 4);
    using Pack = ResourcePack<CumulativeCostResource>;

    BucketGraph<Pack> mono(pv, Pack(ccr),
                           {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    mono.build();
    auto mp = mono.solve();

    BucketGraph<Pack> bidir(
        pv, Pack(ccr),
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    bidir.build();
    auto bp = bidir.solve();

    REQUIRE(!mp.empty());
    REQUIRE(!bp.empty());
    CHECK(mp[0].reduced_cost == approx(bp[0].reduced_cost).epsilon(1e-6));
}

// ════════════════════════════════════════════════════════════════════
// PickupDeliveryResource integration with feasible paths (Meta-Solver §6)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: PickupDeliveryResource feasible solve") {
    // 4 vertices: 0=source(depot), 3=sink(depot)
    // Customers 1 and 2 have pickup/delivery demands.
    // Vehicle capacity Q = 10.
    //
    // Path 0→1→3: pickup 3, delivery 2 at vertex 1. Feasible.
    // Path 0→2→3: pickup 8, delivery 1 at vertex 2. Feasible.
    // Path 0→1→2→3: cumulative pickup = 3+8 = 11 > Q=10. Infeasible!

    int from[] = {0, 0, 1, 2, 1};
    int to[] = {1, 2, 3, 3, 2};
    double base_cost[] = {1.0, 2.0, 3.0, 1.0, 1.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 5;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = base_cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Depot: no demand. Customer 1: pickup=3, delivery=2. Customer 2: pickup=8,
    // delivery=1.
    double pickup[] = {0.0, 3.0, 8.0, 0.0};
    double delivery[] = {0.0, 2.0, 1.0, 0.0};
    PickupDeliveryResource pd(pickup, delivery, /*Q=*/10.0, /*n_vertices=*/4);
    using Pack = ResourcePack<PickupDeliveryResource>;

    BucketGraph<Pack> bg(pv, Pack(pd),
                         {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    bg.build();
    auto paths = bg.solve();

    REQUIRE(!paths.empty());
    // Best feasible path: 0→2→3 cost=3 or 0→1→3 cost=4
    CHECK(paths[0].reduced_cost == approx(3.0).epsilon(1e-6));

    // All returned paths must be feasible (no path with cumulative pickup > Q)
    for (const auto& p : paths) {
        double total_pickup = 0.0;
        for (int v : p.vertices) {
            total_pickup += pickup[v];
        }
        CHECK(total_pickup <= 10.0 + 1e-6);
    }
}

// ════════════════════════════════════════════════════════════════════
// Warm label injection across Solver stage transitions
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Stress: warm labels across Heuristic1 to Exact transition") {
    // Use a graph with multiple paths so Heuristic1 (1 label/bucket) may
    // miss the optimal, but warm labels help Exact converge.
    //
    // LargerGraph-style: 6 vertices, 8 arcs.
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    // Get exact optimal for reference
    BucketGraph<EmptyPack> ref(pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    ref.build();
    auto exact_paths = ref.solve();
    REQUIRE(!exact_paths.empty());
    double exact_best = exact_paths[0].reduced_cost;

    // Solver starts at Heuristic1, transitions through stages
    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();

    CHECK(solver.current_stage() == Stage::Heuristic1);

    // First solve in Heuristic1
    auto paths1 = solver.solve();
    REQUIRE(!paths1.empty());
    // Heuristic1 must find cost >= exact (it's a heuristic)
    CHECK(paths1[0].reduced_cost >= exact_best - 1e-6);

    // Save warm labels
    solver.save_warm_labels(0.7);

    // Force to Exact for deterministic comparison
    solver.set_stage(Stage::Exact);

    // Solve in Exact with warm labels injected
    auto paths2 = solver.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(exact_best).epsilon(1e-6));
}

TEST_CASE("Stress: warm labels with ng-path resource across stages") {
    // Verify warm labels preserve ng-path resource states correctly.
    int from[] = {0, 0, 1, 2, 1, 2};
    int to[] = {1, 2, 3, 3, 2, 1};
    double cost[] = {1.0, 2.0, 3.0, 1.0, 1.0, 1.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};

    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 6;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // ng-neighborhoods: each vertex sees all others (k=3)
    std::vector<std::vector<int>> neighbors = {{1, 2, 3}, {0, 2, 3}, {0, 1, 3}, {0, 1, 2}};
    NgPathResource ng(4, 6, from, to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    // Exact solve for reference
    BucketGraph<Pack> ref(pv, Pack(ng),
                          {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
    ref.build();
    auto exact_paths = ref.solve();
    REQUIRE(!exact_paths.empty());
    double exact_best = exact_paths[0].reduced_cost;

    // Solver with warm labels across Heuristic1 → Exact
    Solver<Pack> solver(pv, Pack(ng), {.bucket_steps = {5.0, 1.0}, .theta = 1e9});
    solver.build();

    auto paths1 = solver.solve();
    REQUIRE(!paths1.empty());

    solver.save_warm_labels(0.7);
    solver.set_stage(Stage::Exact);

    auto paths2 = solver.solve();
    REQUIRE(!paths2.empty());
    CHECK(paths2[0].reduced_cost == approx(exact_best).epsilon(1e-6));
}

// ════════════════════════════════════════════════════════════════════
// Parallel bidirectional labeling
// ════════════════════════════════════════════════════════════════════

TEST_CASE("Parallel bidir: single-arc source→sink") {
    int from[] = {0};
    int to[] = {1};
    double cost[] = {7.0};
    double time_d[] = {3.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_parallel_bidir_agree(pv);
}

TEST_CASE("Parallel bidir: 5-vertex diamond graph") {
    int from[] = {0, 0, 1, 2, 1, 3, 2};
    int to[] = {1, 2, 3, 3, 4, 4, 4};
    double cost[] = {10.0, 3.0, 5.0, 4.0, 8.0, 2.0, 7.0};
    double time_d[] = {2.0, 4.0, 3.0, 2.0, 5.0, 1.0, 3.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    check_parallel_bidir_agree(pv, 1e9, 5.0);
    check_parallel_bidir_agree(pv, 1e9, 1.0);
}

TEST_CASE("Parallel bidir: 6-vertex with cross arcs") {
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    check_parallel_bidir_agree(pv, 1e9, 1.0);
}

TEST_CASE("Parallel bidir: random 8-vertex graph") {
    constexpr int N = 8;
    std::vector<int> from_v;
    std::vector<int> to_v;
    std::vector<double> cost_v;
    std::vector<double> time_v;
    for (int i = 0; i < N; ++i) {
        for (int j = i + 1; j < N; ++j) {
            from_v.push_back(i);
            to_v.push_back(j);
            cost_v.push_back(1.0 + (i * 7 + j * 3) % 10);
            time_v.push_back(1.0 + (i + j) % 4);
        }
    }
    int n_arcs = static_cast<int>(from_v.size());
    std::vector<double> tw_lb(N, 0.0);
    std::vector<double> tw_ub(N, 30.0);
    const double* arc_res[] = {time_v.data()};
    const double* v_lb[] = {tw_lb.data()};
    const double* v_ub[] = {tw_ub.data()};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = n_arcs;
    pv.arc_from = from_v.data();
    pv.arc_to = to_v.data();
    pv.arc_base_cost = cost_v.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    check_parallel_bidir_agree(pv, 1e9, 3.0);
    check_parallel_bidir_agree(pv, 1e9, 1.0);
}

TEST_CASE("Parallel bidir: with NgPathResource") {
    constexpr int N = 6;
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = 8;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Build ng-neighborhoods: 3 nearest neighbors per vertex
    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {1, 0, 3}, {2, 0, 4},
                                               {3, 1, 4}, {4, 2, 3}, {5, 3, 4}};
    NgPathResource ng(N, 8, from, to, neighbors);
    using Pack = ResourcePack<NgPathResource>;

    BucketGraph<Pack> seq(
        pv, Pack(ng),
        {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    seq.build();
    auto sp = seq.solve();

    BucketGraph<Pack, StdThreadExecutor> par(
        pv, Pack(ng),
        {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    par.build();
    auto pp = par.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
}

TEST_CASE("Parallel bidir: via Solver API") {
    int from[] = {0, 0, 1, 2, 1, 3, 2};
    int to[] = {1, 2, 3, 3, 4, 4, 4};
    double cost[] = {10.0, 3.0, 5.0, 4.0, 8.0, 2.0, 7.0};
    double time_d[] = {2.0, 4.0, 3.0, 2.0, 5.0, 1.0, 3.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    Solver<EmptyPack> seq_solver(pv, EmptyPack{},
                                 {.bucket_steps = {5.0, 1.0}, .bidirectional = true, .theta = 1e9});
    seq_solver.set_stage(Stage::Exact);
    seq_solver.build();
    auto sp = seq_solver.solve();

    Solver<EmptyPack, StdThreadExecutor> par_solver(
        pv, EmptyPack{}, {.bucket_steps = {5.0, 1.0}, .bidirectional = true, .theta = 1e9});
    par_solver.set_stage(Stage::Exact);
    par_solver.build();
    auto pp = par_solver.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));

    // Check timing field is populated
    CHECK(par_solver.solve_timings().parallel_labeling.count() > 0.0);
}

TEST_CASE("Parallel bidir: infeasible instance") {
    int from[] = {0};
    int to[] = {1};
    double cost[] = {1.0};
    double time_d[] = {15.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack, StdThreadExecutor> par(
        pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    par.build();
    auto pp = par.solve();
    CHECK(pp.empty());
}

TEST_CASE("Parallel bidir: with reduced costs") {
    int from[] = {0, 0, 1, 2, 1, 3, 2};
    int to[] = {1, 2, 3, 3, 4, 4, 4};
    double cost[] = {10.0, 3.0, 5.0, 4.0, 8.0, 2.0, 7.0};
    double time_d[] = {2.0, 4.0, 3.0, 2.0, 5.0, 1.0, 3.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    double reduced[] = {-5.0, 3.0, 5.0, 4.0, -3.0, 2.0, 7.0};

    BucketGraph<EmptyPack> seq(
        pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    seq.build();
    seq.update_arc_costs(reduced);
    auto sp = seq.solve();

    BucketGraph<EmptyPack, StdThreadExecutor> par(
        pv, EmptyPack{},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    par.build();
    par.update_arc_costs(reduced);
    auto pp = par.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
}

TEST_CASE("Parallel bidir: with R1CResource") {
    constexpr int N = 6;
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = 8;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    using R1CPack = ResourcePack<R1CResource>;

    R1Cut cut;
    cut.base_set = {3};
    cut.multipliers = {0.5};
    cut.memory_arcs = {{2, 0}, {7, 0}};
    cut.dual_value = -5.0;

    R1CResource r1c_seq;
    BucketGraph<R1CPack> seq(
        pv, R1CPack{r1c_seq},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    seq.resource<R1CResource>().set_cuts({{cut}}, N, 8);
    seq.build();
    auto sp = seq.solve();

    R1CResource r1c_par;
    BucketGraph<R1CPack, StdThreadExecutor> par(
        pv, R1CPack{r1c_par},
        {.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    par.resource<R1CResource>().set_cuts({{cut}}, N, 8);
    par.build();
    auto pp = par.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
}

TEST_CASE("Parallel bidir: symmetric + StdThreadExecutor falls back to sequential") {
    // Symmetric mode is the depot convention (#126): depot 0, every arc with
    // its opposite.
    int from[] = {0, 1, 0, 2, 1, 2};
    int to[] = {1, 0, 2, 0, 2, 1};
    double cost[] = {5.0, 5.0, 3.0, 3.0, 4.0, 4.0};
    double time_d[] = {1.0, 1.0, 2.0, 2.0, 2.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 6;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> seq(pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0},
                                .theta = 1e9,
                                .bidirectional = true,
                                .symmetric = true,
                                .stage = Stage::Exact});
    seq.build();
    auto sp = seq.solve();

    BucketGraph<EmptyPack, StdThreadExecutor> par(pv, EmptyPack{},
                                                  {.bucket_steps = {5.0, 1.0},
                                                   .theta = 1e9,
                                                   .bidirectional = true,
                                                   .symmetric = true,
                                                   .stage = Stage::Exact});
    par.build();
    auto pp = par.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
    CHECK(par.solve_timings().parallel_labeling.count() == 0.0);
}

TEST_CASE("Parallel bidir: Enumerate stage") {
    int from[] = {0, 0, 1, 2, 1};
    int to[] = {1, 2, 3, 3, 2};
    double cost[] = {2.0, 3.0, 4.0, 1.0, 5.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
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

    BucketGraph<EmptyPack> seq(pv, EmptyPack{},
                               {.bucket_steps = {5.0, 1.0},
                                .theta = 1e9,
                                .bidirectional = true,
                                .stage = Stage::Enumerate});
    seq.build();
    auto sp = seq.solve();

    BucketGraph<EmptyPack, StdThreadExecutor> par(pv, EmptyPack{},
                                                  {.bucket_steps = {5.0, 1.0},
                                                   .theta = 1e9,
                                                   .bidirectional = true,
                                                   .stage = Stage::Enumerate});
    par.build();
    auto pp = par.solve();

    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
    CHECK(sp.size() == pp.size());
}

TEST_CASE("Bidir: a label cap leaves fw labels to join, each path once") {
    // Chain 0 -> 1 -> 2 -> 3 -> 4, windows [0, 10] (midpoint 5), unit times: no
    // fw label passes the midpoint. A low enumeration cap stops the labeling
    // with fw labels below it unextended; they still join the bw labels, and
    // the one path comes back once.
    int from[] = {0, 1, 2, 3};
    int to[] = {1, 2, 3, 4};
    double cost[] = {-5.0, 1.0, 1.0, 1.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    for (int cap = 3; cap <= 8; ++cap) {
        CAPTURE(cap);
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.theta = 1e9,
                                   .bidirectional = true,
                                   .stage = Stage::Enumerate,
                                   .max_enum_labels = cap});
        bg.build();
        auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].vertices == std::vector<int>{0, 1, 2, 3, 4});
        CHECK(paths[0].reduced_cost == approx(-2.0));
    }
}

/// Random time-window (and capacity) instance with negative arc costs, so bw
/// labels can be cheaper than 0: 0 is the source, n - 1 the sink.
struct RandomTwInstance {
    std::vector<int> from_v;
    std::vector<int> to_v;
    std::vector<double> cost_v;
    std::vector<double> time_v;
    std::vector<double> load_v;
    std::vector<double> lb0;
    std::vector<double> ub0;
    std::vector<double> lb1;
    std::vector<double> ub1;
    std::array<const double*, 2> arc_res{};
    std::array<const double*, 2> v_lb{};
    std::array<const double*, 2> v_ub{};
    ProblemView pv;

    /// n_vertices 0 takes 6 to 11 vertices from the seed.
    RandomTwInstance(int seed, int n_main, int n_vertices = 0) {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        const int n = n_vertices > 0 ? n_vertices : 6 + seed % 6;
        std::vector<double> x(n);
        std::vector<double> y(n);
        std::vector<double> du(n);
        std::vector<double> dem(n);
        lb0.resize(n);
        ub0.resize(n);
        lb1.assign(n, 0.0);
        ub1.resize(n);
        for (int v = 0; v < n; ++v) {
            x[v] = U(rng) * 10;
            y[v] = U(rng) * 10;
            du[v] = (v > 0 && v < n - 1) ? U(rng) * 14 : 0;
            dem[v] = (v > 0 && v < n - 1) ? 1 + static_cast<int>(U(rng) * 3) : 0;
            double c = U(rng) * 40;
            lb0[v] = c;
            ub0[v] = c + 5 + U(rng) * 20;
        }
        x[n - 1] = x[0];
        y[n - 1] = y[0];
        lb0[0] = lb0[n - 1] = 0;
        ub0[0] = ub0[n - 1] = 60;
        std::ranges::fill(ub1, 6 + static_cast<int>(U(rng) * 6));

        for (int u = 0; u <= n - 2; ++u) {
            for (int v = 1; v <= n - 1; ++v) {
                if (u == v || (u == 0 && v == n - 1)) {
                    continue;
                }
                double d = std::hypot(x[u] - x[v], y[u] - y[v]);
                from_v.push_back(u);
                to_v.push_back(v);
                cost_v.push_back(d - du[u] / 2 - du[v] / 2);
                time_v.push_back(d + 1);
                load_v.push_back(dem[v]);
            }
        }
        arc_res = {time_v.data(), load_v.data()};
        v_lb = {lb0.data(), lb1.data()};
        v_ub = {ub0.data(), ub1.data()};

        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from_v.size());
        pv.arc_from = from_v.data();
        pv.arc_to = to_v.data();
        pv.arc_base_cost = cost_v.data();
        pv.n_resources = 2;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = n_main;
    }

    // pv points into the vectors above.
    RandomTwInstance(const RandomTwInstance&) = delete;
    RandomTwInstance& operator=(const RandomTwInstance&) = delete;
};

template <typename Paths>
static double best_reduced_cost(const Paths& paths) {
    double b = INF;
    for (const auto& p : paths) {
        b = std::min(b, p.reduced_cost);
    }
    return b;
}

// Every path the solve returns costs, under cost_of, what labelling gave it:
// exactly for a forward label (mono), up to rounding for a bidir join.
template <typename BG>
static void check_cost_of_paths(const BG& bg, const std::vector<typename BG::Path>& paths,
                                bool exact) {
    for (const auto& p : paths) {
        CAPTURE(p.arcs.size());
        auto c = bg.cost_of(p.arcs);
        REQUIRE(c.has_value());
        const auto w = c.value_or(typename BG::WalkCost{.reduced_cost = INF, .original_cost = INF});
        if (exact) {
            CHECK(w.reduced_cost == p.reduced_cost);
            CHECK(w.original_cost == p.original_cost);
        } else {
            CHECK(w.reduced_cost == approx(p.reduced_cost).epsilon(1e-9));
            CHECK(w.original_cost == approx(p.original_cost).epsilon(1e-9));
        }
    }
}

TEST_CASE("cost_of matches labelling on random instances with ng-paths") {
    using Pack = ResourcePack<NgPathResource>;
    int checked = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 150; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
            // Duals on the customers make cycles negative, which ng must cut.
            std::mt19937 rng(seed);
            std::uniform_real_distribution<double> U(0, 1);
            std::vector<double> dual(n, 0.0);
            for (int v = 1; v < n - 1; ++v) {
                dual[v] = U(rng) * 15;
            }
            std::vector<double> reduced(inst.cost_v);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                reduced[a] -= dual[inst.to_v[a]];
            }
            for (bool bidir : {false, true}) {
                CAPTURE(bidir);
                BucketGraph<Pack> bg(inst.pv, Pack(ng),
                                     {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                      .theta = 1e9,
                                      .bidirectional = bidir});
                bg.build();
                bg.update_arc_costs(reduced.data());
                auto paths = bg.solve();
                check_cost_of_paths(bg, paths, !bidir);
                checked += static_cast<int>(paths.size());
            }
        }
    }
    CHECK(checked > 1000);
}

// A depot graph whose every edge {u, v} has one to three parallel copies, each
// a pair of opposite arcs of one cost and load, all listed in a shuffled
// order. Loads are symmetric ((dem u + dem v) / 2), as are the duals in the
// reduced costs, so symmetric mode applies. With `split` the arcs into the
// depot go to a sink copy instead, for the modes that need source != sink.
struct ParallelArcInstance {
    std::vector<int> from_v;
    std::vector<int> to_v;
    std::vector<double> cost_v;
    std::vector<double> reduced_v;
    std::vector<double> load_v;
    std::vector<double> lb;
    std::vector<double> ub;
    std::array<const double*, 1> arc_res{};
    std::array<const double*, 1> v_lb{};
    std::array<const double*, 1> v_ub{};
    ProblemView pv;

    ParallelArcInstance(int seed, bool split) {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        const int n = 4 + seed % 4;  // depot and customers
        std::vector<double> x(n);
        std::vector<double> y(n);
        std::vector<double> dem(n, 0.0);
        std::vector<double> dual(n, 0.0);
        for (int v = 0; v < n; ++v) {
            x[v] = U(rng) * 10;
            y[v] = U(rng) * 10;
            if (v > 0) {
                dem[v] = 1 + static_cast<int>(U(rng) * 3);
                dual[v] = U(rng) * 15;
            }
        }
        struct Arc {
            int from;
            int to;
            double cost;
            double reduced;
            double load;
        };
        std::vector<Arc> arcs;
        for (int u = 0; u < n; ++u) {
            for (int v = u + 1; v < n; ++v) {
                const double d = std::hypot(x[u] - x[v], y[u] - y[v]);
                const int copies = 1 + static_cast<int>(U(rng) * 3);
                for (int k = 0; k < copies; ++k) {
                    const double c = d * (0.3 + U(rng) * 2);
                    const double rc = c - (dual[u] + dual[v]) / 2;
                    const double load = (dem[u] + dem[v]) / 2;
                    arcs.push_back({.from = u, .to = v, .cost = c, .reduced = rc, .load = load});
                    arcs.push_back({.from = v, .to = u, .cost = c, .reduced = rc, .load = load});
                }
            }
        }
        std::ranges::shuffle(arcs, rng);
        const int sink = split ? n : 0;
        for (const Arc& a : arcs) {
            from_v.push_back(a.from);
            to_v.push_back(a.to == 0 ? sink : a.to);
            cost_v.push_back(a.cost);
            reduced_v.push_back(a.reduced);
            load_v.push_back(a.load);
        }
        const int n_vertices = split ? n + 1 : n;
        lb.assign(n_vertices, 0.0);
        ub.assign(n_vertices, 6 + static_cast<int>(U(rng) * 6));
        arc_res = {load_v.data()};
        v_lb = {lb.data()};
        v_ub = {ub.data()};

        pv.n_vertices = n_vertices;
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from_v.size());
        pv.arc_from = from_v.data();
        pv.arc_to = to_v.data();
        pv.arc_base_cost = cost_v.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = 1;
    }
};

TEST_CASE("Parallel arcs: every returned path is priced by its own arcs (#253)") {
    // A symmetric join appends its second half reversed; with parallel arcs
    // it must take the opposite of the arc each label priced, not any arc
    // between the same vertices. Every mode's paths reprice to their
    // reported costs, and all modes find the same best tour.
    int checked = 0;
    for (int seed = 0; seed < 100; ++seed) {
        CAPTURE(seed);
        ParallelArcInstance depot(seed, false);
        ParallelArcInstance split(seed, true);
        auto run = [&]<typename Exec>(Exec exec, const ParallelArcInstance& inst, bool bidir,
                                      bool symmetric) {
            CAPTURE(bidir);
            CAPTURE(symmetric);
            BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{},
                                            {.bucket_steps = {1.0, 0.0},
                                             .max_paths = 50,
                                             .theta = 1e9,
                                             .bidirectional = bidir,
                                             .symmetric = symmetric},
                                            std::move(exec));
            bg.build();
            bg.update_arc_costs(inst.reduced_v.data());
            auto paths = bg.solve();
            // A symmetric path's reversed half is summed in the other order.
            check_cost_of_paths(bg, paths, !bidir && !symmetric);
            checked += static_cast<int>(paths.size());
            return best_reduced_cost(paths);
        };
        const double mono = run(SequentialExecutor{}, split, false, false);
        REQUIRE(mono < INF);
        CHECK(run(SequentialExecutor{}, split, true, false) == approx(mono));
        CHECK(run(StdThreadExecutor{}, split, true, false) == approx(mono));
        // A symmetric depot has the same tours, and no empty one (#263).
        CHECK(run(SequentialExecutor{}, depot, false, true) == approx(mono));
        CHECK(run(SequentialExecutor{}, depot, true, true) == approx(mono));
        CHECK(run(StdThreadExecutor{}, depot, true, true) == approx(mono));
    }
    CHECK(checked > 1000);
}

namespace {

/// A graph on `n` vertices (source 0, sink n-1) priced with a
/// `CumulativeCostResource`. The main resource is a load apart from the
/// travel times, so a label that dominates by load can arrive later: T and W
/// then decide the domination. `best()` enumerates every source-sink path
/// within the load windows.
struct CumulativeCostInstance {
    int n = 0;
    std::vector<int> from, to;
    std::vector<double> cost, travel, weight, load;
    std::vector<double> tw_lb, tw_ub;
    const double* arc_res[1] = {};
    const double* v_lb[1] = {};
    const double* v_ub[1] = {};
    ProblemView pv;
    // Bounds on the weight a forward label can still collect and the time a
    // backward one can still be put back; finish_view() computes them when
    // left negative.
    double w_max = -1.0;
    double t_max = -1.0;

    CumulativeCostInstance() = default;
    CumulativeCostInstance(const CumulativeCostInstance&) = delete;
    CumulativeCostInstance& operator=(const CumulativeCostInstance&) = delete;

    void add_arc(int i, int j, double c, double l, double w, double q) {
        from.push_back(i);
        to.push_back(j);
        cost.push_back(c);
        travel.push_back(l);
        weight.push_back(w);
        load.push_back(q);
    }

    void finish_view(double capacity) {
        tw_lb.assign(static_cast<std::size_t>(n), 0.0);
        tw_ub.assign(static_cast<std::size_t>(n), capacity);
        arc_res[0] = load.data();
        v_lb[0] = tw_lb.data();
        v_ub[0] = tw_ub.data();
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
        if (w_max < 0.0 || t_max < 0.0) {
            tight_bounds();
        }
    }

    /// The tightest valid bounds on a DAG whose arcs go i → j > i: W_max the
    /// heaviest path to the sink from any vertex but the source, T_max the
    /// longest path from the source to any vertex but the sink (the source
    /// and sink hold one label each, which nothing is compared with). Loose
    /// bounds hide a domination that overprices nothing, so these are what
    /// tests one.
    void tight_bounds() {
        const auto un = static_cast<std::size_t>(n);
        std::vector<double> suffix(un, 0.0);
        std::vector<double> prefix(un, 0.0);
        for (std::size_t a = from.size(); a-- > 0;) {  // descending tails
            const auto i = static_cast<std::size_t>(from[a]);
            suffix[i] = std::max(suffix[i], weight[a] + suffix[static_cast<std::size_t>(to[a])]);
        }
        for (std::size_t a = 0; a < from.size(); ++a) {  // ascending tails
            const auto j = static_cast<std::size_t>(to[a]);
            prefix[j] = std::max(prefix[j], prefix[static_cast<std::size_t>(from[a])] + travel[a]);
        }
        w_max = *std::max_element(suffix.begin() + 1, suffix.end());
        t_max = *std::max_element(prefix.begin(), prefix.end() - 1);
    }

    [[nodiscard]] CumulativeCostResource resource() const {
        return {travel.data(), weight.data(), w_max, t_max, static_cast<int>(from.size())};
    }

    /// Min cost over every source-sink path within the windows: base costs
    /// plus Σ w_a · (arrival time at a's head).
    [[nodiscard]] double best() const {
        double out = INF;
        auto dfs = [&](auto&& self, int v, double t, double q, double c) -> void {
            if (v == n - 1) {
                out = std::min(out, c);
                return;
            }
            for (std::size_t a = 0; a < from.size(); ++a) {
                if (from[a] != v) {
                    continue;
                }
                const double t2 = t + travel[a];
                const double q2 = q + load[a];
                if (q2 <= tw_ub[static_cast<std::size_t>(to[a])]) {
                    self(self, to[a], t2, q2, c + cost[a] + weight[a] * t2);
                }
            }
        };
        dfs(dfs, 0, 0.0, 0.0, 0.0);
        return out;
    }
};

/// Solves `inst` mono, bidir and parallel bidir in the exact stage, and
/// checks each finds `want` as its best, completely, with every path costing
/// under `cost_of` what labelling gave it.
void check_cumulative_cost_modes(const CumulativeCostInstance& inst, double want) {
    using Pack = ResourcePack<CumulativeCostResource>;
    auto check = [&](auto& bg, bool exact) {
        bg.build();
        const auto paths = bg.solve();
        CHECK(bg.exact_complete());
        CHECK(best_reduced_cost(paths) == approx(want));
        check_cost_of_paths(bg, paths, exact);
    };
    {
        INFO("mono");
        BucketGraph<Pack> bg(inst.pv, Pack(inst.resource()),
                             {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .stage = Stage::Exact});
        check(bg, true);
    }
    {
        INFO("bidir");
        BucketGraph<Pack> bg(inst.pv, Pack(inst.resource()),
                             {.bucket_steps = {1.0, 1.0},
                              .theta = 1e9,
                              .bidirectional = true,
                              .stage = Stage::Exact});
        check(bg, false);
    }
    {
        INFO("parallel bidir");
        BucketGraph<Pack, StdThreadExecutor> bg(inst.pv, Pack(inst.resource()),
                                                {.bucket_steps = {1.0, 1.0},
                                                 .theta = 1e9,
                                                 .bidirectional = true,
                                                 .stage = Stage::Exact});
        check(bg, false);
    }
}

}  // namespace

TEST_CASE("CumulativeCostResource: the cheaper of two routes is found in every mode (#252)") {
    // Two routes, arcs (cost, travel l, weight w, load):
    //   A: 0→1 (−2.5, 1.5, 0, 0), 1→3 (0, 1, 1, 0): −2.5 + 1 · 2.5 = 0
    //   B: 0→2 (−3.5, 0.25, 4, 0.5), 2→1 (0, 0.25, 0, 0.5), 1→3:
    //      −3.5 + 4 · 0.25 + 1 · 1.5 = −1
    // At vertex 1 both cost −2.5; A has load 0, T 1.5, S 0 and B load 1,
    // T 0.5, S 1. With W_max = 1, A costs up to (1.5 − 0.5) · 1 more than B
    // on any completion, so neither dominates. Counting S1 − S2 on top of
    // costs that hold S let A dominate B: −2.5 − 1 + 1 ≤ −2.5.
    CumulativeCostInstance inst;
    inst.n = 4;
    inst.add_arc(0, 1, -2.5, 1.5, 0.0, 0.0);
    inst.add_arc(0, 2, -3.5, 0.25, 4.0, 0.5);
    inst.add_arc(2, 1, 0.0, 0.25, 0.0, 0.5);
    inst.add_arc(1, 3, 0.0, 1.0, 1.0, 0.0);
    // Heaviest path to the sink from 1 or 2: 1; longest from 0 to 0-2: 1.5.
    inst.w_max = 1.0;
    inst.t_max = 1.5;
    inst.finish_view(10.0);
    REQUIRE(inst.best() == -1.0);
    check_cumulative_cost_modes(inst, -1.0);
}

TEST_CASE("CumulativeCostResource: labelling finds the brute-force best path (#252)") {
    // Every arc into the sink weighs 3, so a completion's weight is W_max,
    // and only arcs out of the source weigh otherwise: S then differs between
    // labels that meet, where a domination that counts it shows. The old
    // S1 − S2 term missed the best path on 6 of these 400 seeds (libstdc++;
    // 113 have a negative best there, and libc++ draws other instances).
    constexpr int N = 8;
    int negative = 0;
    for (unsigned seed = 1; seed <= 400; ++seed) {
        CAPTURE(seed);
        CumulativeCostInstance inst;
        inst.n = N;
        std::mt19937 rng(seed);
        std::uniform_int_distribution<int> small(0, 3);
        std::uniform_int_distribution<int> base(-8, 0);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (int i = 0; i < N - 1; ++i) {
            for (int j = i + 1; j < N; ++j) {
                if (j != i + 1 && unit(rng) >= 0.5) {
                    continue;
                }
                const double c = base(rng);
                const double l = 1.0 + small(rng);
                double w = 0.0;
                if (j == N - 1) {
                    w = 3.0;
                } else if (i == 0) {
                    w = 1.0 + small(rng);
                }
                const double q = small(rng) == 3 ? 1.0 : 0.0;
                inst.add_arc(i, j, c, l, w, q);
            }
        }
        // Some paths overrun the load.
        inst.finish_view(1.0 + small(rng));
        const double want = inst.best();
        if (want == INF) {
            continue;
        }
        negative += want < 0.0 ? 1 : 0;
        check_cumulative_cost_modes(inst, want);
    }
    CHECK(negative >= 50);
}

// The jump arcs of BG2021 §4.1 straight from the definition, as
// obtain_jump_arcs built them before #128: for each bucket b not closed to the
// direction (#273) and each arc a at its vertex that b lacks, the component-wise minimal (fw) /
// maximal (bw) buckets b' ≻ b of the same vertex that hold a. Entries are (arc_id, jump_bucket,
// to_vertex), sorted per bucket.
using JumpKey = std::array<int, 3>;

template <typename BG>
static std::vector<std::vector<JumpKey>> reference_jump_arcs(const BG& bg, const ProblemView& pv,
                                                             bool fw) {
    const int nb = bg.n_buckets();
    std::vector<std::vector<JumpKey>> out(nb);
    // Buckets of a vertex are contiguous and row-major in (k0, k1).
    std::vector<int> start(pv.n_vertices, -1);
    std::vector<int> count(pv.n_vertices, 0);
    std::vector<int> n1(pv.n_vertices, 0);
    for (int bi = 0; bi < nb; ++bi) {
        const auto& b = bg.bucket(bi);
        if (start[b.vertex] < 0) {
            start[b.vertex] = bi;
        }
        ++count[b.vertex];
        if (b.lb[0] == bg.bucket(start[b.vertex]).lb[0]) {
            ++n1[b.vertex];
        }
    }
    auto holds = [&](int bi, int a) {
        const auto arcs = bg.bucket_arcs(bi, fw ? Direction::Forward : Direction::Backward);
        return std::ranges::contains(arcs, a, &BucketArc::arc_id);
    };
    for (int bi = 0; bi < nb; ++bi) {
        const int v = bg.bucket(bi).vertex;
        if (bg.is_bucket_closed(bi, fw ? Direction::Forward : Direction::Backward) ||
            count[v] <= 1) {
            continue;
        }
        const int k0 = (bi - start[v]) / n1[v];
        const int k1 = (bi - start[v]) % n1[v];
        for (int a = 0; a < pv.n_arcs; ++a) {
            if ((fw ? pv.arc_from[a] : pv.arc_to[a]) != v || holds(bi, a)) {
                continue;
            }
            std::vector<std::array<int, 2>> succ;
            std::vector<int> succ_bi;
            for (int b2 = start[v]; b2 < start[v] + count[v]; ++b2) {
                const int j0 = (b2 - start[v]) / n1[v];
                const int j1 = (b2 - start[v]) % n1[v];
                const bool after = fw ? (j0 >= k0 && j1 >= k1 && (j0 > k0 || j1 > k1))
                                      : (j0 <= k0 && j1 <= k1 && (j0 < k0 || j1 < k1));
                if (after && holds(b2, a)) {
                    succ.push_back({j0, j1});
                    succ_bi.push_back(b2);
                }
            }
            for (size_t i = 0; i < succ.size(); ++i) {
                bool dominated = false;
                for (size_t j = 0; j < succ.size() && !dominated; ++j) {
                    dominated =
                        j != i && (fw ? (succ[j][0] <= succ[i][0] && succ[j][1] <= succ[i][1])
                                      : (succ[j][0] >= succ[i][0] && succ[j][1] >= succ[i][1]));
                }
                if (!dominated) {
                    out[bi].push_back({a, succ_bi[i], fw ? pv.arc_to[a] : pv.arc_from[a]});
                }
            }
        }
        std::ranges::sort(out[bi]);
    }
    return out;
}

// Jump arcs checked, and the (bucket, arc) pairs whose front has two or more.
struct JumpCount {
    int arcs = 0;
    int multi = 0;
};

template <typename BG>
static JumpCount check_jump_arcs(const BG& bg, const ProblemView& pv, bool fw) {
    const auto want = reference_jump_arcs(bg, pv, fw);
    JumpCount n;
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        CAPTURE(bi);
        std::vector<JumpKey> got;
        for (const auto& ja : bg.jump_arcs(bi, fw ? Direction::Forward : Direction::Backward)) {
            got.push_back({ja.arc_id, ja.jump_bucket, ja.to_vertex});
            CHECK(ja.real_cost == pv.arc_base_cost[ja.arc_id]);
            CHECK(ja.resource[0] == pv.arc_resource[0][ja.arc_id]);
            // Where the jump bucket's own bucket arc leads (#374).
            const auto held =
                bg.bucket_arcs(ja.jump_bucket, fw ? Direction::Forward : Direction::Backward);
            const auto ba = std::ranges::find(held, ja.arc_id, &BucketArc::arc_id);
            REQUIRE(ba != held.end());
            CHECK(ja.to_bucket == ba->to_bucket);
        }
        std::ranges::sort(got);
        CHECK(got == want[bi]);
        n.arcs += static_cast<int>(got.size());
        for (size_t i = 1; i < got.size(); ++i) {
            // got is sorted, so a run of one arc id is one front.
            n.multi +=
                (got[i][0] == got[i - 1][0] && (i == 1 || got[i - 2][0] != got[i][0])) ? 1 : 0;
        }
    }
    return n;
}

TEST_CASE("jump arcs after elimination match their definition (#128)") {
    int jumps = 0;
    // Fronts of two or more buckets exist only in 2D: count them per direction.
    std::array<int, 2> multi_2d{};
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 60; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const int n = inst.pv.n_vertices;
            std::mt19937 rng(seed);
            std::uniform_real_distribution<double> U(0, 1);
            std::vector<double> dual(n, 0.0);
            for (int v = 1; v < n - 1; ++v) {
                dual[v] = U(rng) * 15;
            }
            std::vector<double> reduced(inst.cost_v);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                reduced[a] -= dual[inst.to_v[a]];
            }
            for (int mode = 0; mode < 3; ++mode) {
                CAPTURE(mode);
                const bool bidir = mode > 0;
                BucketGraph<ResourcePack<>> bg(inst.pv, ResourcePack<>{},
                                               {.bucket_steps = {1.5, n_main == 2 ? 1.0 : 0.0},
                                                .theta = 1e9,
                                                .bidirectional = bidir,
                                                .stage = Stage::Exact});
                bg.build();
                bg.update_arc_costs(reduced.data());
                auto paths = bg.solve();
                if (paths.empty()) {
                    continue;
                }
                const double gap = 2.0 + U(rng) * 6.0;
                bg.fix_buckets(gap);
                if (mode == 2) {
                    bg.eliminate_arcs_label_based(gap);
                } else {
                    bg.eliminate_arcs(gap);
                }
                for (bool fw : {true, false}) {
                    if (!fw && !bidir) {
                        continue;
                    }
                    const auto n = check_jump_arcs(bg, inst.pv, fw);
                    jumps += n.arcs;
                    if (n_main == 2) {
                        multi_2d[fw ? 0 : 1] += n.multi;
                    }
                }
            }
        }
    }
    CHECK(jumps > 1000);
    CHECK(multi_2d[0] > 0);
    CHECK(multi_2d[1] > 0);
}

// Where bucket bi's arc a leads: the bucket of the arc's other end that holds
// the load bi's corner arrives with, and so starts at or below it. Vertex v's
// buckets are those from start[v] to start[v + 1].
template <typename BG>
static int bucket_led_to(const BG& bg, const ProblemView& pv, const std::vector<int>& start,
                         int n_main, int bi, int a, Direction dir) {
    const bool fw = dir == Direction::Forward;
    const auto& b = bg.bucket(bi);
    const int v = fw ? pv.arc_to[a] : pv.arc_from[a];
    std::array<double, 2> q{};
    for (int r = 0; r < n_main; ++r) {
        const double d = pv.arc_resource[r][a];
        // Only a vertex's last bucket holds its ub.
        const double top = b.ub[r] >= pv.vertex_ub[r][b.vertex]
                               ? pv.vertex_ub[r][b.vertex]
                               : std::nextafter(b.ub[r], -std::numeric_limits<double>::infinity());
        q[r] = fw ? std::max(b.lb[r] + d, pv.vertex_lb[r][v])
                  : std::max(std::min(top - d, pv.vertex_ub[r][v]), pv.vertex_lb[r][v]);
    }
    // Buckets come by rising load, so the last that starts at or below q.
    for (int b2 = start[v + 1] - 1; b2 >= start[v]; --b2) {
        const auto& to = bg.bucket(b2);
        if (to.lb[0] <= q[0] && (n_main < 2 || to.lb[1] <= q[1])) {
            return b2;
        }
    }
    return -1;
}

// Whether dir's SCCs are those of the bucket arcs and the steps to the next
// bucket of the same vertex, from edges listed here one by one. Also their
// ids, which follow the order of the edges, and labelling follows them.
template <typename BG>
static bool sccs_match_arcs(const BG& bg, int n_main, Direction dir) {
    const int nb = bg.n_buckets();
    std::vector<std::vector<int>> edges(static_cast<std::size_t>(nb));
    for (int bi = 0; bi < nb; ++bi) {
        for (const BucketArc& ba : bg.bucket_arcs(bi, dir)) {
            edges[bi].push_back(ba.to_bucket);
        }
        const auto& b = bg.bucket(bi);
        for (int r = 0; r < n_main; ++r) {
            int next = -1;
            for (int b2 = 0; b2 < nb; ++b2) {
                const auto& c = bg.bucket(b2);
                const bool past = dir == Direction::Forward ? c.lb[r] > b.lb[r] : c.lb[r] < b.lb[r];
                if (c.vertex != b.vertex || !past || c.lb[1 - r] != b.lb[1 - r]) {
                    continue;
                }
                if (next < 0 ||
                    std::abs(c.lb[r] - b.lb[r]) < std::abs(bg.bucket(next).lb[r] - b.lb[r])) {
                    next = b2;
                }
            }
            if (next >= 0) {
                edges[bi].push_back(next);
            }
        }
    }
    std::vector<int> want;
    bgspprc::detail::tarjan_scc(
        nb, [&](int bi, int k) { return k < std::ssize(edges[bi]) ? edges[bi][k] : -1; }, want);
    return std::ranges::equal(bg.bucket_scc_ids(dir), want);
}

TEST_CASE("bucket arcs of vertices with over 64 arcs match their definition (#368)") {
    // 88 arcs a vertex, so that a bucket's mask takes two words.
    constexpr int kN = 90;
    int far_kept = 0;  // arcs in the second word
    int far_eliminated = 0;
    int jumps = 0;
    for (const auto& [n_main, label_based] :
         {std::pair{1, false}, std::pair{2, false}, std::pair{1, true}, std::pair{2, true}}) {
        CAPTURE(n_main);
        CAPTURE(label_based);
        const RandomTwInstance inst(5, n_main, kN);
        const ProblemView& pv = inst.pv;
        BucketGraph<ResourcePack<>> bg(pv, ResourcePack<>{},
                                       {.bucket_steps = {8.0, n_main == 2 ? 4.0 : 0.0},
                                        .theta = 1e9,
                                        .bidirectional = true,
                                        .stage = Stage::Exact});
        bg.build();
        // An arc's place among those of its vertex, in adjacency order.
        std::array<std::vector<int>, 2> place;
        for (const bool fw : {true, false}) {
            std::vector<int> seen(kN, 0);
            for (int a = 0; a < pv.n_arcs; ++a) {
                place[fw ? 0 : 1].push_back(seen[fw ? pv.arc_from[a] : pv.arc_to[a]]++);
            }
        }
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            const auto& b = bg.bucket(bi);
            std::vector<int> want;
            for (int a = 0; a < pv.n_arcs; ++a) {
                bool fits = pv.arc_from[a] == b.vertex;
                for (int r = 0; r < n_main; ++r) {
                    fits = fits && b.lb[r] + pv.arc_resource[r][a] <= pv.vertex_ub[r][pv.arc_to[a]];
                }
                if (fits) {
                    want.push_back(a);
                }
            }
            std::vector<int> got;
            for (const BucketArc& ba : bg.bucket_arcs(bi, Direction::Forward)) {
                got.push_back(ba.arc_id);
            }
            CHECK(got == want);
        }
        std::vector<int> start(kN + 1, 0);
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            start[bg.bucket(bi).vertex + 1] = bi + 1;
        }
        for (const Direction dir : {Direction::Forward, Direction::Backward}) {
            int wrong = 0;
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                for (const BucketArc& ba : bg.bucket_arcs(bi, dir)) {
                    wrong +=
                        ba.to_bucket != bucket_led_to(bg, pv, start, n_main, bi, ba.arc_id, dir);
                }
            }
            CHECK(wrong == 0);
            CHECK(bg.n_cyclic_sccs(dir) > 0);
            CHECK(sccs_match_arcs(bg, n_main, dir));
        }

        const auto first = bg.solve();
        REQUIRE_FALSE(first.empty());
        const auto arc_ids = [&](int bi, Direction dir) {
            std::vector<int> ids;
            for (const BucketArc& ba : bg.bucket_arcs(bi, dir)) {
                ids.push_back(ba.arc_id);
            }
            return ids;
        };
        std::array<std::vector<std::vector<int>>, 2> before;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            before[0].push_back(arc_ids(bi, Direction::Forward));
            before[1].push_back(arc_ids(bi, Direction::Backward));
        }
        if (label_based) {
            bg.eliminate_arcs_label_based(2.0);
        } else {
            bg.eliminate_arcs(2.0);
        }
        for (const bool fw : {true, false}) {
            const Direction dir = fw ? Direction::Forward : Direction::Backward;
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                const std::vector<int>& had = before[fw ? 0 : 1][bi];
                const std::vector<int> kept = arc_ids(bi, dir);
                CHECK(std::ranges::is_sorted(had));
                CHECK(std::ranges::is_sorted(kept));
                CHECK(std::ranges::includes(had, kept));
                const auto far = [&](int a) { return place[fw ? 0 : 1][a] >= 64; };
                const auto n_kept = static_cast<int>(std::ranges::count_if(kept, far));
                far_kept += n_kept;
                far_eliminated += static_cast<int>(std::ranges::count_if(had, far)) - n_kept;
            }
            jumps += check_jump_arcs(bg, pv, fw).arcs;
        }
        const auto again = bg.solve();
        REQUIRE_FALSE(again.empty());
        CHECK(std::abs(again.front().reduced_cost - first.front().reduced_cost) < 1e-9);
    }
    CHECK(far_kept > 0);
    CHECK(far_eliminated > 0);
    CHECK(jumps > 0);
}

// Every bucket of bi's vertex at or past it in direction dir, bi included: the
// component-wise later ones forward, the earlier ones backward.
template <typename BG>
static std::vector<int> buckets_from(const BG& bg, int bi, Direction dir) {
    const auto& b = bg.bucket(bi);
    std::vector<int> out;
    for (int b2 = 0; b2 < bg.n_buckets(); ++b2) {
        const auto& c = bg.bucket(b2);
        const bool past = dir == Direction::Forward ? c.lb[0] >= b.lb[0] && c.lb[1] >= b.lb[1]
                                                    : c.lb[0] <= b.lb[0] && c.lb[1] <= b.lb[1];
        if (c.vertex == b.vertex && past) {
            out.push_back(b2);
        }
    }
    return out;
}

TEST_CASE("closed buckets and no_jump_arcs' kept arcs match their definition (#273, #274)") {
    int fixed_but_open = 0;
    int put_back = 0;
    int wide_put_back = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 16; ++seed) {
            // The last with 88 arcs a vertex: over 64, so two words a mask (#368).
            const bool wide = seed == 15;
            for (int mode = 0; mode < 3; ++mode) {
                CAPTURE(n_main);
                CAPTURE(seed);
                CAPTURE(mode);
                const bool bidir = mode > 0;
                RandomTwInstance inst(seed, n_main, wide ? 90 : 0);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                std::vector<double> reduced(inst.cost_v);
                std::vector<double> dual(inst.pv.n_vertices, 0.0);
                for (int v = 1; v < inst.pv.n_vertices - 1; ++v) {
                    dual[v] = U(rng) * 15;
                }
                for (int a = 0; a < inst.pv.n_arcs; ++a) {
                    reduced[a] -= dual[inst.to_v[a]];
                }
                using BG = BucketGraph<ResourcePack<>>;
                const double step_1 = wide ? 4.0 : 1.0;
                BG::Options opts{.bucket_steps = {wide ? 6.0 : 1.5, n_main == 2 ? step_1 : 0.0},
                                 .theta = 1e9,
                                 .bidirectional = bidir,
                                 .stage = Stage::Exact};
                // Alike but for jump arcs: `raw` keeps what the elimination
                // itself leaves.
                BG raw(inst.pv, ResourcePack<>{}, opts);
                opts.no_jump_arcs = true;
                BG bg(inst.pv, ResourcePack<>{}, opts);
                double gap = 0.0;
                for (BG* g : {&raw, &bg}) {
                    g->build();
                    g->update_arc_costs(reduced.data());
                    const auto paths = g->solve();
                    if (paths.empty()) {
                        continue;
                    }
                    gap = best_reduced_cost(paths) + 2.0;
                    g->fix_buckets(gap);
                    CHECK(g->n_jump_arcs() == 0);  // only elimination makes them (#264)
                    if (mode == 2) {
                        g->eliminate_arcs_label_based(gap);
                    } else {
                        g->eliminate_arcs(gap);
                    }
                }
                CHECK(bg.n_jump_arcs() == 0);
                int64_t jump_arcs = 0;
                for (int bi = 0; bi < raw.n_buckets(); ++bi) {
                    jump_arcs += std::ssize(raw.jump_arcs(bi, Direction::Forward));
                    if (bidir) {
                        jump_arcs += std::ssize(raw.jump_arcs(bi, Direction::Backward));
                    }
                }
                CHECK(raw.n_jump_arcs() == jump_arcs);
                for (const Direction dir : {Direction::Forward, Direction::Backward}) {
                    int closed = 0;
                    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                        CAPTURE(bi);
                        const auto past = buckets_from(bg, bi, dir);
                        const bool want = std::ranges::all_of(
                            past, [&](int b2) { return bg.is_bucket_fixed(b2); });
                        CHECK(bg.is_bucket_closed(bi, dir) == want);
                        closed += want ? 1 : 0;
                        fixed_but_open += bg.is_bucket_fixed(bi) && !want ? 1 : 0;
                        if (want || (dir == Direction::Backward && !bidir)) {
                            continue;
                        }
                        CHECK(bg.jump_arcs(bi, dir).empty());
                        std::set<int> keep;
                        for (const int b2 : past) {
                            if (!bg.is_bucket_closed(b2, dir)) {
                                for (const auto& ba : raw.bucket_arcs(b2, dir)) {
                                    keep.insert(ba.arc_id);
                                }
                            }
                        }
                        std::vector<int> got;
                        for (const auto& ba : bg.bucket_arcs(bi, dir)) {
                            got.push_back(ba.arc_id);
                        }
                        // In adjacency order too, as a std::set is.
                        CHECK(std::ranges::equal(got, keep));
                        const auto back =
                            static_cast<int>(got.size() - raw.bucket_arcs(bi, dir).size());
                        put_back += back;
                        wide_put_back += wide ? back : 0;
                    }
                    CHECK(bg.n_closed_buckets(dir) == closed);
                    CHECK(closed <= bg.n_fixed_buckets());
                }
                bg.reset_elimination();
                CHECK(bg.n_closed_buckets(Direction::Forward) == 0);
                CHECK(bg.n_closed_buckets(Direction::Backward) == 0);
            }
        }
    }
    CHECK(fixed_but_open > 100);
    CHECK(put_back > 100);
    CHECK(wide_put_back > 100);
}

// Solve at `before`, fix or eliminate at gap, then solve at `after`: the
// second solve must still find a path at most `kept`, the cost at `after` of
// one that cost less than gap at `before` (#273, #274).
static void check_kept_path_found(const ProblemView& pv, const std::vector<double>& before,
                                  double gap, const std::vector<double>& after, double kept) {
    for (const bool bidir : {false, true}) {
        for (const bool no_jump : {false, true}) {
            for (int cut = 1; cut < 6; ++cut) {  // fix, eliminate, both; then by labels
                CAPTURE(bidir);
                CAPTURE(no_jump);
                CAPTURE(cut);
                BucketGraph<ResourcePack<>> bg(
                    pv, ResourcePack<>{},
                    {.bucket_steps = {1.0, pv.n_main_resources == 2 ? 1.0 : 0.0},
                     .theta = 1e9,
                     .bidirectional = bidir,
                     .no_jump_arcs = no_jump,
                     .stage = Stage::Exact});
                bg.build();
                bg.update_arc_costs(before.data());
                bg.solve();
                if (cut % 2 == 1) {
                    CHECK(bg.fix_buckets(gap) > 0);
                }
                if (cut == 2 || cut == 3) {
                    bg.eliminate_arcs(gap);
                } else if (cut > 3) {
                    bg.eliminate_arcs_label_based(gap);
                }
                CHECK(bg.n_fixed_buckets() + bg.eliminated_bucket_arcs() > 0);
                bg.update_arc_costs(after.data());
                const auto paths = bg.solve();
                CHECK(bg.exact_complete());
                CHECK(best_reduced_cost(paths) <= kept + 1e-9);
            }
        }
    }
}

TEST_CASE("fixing and elimination keep the paths within the gap once the costs change") {
    SECTION("a lap") {
        // 0 → 3 (→ 2 → 3)* → 1 with 0 to 2 laps, from the #273 repro. The
        // sink is reached at 6, 6 and 10, and only 2 laps are kept; then the
        // label of no lap dominates the others at vertex 3.
        std::vector<int> from = {0, 2, 3, 3};
        std::vector<int> to = {3, 3, 1, 2};
        std::vector<double> q = {1, 2, 1, 2};
        std::vector<double> lb = {0, 6, 0, 0};
        std::vector<double> ub = {10, 10, 10, 10};
        const std::vector<double> before = {0, 0, 0, -5};
        const double* res[] = {q.data()};
        const double* v_lb[] = {lb.data()};
        const double* v_ub[] = {ub.data()};
        ProblemView pv;
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 1;
        pv.n_arcs = 4;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = before.data();
        pv.n_resources = 1;
        pv.arc_resource = res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
        check_kept_path_found(pv, before, -9.0, {0, 0, 0, 1}, 2.0);
    }
    SECTION("two incomparable later buckets") {
        // Three arcs 0 → 1, reaching (0, 0), (4, 0) and (0, 4), then 1 → 2
        // for nothing or for (8, 8). Kept: the last two by the free arc, and
        // the first by the other, so its bucket at 1 stays and that of the
        // free arc at the sink is ruled out. Then the first dominates both.
        std::vector<int> from = {0, 0, 0, 1, 1};
        std::vector<int> to = {1, 1, 1, 2, 2};
        std::vector<double> q0 = {0, 4, 0, 0, 8};
        std::vector<double> q1 = {0, 0, 4, 0, 8};
        std::vector<double> lb = {0, 0, 0};
        std::vector<double> ub = {10, 10, 10};
        const std::vector<double> before = {0, -10, -10, 0, -10};
        const double* res[] = {q0.data(), q1.data()};
        const double* v_lb[] = {lb.data(), lb.data()};
        const double* v_ub[] = {ub.data(), ub.data()};
        ProblemView pv;
        pv.n_vertices = 3;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = 5;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = before.data();
        pv.n_resources = 2;
        pv.arc_resource = res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 2;
        check_kept_path_found(pv, before, -5.0, {-3, 0, 0, 0, 20}, 0.0);
    }
    SECTION("a kept path dominated when the buckets were fixed") {
        // Both arcs 0 → 1 are within the gap, and the first dominates the
        // second's label, whose bucket then holds none; the costs turn. The
        // detour 0 → 3 → 2 is there to be cut.
        std::vector<int> from = {0, 0, 1, 0, 3};
        std::vector<int> to = {1, 1, 2, 3, 2};
        std::vector<double> q = {1, 3, 1, 1, 1};
        std::vector<double> lb = {0, 0, 0, 0};
        std::vector<double> ub = {10, 10, 10, 10};
        const std::vector<double> before = {-10, -9, 0, 100, 100};
        const double* res[] = {q.data()};
        const double* v_lb[] = {lb.data()};
        const double* v_ub[] = {ub.data()};
        ProblemView pv;
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = 5;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = before.data();
        pv.n_resources = 1;
        pv.arc_resource = res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
        check_kept_path_found(pv, before, -8.0, {5, 0, 0, 100, 100}, 0.0);
    }
}

TEST_CASE("cost_of matches labelling with an R1C dual, through Solver") {
    constexpr int N = 6;
    int from[] = {0, 0, 1, 2, 3, 4, 1, 2};
    int to[] = {1, 2, 3, 4, 5, 5, 4, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0, 2.0, 1.0, 7.0, 8.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0, 1.0, 2.0, 3.0, 2.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = 8;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    using R1CPack = ResourcePack<R1CResource>;
    // A 3-row subset cut over {1, 3, 4}, remembered on every arc: a path
    // through two of them pays beta = 5.
    R1Cut cut;
    cut.base_set = {1, 3, 4};
    cut.multipliers = {0.5, 0.5, 0.5};
    for (int a = 0; a < 8; ++a) {
        cut.memory_arcs.emplace_back(a, 0);
    }
    cut.dual_value = -5.0;

    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        Solver<R1CPack> solver(pv, R1CPack{R1CResource{}},
                               {.bucket_steps = {5.0, 0.0}, .bidirectional = bidir, .theta = 1e9});
        solver.resource<R1CResource>().set_cuts({{cut}}, N, 8);
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();
        REQUIRE(!paths.empty());
        bool saw_cut = false;
        for (const auto& p : paths) {
            auto c = solver.cost_of(p.arcs);
            REQUIRE(c.has_value());
            const auto w =
                c.value_or(Solver<R1CPack>::WalkCost{.reduced_cost = INF, .original_cost = INF});
            CHECK(w.reduced_cost == approx(p.reduced_cost).epsilon(1e-9));
            CHECK(w.original_cost == approx(p.original_cost).epsilon(1e-9));
            saw_cut = saw_cut || w.reduced_cost > w.original_cost + 1.0;
        }
        CHECK(saw_cut);
        // 0 -> 1 -> 3 -> 5 visits 1 and 3.
        auto c = solver.cost_of(std::vector<int>{0, 2, 4});
        REQUIRE(c.has_value());
        const auto w =
            c.value_or(Solver<R1CPack>::WalkCost{.reduced_cost = INF, .original_cost = INF});
        CHECK(w.reduced_cost == approx(16.0));
        CHECK(w.original_cost == approx(11.0));
    }
}

// ════════════════════════════════════════════════════════════════════
// Borrowed adjacency (#133)
// ════════════════════════════════════════════════════════════════════

template <typename Path>
static void check_same_paths(const std::vector<Path>& a, const std::vector<Path>& b) {
    REQUIRE(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        CAPTURE(i);
        CHECK(a[i].arcs == b[i].arcs);
        CHECK(a[i].vertices == b[i].vertices);
        CHECK(a[i].reduced_cost == b[i].reduced_cost);
        CHECK(a[i].original_cost == b[i].original_cost);
    }
}

// A temporary CsrAdjacency would dangle once the constructor returns, so it
// does not convert; an lvalue one and a plain view do.
static_assert(!std::is_constructible_v<BucketGraph<ResourcePack<>>, const ProblemView&,
                                       CsrAdjacency, ResourcePack<>>);
static_assert(std::is_constructible_v<BucketGraph<ResourcePack<>>, const ProblemView&,
                                      const CsrAdjacency&, ResourcePack<>>);
static_assert(std::is_constructible_v<Solver<ResourcePack<>>, const ProblemView&, AdjacencyView,
                                      ResourcePack<>>);
static_assert(!std::is_constructible_v<Solver<ResourcePack<>>, const ProblemView&, CsrAdjacency,
                                       ResourcePack<>>);

/// The CSR of `pv`'s arcs with each vertex's arcs in reverse arc-index order,
/// as a caller's own CSR might list them.
struct ReversedCsr {
    std::vector<int> out_begin, out_arcs, in_begin, in_arcs;

    explicit ReversedCsr(const ProblemView& pv) {
        CsrAdjacency csr;
        csr.build(pv);
        for (int v = 0; v < pv.n_vertices; ++v) {
            out_begin.push_back(static_cast<int>(out_arcs.size()));
            in_begin.push_back(static_cast<int>(in_arcs.size()));
            const auto o = csr.outgoing(v);
            const auto i = csr.incoming(v);
            out_arcs.insert(out_arcs.end(), o.rbegin(), o.rend());
            in_arcs.insert(in_arcs.end(), i.rbegin(), i.rend());
        }
        out_begin.push_back(pv.n_arcs);
        in_begin.push_back(pv.n_arcs);
    }

    [[nodiscard]] AdjacencyView view() const {
        return {.out_begin = out_begin.data(),
                .out_arcs = out_arcs.data(),
                .in_begin = in_begin.data(),
                .in_arcs = in_arcs.data(),
                .n_vertices = static_cast<int>(out_begin.size()) - 1,
                .n_arcs = static_cast<int>(out_arcs.size())};
    }
};

TEST_CASE("a borrowed adjacency gives the same paths as an owned one (#133)") {
    using Pack = ResourcePack<NgPathResource>;
    using BG = BucketGraph<Pack>;
    int checked = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 40; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
            std::mt19937 rng(seed);
            std::uniform_real_distribution<double> U(0, 1);
            std::vector<double> reduced(inst.cost_v);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                reduced[a] -= inst.to_v[a] < n - 1 ? U(rng) * 15 : 0.0;
            }
            CsrAdjacency csr;
            csr.build(inst.pv);
            const ReversedCsr reversed(inst.pv);
            for (bool bidir : {false, true}) {
                CAPTURE(bidir);
                const BG::Options opts{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                       .theta = 1e9,
                                       .bidirectional = bidir};
                BG owned(inst.pv, Pack(ng), opts);
                BG borrowed(inst.pv, csr, Pack(ng), opts);
                BG reordered(inst.pv, reversed.view(), Pack(ng), opts);
                CHECK(owned.owns_adjacency());
                CHECK_FALSE(borrowed.owns_adjacency());
                CHECK_FALSE(reordered.owns_adjacency());
                std::vector<std::vector<BG::Path>> paths;
                for (BG* bg : {&owned, &borrowed, &reordered}) {
                    bg->build();
                    bg->update_arc_costs(reduced.data());
                    paths.push_back(bg->solve());
                }
                // The same CSR order labels identically; another order may
                // break ties apart but finds the same optimum.
                check_same_paths(paths[0], paths[1]);
                CHECK(best_reduced_cost(paths[2]) ==
                      approx(best_reduced_cost(paths[0])).epsilon(1e-9));
                CHECK(paths[2].empty() == paths[0].empty());
                checked += static_cast<int>(paths[0].size());
            }
        }
    }
    CHECK(checked > 100);
}

TEST_CASE("Solver with a borrowed adjacency matches the owning one (#133)") {
    using Pack = ResourcePack<>;
    using S = Solver<Pack>;
    for (int seed = 0; seed < 20; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        std::vector<double> reduced(inst.cost_v);
        for (int a = 0; a < inst.pv.n_arcs; ++a) {
            reduced[a] -= 6.0;
        }
        CsrAdjacency csr;
        csr.build(inst.pv);
        const S::Options opts{.bucket_steps = {2.0, 0.0}, .theta = 1e9};
        S owned(inst.pv, Pack{}, opts);
        S borrowed(inst.pv, csr.view(), Pack{}, opts);
        CHECK(owned.owns_adjacency());
        CHECK_FALSE(borrowed.owns_adjacency());
        for (S* s : {&owned, &borrowed}) {
            s->set_stage(Stage::Exact);
            s->build();
            s->update_arc_costs(reduced);
        }
        check_same_paths(owned.solve(), borrowed.solve());
    }
}

TEST_CASE("Solver::set_theta prices the next solve as a Solver built with that theta (#228)") {
    using Pack = ResourcePack<>;
    using S = Solver<Pack>;
    // Pricing, an enumeration at its own gap, and pricing again: each solve
    // must match a fresh solver built with the theta set before it.
    const std::array<double, 6> thetas = {-1e-6, 1e9, -3.0, 2.0, -1e-6, -8.0};
    bool cut_differs = false;  // some theta returned other paths than the one before it
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (bool bidir : {false, true}) {
            for (int seed = 0; seed < 20; ++seed) {
                CAPTURE(n_main);
                CAPTURE(bidir);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                std::vector<double> reduced(inst.cost_v);
                for (double& c : reduced) {
                    c -= 6.0;
                }
                auto options = [&](double theta) {
                    return S::Options{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                      .bidirectional = bidir,
                                      .theta = theta};
                };
                auto ready = [&](S& s) {
                    s.set_stage(Stage::Exact);
                    s.build();
                    s.update_arc_costs(reduced);
                };
                S reused(inst.pv, Pack{}, options(thetas[0]));
                ready(reused);
                CHECK(reused.theta() == thetas[0]);
                std::size_t last_count = 0;
                for (std::size_t k = 0; k < thetas.size(); ++k) {
                    CAPTURE(k);
                    reused.set_theta(thetas[k]);
                    CHECK(reused.theta() == thetas[k]);
                    if (k == 3) {
                        // Its gap is gone by the solve below, which prices at
                        // the theta set, not at Options::theta.
                        reused.enumerate(5.0);
                    }
                    S fresh(inst.pv, Pack{}, options(thetas[k]));
                    ready(fresh);
                    const auto paths = reused.solve();
                    check_same_paths(paths, fresh.solve());
                    CHECK(reused.exact_complete() == fresh.exact_complete());
                    cut_differs = cut_differs || (k > 0 && paths.size() != last_count);
                    last_count = paths.size();
                }
            }
        }
    }
    CHECK(cut_differs);
}

TEST_CASE("Solver::set_theta takes a subproblem dual off the source arcs (#228)") {
    // Column generation's subproblem dual: subtracting it from every arc out
    // of the source at theta0 prices the same paths as the costs without it at
    // theta0 + dual, each costing the dual less. One solver follows the duals
    // through update_arc_costs() and set_theta(), as a CG loop would, and
    // eliminates, fixes and enumerates at gaps shifted by the dual: the
    // enumeration then lists the same paths.
    using Pack = ResourcePack<>;
    constexpr double theta0 = -1e-6;
    constexpr double gap = 5.0;
    auto arc_sets = [](const auto& paths) {
        std::vector<std::vector<int>> sets;
        sets.reserve(paths.size());
        for (const auto& p : paths) {
            sets.push_back(p.arcs);
        }
        std::ranges::sort(sets);
        return sets;
    };
    bool cut_any = false;  // some elimination or fixing removed something
    auto run = [&]<typename Exec>(Exec, bool bidir, bool parallel_bidir, int seed) {
        using S = Solver<Pack, Exec>;
        CAPTURE(bidir);
        CAPTURE(parallel_bidir);
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        std::vector<double> reduced(inst.cost_v);
        for (double& c : reduced) {
            c -= 6.0;
        }
        const typename S::Options opts{.bucket_steps = {2.0, 0.0},
                                       .bidirectional = bidir,
                                       .parallel_bidir = parallel_bidir,
                                       .theta = theta0};
        S moving(inst.pv, Pack{}, opts);
        moving.set_stage(Stage::Exact);
        moving.build();
        for (double dual : {4.0, -2.5, 11.0}) {
            CAPTURE(dual);
            std::vector<double> shifted(reduced);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                if (inst.pv.arc_from[a] == inst.pv.source) {
                    shifted[a] -= dual;
                }
            }
            S on_arcs(inst.pv, Pack{}, opts);
            on_arcs.set_stage(Stage::Exact);
            on_arcs.build();
            on_arcs.update_arc_costs(shifted);
            const auto expected = on_arcs.solve();

            moving.update_arc_costs(reduced);
            moving.set_theta(theta0 + dual);
            const auto got = moving.solve();
            REQUIRE(got.empty() == expected.empty());
            if (!got.empty()) {
                CHECK(best_reduced_cost(got) - dual == approx(best_reduced_cost(expected)));
            }

            // A cutoff moved after the solve must not stand in for the one it
            // pruned at: the gap is above theta0 + dual, so the solver first
            // labels at it.
            moving.set_theta(1e9);
            on_arcs.eliminate_arcs_label_based(gap);
            on_arcs.fix_buckets(gap);
            moving.eliminate_arcs_label_based(gap + dual);
            const int fixed = moving.fix_buckets(gap + dual);
            cut_any = cut_any || fixed > 0 || moving.eliminated_bucket_arcs() > 0;
            CHECK(arc_sets(moving.enumerate(gap + dual)) == arc_sets(on_arcs.enumerate(gap)));
            CHECK(moving.enumeration_complete());
            CHECK(on_arcs.enumeration_complete());
            moving.reset_elimination();  // the next dual moves the gap on the arc sum
        }
    };
    for (int seed = 0; seed < 20; ++seed) {
        run(SequentialExecutor{}, false, false, seed);
        run(SequentialExecutor{}, true, false, seed);
        run(StdThreadExecutor{}, true, true, seed);
    }
    CHECK(cut_any);

    const RandomTwInstance inst(0, 1);
    Solver<Pack> solver(inst.pv, Pack{});
    CHECK_THROWS_AS(solver.set_theta(std::nan("")), std::invalid_argument);
    CHECK(solver.theta() == theta0);
}

TEST_CASE("a borrowed adjacency that does not match the view is refused (#133)") {
    using Pack = ResourcePack<>;
    RandomTwInstance inst(3, 1);
    CsrAdjacency csr;
    csr.build(inst.pv);

    AdjacencyView fewer_arcs = csr.view();
    --fewer_arcs.n_arcs;
    CHECK_THROWS_AS(BucketGraph<Pack>(inst.pv, fewer_arcs, Pack{}), std::invalid_argument);

    AdjacencyView fewer_vertices = csr.view();
    --fewer_vertices.n_vertices;
    CHECK_THROWS_AS(BucketGraph<Pack>(inst.pv, fewer_vertices, Pack{}), std::invalid_argument);

    AdjacencyView no_arrays = csr.view();
    no_arrays.in_arcs = nullptr;
    CHECK_THROWS_AS(BucketGraph<Pack>(inst.pv, no_arrays, Pack{}), std::invalid_argument);
    CHECK_THROWS_AS(Solver<Pack>(inst.pv, AdjacencyView{}, Pack{}), std::invalid_argument);
}

TEST_CASE("cost_of refuses walks labelling would not produce") {
    // 0 -> 1 -> 2 (sink), and 0 -> 2 directly; vertex 1 closes at 1.
    int from[] = {0, 1, 0, 1};
    int to[] = {1, 2, 2, 1};
    double cost[] = {1.0, 2.0, 5.0, 0.5};
    double time_d[] = {1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 1.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.0, 0.0}});
    bg.build();

    auto ok = bg.cost_of(std::vector<int>{0, 1});
    REQUIRE(ok.has_value());
    const auto w =
        ok.value_or(BucketGraph<EmptyPack>::WalkCost{.reduced_cost = INF, .original_cost = INF});
    CHECK(w.reduced_cost == 3.0);
    CHECK(w.original_cost == 3.0);

    CHECK_FALSE(bg.cost_of(std::vector<int>{}).has_value());         // never leaves the source
    CHECK_FALSE(bg.cost_of(std::vector<int>{0}).has_value());        // ends short of the sink
    CHECK_FALSE(bg.cost_of(std::vector<int>{1, 0}).has_value());     // not a walk from the source
    CHECK_FALSE(bg.cost_of(std::vector<int>{0, 3, 1}).has_value());  // closes vertex 1's window
    CHECK_FALSE(bg.cost_of(std::vector<int>{0, 4}).has_value());     // arc id out of range
    CHECK_FALSE(bg.cost_of(std::vector<int>{-1}).has_value());

    // Reduced costs replace the base ones; an INF one forbids its arc.
    double reduced[] = {-4.0, 1.0, INF, 0.0};
    bg.update_arc_costs(reduced);
    auto rc = bg.cost_of(std::vector<int>{0, 1});
    REQUIRE(rc.has_value());
    const auto wr =
        rc.value_or(BucketGraph<EmptyPack>::WalkCost{.reduced_cost = INF, .original_cost = INF});
    CHECK(wr.reduced_cost == -3.0);
    CHECK(wr.original_cost == 3.0);
    CHECK_FALSE(bg.cost_of(std::vector<int>{2}).has_value());
}

TEST_CASE("Bidir finds the mono best at the default theta on random instances") {
    // Bidir at the default theta must return the mono best; a join skip that
    // took bw costs as non-negative lost it on seeds 936 and 1099 (1D) and
    // 459 (2D).
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 1200; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);

            auto best = [&](bool bidir) {
                BucketGraph<EmptyPack> bg(
                    inst.pv, EmptyPack{},
                    {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0}, .bidirectional = bidir});
                bg.build();
                return best_reduced_cost(bg.solve());
            };
            const double mono = best(false);
            const double bidir = best(true);
            if (mono >= INF) {
                CHECK(bidir >= INF);
            } else {
                CHECK(bidir == approx(mono));
            }
        }
    }
}

TEST_CASE("A fixed mid_frac keeps the mono best and its midpoint over solves (#209)") {
    // The midpoint stays at min lb + frac * (max ub - min lb) over repeated
    // exact solves, sequential and parallel bidir alike, and the best path is
    // the mono one. Off (0), the same solves move it on some seed, so a
    // midpoint left in place is the knob's doing.
    bool default_moved = false;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 300; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const double min_lb = std::ranges::min(inst.lb0);
            const double max_ub = std::ranges::max(inst.ub0);
            const std::array<double, 2> steps = {2.0, n_main == 2 ? 2.0 : 0.0};
            BucketGraph<EmptyPack> mono_bg(inst.pv, EmptyPack{}, {.bucket_steps = steps});
            mono_bg.build();
            const double mono = best_reduced_cost(mono_bg.solve());

            auto run = [&]<typename Exec>(Exec exec, double frac) {
                CAPTURE(frac);
                BucketGraph<EmptyPack, Exec> bg(
                    inst.pv, EmptyPack{},
                    {.bucket_steps = steps, .bidirectional = true, .mid_frac = frac},
                    std::move(exec));
                bg.build();
                const double want =
                    frac > 0.0 ? min_lb + frac * (max_ub - min_lb) : (min_lb + max_ub) / 2.0;
                for (int solve = 0; solve < 3; ++solve) {
                    CAPTURE(solve);
                    const double best = best_reduced_cost(bg.solve());
                    if (mono >= INF) {
                        CHECK(best >= INF);
                    } else {
                        CHECK(best == approx(mono));
                    }
                    if (frac > 0.0) {
                        CHECK(bg.midpoint() == want);
                    } else if (bg.midpoint() != want) {
                        default_moved = true;
                    }
                }
            };
            for (double frac : {0.0, 0.1, 0.3, 0.7, 0.9}) {
                run(SequentialExecutor{}, frac);
            }
            if (seed % 10 == 0) {
                run(StdThreadExecutor{}, 0.6);
            }
        }
    }
    CHECK(default_moved);
}

// A balanced exact solve moves the midpoint while it labels (#328): the same
// best path, the same counts on one thread and two, and a midpoint that
// elimination and fixing can go on from.
TEST_CASE("balance_midpoint: the mono best at a midpoint the solve chose (#328)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    int moved = 0;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 40; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            const NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                    neighbors);
            const std::array<double, 2> steps = {1.0, n_main == 2 ? 1.0 : 0.0};
            BucketGraph<Pack> mono_bg(inst.pv, Pack(ng), {.bucket_steps = steps, .theta = 1e9});
            mono_bg.build();
            const double mono = best_reduced_cost(mono_bg.solve());
            const double min_lb = std::ranges::min(inst.lb0);
            const double max_ub = std::ranges::max(inst.ub0);

            struct Run {
                double mid = INF;
                std::array<int64_t, 3> counts{};
                bool operator==(const Run&) const = default;
            };
            auto run = [&]<typename Exec>(Exec exec) {
                BucketGraph<Pack, Exec> bg(inst.pv, Pack(ng),
                                           {.bucket_steps = steps,
                                            .theta = 1e9,
                                            .bidirectional = true,
                                            .mid_frac = 0.0,
                                            .balance_midpoint = true},
                                           std::move(exec));
                bg.build();
                auto check_best = [&](const auto& paths) {
                    check_cost_of_paths(bg, paths, false);
                    const double best = best_reduced_cost(paths);
                    if (mono >= INF) {
                        CHECK(best >= INF);
                    } else {
                        CHECK(best == approx(mono));
                    }
                };
                check_best(bg.solve());
                CHECK(bg.exact_complete());
                const Run out{.mid = bg.labelled_midpoint(),
                              .counts = {bg.labels_created(), bg.dominance_checks(),
                                         bg.non_dominated_labels()}};
                // Between the two first ends, whatever mid_frac says, and
                // midpoint(), the other stages', stays where it was.
                CHECK(out.mid >= min_lb + (0.19 * (max_ub - min_lb)));
                CHECK(out.mid <= min_lb + (0.81 * (max_ub - min_lb)));
                CHECK(bg.midpoint() == (min_lb + max_ub) / 2.0);
                if (mono < INF) {
                    const double gap = mono + 0.5;
                    if (seed % 2 == 1) {
                        bg.eliminate_arcs_label_based(gap);
                    } else {
                        bg.eliminate_arcs(gap);
                    }
                    bg.fix_buckets(gap);
                    check_best(bg.solve());
                    bg.save_warm_labels();
                    check_best(bg.solve());
                }
                return out;
            };
            const Run one = run(SequentialExecutor{});
            ThreadPool pool(2);
            CHECK(run(ThreadPoolExecutor(pool)) == one);
            found += mono < INF ? 1 : 0;
            moved += one.mid != (min_lb + max_ub) / 2.0 ? 1 : 0;
        }
    }
    CHECK(found > 0);
    CHECK(moved > 0);
    CHECK_FALSE(BucketGraph<Pack>::Options{}.balance_midpoint);
    CHECK_FALSE(Solver<Pack>::Options{}.balance_midpoint);
}

// Only a bidirectional, asymmetric, exact solve is balanced (#328). In
// bidirectional mode the option turns cross_join's default off in every stage
// (#347), so there the two arms set it alike; elsewhere they leave it unset.
TEST_CASE("balance_midpoint: balances no other stage, mono or symmetric solve (#328)") {
    for (int seed = 0; seed < 20; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        RandomTwInstance depot(seed, 1);
        std::ranges::replace(depot.to_v, depot.pv.n_vertices - 1, 0);
        depot.pv.sink = 0;
        auto run = [](const ProblemView& pv, bool balance, bool bidir, bool symmetric,
                      Stage stage) {
            BucketGraph<EmptyPack>::Options opts{.bucket_steps = {2.0, 0.0},
                                                 .theta = 0.0,
                                                 .bidirectional = bidir,
                                                 .symmetric = symmetric,
                                                 .stage = stage,
                                                 .balance_midpoint = balance};
            if (bidir && !symmetric) {
                opts.cross_join = false;
            }
            BucketGraph<EmptyPack> bg(pv, EmptyPack{}, opts);
            bg.build();
            const auto paths = bg.solve();
            return std::tuple(paths.size(), best_reduced_cost(paths), bg.labels_created(),
                              bg.dominance_checks(), bg.labelled_midpoint());
        };
        for (Stage stage : {Stage::Heuristic1, Stage::Heuristic2, Stage::Enumerate}) {
            CAPTURE(static_cast<int>(stage));
            CHECK(run(inst.pv, true, true, false, stage) ==
                  run(inst.pv, false, true, false, stage));
        }
        CHECK(run(inst.pv, true, false, false, Stage::Exact) ==
              run(inst.pv, false, false, false, Stage::Exact));
        CHECK(run(depot.pv, true, true, true, Stage::Exact) ==
              run(depot.pv, false, true, true, Stage::Exact));
    }
}

// max_scc_labels holds over all the steps of a balanced solve, not over each
// (#328). With one bucket a vertex and open windows the customers are one SCC
// a direction. At a cap of 1 that SCC extends the labels of one bucket, a
// single one from the terminal, and no later step may start on another: a
// direction makes at most one label per customer from the terminal's and one
// per other vertex from that bucket's.
TEST_CASE("balance_midpoint: a label cap holds over the whole solve (#328)") {
    for (int seed = 0; seed < 60; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        std::ranges::fill(inst.lb0, 0.0);
        std::ranges::fill(inst.ub0, 60.0);
        const int64_t most = int64_t{2} * inst.pv.n_vertices;
        auto run = [&](int cap) {
            BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{},
                                      {.bucket_steps = {60.0, 0.0},
                                       .theta = 1e9,
                                       .bidirectional = true,
                                       .max_scc_labels = cap,
                                       .balance_midpoint = true});
            bg.build();
            check_cost_of_paths(bg, bg.solve(), false);
            CHECK(bg.label_cap_hit() == (cap == 1));
            CHECK(bg.exact_complete() == (cap != 1));
            return std::array{bg.non_dominated_labels(Direction::Forward),
                              bg.non_dominated_labels(Direction::Backward)};
        };
        const auto all = run(1000000);
        CHECK(all[0] + all[1] > 2 * most);
        const auto kept = run(1);
        CHECK(kept[0] <= most);
        CHECK(kept[1] <= most);
    }
}

TEST_CASE("mid_frac outside (0, 1) is refused (#209)") {
    RandomTwInstance inst(1, 1);
    for (double bad : {-0.5, 1.0, 1.5, std::numeric_limits<double>::quiet_NaN(), INF}) {
        CAPTURE(bad);
        CHECK_THROWS_AS(
            BucketGraph<EmptyPack>(inst.pv, EmptyPack{}, {.bidirectional = true, .mid_frac = bad}),
            std::invalid_argument);
        CHECK_THROWS_AS(Solver<EmptyPack>(inst.pv, EmptyPack{}, {.mid_frac = bad}),
                        std::invalid_argument);
    }
    // Symmetric mode mirrors fw labels for bw, which needs the middle: it
    // takes 0 and 0.5 (the default, #224), both the middle, and no other.
    RandomTwInstance depot(1, 1);
    depot.pv.sink = depot.pv.source;
    CHECK_THROWS_AS(
        BucketGraph<EmptyPack>(depot.pv, EmptyPack{}, {.symmetric = true, .mid_frac = 0.3}),
        std::invalid_argument);
    CHECK_THROWS_AS(Solver<EmptyPack>(depot.pv, EmptyPack{}, {.symmetric = true, .mid_frac = 0.7}),
                    std::invalid_argument);
    CHECK_NOTHROW(BucketGraph<EmptyPack>(depot.pv, EmptyPack{}, {.symmetric = true}));
    CHECK_NOTHROW(Solver<EmptyPack>(depot.pv, EmptyPack{}, {.symmetric = true}));
    CHECK_NOTHROW(
        BucketGraph<EmptyPack>(depot.pv, EmptyPack{}, {.symmetric = true, .mid_frac = 0.0}));

    // Windows shifted off 0, so the formula's min lb term counts.
    for (auto* w : {&inst.lb0, &inst.ub0}) {
        for (double& x : *w) {
            x += 7.0;
        }
    }
    Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}, .mid_frac = 0.25});
    solver.set_stage(Stage::Exact);
    solver.build();
    solver.solve();
    const double min_lb = std::ranges::min(inst.lb0);
    const double max_ub = std::ranges::max(inst.ub0);
    REQUIRE(min_lb == 7.0);
    CHECK(solver.midpoint() == min_lb + 0.25 * (max_ub - min_lb));
}

TEST_CASE("Options default to xi 100 and a fixed middle midpoint (#224)") {
    using BgOptions = BucketGraph<EmptyPack>::Options;
    using SolverOptions = Solver<EmptyPack>::Options;
    CHECK(BgOptions{}.xi == 100.0);
    CHECK(SolverOptions{}.xi == 100.0);
    CHECK(BgOptions{}.mid_frac == 0.5);
    CHECK(SolverOptions{}.mid_frac == 0.5);

    // The default midpoint stays in the middle over exact solves, where the
    // old default (0) moves it on some seed; both start there.
    bool old_moved = false;
    for (int seed = 0; seed < 100; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        const double middle = (std::ranges::min(inst.lb0) + std::ranges::max(inst.ub0)) / 2.0;
        Solver<EmptyPack> fixed(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}});
        Solver<EmptyPack> moving(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}, .mid_frac = 0});
        for (auto* s : {&fixed, &moving}) {
            s->set_stage(Stage::Exact);
            s->build();
        }
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            const double before = moving.midpoint();
            CHECK(best_reduced_cost(fixed.solve()) ==
                  approx(best_reduced_cost(moving.solve())).epsilon(1e-9));
            CHECK(fixed.midpoint() == approx(middle));
            if (k == 0) {
                CHECK(before == 0.0);  // not yet set
            }
            old_moved = old_moved || moving.midpoint() != approx(middle);
        }
    }
    CHECK(old_moved);
}

TEST_CASE("The bw midpoint offset keeps every path and the mono best (#220, #224)") {
    // bw labels stop at the midpoint less the least q[0] consumption of an
    // arc into their vertex. Enumerate must still return exactly mono's
    // paths (each joined once), and repeated exact solves with elimination
    // and fixing between them the mono best, at the moving midpoint and at
    // fixed ones, sequential and parallel bidir.
    auto enum_paths = [&]<typename Exec>(Exec exec, const ProblemView& pv, int n_main, bool bidir) {
        BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                        {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                         .theta = 5.0,
                                         .bidirectional = bidir,
                                         .stage = Stage::Enumerate},
                                        std::move(exec));
        bg.build();
        std::vector<std::vector<int>> v;
        for (const auto& p : bg.solve()) {
            v.push_back(p.vertices);
        }
        CHECK(bg.enumeration_complete());
        std::ranges::sort(v);
        return v;
    };
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 200; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const auto mono = enum_paths(SequentialExecutor{}, inst.pv, n_main, false);
            CHECK(enum_paths(SequentialExecutor{}, inst.pv, n_main, true) == mono);
            CHECK(enum_paths(StdThreadExecutor{}, inst.pv, n_main, true) == mono);

            const std::array<double, 2> steps = {2.0, n_main == 2 ? 2.0 : 0.0};
            BucketGraph<EmptyPack> mono_bg(inst.pv, EmptyPack{}, {.bucket_steps = steps});
            mono_bg.build();
            const double best = best_reduced_cost(mono_bg.solve());
            auto run = [&]<typename Exec>(Exec exec, double frac, bool parallel_bidir) {
                CAPTURE(frac);
                CAPTURE(parallel_bidir);
                BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{},
                                                {.bucket_steps = steps,
                                                 .bidirectional = true,
                                                 .parallel_bidir = parallel_bidir,
                                                 .mid_frac = frac},
                                                exec);
                bg.build();
                for (int k = 0; k < 4; ++k) {
                    CAPTURE(k);
                    const double got = best_reduced_cost(bg.solve());
                    if (best >= INF) {
                        CHECK(got >= INF);
                    } else {
                        CHECK(got == approx(best));
                    }
                    bg.eliminate_arcs_label_based(-1e-6);
                    bg.fix_buckets(-1e-6);
                }
            };
            for (double frac : {0.0, 0.3, 0.5, 0.7}) {
                run(SequentialExecutor{}, frac, false);
            }
            if (seed % 5 == 0) {
                run(StdThreadExecutor{}, 0.0, true);
                run(StdThreadExecutor{}, 0.5, true);
            }
        }
    }
}

TEST_CASE("Bidir keeps the path where a consumption is negative (#220, #271)") {
    // s -> a -> b -> c -> t, windows [0, 20] but c's [0, 14], midpoint 10.
    // f_a = 11 is past it, so a join would be at (a, b) and need a bw label
    // at b. With an offset of 8 at c, its bw label (14 - 8 < 10) would stop,
    // and the one path would be lost: the -5 arc breaks the argument.
    int from[] = {0, 1, 2, 3};
    int to[] = {1, 2, 3, 4};
    double cost[] = {-5.0, 1.0, 1.0, 1.0};
    double q[] = {11.0, -5.0, 8.0, 0.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 14.0, 20.0};
    const double* arc_res[] = {q};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};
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
    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {1.0, 0.0}, .bidirectional = true});
    bg.build();
    CHECK(best_reduced_cost(bg.solve()) == approx(-2.0));
    CHECK_FALSE(bg.bidirectional());
}

TEST_CASE("The bw midpoint offset stops bw labels earlier (#220, #224)") {
    // The same instance four ways: as it is; with free arcs into its inner
    // vertices from one no path reaches, forward or backward, which leaves
    // the offset there at 0 (the bw labels stop at the midpoint itself); with
    // an arc of negative q[0] consumption into the source, which is never
    // labelled (#125) and so changes nothing; and with such an arc out of the
    // unreachable vertex, which turns bidir off (#271). All solve to one
    // cost; the offset keeps fewer bw labels on some instance.
    bool fewer_bw = false;
    for (int seed = 0; seed < 50; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        const int n = inst.pv.n_vertices;
        const int m = inst.pv.n_arcs;
        // Vertex n, its window [60, 60] past every bw label but the sink's.
        const double q1_ub = inst.ub1[0];
        inst.lb0.push_back(60.0);
        inst.ub0.push_back(60.0);
        inst.lb1.push_back(0.0);
        inst.ub1.push_back(q1_ub);
        // Arcs m and m + 1 of q[0] -1: 1 -> source and n -> 1. Then the free
        // ones: n -> v for each inner vertex v.
        inst.from_v.insert(inst.from_v.end(), {1, n});
        inst.to_v.insert(inst.to_v.end(), {0, 1});
        inst.time_v.insert(inst.time_v.end(), {-1.0, -1.0});
        std::vector<int> free_arcs;
        for (int v = 1; v < n - 1; ++v) {
            free_arcs.push_back(static_cast<int>(inst.from_v.size()));
            inst.from_v.push_back(n);
            inst.to_v.push_back(v);
            inst.time_v.push_back(0.0);
        }
        inst.cost_v.resize(inst.from_v.size(), 0.0);
        inst.load_v.resize(inst.from_v.size(), 0.0);
        inst.arc_res = {inst.time_v.data(), inst.load_v.data()};
        inst.v_lb = {inst.lb0.data(), inst.lb1.data()};
        inst.v_ub = {inst.ub0.data(), inst.ub1.data()};
        inst.pv.arc_resource = inst.arc_res.data();
        inst.pv.vertex_lb = inst.v_lb.data();
        inst.pv.vertex_ub = inst.v_ub.data();

        // Solves the instance's own m arcs plus the arcs `extra` of those
        // added above, over the first n_vertices vertices.
        auto run = [&](int n_vertices, std::span<const int> extra, bool bidir = true) {
            std::vector<int> from(inst.from_v.begin(), inst.from_v.begin() + m);
            std::vector<int> to(inst.to_v.begin(), inst.to_v.begin() + m);
            std::vector<double> cost(inst.cost_v.begin(), inst.cost_v.begin() + m);
            std::vector<double> time(inst.time_v.begin(), inst.time_v.begin() + m);
            std::vector<double> load(inst.load_v.begin(), inst.load_v.begin() + m);
            for (int a : extra) {
                from.push_back(inst.from_v[a]);
                to.push_back(inst.to_v[a]);
                cost.push_back(inst.cost_v[a]);
                time.push_back(inst.time_v[a]);
                load.push_back(inst.load_v[a]);
            }
            const std::array<const double*, 2> res = {time.data(), load.data()};
            ProblemView pv = inst.pv;
            pv.n_vertices = n_vertices;
            pv.n_arcs = static_cast<int>(from.size());
            pv.arc_from = from.data();
            pv.arc_to = to.data();
            pv.arc_base_cost = cost.data();
            pv.arc_resource = res.data();
            BucketGraph<EmptyPack> bg(
                pv, EmptyPack{},
                {.bucket_steps = {2.0, 0.0}, .bidirectional = true, .parallel_bidir = false});
            CHECK(bg.bidirectional() == bidir);
            bg.build();
            return std::pair{best_reduced_cost(bg.solve()),
                             bg.non_dominated_labels(Direction::Backward)};
        };
        const auto on = run(n, {});
        const auto off = run(n + 1, free_arcs);
        const std::array<int, 1> into_source = {m};
        const auto source_arc = run(n, into_source);
        const std::array<int, 1> unreachable = {m + 1};
        const auto mono = run(n + 1, unreachable, false);
        for (const double cost : {off.first, mono.first}) {
            if (on.first >= INF) {
                CHECK(cost >= INF);
            } else {
                CHECK(cost == approx(on.first));
            }
        }
        CHECK(source_arc == on);
        CHECK(mono.second == 0);
        fewer_bw = fewer_bw || on.second < off.second;
    }
    CHECK(fewer_bw);
}

TEST_CASE("Bidir arc elimination keeps the arcs of an improving path (#111)") {
    // Chain 0 -> 1 -> 2 -> 3 -> 4, windows [0, 10] (midpoint 5): the first
    // arc takes 5.5, so the fw labels at 2 and 3 lie past the midpoint and
    // were never there to give c_best. Elimination took that as no path and
    // removed the arcs out of 2 and 3; every later solve came back empty.
    int from[] = {0, 1, 2, 3};
    int to[] = {1, 2, 3, 4};
    double cost[] = {-5.0, 1.0, 1.0, 1.0};
    double time_d[] = {5.5, 0.1, 0.1, 0.1};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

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

    auto run = [&]<typename Exec>(Exec) {
        for (bool label_based : {false, true}) {
            CAPTURE(label_based);
            BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                            {.bucket_steps = {0.25, 1.0},
                                             .bidirectional = true,
                                             .parallel_bidir = false,
                                             .stage = Stage::Exact});
            bg.build();
            for (int k = 0; k < 6; ++k) {
                CAPTURE(k);
                auto paths = bg.solve();
                REQUIRE(paths.size() == 1);
                CHECK(paths[0].vertices == std::vector<int>{0, 1, 2, 3, 4});
                CHECK(paths[0].reduced_cost == approx(-2.0));
                if (label_based) {
                    bg.eliminate_arcs_label_based(-1e-6);
                    bg.fix_buckets(-1e-6);
                } else {
                    bg.eliminate_arcs(-1e-6);
                }
            }
        }
    };
    run(SequentialExecutor{});
    run(StdThreadExecutor{});
}

TEST_CASE("Bidir elimination and fixing keep the mono best on random instances (#111)") {
    // Repeated bidir solves, each followed by elimination (bound- or
    // label-based, the latter with bucket fixing), must keep returning the
    // mono best: the midpoint moves between solves, and elimination may drop
    // only arcs no improving path uses. Before #111, 11 (bound-based) and 35
    // (label-based with fixing) of the 597 improving instances here lost it.
    auto run = [&]<typename Exec>(Exec, bool parallel_bidir) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 300; ++seed) {
                RandomTwInstance inst(seed, n_main);
                // mid_frac 0: the midpoint that moves (#224 made 0.5 the default).
                typename BucketGraph<EmptyPack, Exec>::Options opts{
                    .bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0}, .mid_frac = 0.0};
                BucketGraph<EmptyPack, Exec> mono(inst.pv, EmptyPack{}, opts);
                mono.build();
                const double best = best_reduced_cost(mono.solve());
                if (best >= opts.theta) {
                    continue;  // nothing improving: elimination may drop it all
                }
                for (bool label_based : {false, true}) {
                    CAPTURE(parallel_bidir);
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    CAPTURE(label_based);
                    opts.bidirectional = true;
                    opts.parallel_bidir = parallel_bidir;
                    BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{}, opts);
                    bg.build();
                    for (int k = 0; k < 6; ++k) {
                        CAPTURE(k);
                        REQUIRE(best_reduced_cost(bg.solve()) == approx(best));
                        if (label_based) {
                            bg.eliminate_arcs_label_based(opts.theta);
                            bg.fix_buckets(opts.theta);
                        } else {
                            bg.eliminate_arcs(opts.theta);
                        }
                    }
                }
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(StdThreadExecutor{}, true);
}

TEST_CASE("Parallel bidir: parallel_bidir=false gives sequential bidir with StdThreadExecutor") {
    int from[] = {0, 0, 1, 2};
    int to[] = {1, 2, 3, 3};
    double cost[] = {5.0, 3.0, 4.0, 6.0};
    double time_d[] = {1.0, 2.0, 2.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {20.0, 20.0, 20.0, 20.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    // parallel_bidir=true: concurrent fw/bw
    BucketGraph<EmptyPack, StdThreadExecutor> par_bidir(pv, EmptyPack{},
                                                        {.bucket_steps = {5.0, 1.0},
                                                         .theta = 1e9,
                                                         .bidirectional = true,
                                                         .parallel_bidir = true,
                                                         .stage = Stage::Exact});
    par_bidir.build();
    auto pp = par_bidir.solve();

    // parallel_bidir=false: data-parallel only, sequential bidir
    BucketGraph<EmptyPack, StdThreadExecutor> seq_bidir(pv, EmptyPack{},
                                                        {.bucket_steps = {5.0, 1.0},
                                                         .theta = 1e9,
                                                         .bidirectional = true,
                                                         .parallel_bidir = false,
                                                         .stage = Stage::Exact});
    seq_bidir.build();
    auto sp = seq_bidir.solve();

    REQUIRE(!pp.empty());
    REQUIRE(!sp.empty());
    CHECK(pp[0].reduced_cost == approx(sp[0].reduced_cost).epsilon(1e-6));
    // parallel_bidir=false should not use parallel labeling
    CHECK(seq_bidir.solve_timings().parallel_labeling.count() == 0.0);
    // parallel_bidir=true should use parallel labeling
    CHECK(par_bidir.solve_timings().parallel_labeling.count() > 0.0);
}

// ════════════════════════════════════════════════════════════════════
// Shared pricer contract (flowty/flowty#58): a core-owned ThreadPool and
// borrowed derived data must solve exactly like the owning, sequential setup.
// ════════════════════════════════════════════════════════════════════

TEST_CASE("ThreadPoolExecutor: borrowed ng and R1C views match owned sequential") {
    // Customers 1..4 with a negative cycle 1 -> 2 -> 3 -> 1 (and 2 -> 1,
    // 3 -> 2), so ng has cycles to block, and a 3-SRC cut on {1, 2, 3} that the
    // best elementary path covers more than once, so the cut has a cost to add.
    constexpr int N = 6;
    std::vector<int> from = {0, 0, 0, 1, 2, 3, 2, 3, 1, 2, 3, 4};
    std::vector<int> to = {1, 2, 3, 2, 3, 1, 1, 2, 4, 4, 4, 5};
    std::vector<double> cost = {1.0, 1.0, 1.0, -4.0, -4.0, -4.0, -3.0, -3.0, 1.0, 1.0, 1.0, 0.0};
    const int n_arcs = static_cast<int>(from.size());
    std::vector<double> time_d(n_arcs, 1.0);
    std::vector<double> tw_lb(N, 0.0);
    std::vector<double> tw_ub(N, 20.0);
    const double* arc_res[] = {time_d.data()};
    const double* v_lb[] = {tw_lb.data()};
    const double* v_ub[] = {tw_ub.data()};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = n_arcs;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    std::vector<std::vector<int>> neighbors(N);
    for (int v = 0; v < N; ++v) {
        for (int w = 0; w < N; ++w) {
            neighbors[v].push_back(w);
        }
    }
    R1Cut cut;
    cut.base_set = {1, 2, 3};
    cut.multipliers = {0.5, 0.5, 0.5};
    for (int a = 0; a < n_arcs; ++a) {
        cut.memory_arcs.emplace_back(a, 0);  // full memory
    }
    cut.dual_value = -5.0;
    const std::vector<R1Cut> cuts = {cut};

    // Core side: derived data built once, one pool for every solve.
    const NgPathData ng_data(N, n_arcs, from.data(), to.data(), neighbors);
    R1CData r1c_data;
    r1c_data.set_cuts(cuts, N, n_arcs);
    R1CData no_cuts;
    ThreadPool pool(4);
    const ThreadPoolExecutor exec(pool);

    using OwnedPack = ResourcePack<NgPathResource, R1CResource>;
    using ViewPack = ResourcePack<NgPathView, R1CView>;
    static_assert(detail::NgResourceIndex<ViewPack>::has_ng);
    static_assert(detail::R1CResourceIndex<ViewPack>::has_r1c);

    auto best = [](auto& bg) {
        bg.build();
        auto paths = bg.solve();
        REQUIRE(!paths.empty());
        return paths[0].reduced_cost;
    };

    for (const bool bidirectional : {false, true}) {
        CAPTURE(bidirectional);
        const BucketGraph<OwnedPack>::Options opts{.bucket_steps = {5.0, 1.0},
                                                   .theta = 1e9,
                                                   .bidirectional = bidirectional,
                                                   .stage = Stage::Exact};
        const BucketGraph<ViewPack>::Options view_opts{.bucket_steps = {5.0, 1.0},
                                                       .theta = 1e9,
                                                       .bidirectional = bidirectional,
                                                       .stage = Stage::Exact};
        const BucketGraph<ViewPack, ThreadPoolExecutor>::Options pool_opts{
            .bucket_steps = {5.0, 1.0},
            .theta = 1e9,
            .bidirectional = bidirectional,
            .stage = Stage::Exact};

        BucketGraph<OwnedPack> owned(
            pv, OwnedPack(NgPathResource(N, n_arcs, from.data(), to.data(), neighbors), {}), opts);
        owned.resource<R1CResource>().set_cuts(cuts, N, n_arcs);
        const double owned_cost = best(owned);

        BucketGraph<ViewPack> view_seq(pv, ViewPack(NgPathView(ng_data), R1CView(r1c_data)),
                                       view_opts);
        BucketGraph<ViewPack, ThreadPoolExecutor> view_pool(
            pv, ViewPack(NgPathView(ng_data), R1CView(r1c_data)), pool_opts, exec);
        CHECK(best(view_seq) == approx(owned_cost).epsilon(1e-9));
        CHECK(best(view_pool) == approx(owned_cost).epsilon(1e-9));

        // Both resources bite: without the cut the path is cheaper, and
        // without ng-sets the negative cycle makes it cheaper still.
        BucketGraph<ViewPack> uncut(pv, ViewPack(NgPathView(ng_data), R1CView(no_cuts)), view_opts);
        const double uncut_cost = best(uncut);
        CHECK(uncut_cost < owned_cost - 1.0);
        BucketGraph<EmptyPack> relaxed(pv, EmptyPack{},
                                       {.bucket_steps = {5.0, 1.0},
                                        .theta = 1e9,
                                        .bidirectional = bidirectional,
                                        .stage = Stage::Exact});
        CHECK(best(relaxed) < uncut_cost - 1.0);
    }
}

/// Forwards to a ThreadPoolExecutor and counts pool-sized dispatches made
/// while a parallel_invoke is running, i.e. the nested case.
struct NestingProbeExecutor {
    ThreadPoolExecutor inner;
    std::atomic<int>* in_invoke;
    std::atomic<int>* nested;

    void note(int begin, int end) const {
        if (in_invoke->load() > 0 && end - begin >= kParallelForMinChunk) {
            nested->fetch_add(1);
        }
    }
    void parallel_for(int begin, int end, auto&& f) const {
        note(begin, end);
        inner.parallel_for(begin, end, f);
    }
    void parallel_for_chunked(int begin, int end, auto&& f) const {
        note(begin, end);
        inner.parallel_for_chunked(begin, end, f);
    }
    void parallel_invoke(auto&& f, auto&& g) const {
        in_invoke->fetch_add(1);
        inner.parallel_invoke(f, g);
        in_invoke->fetch_sub(1);
    }
    [[nodiscard]] int n_threads() const { return inner.n_threads(); }
};
static_assert(Executor<NestingProbeExecutor>);

TEST_CASE("ThreadPoolExecutor: bidir with nested pool dispatch matches sequential") {
    // compact_labels dispatches once a bucket SCC has >= 1024 buckets. With a
    // bucket step wider than the horizon each vertex has one bucket, and the
    // customer rings (i -> i+1, i -> i+7) make all customers one SCC, so the
    // bidirectional solve dispatches to the pool inside parallel_invoke.
    constexpr int kCustomers = 1100;
    constexpr int N = kCustomers + 2;
    constexpr double kHorizon = 8.0;
    std::mt19937 rng(2026);
    std::uniform_real_distribution<double> cost_dist(-3.0, 6.0);
    std::vector<int> from;
    std::vector<int> to;
    std::vector<double> cost;
    auto add_arc = [&](int i, int j) {
        from.push_back(i);
        to.push_back(j);
        cost.push_back(cost_dist(rng));
    };
    for (int c = 0; c < kCustomers; ++c) {
        const int v = c + 1;
        add_arc(0, v);
        add_arc(v, N - 1);
        add_arc(v, (c + 1) % kCustomers + 1);
        add_arc(v, (c + 7) % kCustomers + 1);
    }
    const int n_arcs = static_cast<int>(from.size());
    std::vector<double> time_d(n_arcs, 1.0);
    std::vector<double> tw_lb(N, 0.0);
    std::vector<double> tw_ub(N, kHorizon);
    const double* arc_res[] = {time_d.data()};
    const double* v_lb[] = {tw_lb.data()};
    const double* v_ub[] = {tw_ub.data()};

    ProblemView pv;
    pv.n_vertices = N;
    pv.source = 0;
    pv.sink = N - 1;
    pv.n_arcs = n_arcs;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    std::vector<std::vector<int>> neighbors(N);
    for (int c = 0; c < kCustomers; ++c) {
        for (int k = 0; k < 4; ++k) {
            neighbors[c + 1].push_back((c + k) % kCustomers + 1);
        }
    }
    const NgPathData ng_data(N, n_arcs, from.data(), to.data(), neighbors);
    using ViewPack = ResourcePack<NgPathView>;

    BucketGraph<ViewPack> seq(
        pv, ViewPack(NgPathView(ng_data)),
        {.bucket_steps = {100.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact});
    seq.build();
    auto sp = seq.solve();

    ThreadPool pool(4);
    std::atomic<int> in_invoke{0};
    std::atomic<int> nested{0};
    BucketGraph<ViewPack, NestingProbeExecutor> par(
        pv, ViewPack(NgPathView(ng_data)),
        {.bucket_steps = {100.0, 1.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact},
        NestingProbeExecutor{
            .inner = ThreadPoolExecutor(pool), .in_invoke = &in_invoke, .nested = &nested});
    par.build();
    auto pp = par.solve();

    CHECK(nested.load() > 0);  // the case under test was actually reached
    REQUIRE(!sp.empty());
    REQUIRE(!pp.empty());
    CHECK(sp[0].reduced_cost == approx(pp[0].reduced_cost).epsilon(1e-6));
}

TEST_CASE("Bidir Enumerate returns the mono paths on random instances (#117)") {
    // Enumerate keeps every label below theta, so mono and bidir must return
    // the same paths. Bidir lost some on over half of these instances:
    // Enumerate stored a bucket's labels unsorted, and the concatenation
    // stopped at the first one over theta.
    auto paths = [&]<typename Exec>(Exec, const ProblemView& pv, int n_main, double theta,
                                    bool bidir) {
        BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                        {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                         .theta = theta,
                                         .bidirectional = bidir,
                                         .stage = Stage::Enumerate});
        bg.build();
        std::vector<std::vector<int>> v;
        for (const auto& p : bg.solve()) {
            v.push_back(p.vertices);
        }
        CHECK(bg.enumeration_complete());
        std::ranges::sort(v);
        return v;
    };
    for (double theta : {-1e-6, 5.0}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 200; ++seed) {
                CAPTURE(theta);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const auto mono = paths(SequentialExecutor{}, inst.pv, n_main, theta, false);
                CHECK(paths(SequentialExecutor{}, inst.pv, n_main, theta, true) == mono);
                CHECK(paths(StdThreadExecutor{}, inst.pv, n_main, theta, true) == mono);
            }
        }
    }
}

TEST_CASE("Elimination keeps the paths that need a jump arc (#115)") {
    // After elimination a bucket can reach an arc only by a jump arc to a
    // later bucket of its vertex. The completion bounds took the min over
    // those later buckets only after the SCC pass, so the buckets before it
    // never saw them, and the next elimination (or Enumerate's pruning) cut
    // improving paths: on seed 104, Enumerate after three rounds lost 4 of
    // its 6 paths (e.g. 0 3 5 3 5 2 4 7).
    auto enumerate = [](BucketGraph<EmptyPack>& bg) {
        bg.set_stage(Stage::Enumerate);
        std::vector<std::vector<int>> v;
        for (const auto& p : bg.solve()) {
            v.push_back(p.vertices);
        }
        CHECK(bg.enumeration_complete());
        std::ranges::sort(v);
        return v;
    };
    for (bool bidir : {false, true}) {
        for (int seed = 0; seed < 200; ++seed) {
            CAPTURE(bidir);
            CAPTURE(seed);
            RandomTwInstance inst(seed, 1);
            const BucketGraph<EmptyPack>::Options opts{.bucket_steps = {2.0, 0.0},
                                                       .bidirectional = bidir};
            BucketGraph<EmptyPack> fresh(inst.pv, EmptyPack{}, opts);
            fresh.build();
            const auto all = enumerate(fresh);

            BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
            bg.build();
            for (int k = 0; k < 3; ++k) {
                bg.solve();
                CHECK(bg.exact_complete());
                bg.eliminate_arcs(-1e-6);
                bg.fix_buckets(-1e-6);
            }
            CHECK(enumerate(bg) == all);
        }
    }
}

namespace {

/// `got` is the first min(k, |all|) paths of `all`, alike to the bit (#324).
template <typename Path>
void check_first_paths(const std::vector<Path>& got, const std::vector<Path>& all, std::size_t k) {
    REQUIRE(got.size() == std::min(k, all.size()));
    for (std::size_t i = 0; i < got.size(); ++i) {
        CAPTURE(i);
        CHECK(got[i].arcs == all[i].arcs);
        CHECK(got[i].vertices == all[i].vertices);
        CHECK(got[i].reduced_cost == all[i].reduced_cost);
        CHECK(got[i].original_cost == all[i].original_cost);
    }
}

}  // namespace

TEST_CASE("2D Enumerate after elimination returns each path once (#164)") {
    // On a 2D grid a bucket whose own bucket arc for a was eliminated gets a
    // jump arc to each Pareto-minimal bucket of its vertex still holding a,
    // e.g. (k0+1, k1) and (k0, k1+1). Each makes a label for the same arc
    // sequence, at incomparable q, and Enumerate keeps both: a path reached
    // the sink, or was joined, once per such label. Under the costs of the
    // elimination itself that cannot show: the eliminated (bucket, arc)
    // bounds every path of both labels at or above the gap, so Enumerate at
    // theta = gap prunes them. Under the next duals, as in column
    // generation, it did: 44 of these 240 runs returned a path twice.
    int fronts = 0;  // (bucket, arc) pairs with two or more jump arcs
    for (bool bidir : {false, true}) {
        for (int seed = 0; seed < 120; ++seed) {
            CAPTURE(bidir);
            CAPTURE(seed);
            RandomTwInstance inst(seed, 2);
            const int n = inst.pv.n_vertices;
            std::mt19937 rng(seed);
            std::uniform_real_distribution<double> U(0, 1);
            std::vector<double> reduced(inst.cost_v);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                const int v = inst.to_v[a];
                reduced[a] -= (v > 0 && v < n - 1) ? 3.0 + (U(rng) * 6.0) : 0.0;
            }
            const double gap = 4.0;
            const BucketGraph<EmptyPack>::Options opts{
                .bucket_steps = {1.5, 1.0}, .theta = 1e9, .bidirectional = bidir};
            auto enumerate = [&](BucketGraph<EmptyPack>& bg) {
                bg.set_stage(Stage::Enumerate);
                bg.set_theta(gap);
                std::vector<std::vector<int>> v;
                for (const auto& p : bg.solve()) {
                    v.push_back(p.arcs);
                }
                CHECK(bg.enumeration_complete());
                std::ranges::sort(v);
                return v;
            };
            auto eliminate = [&](BucketGraph<EmptyPack>& bg) {
                bg.build();
                bg.update_arc_costs(reduced.data());
                bg.set_stage(Stage::Exact);
                bg.solve();
                REQUIRE(bg.exact_complete());
                bg.fix_buckets(gap);
                bg.eliminate_arcs(gap);
            };

            BucketGraph<EmptyPack> fresh(inst.pv, EmptyPack{}, opts);
            fresh.build();
            fresh.update_arc_costs(reduced.data());
            auto all = enumerate(fresh);
            CHECK(std::ranges::adjacent_find(all) == all.end());

            BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
            eliminate(bg);
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                for (const auto dir : {Direction::Forward, Direction::Backward}) {
                    std::vector<int> ids;
                    for (const auto& ja : bg.jump_arcs(bi, dir)) {
                        ids.push_back(ja.arc_id);
                    }
                    std::ranges::sort(ids);
                    fronts += std::ranges::adjacent_find(ids) != ids.end() ? 1 : 0;
                }
            }
            const auto got = enumerate(bg);
            CHECK(std::ranges::adjacent_find(got) == got.end());
            auto distinct = got;
            distinct.erase(std::ranges::unique(distinct).begin(), distinct.end());
            CHECK(distinct == all);

            // Other duals, as column generation sets after elimination.
            std::vector<double> reduced2(inst.cost_v);
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                const int v = inst.to_v[a];
                reduced2[a] -= (v > 0 && v < n - 1) ? 6.0 + (U(rng) * 10.0) : 0.0;
            }
            bg.update_arc_costs(reduced2.data());
            const auto got2 = enumerate(bg);
            CHECK(std::ranges::adjacent_find(got2) == got2.end());
            BucketGraph<EmptyPack> fresh2(inst.pv, EmptyPack{}, opts);
            fresh2.build();
            fresh2.update_arc_costs(reduced2.data());
            CHECK(std::ranges::includes(enumerate(fresh2), got2));

            // max_paths counts distinct paths: the cheapest of got2, each once.
            if (got2.size() < 2) {
                continue;
            }
            const int k = std::max(1, static_cast<int>(got2.size()) / 3);
            auto capped_opts = opts;
            capped_opts.max_paths = k;
            BucketGraph<EmptyPack> capped(inst.pv, EmptyPack{}, capped_opts);
            eliminate(capped);
            capped.update_arc_costs(reduced2.data());
            capped.set_stage(Stage::Enumerate);
            capped.set_theta(gap);
            const auto top = capped.solve();
            std::vector<std::vector<int>> top_arcs;
            top_arcs.reserve(top.size());
            for (const auto& p : top) {
                top_arcs.push_back(p.arcs);
            }
            CHECK(std::cmp_less_equal(top.size(), k));
            CHECK(std::ranges::is_sorted(top, {}, &BucketGraph<EmptyPack>::Path::reduced_cost));
            std::ranges::sort(top_arcs);
            CHECK(std::ranges::adjacent_find(top_arcs) == top_arcs.end());
            CHECK(std::ranges::includes(got2, top_arcs));
            CHECK(!capped.enumeration_complete());  // got2 holds more than k

            // Exact has no labelling cap, so there max_paths keeps the k
            // cheapest distinct paths of the uncapped result.
            bg.set_stage(Stage::Exact);
            const auto every = bg.solve();
            std::vector<std::vector<int>> every_arcs;
            every_arcs.reserve(every.size());
            for (const auto& p : every) {
                every_arcs.push_back(p.arcs);
            }
            std::ranges::sort(every_arcs);
            CHECK(std::ranges::adjacent_find(every_arcs) == every_arcs.end());
            // Repeats are rare in Exact (the two labels meet again at a
            // window's lower bound and dominate each other). On seed 116 bidir
            // they leave the k cheapest candidates short of k distinct paths
            // for k in 34..36, so the prefix select_distinct sorts must grow:
            // sweep k there, and only a few k elsewhere, to keep this short.
            const int k_max =
                std::min<int>((bidir && seed == 116) ? 40 : 3, static_cast<int>(every.size()));
            // max_built_paths (#324) also counts distinct paths: the first kx
            // of the same solve without it, though repeats are among the
            // candidates it realizes.
            BucketGraph<EmptyPack> ref(inst.pv, EmptyPack{}, opts);
            eliminate(ref);
            ref.update_arc_costs(reduced2.data());
            ref.set_theta(gap);
            const auto ref_paths = ref.solve();
            for (int kx = 1; kx <= k_max; ++kx) {
                CAPTURE(kx);
                auto built_opts = opts;
                built_opts.max_built_paths = kx;
                built_opts.prune_to_built_paths = false;
                BucketGraph<EmptyPack> built(inst.pv, EmptyPack{}, built_opts);
                eliminate(built);
                built.update_arc_costs(reduced2.data());
                built.set_theta(gap);
                check_first_paths(built.solve(), ref_paths, static_cast<std::size_t>(kx));

                // Pruned to kx (#332), the same paths (#361). With a multi-jump
                // front the join keeps every copy and only the sort is a
                // prefix; on the other seeds the join is pruned too.
                built_opts.prune_to_built_paths = true;
                BucketGraph<EmptyPack> pruned(inst.pv, EmptyPack{}, built_opts);
                eliminate(pruned);
                pruned.update_arc_costs(reduced2.data());
                pruned.set_theta(gap);
                check_first_paths(pruned.solve(), ref_paths, static_cast<std::size_t>(kx));
            }
            for (int kx = 1; kx <= k_max; ++kx) {
                CAPTURE(kx);
                auto exact_opts = opts;
                exact_opts.max_paths = kx;
                BucketGraph<EmptyPack> exact(inst.pv, EmptyPack{}, exact_opts);
                eliminate(exact);
                exact.update_arc_costs(reduced2.data());
                exact.set_theta(gap);  // as bg's
                const auto best = exact.solve();
                REQUIRE(std::cmp_equal(best.size(), kx));
                for (int i = 0; i < kx; ++i) {
                    CHECK(best[i].reduced_cost == approx(every[i].reduced_cost));
                }
            }
        }
    }
    CHECK(fronts > 0);  // the case under test was reached
}

TEST_CASE("Completion bounds stay lower bounds in a negative bucket cycle (#115)") {
    // 0 -> 1 <-> 2 -> 3, windows [0, 10], one bucket per vertex: 1 and 2 form
    // one SCC whose cycle 1 2 1 costs -2 and takes 0.2, so the best path
    // (-79) takes 89 cycle arcs. |SCC| + 1 relaxation passes left completion
    // bounds far above that instead of unbounded below: parallel bidir
    // pruned every label by them, and elimination cut the path's arcs.
    int from[] = {0, 1, 2, 2};
    int to[] = {1, 2, 1, 3};
    double cost[] = {10.0, -1.0, -1.0, 0.0};
    double time_d[] = {1.0, 0.1, 0.1, 0.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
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

    auto run = [&]<typename Exec>(Exec, bool bidir) {
        BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                        {.bucket_steps = {20.0, 0.0}, .bidirectional = bidir});
        bg.build();
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            auto paths = bg.solve();
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) == approx(-79.0));
            bg.eliminate_arcs(-1e-6);
            bg.fix_buckets(-1e-6);
        }
    };
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        run(SequentialExecutor{}, bidir);
        run(StdThreadExecutor{}, bidir);
    }
}

namespace {

/// Refuses each arc whose id is 0 mod `refuse` (0: none) and logs the calls.
/// The state is a number of the label's own, so the log tells labels apart.
struct CallLogResource {
    struct Log {
        int labels = 0;
        std::map<std::pair<int, int>, int> forward;  // (label, arc) -> calls
        std::map<std::pair<int, int>, int> joined;   // (fw label, vertex) -> bw labels
    };
    using State = int;
    Log* log;
    int refuse;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return ++log->labels; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, State s,
                                                            int arc_id) const {
        if (dir == Direction::Forward) {
            ++log->forward[{s, arc_id}];
        }
        return {s, refuse > 0 && arc_id % refuse == 0 ? INF : 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State /*s*/,
                                                            int /*vertex*/) const {
        return {++log->labels, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State /*s1*/,
                                         State /*s2*/) const {
        return 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int vertex, State s_fw,
                                            State /*s_bw*/) const {
        ++log->joined[{s_fw, vertex}];
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

}  // namespace

TEST_CASE("The join extends a fw label along an arc once, not per bw label (#335)") {
    using Pack = ResourcePack<CallLogResource>;
    using BG = BucketGraph<Pack>;
    std::size_t shared = 0;  // fw labels joined with several bw labels across an arc
    for (int seed = 0; seed < 24; ++seed) {
        for (int n_main : {1, 2}) {
            const RandomTwInstance inst(seed, n_main);
            for (int refuse : {0, 3}) {
                CAPTURE(seed, n_main, refuse);
                auto solve = [&](bool bidir, Stage stage, CallLogResource::Log& log) {
                    BG bg(inst.pv, Pack{CallLogResource{.log = &log, .refuse = refuse}},
                          {.bucket_steps = {5.0, 3.0},
                           .theta = 1e9,
                           .bidirectional = bidir,
                           .stage = stage});
                    bg.build();
                    return bg.solve();
                };
                CallLogResource::Log log;
                const auto bidir = solve(true, Stage::Exact, log);
                int most = 0;
                for (const auto& [label_arc, calls] : log.forward) {
                    most = std::max(most, calls);
                }
                CHECK(most == 1);
                shared += static_cast<std::size_t>(std::ranges::count_if(
                    log.joined, [](const auto& entry) { return entry.second > 1; }));

                // A refused arc ends the scan for that arc alone.
                CallLogResource::Log mono_log;
                const auto mono = solve(false, Stage::Exact, mono_log);
                REQUIRE(mono.empty() == bidir.empty());
                if (!mono.empty()) {
                    CHECK(best_reduced_cost(bidir) == approx(best_reduced_cost(mono)));
                }
                auto arcs_of = [](const auto& paths) {
                    std::set<std::vector<int>> arcs;
                    for (const auto& p : paths) {
                        arcs.insert(p.arcs);
                    }
                    return arcs;
                };
                CallLogResource::Log enum_log;
                CHECK(arcs_of(solve(true, Stage::Enumerate, enum_log)) ==
                      arcs_of(solve(false, Stage::Enumerate, enum_log)));
            }
        }
    }
    CHECK(shared > 0);
}

TEST_CASE("Bidir max_paths keeps the cheapest joins, not every one (#197)") {
    // The concatenation keeps only the max_paths cheapest joins per chunk
    // and prunes by the worst of them; the result must still be the k
    // cheapest of the uncapped solve, and a capped Enumerate still cut.
    auto run = []<typename Exec>(Exec exec, const ProblemView& pv) {
        using BG = BucketGraph<EmptyPack, Exec>;
        typename BG::Options opts{
            .bucket_steps = {5.0, 0.0}, .theta = 1e9, .bidirectional = true, .stage = Stage::Exact};
        BG all_bg(pv, EmptyPack{}, opts, exec);
        all_bg.build();
        const auto all = all_bg.solve();
        REQUIRE(std::ranges::is_sorted(all, {}, &BG::Path::reduced_cost));
        for (int k : {1, 2, 3, static_cast<int>(all.size()) / 2}) {
            if (k < 1 || std::cmp_greater_equal(k, all.size())) {
                continue;
            }
            CAPTURE(k);
            // The shared join bound (#210) keeps the same k cheapest costs.
            for (bool shared : {false, true}) {
                CAPTURE(shared);
                auto capped_opts = opts;
                capped_opts.max_paths = k;
                capped_opts.shared_join_bound = shared;
                BG capped(pv, EmptyPack{}, capped_opts, exec);
                capped.build();
                const auto best = capped.solve();
                REQUIRE(std::cmp_equal(best.size(), k));
                for (int i = 0; i < k; ++i) {
                    CHECK(best[i].reduced_cost == approx(all[i].reduced_cost));
                    const auto walk = capped.cost_of(best[i].arcs);
                    REQUIRE(walk.has_value());
                    CHECK(walk->reduced_cost == approx(best[i].reduced_cost));
                }
            }
        }

        auto enum_opts = opts;
        enum_opts.stage = Stage::Enumerate;
        BG every_bg(pv, EmptyPack{}, enum_opts, exec);
        every_bg.build();
        const auto every = every_bg.solve();
        if (every.size() < 2) {
            return;
        }
        // One short of every path: the sink-label cap rarely fires first, so
        // the joins left out (left_out) are what mark the solve cut. The
        // shared join bound is ignored in Enumerate: on, the solve is still cut.
        const int k = static_cast<int>(every.size()) - 1;
        enum_opts.max_paths = k;
        for (bool shared : {false, true}) {
            CAPTURE(shared);
            enum_opts.shared_join_bound = shared;
            BG capped(pv, EmptyPack{}, enum_opts, exec);
            capped.build();
            const auto top = capped.solve();
            CHECK(std::cmp_less_equal(top.size(), k));
            CHECK(std::ranges::is_sorted(top, {}, &BG::Path::reduced_cost));
            CHECK_FALSE(capped.enumeration_complete());
        }
    };
    // A pool of 4 makes 4 join chunks on any host, so the shared join bound
    // is exercised even where StdThreadExecutor has one thread.
    ThreadPool pool(4);
    for (int seed = 0; seed < 24; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        run(SequentialExecutor{}, inst.pv);
        run(StdThreadExecutor{}, inst.pv);
        run(ThreadPoolExecutor(pool), inst.pv);
    }

    // Every path a join: each customer's window opens past the midpoint
    // ((0 + 60) / 2), so no fw label at a customer is extended and there is no
    // fw sink label. One chunk (SequentialExecutor) then keeps max_paths joins
    // and only the joins left out show that Enumerate was cut. k starts at 2:
    // the bw start label is a sink label, so max_paths = 1 stops the bw
    // labelling at that cap before any join.
    using BG = BucketGraph<EmptyPack, SequentialExecutor>;
    for (int seed = 0; seed < 8; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        for (int v = 1; v < inst.pv.n_vertices - 1; ++v) {
            inst.lb0[v] = 35.0;
            inst.ub0[v] = 60.0;
        }
        BG::Options opts{.bucket_steps = {5.0, 0.0},
                         .theta = 1e9,
                         .bidirectional = true,
                         .stage = Stage::Enumerate};
        BG every_bg(inst.pv, EmptyPack{}, opts);
        every_bg.build();
        const auto every = every_bg.solve();
        REQUIRE(every_bg.enumeration_complete());
        REQUIRE(every.size() > 2);
        REQUIRE(std::ranges::is_sorted(every, {}, &BG::Path::reduced_cost));
        for (int k : {2, static_cast<int>(every.size()) - 1, static_cast<int>(every.size())}) {
            CAPTURE(k);
            auto capped_opts = opts;
            capped_opts.max_paths = k;
            BG capped(inst.pv, EmptyPack{}, capped_opts);
            capped.build();
            const auto top = capped.solve();
            REQUIRE(std::cmp_equal(top.size(), k));
            for (int i = 0; i < k; ++i) {
                CHECK(top[i].reduced_cost == approx(every[i].reduced_cost));
            }
            CHECK(capped.enumeration_complete() == std::cmp_equal(k, every.size()));
        }
    }
}

TEST_CASE("max_built_paths returns the first K paths of the full result (#324)") {
    // It builds only a prefix of the sorted candidates and changes neither
    // the labelling nor the join, so a solve returns the first K paths of
    // the one without it, in the same order, at the same label counts; with
    // max_paths set too, the first K of that one's. One thread, so equal
    // costs come in one order.
    using BG = BucketGraph<EmptyPack>;
    int cut = 0;  // solves it cut short, so the case under test was reached
    for (const bool bidir : {false, true}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 30; ++seed) {
                for (const int max_paths : {0, 4}) {
                    CAPTURE(bidir, n_main, seed, max_paths);
                    RandomTwInstance inst(seed, n_main);
                    const BG::Options opts{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                           .max_paths = max_paths,
                                           .theta = 1e9,
                                           .bidirectional = bidir};
                    BG full(inst.pv, EmptyPack{}, opts);
                    full.build();
                    const auto all = full.solve();
                    REQUIRE(full.exact_complete());
                    const std::size_t n = all.size();
                    for (const std::size_t k :
                         {std::size_t{1}, std::size_t{2}, std::size_t{3}, n / 2, n, n + 3}) {
                        if (k == 0) {
                            continue;
                        }
                        CAPTURE(k);
                        auto k_opts = opts;
                        k_opts.max_built_paths = static_cast<int>(k);
                        BG bg(inst.pv, EmptyPack{}, k_opts);
                        bg.build();
                        check_first_paths(bg.solve(), all, k);
                        CHECK(bg.exact_complete());
                        CHECK(bg.non_dominated_labels() == full.non_dominated_labels());
                        CHECK(bg.dominance_checks() == full.dominance_checks());
                        cut += k < n ? 1 : 0;
                    }
                }
            }
        }
    }
    CHECK(cut > 0);
}

TEST_CASE("max_built_paths is ignored in enumeration (#324)") {
    // An enumeration returns every path below theta, with it set or not, in
    // Stage::Enumerate and through Solver::enumerate alike.
    using BG = BucketGraph<EmptyPack>;
    int several = 0;  // enumerations of two paths or more
    for (const bool bidir : {false, true}) {
        for (int seed = 0; seed < 30; ++seed) {
            CAPTURE(bidir, seed);
            RandomTwInstance inst(seed, 1);
            const BG::Options opts{.bucket_steps = {2.0, 0.0},
                                   .theta = 5.0,
                                   .bidirectional = bidir,
                                   .stage = Stage::Enumerate};
            BG full(inst.pv, EmptyPack{}, opts);
            full.build();
            const auto all = full.solve();
            REQUIRE(full.enumeration_complete());
            several += all.size() > 1 ? 1 : 0;

            auto k_opts = opts;
            k_opts.max_built_paths = 1;
            BG bg(inst.pv, EmptyPack{}, k_opts);
            bg.build();
            check_first_paths(bg.solve(), all, all.size());
            CHECK(bg.enumeration_complete());

            // Solver: its own solves stop at one path, enumerate() does not.
            Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                                     {.bucket_steps = {2.0, 0.0},
                                      .bidirectional = bidir,
                                      .max_built_paths = 1,
                                      .theta = 5.0});
            solver.set_stage(Stage::Exact);
            solver.build();
            CHECK(solver.solve().size() <= 1);
            CHECK(solver.enumerate(5.0).size() == all.size());
        }
    }
    CHECK(several > 0);
}

TEST_CASE("max_built_paths refuses a negative count (#324)") {
    RandomTwInstance inst(0, 1);
    CHECK_THROWS_AS(BucketGraph<EmptyPack>(inst.pv, EmptyPack{}, {.max_built_paths = -1}),
                    std::invalid_argument);
    CHECK_THROWS_AS(Solver<EmptyPack>(inst.pv, EmptyPack{}, {.max_built_paths = -1}),
                    std::invalid_argument);
}

TEST_CASE("set_max_built_paths gives the next solve what a construction with K gives (#327)") {
    // One BucketGraph and one Solver take a new count before each solve, up,
    // down and back to all, without a rebuild; each solve returns the first K
    // of the full result, as one constructed with K does, and the count
    // touches neither the search nor its proof. One thread, as in the #324 test.
    using BG = BucketGraph<EmptyPack>;
    int cut = 0;  // solves it cut short, so the case under test was reached
    for (const bool bidir : {false, true}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 15; ++seed) {
                CAPTURE(bidir, n_main, seed);
                RandomTwInstance inst(seed, n_main);
                const std::array<double, 2> steps{2.0, n_main == 2 ? 2.0 : 0.0};
                const BG::Options opts{.bucket_steps = steps, .theta = 1e9, .bidirectional = bidir};
                BG full(inst.pv, EmptyPack{}, opts);
                full.build();
                const auto all = full.solve();
                REQUIRE(full.exact_complete());
                const std::size_t n = all.size();

                BG bg(inst.pv, EmptyPack{}, opts);
                bg.build();
                Solver<EmptyPack> solver(
                    inst.pv, EmptyPack{},
                    {.bucket_steps = steps, .bidirectional = bidir, .theta = 1e9});
                solver.set_stage(Stage::Exact);
                solver.build();
                for (const std::size_t k :
                     {std::size_t{1}, std::size_t{3}, n + 3, std::size_t{2}, std::size_t{0}}) {
                    CAPTURE(k);
                    const std::size_t want = k == 0 ? n : k;
                    bg.set_max_built_paths(static_cast<int>(k));
                    check_first_paths(bg.solve(), all, want);
                    CHECK(bg.non_dominated_labels() == full.non_dominated_labels());
                    CHECK(bg.dominance_checks() == full.dominance_checks());

                    auto k_opts = opts;
                    k_opts.max_built_paths = static_cast<int>(k);
                    BG constructed(inst.pv, EmptyPack{}, k_opts);
                    constructed.build();
                    check_first_paths(constructed.solve(), all, want);

                    solver.set_max_built_paths(static_cast<int>(k));
                    check_first_paths(solver.solve(), all, want);
                    // Setting it drops no proof.
                    REQUIRE(solver.exact_complete());
                    REQUIRE(bg.exact_complete());
                    solver.set_max_built_paths(1);
                    bg.set_max_built_paths(1);
                    CHECK(solver.exact_complete());
                    CHECK(bg.exact_complete());
                    cut += want < n ? 1 : 0;
                }
            }
        }
    }
    CHECK(cut > 0);
}

TEST_CASE("set_max_built_paths is ignored in enumeration (#327)") {
    using BG = BucketGraph<EmptyPack>;
    int several = 0;  // enumerations of two paths or more
    for (const bool bidir : {false, true}) {
        for (int seed = 0; seed < 30; ++seed) {
            CAPTURE(bidir, seed);
            RandomTwInstance inst(seed, 1);
            BG bg(inst.pv, EmptyPack{},
                  {.bucket_steps = {2.0, 0.0},
                   .theta = 5.0,
                   .bidirectional = bidir,
                   .stage = Stage::Enumerate});
            bg.build();
            const auto all = bg.solve();
            REQUIRE(bg.enumeration_complete());
            several += all.size() > 1 ? 1 : 0;
            bg.set_max_built_paths(1);
            check_first_paths(bg.solve(), all, all.size());
            CHECK(bg.enumeration_complete());

            Solver<EmptyPack> solver(
                inst.pv, EmptyPack{},
                {.bucket_steps = {2.0, 0.0}, .bidirectional = bidir, .theta = 5.0});
            solver.set_stage(Stage::Exact);
            solver.build();
            solver.set_max_built_paths(1);
            CHECK(solver.solve().size() <= 1);
            CHECK(solver.enumerate(5.0).size() == all.size());
            // The count is still in force after the enumeration.
            solver.set_stage(Stage::Exact);
            CHECK(solver.solve().size() <= 1);
        }
    }
    CHECK(several > 0);
}

TEST_CASE("set_max_built_paths refuses a negative count and keeps the old one (#327)") {
    using BG = BucketGraph<EmptyPack>;
    RandomTwInstance inst(0, 1);
    BG bg(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}, .theta = 1e9});
    bg.build();
    REQUIRE(bg.solve().size() > 1);
    bg.set_max_built_paths(1);
    CHECK_THROWS_AS(bg.set_max_built_paths(-1), std::invalid_argument);
    CHECK(bg.solve().size() == 1);

    Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}, .theta = 1e9});
    solver.set_stage(Stage::Exact);
    solver.build();
    REQUIRE(solver.solve().size() > 1);
    solver.set_max_built_paths(1);
    CHECK_THROWS_AS(solver.set_max_built_paths(-1), std::invalid_argument);
    CHECK(solver.solve().size() == 1);
}

TEST_CASE("prune_to_built_paths prunes the join and the sort to max_built_paths (#332)") {
    // With it max_built_paths = K returns what max_paths = K does: the first K
    // paths of the full result, from fewer candidates, at the same label
    // counts. The smaller of the two limits prunes, and without it
    // max_built_paths leaves the candidates alone. K changes on one graph
    // through set_max_built_paths.
    using BG = BucketGraph<EmptyPack>;
    int fewer = 0;  // solves whose join it cut down
    for (const bool bidir : {false, true}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 20; ++seed) {
                CAPTURE(bidir, n_main, seed);
                RandomTwInstance inst(seed, n_main);
                const BG::Options opts{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                       .theta = 1e9,
                                       .bidirectional = bidir};
                auto solve_with = [&](int max_paths, int built, bool prune) {
                    auto o = opts;
                    o.max_paths = max_paths;
                    o.max_built_paths = built;
                    o.prune_to_built_paths = prune;
                    BG bg(inst.pv, EmptyPack{}, o);
                    bg.build();
                    auto paths = bg.solve();
                    return std::pair{std::move(paths), bg.path_candidates()};
                };
                BG full(inst.pv, EmptyPack{}, opts);
                full.build();
                const auto all = full.solve();
                REQUIRE(full.exact_complete());
                CHECK(std::cmp_equal(full.path_candidates(), all.size()));
                const int n = static_cast<int>(all.size());

                auto pruned_opts = opts;
                pruned_opts.prune_to_built_paths = true;
                BG pruned(inst.pv, EmptyPack{}, pruned_opts);
                pruned.build();
                Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                                         {.bucket_steps = opts.bucket_steps,
                                          .bidirectional = bidir,
                                          .prune_to_built_paths = true,
                                          .theta = 1e9});
                solver.set_stage(Stage::Exact);
                solver.build();
                for (const int k : {3, 1, n + 3, 2, 0}) {
                    CAPTURE(k);
                    const auto [want, want_candidates] = solve_with(k, 0, false);
                    pruned.set_max_built_paths(k);
                    const auto got = pruned.solve();
                    check_first_paths(got, want, want.size());
                    CHECK(pruned.path_candidates() == want_candidates);
                    check_first_paths(got, all, static_cast<std::size_t>(k == 0 ? n : k));
                    CHECK(pruned.exact_complete());
                    CHECK(pruned.non_dominated_labels() == full.non_dominated_labels());
                    CHECK(pruned.dominance_checks() == full.dominance_checks());
                    fewer += pruned.path_candidates() < full.path_candidates() ? 1 : 0;

                    solver.set_max_built_paths(k);
                    check_first_paths(solver.solve(), want, want.size());
                    CHECK(solver.path_candidates() == want_candidates);

                    if (k > 0) {
                        CHECK(solve_with(0, k, false).second == full.path_candidates());
                        CHECK(solve_with(k, k + 2, true).second == want_candidates);
                        CHECK(solve_with(k + 2, k, true).second == want_candidates);
                        CHECK(solve_with(k + 2, k, false).second ==
                              solve_with(k + 2, 0, false).second);
                    }
                }
            }
        }
    }
    CHECK(fewer > 0);
}

TEST_CASE("prune_to_built_paths returns the K cheapest paths from several join chunks (#332)") {
    // Four chunks on any host, each with a heap of its own. With
    // shared_join_bound no more may be kept: whether the shared bound took
    // effect hangs on how the chunks run, and the next test runs them in
    // order for that.
    ThreadPool pool(4);
    using BG = BucketGraph<EmptyPack, ThreadPoolExecutor>;
    int cut = 0;  // solves whose join kept fewer candidates than the full one
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 20; ++seed) {
            RandomTwInstance inst(seed, n_main);
            const BG::Options opts{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                   .theta = 1e9,
                                   .bidirectional = true};
            BG full(inst.pv, EmptyPack{}, opts, ThreadPoolExecutor(pool));
            full.build();
            const auto all = full.solve();
            for (const int k : {1, 3}) {
                // max_paths = k prunes the join by the same heaps.
                auto max_opts = opts;
                max_opts.max_paths = k;
                BG by_max_paths(inst.pv, EmptyPack{}, max_opts, ThreadPoolExecutor(pool));
                by_max_paths.build();
                by_max_paths.solve();
                for (const bool shared : {false, true}) {
                    CAPTURE(n_main, seed, shared, k);
                    auto built_opts = opts;
                    built_opts.max_built_paths = k;
                    built_opts.prune_to_built_paths = true;
                    built_opts.shared_join_bound = shared;
                    BG bg(inst.pv, EmptyPack{}, built_opts, ThreadPoolExecutor(pool));
                    bg.build();
                    check_first_paths(bg.solve(), all, static_cast<std::size_t>(k));
                    // The shared bound may prune more, by how the chunks run.
                    if (shared) {
                        CHECK(bg.path_candidates() <= by_max_paths.path_candidates());
                    } else {
                        CHECK(bg.path_candidates() == by_max_paths.path_candidates());
                    }
                    cut += bg.path_candidates() < full.path_candidates() ? 1 : 0;
                }
            }
        }
    }
    CHECK(cut > 0);
}

TEST_CASE("shared_join_bound cuts the candidates of later join chunks (#210, #346)") {
    // The chunks run in order, so a later one prunes by the earlier ones'
    // full heaps: fewer candidates than with a bound per chunk, the same
    // paths, and as many under max_paths = K as under
    // max_built_paths = K with prune_to_built_paths.
    using BG = BucketGraph<EmptyPack, InOrderChunksExecutor>;
    int fewer = 0;  // solves whose join the shared bound cut down
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (int seed = 0; seed < 20; ++seed) {
            RandomTwInstance inst(seed, n_main);
            for (const int k : {1, 3}) {
                CAPTURE(n_main, seed, k);
                auto solve_with = [&](bool built, bool shared) {
                    BG::Options opts{.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                     .theta = 1e9,
                                     .bidirectional = true};
                    (built ? opts.max_built_paths : opts.max_paths) = k;
                    opts.prune_to_built_paths = built;
                    opts.shared_join_bound = shared;
                    BG bg(inst.pv, EmptyPack{}, opts);
                    bg.build();
                    auto paths = bg.solve();
                    return std::pair{std::move(paths), bg.path_candidates()};
                };
                const auto [own, own_candidates] = solve_with(false, false);
                const auto [shared, shared_candidates] = solve_with(false, true);
                check_first_paths(shared, own, own.size());
                CHECK(shared_candidates <= own_candidates);
                fewer += shared_candidates < own_candidates ? 1 : 0;
                CHECK(solve_with(true, false).second == own_candidates);
                CHECK(solve_with(true, true).second == shared_candidates);
            }
        }
    }
    CHECK(fewer > 0);
}

namespace {

/// Counts the pairs the join tests: first in its pack, it is asked about each
/// pair that reaches concatenation_cost, and never about a whole bucket.
struct PairCountResource {
    using State = char;
    int64_t* pairs;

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
        ++*pairs;
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};
static_assert(!RelaxesForJoin<PairCountResource>);
static_assert(!EmptyPack::relaxes_for_join);
static_assert(!ResourcePack<PairCountResource>::relaxes_for_join);
static_assert(ResourcePack<PairCountResource, SideResources>::relaxes_for_join);

/// SideResources for symmetric mode, where the caller vouches that the
/// consumptions and windows read the same both ways.
struct SymmetricSideResources {
    using State = SideResources::State;
    SideResources side;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction dir) const { return side.init_state(dir); }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, const State& s,
                                                            int arc_id) const {
        return side.extend_along_arc(dir, s, arc_id);
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction dir, const State& s,
                                                            int vertex) const {
        return side.extend_to_vertex(dir, s, vertex);
    }
    [[nodiscard]] double domination_cost(Direction dir, int vertex, const State& s1,
                                         const State& s2) const {
        return side.domination_cost(dir, vertex, s1, s2);
    }
    [[nodiscard]] double concatenation_cost(Symmetry sym, int vertex, const State& s_fw,
                                            const State& s_bw) const {
        return side.concatenation_cost(sym, vertex, s_fw, s_bw);
    }
    [[nodiscard]] double min_domination_cost() const { return side.min_domination_cost(); }
    void relax_for_join(Symmetry sym, State& acc, const State& s) const {
        side.relax_for_join(sym, acc, s);
    }
};
static_assert(RelaxesForJoin<SymmetricSideResources>);

/// Solves with and without side_join_bound, in one join chunk and in four,
/// and checks that nothing but the pairs tested differs. Adds those to off
/// and on. make_side(pv) is the resource outside the grid.
void check_side_join_bound(const ProblemView& pv, auto make_side, bool symmetric, int64_t& off,
                           int64_t& on) {
    using Side = decltype(make_side(pv));
    using Pack = ResourcePack<PairCountResource, Side>;
    auto run = [&]<typename Exec>(Exec exec, Stage stage, int max_paths, bool shared) {
        CAPTURE(exec.n_threads(), static_cast<int>(stage), max_paths, shared);
        using BG = BucketGraph<Pack, Exec>;
        auto solve_with = [&](bool side, int64_t& pairs) {
            typename BG::Options opts{.bucket_steps = {8.0, 4.0},
                                      .max_paths = max_paths,
                                      .theta = 1e9,
                                      .bidirectional = true,
                                      .symmetric = symmetric,
                                      .stage = stage};
            opts.shared_join_bound = shared;
            opts.side_join_bound = side;
            BG bg(pv, Pack{PairCountResource{&pairs}, make_side(pv)}, opts, exec);
            bg.build();
            auto paths = bg.solve();
            return std::tuple{std::move(paths), bg.path_candidates(), bg.non_dominated_labels(),
                              bg.dominance_checks(), bg.enumeration_complete()};
        };
        int64_t without = 0;
        int64_t with = 0;
        const auto want = solve_with(false, without);
        const auto got = solve_with(true, with);
        check_first_paths(std::get<0>(got), std::get<0>(want), std::get<0>(want).size());
        CHECK(std::get<1>(got) == std::get<1>(want));
        CHECK(std::get<2>(got) == std::get<2>(want));
        CHECK(std::get<3>(got) == std::get<3>(want));
        CHECK(std::get<4>(got) == std::get<4>(want));
        CHECK(with <= without);
        off += without;
        on += with;
    };
    for (const Stage stage : {Stage::Exact, Stage::Enumerate}) {
        for (const int max_paths : {0, 3}) {
            run(SequentialExecutor{}, stage, max_paths, false);
            run(InOrderChunksExecutor{}, stage, max_paths, false);
            run(InOrderChunksExecutor{}, stage, max_paths, true);
        }
    }
}

}  // namespace

TEST_CASE("side_join_bound skips joins and changes no path (#336)") {
    // A limit on the arcs of a path, outside the grid, refuses most joins.
    for (int n_main = 1; n_main <= 2; ++n_main) {
        int64_t off_standard = 0;
        int64_t on_standard = 0;
        int64_t off_side = 0;
        int64_t on_side = 0;
        for (int seed = 0; seed < 12; ++seed) {
            CAPTURE(n_main, seed);
            const RandomTwInstance inst(seed, n_main, 10);
            const std::vector<double> hops(inst.pv.n_arcs, 1.0);
            const std::vector<double> least(inst.pv.n_vertices, 0.0);
            const std::vector<double> most(inst.pv.n_vertices, 4.0);
            check_side_join_bound(
                inst.pv,
                [&](const ProblemView& pv) {
                    return StandardResource(hops.data(), least.data(), most.data(), pv.source,
                                            pv.sink, pv.n_arcs);
                },
                false, off_standard, on_standard);

            // The same limit as the view's third resource.
            const std::array<const double*, 3> arc_res{inst.arc_res[0], inst.arc_res[1],
                                                       hops.data()};
            const std::array<const double*, 3> lb{inst.v_lb[0], inst.v_lb[1], least.data()};
            const std::array<const double*, 3> ub{inst.v_ub[0], inst.v_ub[1], most.data()};
            ProblemView three = inst.pv;
            three.n_resources = 3;
            three.arc_resource = arc_res.data();
            three.vertex_lb = lb.data();
            three.vertex_ub = ub.data();
            check_side_join_bound(
                three, [&](const ProblemView& pv) { return SideResources(pv, n_main, 3 - n_main); },
                false, off_side, on_side);
        }
        CAPTURE(n_main, off_standard, on_standard, off_side, on_side);
        CHECK(on_standard < off_standard);
        CHECK(on_side < off_side);
    }
}

TEST_CASE("side_join_bound changes no path in symmetric mode (#336)") {
    // Depot 0; a tour's length is the grid's, its load SideResources': half
    // of each end's demand per arc, so a tour and its reverse agree.
    int64_t off = 0;
    int64_t on = 0;
    for (int seed = 0; seed < 12; ++seed) {
        CAPTURE(seed);
        constexpr int kVertices = 8;
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        std::vector<double> x(kVertices);
        std::vector<double> y(kVertices);
        std::vector<double> prize(kVertices);
        std::vector<double> demand(kVertices);
        for (int v = 0; v < kVertices; ++v) {
            x[v] = U(rng) * 10;
            y[v] = U(rng) * 10;
            prize[v] = v > 0 ? U(rng) * 14 : 0;
            demand[v] = v > 0 ? 1 + static_cast<int>(U(rng) * 3) : 0;
        }
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> cost;
        std::vector<double> length;
        std::vector<double> load;
        for (int u = 0; u < kVertices; ++u) {
            for (int v = 0; v < kVertices; ++v) {
                if (u == v) {
                    continue;
                }
                const double d = std::hypot(x[u] - x[v], y[u] - y[v]);
                from.push_back(u);
                to.push_back(v);
                cost.push_back(d - (prize[u] + prize[v]) / 2);
                length.push_back(d + 1);
                load.push_back((demand[u] + demand[v]) / 2);
            }
        }
        const std::vector<double> least(kVertices, 0.0);
        const std::vector<double> longest(kVertices, 32.0);
        const std::vector<double> capacity(kVertices, 5.0);
        const std::array<const double*, 2> arc_res{length.data(), load.data()};
        const std::array<const double*, 2> lb{least.data(), least.data()};
        const std::array<const double*, 2> ub{longest.data(), capacity.data()};
        ProblemView pv;
        pv.n_vertices = kVertices;
        pv.source = 0;
        pv.sink = 0;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 2;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = lb.data();
        pv.vertex_ub = ub.data();
        pv.n_main_resources = 1;
        check_side_join_bound(
            pv,
            [](const ProblemView& view) {
                return SymmetricSideResources{SideResources(view, 1, 1)};
            },
            true, off, on);
    }
    CAPTURE(off, on);
    CHECK(on < off);
}

TEST_CASE("Solver passes side_join_bound on (#336)") {
    using Pack = ResourcePack<PairCountResource, SideResources>;
    std::array<int64_t, 2> pairs{};
    std::array<double, 2> best{};
    const RandomTwInstance inst(3, 1, 14);
    for (const bool side : {false, true}) {
        Solver<Pack> solver(inst.pv,
                            Pack{PairCountResource{&pairs[side]}, SideResources(inst.pv, 1, 1)},
                            {.bucket_steps = {8.0, 0.0}, .theta = 1e9, .side_join_bound = side});
        solver.set_stage(Stage::Exact);
        solver.build();
        best[side] = best_reduced_cost(solver.solve());
    }
    CHECK(best[0] == best[1]);
    CHECK(pairs[1] < pairs[0]);
}

TEST_CASE("arrival_prune keeps fewer labels and the same paths (#351)") {
    for (int n_main = 1; n_main <= 2; ++n_main) {
        int64_t off = 0;
        int64_t on = 0;
        for (int seed = 0; seed < 40; ++seed) {
            const RandomTwInstance inst(seed, n_main, 12);
            for (const double theta : {-2.0, 5.0}) {
                for (const double step : {1.0, 6.0}) {
                    for (const bool scc_c_best : {false, true}) {
                        CAPTURE(n_main, seed, theta, step, scc_c_best);
                        BucketGraph<EmptyPack>::Options opts{.bucket_steps = {step, 2.0},
                                                             .theta = theta,
                                                             .bidirectional = true,
                                                             .stage = Stage::Exact};
                        opts.scc_c_best = scc_c_best;
                        opts.cross_join = false;  // it makes none of the labels in question
                        BucketGraph<EmptyPack> vertex_wide(inst.pv, EmptyPack{}, opts);
                        opts.arrival_prune = true;
                        BucketGraph<EmptyPack> arrival(inst.pv, EmptyPack{}, opts);
                        vertex_wide.build();
                        arrival.build();
                        const auto want = vertex_wide.solve();
                        const auto got = arrival.solve();
                        check_first_paths(got, want, want.size());
                        CHECK(arrival.non_dominated_labels() <= vertex_wide.non_dominated_labels());
                        off += vertex_wide.non_dominated_labels();
                        on += arrival.non_dominated_labels();

                        // Elimination and fixing on what it left lose no path.
                        arrival.eliminate_arcs_label_based(theta);
                        arrival.fix_buckets(theta);
                        const auto again = arrival.solve();
                        REQUIRE(again.empty() == want.empty());
                        if (!want.empty()) {
                            CHECK(again[0].reduced_cost == approx(want[0].reduced_cost));
                        }
                    }
                }
            }
        }
        CAPTURE(n_main, off, on);
        CHECK(on < off);
    }
}

TEST_CASE("arrival_prune looks a rounding error under the bucket edge (#351)") {
    // 1's label, at 0.1 past the midpoint 0.07, arrives at 2 with 0.1 + 0.2 =
    // 0.30000000000000004, in the bucket from 0.3. Its one partner is at
    // 0.7 - 0.4 = 0.29999999999999993, in the bucket below, and the join
    // takes the pair within its tolerance.
    int from[] = {0, 1, 2};
    int to[] = {1, 2, 3};
    double cost[] = {-1.0, -1.0, -1.0};
    double time_d[] = {0.1, 0.2, 0.4};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {0.7, 0.7, 0.7, 0.7};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};
    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;
    REQUIRE(0.1 + 0.2 > 0.3);
    REQUIRE(0.7 - 0.4 < 0.3);

    for (const bool arrival_prune : {false, true}) {
        CAPTURE(arrival_prune);
        BucketGraph<EmptyPack>::Options opts{
            .bucket_steps = {0.3, 0.0}, .theta = 0.0, .bidirectional = true, .stage = Stage::Exact};
        opts.mid_frac = 0.1;
        opts.arrival_prune = arrival_prune;
        BucketGraph<EmptyPack> bg(pv, EmptyPack{}, opts);
        bg.build();
        const auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(-3.0));
    }
}

TEST_CASE("Solver passes arrival_prune on (#351)") {
    std::array<int64_t, 2> labels{};
    std::array<double, 2> best{};
    const RandomTwInstance inst(3, 1, 14);
    for (const bool on : {false, true}) {
        Solver<EmptyPack> solver(
            inst.pv, EmptyPack{},
            {.bucket_steps = {1.0, 0.0},
             .theta = -2.0,
             .arrival_prune = on,
             .cross_join = false,
             .completion_prune = false});  // it leaves arrival_prune nothing to drop here
        solver.set_stage(Stage::Exact);
        solver.build();
        best[on] = best_reduced_cost(solver.solve());
        labels[on] = solver.non_dominated_labels();
    }
    CHECK(best[0] == best[1]);
    CHECK(labels[1] < labels[0]);
}

TEST_CASE("arrival_join_bound changes no path in symmetric mode (#349)") {
    // Depot 0; an arc's length and load read the same both ways, half of each
    // end's prize and demand per arc.
    std::size_t several = 0;  // solves returning two paths or more
    for (int seed = 0; seed < 10; ++seed) {
        constexpr int kVertices = 8;
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        std::vector<double> x(kVertices);
        std::vector<double> y(kVertices);
        std::vector<double> prize(kVertices);
        std::vector<double> demand(kVertices);
        for (int v = 0; v < kVertices; ++v) {
            x[v] = U(rng) * 10;
            y[v] = U(rng) * 10;
            prize[v] = v > 0 ? U(rng) * 14 : 0;
            demand[v] = v > 0 ? 1 + static_cast<int>(U(rng) * 3) : 0;
        }
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> cost;
        std::vector<double> length;
        std::vector<double> load;
        for (int u = 0; u < kVertices; ++u) {
            for (int v = 0; v < kVertices; ++v) {
                if (u == v) {
                    continue;
                }
                const double d = std::hypot(x[u] - x[v], y[u] - y[v]);
                from.push_back(u);
                to.push_back(v);
                cost.push_back(d - (prize[u] + prize[v]) / 2);
                length.push_back(d + 1);
                load.push_back((demand[u] + demand[v]) / 2);
            }
        }
        const std::vector<double> least(kVertices, 0.0);
        const std::vector<double> longest(kVertices, 24.0);
        const std::vector<double> capacity(kVertices, 7.0);
        const std::array<const double*, 2> arc_res{length.data(), load.data()};
        const std::array<const double*, 2> lb{least.data(), least.data()};
        const std::array<const double*, 2> ub{longest.data(), capacity.data()};
        ProblemView pv;
        pv.n_vertices = kVertices;
        pv.source = 0;
        pv.sink = 0;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 2;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = lb.data();
        pv.vertex_ub = ub.data();

        for (int n_main = 1; n_main <= 2; ++n_main) {
            pv.n_main_resources = n_main;
            auto run = [&]<typename Exec>(Exec exec, Stage stage, int max_paths, double theta) {
                CAPTURE(seed, n_main, exec.n_threads(), static_cast<int>(stage), max_paths, theta);
                auto solve_with = [&](bool on) {
                    using BG = BucketGraph<EmptyPack, Exec>;
                    typename BG::Options opts{.bucket_steps = {2.0, 1.0},
                                              .max_paths = max_paths,
                                              .theta = theta,
                                              .bidirectional = true,
                                              .symmetric = true,
                                              .stage = stage};
                    opts.arrival_join_bound = on;
                    BG bg(pv, EmptyPack{}, opts, exec);
                    bg.build();
                    auto paths = bg.solve();
                    return std::tuple{std::move(paths), bg.path_candidates(),
                                      bg.enumeration_complete()};
                };
                const auto want = solve_with(false);
                const auto got = solve_with(true);
                check_first_paths(std::get<0>(got), std::get<0>(want), std::get<0>(want).size());
                CHECK(std::get<1>(got) == std::get<1>(want));
                CHECK(std::get<2>(got) == std::get<2>(want));
                several += std::get<0>(want).size() > 1 ? 1 : 0;
            };
            for (const int max_paths : {0, 1, 3}) {
                for (const double theta : {-10.0, 0.0}) {
                    run(SequentialExecutor{}, Stage::Exact, max_paths, theta);
                    run(InOrderChunksExecutor{}, Stage::Exact, max_paths, theta);
                }
                run(SequentialExecutor{}, Stage::Enumerate, max_paths, -10.0);
            }
        }
    }
    CHECK(several > 100);
    CHECK(BucketGraph<EmptyPack>::Options{}.arrival_join_bound);  // on by default (#367)
    CHECK(Solver<EmptyPack>::Options{}.arrival_join_bound);
}

TEST_CASE("arrival bounds change no path on loads in tenths (#351, #349)") {
    // Loads and steps in tenths, inexact in binary: partners often lie a
    // rounding error to either side of a bucket edge. Each arc's cost and
    // loads read the same both ways, so the instance also serves symmetric
    // mode, with vertex n - 1 a copy of the depot otherwise.
    std::size_t found = 0;  // solves returning a path
    int64_t off = 0;
    int64_t on = 0;
    for (unsigned seed = 0; seed < 300; ++seed) {
        std::mt19937 rng(seed);
        auto draw = [&](int lo, int hi) {
            return lo + static_cast<int>(rng() % static_cast<unsigned>(hi - lo + 1));
        };
        const bool symmetric = seed % 2 == 1;
        const int n_main = draw(1, 2);
        const int n = draw(5, 7);
        const int n_customers_end = symmetric ? n : n - 1;
        std::vector<int> prize(n, 0);
        std::array<std::vector<int>, 2> half{std::vector<int>(n, 0), std::vector<int>(n, 0)};
        for (int v = 1; v < n_customers_end; ++v) {
            prize[v] = draw(0, 8);
            half[0][v] = draw(1, 3);
            half[1][v] = draw(0, 3);
        }
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> cost;
        std::array<std::vector<double>, 2> load;
        std::vector<int> length(static_cast<std::size_t>(n) * n);
        for (int u = 0; u < n; ++u) {
            for (int v = 0; v < u; ++v) {
                length[(u * n) + v] = length[(v * n) + u] = draw(1, 9);
            }
        }
        for (int u = 0; u < n_customers_end; ++u) {
            for (int v = symmetric ? 0 : 1; v < n; ++v) {
                if (u == v || (u == 0 && v == n_customers_end)) {
                    continue;
                }
                from.push_back(u);
                to.push_back(v);
                cost.push_back(length[(u * n) + v] - prize[u] - prize[v]);
                for (int r = 0; r < 2; ++r) {
                    load[r].push_back((half[r][u] + half[r][v]) * 0.1);
                }
            }
        }
        const std::vector<double> least(n, 0.0);
        const std::vector<double> most0(n, draw(8, 16) * 0.1);
        const std::vector<double> most1(n, draw(8, 16) * 0.1);
        const std::array<const double*, 2> arc_res{load[0].data(), load[1].data()};
        const std::array<const double*, 2> lb{least.data(), least.data()};
        const std::array<const double*, 2> ub{most0.data(), most1.data()};
        ProblemView pv;
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = symmetric ? 0 : n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = lb.data();
        pv.vertex_ub = ub.data();
        pv.n_main_resources = n_main;

        const double step = draw(1, 3) * 0.1;
        auto run = [&](double theta, bool cross_join) {
            CAPTURE(seed, symmetric, n_main, step, theta, cross_join);
            BucketGraph<EmptyPack>::Options opts{.bucket_steps = {step, step},
                                                 .theta = theta,
                                                 .bidirectional = true,
                                                 .symmetric = symmetric,
                                                 .stage = Stage::Exact};
            opts.cross_join = cross_join;
            opts.arrival_join_bound = false;
            BucketGraph<EmptyPack> plain(pv, EmptyPack{}, opts);
            opts.arrival_prune = true;
            opts.arrival_join_bound = true;
            BucketGraph<EmptyPack> bounded(pv, EmptyPack{}, opts);
            plain.build();
            bounded.build();
            const auto want = plain.solve();
            check_first_paths(bounded.solve(), want, want.size());
            found += want.empty() ? 0 : 1;
            off += plain.non_dominated_labels();
            on += bounded.non_dominated_labels();
        };
        for (const double theta : {-12.0, -3.0}) {
            run(theta, false);
            // The default there (#347), which arrival_join_bound goes with. In
            // bidirectional mode arrival_prune turns it off.
            if (symmetric) {
                run(theta, true);
            }
        }
    }
    CAPTURE(found, off, on);
    CHECK(found > 100);
    CHECK(on < off);
}

TEST_CASE("join_skip_extended changes no path, with a label cap or without (#349)") {
    // Wide buckets hold labels on both sides of the midpoint, and a cap leaves
    // some below it unextended, behind extended ones: the join takes those.
    // Enumeration's own caps do too, and label_cap_hit() does not tell.
    int capped = 0;                    // solves a cap cut that still returned paths
    int whole = 0;                     // the others that did
    std::array<int, 2> enum_cut = {};  // enumerations max_enum_labels, max_paths cut, with paths
    for (int seed = 0; seed < 24; ++seed) {
        const int n_main = 1 + seed % 2;
        const RandomTwInstance inst(seed, n_main);
        auto run = [&]<typename Exec>(Exec exec, Stage stage, int max_paths, double step, int cap,
                                      int enum_cap = 5000000) {
            CAPTURE(seed, n_main, exec.n_threads(), static_cast<int>(stage), max_paths, step, cap,
                    enum_cap);
            auto solve_with = [&](bool on) {
                using BG = BucketGraph<EmptyPack, Exec>;
                BG bg(inst.pv, EmptyPack{},
                      {.bucket_steps = {step, step},
                       .max_paths = max_paths,
                       .theta = 0.0,
                       .bidirectional = true,
                       .stage = stage,
                       .max_enum_labels = enum_cap,
                       .max_scc_labels = cap,
                       .join_skip_extended = on,
                       .cross_join = false},  // the default with the option on
                      exec);
                bg.build();
                auto paths = bg.solve();
                return std::tuple{std::move(paths), bg.path_candidates(), bg.label_cap_hit(),
                                  bg.enumeration_complete()};
            };
            const auto want = solve_with(false);
            const auto got = solve_with(true);
            check_first_paths(std::get<0>(got), std::get<0>(want), std::get<0>(want).size());
            CHECK(std::get<1>(got) == std::get<1>(want));
            CHECK(std::get<2>(got) == std::get<2>(want));
            CHECK(std::get<3>(got) == std::get<3>(want));
            if (!std::get<0>(want).empty()) {
                ++(std::get<2>(want) ? capped : whole);
                if (stage == Stage::Enumerate && !std::get<2>(want) && !std::get<3>(want)) {
                    ++enum_cut[max_paths > 0 ? 1 : 0];
                }
            }
        };
        for (const double step : {2.0, 60.0}) {
            for (const int cap : {3, 12, 500000}) {
                for (const int max_paths : {0, 1, 3}) {
                    run(SequentialExecutor{}, Stage::Exact, max_paths, step, cap);
                    run(InOrderChunksExecutor{}, Stage::Exact, max_paths, step, cap);
                }
                run(SequentialExecutor{}, Stage::Heuristic1, 0, step, cap);
            }
            run(SequentialExecutor{}, Stage::Enumerate, 0, step, 500000);
            for (const int enum_cap : {10, 30, 100}) {
                run(SequentialExecutor{}, Stage::Enumerate, 0, step, 500000, enum_cap);
            }
            for (const int max_paths : {1, 3}) {
                run(SequentialExecutor{}, Stage::Enumerate, max_paths, step, 500000);
            }
        }
    }
    CAPTURE(enum_cut);
    CHECK(enum_cut[0] > 20);
    CHECK(enum_cut[1] > 20);
    CHECK(capped > 100);
    CHECK(whole > 100);
}

TEST_CASE("prune_to_built_paths is ignored in enumeration (#332)") {
    using BG = BucketGraph<EmptyPack>;
    int several = 0;  // enumerations of two paths or more
    for (const bool bidir : {false, true}) {
        for (int seed = 0; seed < 30; ++seed) {
            CAPTURE(bidir, seed);
            RandomTwInstance inst(seed, 1);
            BG::Options opts{.bucket_steps = {2.0, 0.0},
                             .theta = 5.0,
                             .bidirectional = bidir,
                             .stage = Stage::Enumerate};
            BG full(inst.pv, EmptyPack{}, opts);
            full.build();
            const auto all = full.solve();
            REQUIRE(full.enumeration_complete());
            several += all.size() > 1 ? 1 : 0;

            opts.max_built_paths = 1;
            opts.prune_to_built_paths = true;
            BG bg(inst.pv, EmptyPack{}, opts);
            bg.build();
            check_first_paths(bg.solve(), all, all.size());
            CHECK(bg.enumeration_complete());
            CHECK(bg.path_candidates() == full.path_candidates());

            Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                                     {.bucket_steps = {2.0, 0.0},
                                      .bidirectional = bidir,
                                      .max_built_paths = 1,
                                      .prune_to_built_paths = true,
                                      .theta = 5.0});
            solver.set_stage(Stage::Exact);
            solver.build();
            CHECK(solver.solve().size() <= 1);
            CHECK(solver.enumerate(5.0).size() == all.size());
            CHECK(solver.enumeration_complete());
        }
    }
    CHECK(several > 0);
}

namespace {

/// The #115 cycle 0 -> 1 <-> 2 -> 3 plus an arc 0 -> 2 (arc 4) costing 1000,
/// with the arcs' consumption of up to two main resources given.
struct LapCycleInstance {
    int from[5] = {0, 1, 2, 2, 0};
    int to[5] = {1, 2, 1, 3, 2};
    double cost[5] = {10.0, -1.0, -1.0, 0.0, 1000.0};
    std::array<std::array<double, 5>, 2> d{};
    std::array<std::array<double, 4>, 2> lb{};
    std::array<std::array<double, 4>, 2> ub{};
    std::array<const double*, 2> arc_res{};
    std::array<const double*, 2> v_lb{};
    std::array<const double*, 2> v_ub{};
    ProblemView pv;

    LapCycleInstance(const LapCycleInstance&) = delete;  // pv points into this
    LapCycleInstance& operator=(const LapCycleInstance&) = delete;
    LapCycleInstance(std::array<double, 5> d0, std::array<double, 5> d1, int n_main, double w)
        : d{d0, d1} {
        for (int r = 0; r < 2; ++r) {
            ub[r].fill(w);
            arc_res[r] = d[r].data();
            v_lb[r] = lb[r].data();
            v_ub[r] = ub[r].data();
        }
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 3;
        pv.n_arcs = 5;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = n_main;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = n_main;
    }
};

/// True when some bucket of the source still has the arc (arc 4 is 0 -> 2).
template <typename BG>
bool source_keeps_arc(const BG& bg, int arc) {
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        if (bg.bucket(bi).vertex == 0 &&
            std::ranges::contains(bg.bucket_arcs(bi, Direction::Forward), arc,
                                  &BucketArc::arc_id)) {
            return true;
        }
    }
    return false;
}

}  // namespace

TEST_CASE("A negative bucket cycle gets a finite lap bound that still eliminates (#121)") {
    // Any path over arc 4 costs more than 1000 minus what the cycle can
    // give back in the windows, so a finite bound eliminates the arc from
    // every source bucket, where NEG_INF eliminated it from none. Finer
    // steps let labels jump out of the cycle's SCCs, and in 2D the second
    // resource bounds the laps more tightly than the first.
    struct Case {
        int n_main;
        std::array<double, 5> d1;
        double best;
    };
    const Case cases[] = {
        // 1D: 45 laps of cost -2 fit time 10.
        {.n_main = 1, .d1 = {}, .best = -79.0},
        // 2D: a load of 0.5 per cycle arc fits 19 of them in 10.
        {.n_main = 2, .d1 = {0.0, 0.5, 0.5, 0.0, 0.0}, .best = -9.0},
    };
    for (const auto& c : cases) {
        const LapCycleInstance inst({1.0, 0.1, 0.1, 0.0, 1.0}, c.d1, c.n_main, 10.0);
        // Elimination and fixing must keep every path Enumerate finds below
        // theta, not only the best: a bound too high cuts the paths with
        // fewer laps first, and the tight theta leaves it no slack.
        auto run = [&]<typename Exec>(Exec, bool bidir, double step, double theta) {
            const typename BucketGraph<EmptyPack, Exec>::Options opts{
                .bucket_steps = {step, c.n_main == 2 ? step : 0.0},
                .theta = theta,
                .bidirectional = bidir};
            auto enumerate = [](BucketGraph<EmptyPack, Exec>& bg) {
                bg.set_stage(Stage::Enumerate);
                std::vector<std::vector<int>> v;
                for (const auto& p : bg.solve()) {
                    v.push_back(p.vertices);
                }
                CHECK(bg.enumeration_complete());
                std::ranges::sort(v);
                return v;
            };
            BucketGraph<EmptyPack, Exec> fresh(inst.pv, EmptyPack{}, opts);
            fresh.build();
            const auto all = enumerate(fresh);
            CHECK(!all.empty());

            BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{}, opts);
            bg.build();
            for (int k = 0; k < 3; ++k) {
                CAPTURE(k);
                auto paths = bg.solve();
                CHECK(bg.exact_complete());
                CHECK(best_reduced_cost(paths) == approx(c.best));
                bg.eliminate_arcs(theta);
                bg.fix_buckets(theta);
            }
            CHECK_FALSE(source_keeps_arc(bg, 4));
            CHECK(enumerate(bg) == all);
        };
        for (double step : {20.0, 1.0, 0.3}) {
            for (bool bidir : {false, true}) {
                for (double theta : {-1e-6, c.best + 2.5}) {
                    CAPTURE(c.n_main);
                    CAPTURE(step);
                    CAPTURE(bidir);
                    CAPTURE(theta);
                    run(SequentialExecutor{}, bidir, step, theta);
                    run(StdThreadExecutor{}, bidir, step, theta);
                }
            }
        }
    }
}

TEST_CASE("A negative bucket cycle no resource bounds keeps NEG_INF (#121)") {
    // Arc 1 -> 2 takes no time at cost -1, so time gives no lap bound for
    // the cycle and its SCC stays NEG_INF: mono elimination keeps arc 4
    // (only bidir's labels can rule it out). The cycle still laps 90 times
    // in the window, through 2 -> 1: best 10 - 1 - 2 * 90.
    const LapCycleInstance inst({1.0, 0.0, 0.1, 0.0, 1.0}, {}, 1, 10.05);
    auto run = [&]<typename Exec>(Exec, bool bidir, double step) {
        BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{},
                                        {.bucket_steps = {step, 0.0}, .bidirectional = bidir});
        bg.build();
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            auto paths = bg.solve();
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) == approx(-171.0));
            bg.eliminate_arcs(-1e-6);
            bg.fix_buckets(-1e-6);
        }
        if (!bidir) {
            CHECK(source_keeps_arc(bg, 4));
        }
    };
    for (double step : {20.0, 1.0}) {
        for (bool bidir : {false, true}) {
            CAPTURE(step);
            CAPTURE(bidir);
            run(SequentialExecutor{}, bidir, step);
            run(StdThreadExecutor{}, bidir, step);
        }
    }
}

TEST_CASE("A lone bucket with a negative self-loop is relaxed as a cycle (#244)") {
    // 0 -> 1 -> 2 with a self-loop 1 -> 1 costing -1 and taking 0.1 of
    // time 10, under every step tried, so each of 1's buckets is a lone SCC
    // with an edge to itself. One relaxation pass left 1's completion at 0
    // (the self-edge, first in the walk, saw INF), where 90 laps give -90:
    // Enumerate's completion prune lost every path, fixing fixed the
    // source's bucket and elimination cut 0 -> 1. The
    // best path laps 90 times after 0 -> 1: 10 - 90. Arc 3 (0 -> 2, 1000)
    // costs more than the laps can give back, so a finite lap bound still
    // eliminates it.
    int from[] = {0, 1, 1, 0};
    int to[] = {1, 1, 2, 2};
    double cost[] = {10.0, -1.0, 0.0, 1000.0};
    double time_d[] = {1.0, 0.1, 0.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    auto run = [&]<typename Exec>(Exec, bool bidir, double step, double theta) {
        using BG = BucketGraph<EmptyPack, Exec>;
        const typename BG::Options opts{
            .bucket_steps = {step, 0.0}, .theta = theta, .bidirectional = bidir};
        auto enumerate = [](BG& bg) {
            bg.set_stage(Stage::Enumerate);
            std::vector<std::vector<int>> v;
            for (const auto& p : bg.solve()) {
                v.push_back(p.vertices);
            }
            CHECK(bg.enumeration_complete());
            std::ranges::sort(v);
            return v;
        };
        BG fresh(pv, EmptyPack{}, opts);
        fresh.build();
        const auto all = enumerate(fresh);
        CHECK(!all.empty());

        BG bg(pv, EmptyPack{}, opts);
        bg.build();
        CHECK(bg.n_cyclic_sccs(Direction::Forward) == 0);
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            auto paths = bg.solve();
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) == approx(-80.0));
            bg.eliminate_arcs(theta);
            bg.fix_buckets(theta);
        }
        bool keeps_arc3 = false;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            if (bg.bucket(bi).vertex == 0 &&
                std::ranges::contains(bg.bucket_arcs(bi, Direction::Forward), 3,
                                      &BucketArc::arc_id)) {
                keeps_arc3 = true;
            }
        }
        CHECK_FALSE(keeps_arc3);
        CHECK(enumerate(bg) == all);
    };
    for (double step : {20.0, 1.0, 0.3}) {
        for (bool bidir : {false, true}) {
            for (double theta : {-1e-6, -77.5}) {
                CAPTURE(step);
                CAPTURE(bidir);
                CAPTURE(theta);
                run(SequentialExecutor{}, bidir, step, theta);
                run(StdThreadExecutor{}, bidir, step, theta);
            }
        }
    }
}

TEST_CASE("Dominance keeps a path that gains under EPS per lap (#247)") {
    // 0 -> 2, laps 2 -> 1 -> 2 costing -8e-10 each and taking 4e-3 of time
    // 10, then 2 -> 3 (sink). Each lap's label at 2 is within EPS of the one
    // before it, so EPS dominance cut every lap and the best path, 2250 laps
    // at 1e-6 - 2250 * 8e-10 = -8e-7, was never built: c_best at 2 and at
    // the sink stayed 1e-6, and fixing fixed the sink's bucket. The slack is
    // a few ulps of the compared costs (cost_slack), so the laps are kept
    // at every cost scale s, with the arcs out of the source lifted by an
    // offset (labels costing 1e3 still keep laps gaining 8e-10), and next to
    // a big-M arc, unused or into the source, which a tolerance taken from
    // the largest arc cost let bring the chaining back.
    struct Case {
        double s;
        double offset;
        int extra_from;  // arc 5, costing 1e6, or none when -1
        int extra_to;
    };
    int from[6] = {0, 1, 2, 2, 0, 0};
    int to[6] = {1, 2, 1, 3, 2, 0};
    const double base_cost[] = {1.0, -4e-10, -4e-10, 0.0, 1e-6};
    double cost[6];
    double time_d[] = {1.0, 2e-3, 2e-3, 0.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // Mono sums the time of 2250 laps a rounding past 10 and stops at 2249.
    auto run = [&]<typename Exec>(Exec, bool bidir, const Case& c) {
        const double theta = c.offset + (-5e-7 * c.s);
        const double best = c.offset + ((1e-6 - (2249 * 8e-10)) * c.s);
        // Summing 2249 laps onto a cost of the offset's size rounds each.
        const double slack =
            (1e-15 * c.s) + (2249 * 2 * std::numeric_limits<double>::epsilon() * c.offset);
        using BG = BucketGraph<EmptyPack, Exec>;
        const typename BG::Options opts{
            .bucket_steps = {20.0, 0.0}, .theta = theta, .bidirectional = bidir};
        BG bg(pv, EmptyPack{}, opts);
        bg.build();
        auto check_best = [&](const auto& paths) {
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) <= best + slack);
            CHECK(best_reduced_cost(paths) >= best - (8e-10 * c.s) - slack);
        };
        check_best(bg.solve());
        // c_best and the completion bounds (#245) hold the laps, so fixing
        // keeps every bucket, and a second solve finds the path again.
        bg.fix_buckets(theta);
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            CAPTURE(bg.bucket(bi).vertex);
            CHECK_FALSE(bg.is_bucket_fixed(bi));
        }
        check_best(bg.solve());
    };
    const Case cases[] = {
        {.s = 1e-3, .offset = 0.0, .extra_from = -1, .extra_to = -1},
        {.s = 1.0, .offset = 0.0, .extra_from = -1, .extra_to = -1},
        {.s = 1e3, .offset = 0.0, .extra_from = -1, .extra_to = -1},
        {.s = 1.0, .offset = 1e3, .extra_from = -1, .extra_to = -1},
        {.s = 1.0, .offset = 0.0, .extra_from = 0, .extra_to = 3},
        {.s = 1.0, .offset = 0.0, .extra_from = 2, .extra_to = 0},
    };
    for (const Case& c : cases) {
        CAPTURE(c.s);
        CAPTURE(c.offset);
        CAPTURE(c.extra_from);
        std::ranges::transform(base_cost, cost, [&](double x) { return x * c.s; });
        cost[0] += c.offset;
        cost[4] += c.offset;
        pv.n_arcs = c.extra_from < 0 ? 5 : 6;
        from[5] = c.extra_from;
        to[5] = c.extra_to;
        cost[5] = 1e6;
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            run(SequentialExecutor{}, bidir, c);
            run(StdThreadExecutor{}, bidir, c);
        }
    }
}

TEST_CASE("Dominance takes a label within a rounding of the victim's cost (#247)") {
    // 0 -> 1 -> 2 sums 0.1 + 0.2 = 0.30000000000000004 at time 0.8; 0 -> 2
    // costs 0.3 at time 1.0. The first is an ulp costlier and earlier: an
    // exact compare keeps both, the slack lets the first dominate, so one
    // path reaches the sink.
    int from[] = {0, 1, 0, 2};
    int to[] = {1, 2, 2, 3};
    double cost[] = {0.1, 0.2, 0.3, 0.0};
    double time_d[] = {0.4, 0.4, 1.0, 0.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};
    ProblemView pv;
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
    REQUIRE(0.1 + 0.2 > 0.3);

    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        BucketGraph<EmptyPack> bg(
            pv, EmptyPack{}, {.bucket_steps = {20.0, 0.0}, .theta = 1.0, .bidirectional = bidir});
        bg.build();
        const auto paths = bg.solve();
        CHECK(paths.size() == 1);
    }
}

TEST_CASE("A self-loop the ng pack refuses leaves the completion bounds alone (#246)") {
    // 0 -> 1 -> 2 at -10, a self-loop 1 -> 1 at -1, and a detour 0 -> 3 -> 1
    // at 1000. With 1 ∈ N(1) the ng pack refuses the loop, so it must not
    // lower 1's completion: at zero time it has no lap bound and gave 1
    // NEG_INF, which 3 inherited, so fixing kept 3's buckets and elimination
    // kept 3 -> 1 (arc 4). With 1 ∉ N(1) the loop is allowed and must still
    // count: at time 0.1 the best path laps 90 times after 0 -> 1, -100, and
    // the lap bound (#244) still cuts the detour.
    constexpr double kTheta = -1e-6;
    int from[] = {0, 1, 1, 0, 3};
    int to[] = {1, 1, 2, 3, 1};
    double cost[] = {-10.0, -1.0, 0.0, 500.0, 500.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0, 10.0};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    auto run = [&]<typename Ng, typename Exec>(std::type_identity<Ng>, Exec, bool refused,
                                               bool bidir, double step) {
        double time_d[] = {1.0, refused ? 0.0 : 0.1, 0.0, 1.0, 1.0};
        const double* arc_res[] = {time_d};
        ProblemView pv;
        pv.n_vertices = 4;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = 5;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;

        const std::vector<std::vector<int>> neighbors =
            refused ? std::vector<std::vector<int>>{{0}, {1}, {2}, {3}}
                    : std::vector<std::vector<int>>(4);
        const Ng ng(pv.n_vertices, pv.n_arcs, from, to, neighbors);
        CHECK(ng.refuses_self_loop(1) == refused);
        using Pack = ResourcePack<Ng>;
        using BG = BucketGraph<Pack, Exec>;
        const typename BG::Options opts{
            .bucket_steps = {step, 0.0}, .theta = kTheta, .bidirectional = bidir};
        auto enumerate = [](BG& bg) {
            bg.set_stage(Stage::Enumerate);
            std::vector<std::vector<int>> v;
            for (const auto& p : bg.solve()) {
                v.push_back(p.vertices);
            }
            CHECK(bg.enumeration_complete());
            std::ranges::sort(v);
            return v;
        };
        BG fresh(pv, Pack(ng), opts);
        fresh.build();
        const auto all = enumerate(fresh);
        CHECK(all.size() == (refused ? 1U : 91U));

        BG bg(pv, Pack(ng), opts);
        bg.build();
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            auto paths = bg.solve();
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) == approx(refused ? -10.0 : -100.0));
            bg.eliminate_arcs(kTheta);
            bg.fix_buckets(kTheta);
        }
        bool detour_cut = true;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            if (bg.bucket(bi).vertex == 3 && !bg.is_bucket_fixed(bi) &&
                std::ranges::contains(bg.bucket_arcs(bi, Direction::Forward), 4,
                                      &BucketArc::arc_id)) {
                detour_cut = false;
            }
        }
        CHECK(detour_cut);
        CHECK(enumerate(bg) == all);
    };
    for (double step : {20.0, 1.0, 0.3}) {
        for (bool refused : {true, false}) {
            for (bool bidir : {false, true}) {
                CAPTURE(step);
                CAPTURE(refused);
                CAPTURE(bidir);
                const std::type_identity<NgPathResource> ng_path;
                const std::type_identity<NgSetResource<1>> ng_set;
                run(ng_path, SequentialExecutor{}, refused, bidir, step);
                run(ng_path, StdThreadExecutor{}, refused, bidir, step);
                run(ng_set, SequentialExecutor{}, refused, bidir, step);
                run(ng_set, StdThreadExecutor{}, refused, bidir, step);
            }
        }
    }
}

TEST_CASE("A long negative ring stops Bellman-Ford early and keeps the lap bound (#129)") {
    // Source 0 -> ring 1 -> 2 -> ... -> kRing -> 1, exit 1 -> sink, and an
    // arc 0 -> 2 costing 1000 to eliminate. Every ring arc costs -1 and
    // takes 0.1 of time 10, so the ring's buckets form one SCC holding a
    // negative cycle, which the predecessor graph shows long before
    // |SCC| + 1 passes. The lap bound it then gets must still eliminate the
    // costly arc and keep every path below theta: 11 laps fit after 0 -> 1.
    constexpr int kRing = 8;
    constexpr int kSink = kRing + 1;
    std::vector<int> from{0, 0, 1};
    std::vector<int> to{1, 2, kSink};
    std::vector<double> cost{10.0, 1000.0, 0.0};
    std::vector<double> time{1.0, 1.0, 0.0};
    for (int v = 1; v <= kRing; ++v) {
        from.push_back(v);
        to.push_back(v == kRing ? 1 : v + 1);
        cost.push_back(-1.0);
        time.push_back(0.1);
    }
    const std::vector<double> lb(kSink + 1, 0.0);
    const std::vector<double> ub(kSink + 1, 10.0);
    const double* arc_res[] = {time.data()};
    const double* v_lb[] = {lb.data()};
    const double* v_ub[] = {ub.data()};
    ProblemView pv;
    pv.n_vertices = kSink + 1;
    pv.source = 0;
    pv.sink = kSink;
    pv.n_arcs = static_cast<int>(from.size());
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    auto run = [&]<typename Exec>(Exec, bool bidir, double step, double theta) {
        const typename BucketGraph<EmptyPack, Exec>::Options opts{
            .bucket_steps = {step, 0.0}, .theta = theta, .bidirectional = bidir};
        auto enumerate = [](BucketGraph<EmptyPack, Exec>& bg) {
            bg.set_stage(Stage::Enumerate);
            std::vector<std::vector<int>> v;
            for (const auto& p : bg.solve()) {
                v.push_back(p.vertices);
            }
            CHECK(bg.enumeration_complete());
            std::ranges::sort(v);
            return v;
        };
        BucketGraph<EmptyPack, Exec> fresh(pv, EmptyPack{}, opts);
        fresh.build();
        const auto all = enumerate(fresh);
        CHECK(!all.empty());

        BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{}, opts);
        bg.build();
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            auto paths = bg.solve();
            CHECK(bg.exact_complete());
            CHECK(best_reduced_cost(paths) == approx(10.0 - (kRing * 11.0)));
            bg.eliminate_arcs(theta);
            bg.fix_buckets(theta);
        }
        bool keeps_arc1 = false;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            keeps_arc1 =
                keeps_arc1 || (bg.bucket(bi).vertex == 0 &&
                               std::ranges::contains(bg.bucket_arcs(bi, Direction::Forward), 1,
                                                     &BucketArc::arc_id));
        }
        CHECK_FALSE(keeps_arc1);
        CHECK(enumerate(bg) == all);
    };
    for (double step : {20.0, 1.0}) {
        for (bool bidir : {false, true}) {
            for (double theta : {-1e-6, -69.0}) {
                CAPTURE(step);
                CAPTURE(bidir);
                CAPTURE(theta);
                run(SequentialExecutor{}, bidir, step, theta);
                run(StdThreadExecutor{}, bidir, step, theta);
            }
        }
    }
}

TEST_CASE("A negative bucket cycle gaining under EPS a lap still gets the lap bound (#245)") {
    // The #121 cycle with each cycle arc costing -4e-10, so a lap 2 1 2 gains
    // 8e-10, under EPS: relaxation counted only gains over EPS, saw no change
    // after a pass, and kept completion(2) at 0. But each arc takes 2e-3 of
    // time 10, so after arc 4 (0 -> 2, cost 1e-6) a path laps up to 2250
    // times, to 1e-6 - 1.8e-6 = -8e-7, and the ~375 paths of over 1875 laps
    // are below theta. Arc 0 -> 1 costs 1, so no other path is. That bound
    // made Enumerate's completion prune drop the label after arc 4, and
    // elimination cut arc 4. Fixing on the same instance, with an exact
    // solve's c_best, is the #247 test's.
    LapCycleInstance inst({1.0, 2e-3, 2e-3, 0.0, 1.0}, {}, 1, 10.0);
    constexpr double kGain = 4e-10;
    std::ranges::copy(std::array{1.0, -kGain, -kGain, 0.0, 1e-6}, inst.cost);
    constexpr double theta = -5e-7;
    auto run = [&]<typename Exec>(Exec, bool bidir, double step) {
        const typename BucketGraph<EmptyPack, Exec>::Options opts{
            .bucket_steps = {step, 0.0}, .theta = theta, .bidirectional = bidir};
        auto enumerate = [](BucketGraph<EmptyPack, Exec>& bg) {
            bg.set_stage(Stage::Enumerate);
            std::vector<std::vector<int>> v;
            double best = INF;
            for (const auto& p : bg.solve()) {
                v.push_back(p.vertices);
                best = std::min(best, p.reduced_cost);
            }
            CHECK(bg.enumeration_complete());
            // 2250 laps, or 2249 if rounding takes the last one past 10.
            CHECK(best == approx(1e-6 - (4500 * kGain)).epsilon(2e-3).scale(0.0));
            std::ranges::sort(v);
            return v;
        };
        BucketGraph<EmptyPack, Exec> fresh(inst.pv, EmptyPack{}, opts);
        fresh.build();
        // 1876 to 2250 laps, give or take one at either end.
        const auto n_paths = enumerate(fresh).size();
        CHECK(n_paths >= 373);
        CHECK(n_paths <= 376);

        // The source's prefix bound is 0, exact, so whether arc 4 goes is
        // the completion bound's call alone. Arc 0 (0 -> 1, cost 1) goes on
        // a finite bound, so it shows the SCC got the lap bound, not NEG_INF.
        BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{}, opts);
        bg.build();
        bg.solve();
        CHECK(bg.exact_complete());
        bg.eliminate_arcs(theta);
        CHECK(source_keeps_arc(bg, 4));
        CHECK_FALSE(source_keeps_arc(bg, 0));
    };
    for (double step : {20.0, 1.0}) {
        for (bool bidir : {false, true}) {
            CAPTURE(step);
            CAPTURE(bidir);
            run(SequentialExecutor{}, bidir, step);
            run(StdThreadExecutor{}, bidir, step);
        }
    }
}

TEST_CASE("A zero-cost bucket cycle that rounding closes is no negative cycle (#245)") {
    // Cycle 1 2 1 costs 7e-17 - 7e-17 = 0, and 2 exits at cost 1, so
    // completion(1) = fl(7e-17 + 1) = 1, then completion(2) gains one rounding
    // to fl(-7e-17 + 1) = 1 - 2^-53 over arc 2 -> 1. That closes the
    // predecessor graph's cycle 1 2 1. Taken for a negative cycle, it sent the
    // SCC to the lap bound, and since arc 2 -> 1 takes no time at a negative
    // cost, to NEG_INF, which every SCC before it inherits: elimination then
    // cut nothing. That gain is within the rounding tolerance, and the
    // cycle's arc costs sum to 0 besides, so the bounds stay finite and cut
    // arcs 0 and 4, on which no path is below theta.
    LapCycleInstance inst({1.0, 0.1, 0.0, 0.0, 1.0}, {}, 1, 10.0);
    std::ranges::copy(std::array{10.0, 7e-17, -7e-17, 1.0, 1000.0}, inst.cost);
    REQUIRE(-7e-17 + (7e-17 + 1.0) < 1.0);  // the rounding the test relies on
    auto run = [&]<typename Exec>(Exec, bool bidir, double step) {
        BucketGraph<EmptyPack, Exec> bg(inst.pv, EmptyPack{},
                                        {.bucket_steps = {step, 0.0}, .bidirectional = bidir});
        bg.build();
        CHECK(bg.solve().empty());
        CHECK(bg.exact_complete());
        bg.eliminate_arcs(-1e-6);
        CHECK_FALSE(source_keeps_arc(bg, 0));
        CHECK_FALSE(source_keeps_arc(bg, 4));
    };
    for (double step : {20.0, 1.0}) {
        for (bool bidir : {false, true}) {
            CAPTURE(step);
            CAPTURE(bidir);
            run(SequentialExecutor{}, bidir, step);
            run(StdThreadExecutor{}, bidir, step);
        }
    }
}

TEST_CASE("A zero-cost bucket cycle that rounding drifts down is no negative cycle (#245)") {
    // Ring 1 2 3 4 1 whose arc costs sum to exactly 0, yet each rounded lap
    // from the exit cost 1.5 drops the bound an ulp, for thousands of laps.
    // Counting any gain, every pass changed, the pass limit took the ring for
    // a negative cycle, and arc 4 -> 1, taking no time at a negative cost,
    // sent it to NEG_INF, which the source inherits: elimination cut nothing.
    // A gain within the rounding tolerance does not count, so the bounds stay
    // finite and cut arc 0, on which no path is below theta.
    constexpr std::array<double, 4> kRing{4.716802985213581e-17, 4.497607667378235e-17,
                                          9.294578725186844e-17, -1.850898937777866e-16};
    {
        double v = 1.5;  // the drift the test relies on
        const double v0 = v;
        for (double c : kRing) {
            v = c + v;
        }
        REQUIRE(v < v0);
    }
    int from[6] = {0, 1, 2, 3, 4, 4};
    int to[6] = {1, 2, 3, 4, 1, 5};
    double cost[6] = {1000.0, kRing[0], kRing[1], kRing[2], kRing[3], 1.5};
    double time[6] = {0.1, 0.1, 0.1, 0.1, 0.0, 0.1};
    std::array<double, 6> lb{};
    std::array<double, 6> ub{};
    ub.fill(10.0);
    const double* arc_res[1] = {time};
    const double* v_lb[1] = {lb.data()};
    const double* v_ub[1] = {ub.data()};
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
    auto run = [&]<typename Exec>(Exec, bool bidir, double step) {
        BucketGraph<EmptyPack, Exec> bg(pv, EmptyPack{},
                                        {.bucket_steps = {step, 0.0}, .bidirectional = bidir});
        bg.build();
        CHECK(bg.solve().empty());
        CHECK(bg.exact_complete());
        bg.eliminate_arcs(-1e-6);
        CHECK_FALSE(source_keeps_arc(bg, 0));
    };
    for (double step : {20.0, 1.0}) {
        for (bool bidir : {false, true}) {
            CAPTURE(step);
            CAPTURE(bidir);
            run(SequentialExecutor{}, bidir, step);
            run(StdThreadExecutor{}, bidir, step);
        }
    }
}

TEST_CASE(
    "exact_complete is false and label_cap_hit true after a label cap, and elimination waits "
    "(#115, #96)") {
    RandomTwInstance inst(104, 1);
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = [&](int cap) {
            return BucketGraph<EmptyPack>(
                inst.pv, EmptyPack{},
                {.bucket_steps = {2.0, 0.0}, .bidirectional = bidir, .max_scc_labels = cap});
        };
        auto bg = make(500000);
        bg.build();
        CHECK_FALSE(bg.exact_complete());  // nothing solved yet
        bg.solve();
        CHECK(bg.exact_complete());
        CHECK_FALSE(bg.label_cap_hit());

        auto capped = make(1);
        capped.build();
        capped.solve();
        CHECK_FALSE(capped.exact_complete());
        CHECK(capped.label_cap_hit());  // #96
        capped.eliminate_arcs(-1e9);
        CHECK(capped.eliminated_bucket_arcs() == 0);
        CHECK(capped.fix_buckets(-1e9) == 0);

        // A later uncapped solve is complete again; a heuristic one is not,
        // and elimination and fixing wait for an exact one.
        bg.set_stage(Stage::Heuristic1);
        bg.solve();
        CHECK_FALSE(bg.exact_complete());
        CHECK_FALSE(bg.label_cap_hit());
        bg.eliminate_arcs(-1e9);
        CHECK(bg.eliminated_bucket_arcs() == 0);
        CHECK(bg.fix_buckets(-1e9) == 0);
        bg.set_stage(Stage::Exact);
        bg.solve();
        CHECK(bg.exact_complete());

        // The cap cuts a heuristic solve too, and nothing is set before a solve (#96).
        capped.build();
        CHECK_FALSE(capped.label_cap_hit());
        capped.set_stage(Stage::Heuristic1);
        capped.solve();
        CHECK(capped.label_cap_hit());
        auto fresh = make(500000);
        fresh.build();
        CHECK_FALSE(fresh.label_cap_hit());

        // Enumeration's own caps clear enumeration_complete(), not the SCC flag.
        auto enum_capped = BucketGraph<EmptyPack>(inst.pv, EmptyPack{},
                                                  {.bucket_steps = {2.0, 0.0},
                                                   .theta = 1e9,
                                                   .bidirectional = bidir,
                                                   .stage = Stage::Enumerate,
                                                   .max_enum_labels = 1});
        enum_capped.build();
        enum_capped.solve();
        CHECK_FALSE(enum_capped.enumeration_complete());
        CHECK_FALSE(enum_capped.exact_complete());
        CHECK_FALSE(enum_capped.label_cap_hit());
    }

    Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                             {.bucket_steps = {2.0, 0.0}, .max_scc_labels = 1});
    solver.set_stage(Stage::Exact);
    solver.build();
    solver.solve();
    CHECK_FALSE(solver.exact_complete());
    CHECK(solver.label_cap_hit());

    Solver<EmptyPack> uncapped(inst.pv, EmptyPack{}, {.bucket_steps = {2.0, 0.0}});
    uncapped.set_stage(Stage::Exact);
    uncapped.build();
    uncapped.solve();
    CHECK(uncapped.exact_complete());
    CHECK_FALSE(uncapped.label_cap_hit());

    // enumerate() reports its own labelling, and a rebuild clears the flag.
    solver.enumerate(0.0);
    CHECK(solver.enumeration_complete());
    CHECK_FALSE(solver.label_cap_hit());
    solver.solve();
    CHECK(solver.label_cap_hit());
    solver.build();
    CHECK_FALSE(solver.label_cap_hit());

    // Parallel bidir: the two directions share the flag.
    ThreadPool pool(4);
    BucketGraph<EmptyPack, ThreadPoolExecutor> par(
        inst.pv, EmptyPack{},
        {.bucket_steps = {2.0, 0.0}, .bidirectional = true, .max_scc_labels = 1},
        ThreadPoolExecutor(pool));
    par.build();
    par.solve();
    CHECK(par.label_cap_hit());
    CHECK_FALSE(par.exact_complete());
    par.build();
    CHECK_FALSE(par.label_cap_hit());
}

// The release settings an on=off comparison runs: neither, release_dominated
// (#231), and release_dominated with release_parents (#240).
struct ReleaseArm {
    bool dominated;
    bool parents;
};
constexpr std::array<ReleaseArm, 3> kReleaseArms = {{{.dominated = false, .parents = false},
                                                     {.dominated = true, .parents = false},
                                                     {.dominated = true, .parents = true}}};

TEST_CASE("max_label_bytes stops a solve cleanly, and a cap never reached changes nothing (#230)") {
    RandomTwInstance inst(104, 1);
    auto run = [&]<typename Exec>(Exec exec, bool bidir, const ReleaseArm& arm, bool grow) {
        auto make = [&](std::size_t cap) {
            return BucketGraph<EmptyPack, Exec>(inst.pv, EmptyPack{},
                                                {.bucket_steps = {2.0, 0.0},
                                                 .max_paths = 0,
                                                 .bidirectional = bidir,
                                                 .max_label_bytes = cap,
                                                 .release_dominated = arm.dominated,
                                                 .release_parents = arm.parents,
                                                 .grow_label_blocks = grow},
                                                exec);
        };
        auto uncapped = make(0);
        uncapped.build();
        const auto want = uncapped.solve();
        REQUIRE(uncapped.exact_complete());
        CHECK_FALSE(uncapped.memory_cap_hit());

        // A cap no pool reaches: the same solve.
        auto roomy = make(std::size_t{1} << 40);
        roomy.build();
        const auto got = roomy.solve();
        CHECK(roomy.exact_complete());
        CHECK_FALSE(roomy.label_cap_hit());
        CHECK_FALSE(roomy.memory_cap_hit());
        // As sets: equal-cost paths may come back in either order.
        auto arcs_of = [](const auto& paths) {
            std::vector<std::vector<int>> all;
            all.reserve(paths.size());
            for (const auto& p : paths) {
                all.push_back(p.arcs);
            }
            std::ranges::sort(all);
            return all;
        };
        CHECK(arcs_of(got) == arcs_of(want));

        // Caps below what the solve's passes take cut it: in bidir the busier
        // direction makes at least half of them, more than its share of
        // either cap. Whatever paths come back are real ones.
        const std::size_t full = uncapped.label_pool_bytes();
        REQUIRE(full > 0);
        for (std::size_t cap : {std::size_t{1}, full / 4, full / 2}) {
            CAPTURE(cap);
            auto capped = make(cap);
            capped.build();
            const auto paths = capped.solve();
            CHECK(capped.memory_cap_hit());
            CHECK(capped.label_cap_hit());
            CHECK_FALSE(capped.exact_complete());
            check_cost_of_paths(capped, paths, false);
            if (cap == full / 2 && !want.empty()) {
                // Each direction keeps its share: the one labelled first
                // cannot starve the other, so a path still comes back.
                CHECK_FALSE(paths.empty());
            }
            capped.eliminate_arcs(-1e9);
            CHECK(capped.eliminated_bucket_arcs() == 0);
            CHECK(capped.fix_buckets(-1e9) == 0);
            capped.build();  // a rebuild forgets the solve
            CHECK_FALSE(capped.memory_cap_hit());
            CHECK_FALSE(capped.label_cap_hit());
        }
    };
    // Every release arm: release_dominated alone and with release_parents
    // (#242, #248: both on by default), and neither; with growing label
    // blocks (#250: on by default) and with blocks of 64.
    for (const ReleaseArm& arm : kReleaseArms) {
        for (bool bidir : {false, true}) {
            for (bool grow : {true, false}) {
                CAPTURE(arm.dominated);
                CAPTURE(arm.parents);
                CAPTURE(bidir);
                CAPTURE(grow);
                run(SequentialExecutor{}, bidir, arm, grow);
                ThreadPool pool(4);
                run(ThreadPoolExecutor(pool), bidir, arm, grow);
                run(StdThreadExecutor{}, bidir, arm, grow);
            }
        }
    }

    // Solver mirrors the flags, and build() clears them.
    Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                             {.bucket_steps = {2.0, 0.0}, .max_label_bytes = 1});
    solver.set_stage(Stage::Exact);
    solver.build();
    solver.solve();
    CHECK(solver.memory_cap_hit());
    CHECK(solver.label_cap_hit());
    CHECK_FALSE(solver.exact_complete());
    solver.build();
    CHECK_FALSE(solver.memory_cap_hit());
    CHECK_FALSE(solver.label_cap_hit());
}

TEST_CASE("A label cap reached only by inserts downstream leaves the solve exact (#115)") {
    // Star 0 -> {1..5} -> 6: the source's SCC is one bucket whose one label
    // inserts 5 labels at other vertices. That reaches a cap of 3, but the
    // SCC has nothing left to extend, so nothing was cut off.
    std::vector<int> from;
    std::vector<int> to;
    for (int v = 1; v <= 5; ++v) {
        from.push_back(0);
        to.push_back(v);
        from.push_back(v);
        to.push_back(6);
    }
    std::vector<double> cost(from.size(), -1.0);
    std::vector<double> time_d(from.size(), 1.0);
    std::vector<double> tw_lb(7, 0.0);
    std::vector<double> tw_ub(7, 10.0);
    const double* arc_res[] = {time_d.data()};
    const double* v_lb[] = {tw_lb.data()};
    const double* v_ub[] = {tw_ub.data()};

    ProblemView pv;
    pv.n_vertices = 7;
    pv.source = 0;
    pv.sink = 6;
    pv.n_arcs = static_cast<int>(from.size());
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.max_paths = 0, .max_scc_labels = 3});
    bg.build();
    auto paths = bg.solve();
    CHECK(best_reduced_cost(paths) == approx(-2.0));
    CHECK(bg.exact_complete());
    CHECK_FALSE(bg.label_cap_hit());  // #96: set only when the cap cut labelling
}

TEST_CASE(
    "Elimination and fixing at a gap above the solve's theta keep the paths below it (#116)") {
    // Pricing solves at theta = -1e-6 and eliminates or fixes at gap 5. The
    // parallel completion prune and the bw post-pass prune dropped labels
    // against the solve's theta, so bounds and partners missed paths between
    // it and the gap: 23 (bound-based), 31 (label-based with fixing) and 16
    // (fixing) of these 400 instances lost one in parallel bidir, 5
    // (label-based with fixing) in sequential. Enumerate at the gap
    // afterwards must still return every path below it.
    constexpr double kGap = 5.0;
    auto enumerate = [](auto& solver) {
        std::vector<std::vector<int>> v;
        for (const auto& p : solver.enumerate(kGap)) {
            v.push_back(p.vertices);
        }
        CHECK(solver.enumeration_complete());
        std::ranges::sort(v);
        return v;
    };
    auto run = [&]<typename Exec>(Exec exec, bool bidirectional, bool parallel_bidir) {
        for (int mode = 0; mode < 3; ++mode) {
            int64_t reduced = 0;
            for (int n_main = 1; n_main <= 2; ++n_main) {
                for (int seed = 0; seed < 200; ++seed) {
                    CAPTURE(bidirectional);
                    CAPTURE(parallel_bidir);
                    CAPTURE(mode);
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    RandomTwInstance inst(seed, n_main);
                    const typename Solver<EmptyPack, Exec>::Options opts{
                        .bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                        .bidirectional = bidirectional,
                        .parallel_bidir = parallel_bidir};
                    Solver<EmptyPack> fresh(
                        inst.pv, EmptyPack{},
                        {.bucket_steps = opts.bucket_steps, .bidirectional = false});
                    fresh.build();
                    const auto all = enumerate(fresh);

                    Solver<EmptyPack, Exec> solver(inst.pv, EmptyPack{}, opts, exec);
                    solver.set_stage(Stage::Exact);
                    solver.build();
                    for (int k = 0; k < 4; ++k) {
                        solver.solve();
                        if (mode == 0) {
                            solver.eliminate_arcs(kGap);
                        } else if (mode == 1) {
                            solver.eliminate_arcs_label_based(kGap);
                            reduced += solver.fix_buckets(kGap);
                        } else {
                            reduced += solver.fix_buckets(kGap);
                        }
                    }
                    reduced += solver.eliminated_bucket_arcs();
                    CHECK(enumerate(solver) == all);
                }
            }
            CHECK(reduced > 0);  // the gap still lets something go
        }
    };
    run(SequentialExecutor{}, true, false);
    run(StdThreadExecutor{}, true, true);
    // The executor flowty passes in, over a caller-owned pool (#135): no
    // other test instantiates Solver<Pack, ThreadPoolExecutor>.
    ThreadPool pool(4);
    run(ThreadPoolExecutor(pool), false, false);
    run(ThreadPoolExecutor(pool), true, true);
}

TEST_CASE("bounds_cover_gap: the theta a solve pruned against bounds the gap (#116)") {
    RandomTwInstance inst(42, 1);
    auto make = [&]<typename Exec>(Exec, bool parallel_bidir, double theta, bool prune) {
        return BucketGraph<EmptyPack, Exec>(inst.pv, EmptyPack{},
                                            {.bucket_steps = {2.0, 0.0},
                                             .theta = theta,
                                             .bidirectional = true,
                                             .parallel_bidir = parallel_bidir,
                                             .mid_frac = 0.0,  // a midpoint that moves
                                             .completion_prune = prune});
    };
    auto solve = [](auto& bg) {
        bg.build();
        CHECK_FALSE(bg.bounds_cover_gap(-1e9));  // nothing solved yet
        bg.solve();
        CHECK(bg.exact_complete());
    };

    // Without the completion prune only the bw partners are pruned against
    // theta, whatever the thread count.
    auto only_partners = [&](auto bg) {
        solve(bg);
        CHECK(bg.bounds_cover_gap(5.0));
        CHECK(bg.bounds_cover_gap(-1e-6, true));
        CHECK_FALSE(bg.bounds_cover_gap(5.0, true));
    };
    only_partners(make(SequentialExecutor{}, false, -1e-6, false));
    only_partners(make(StdThreadExecutor{}, true, -1e-6, false));

    // It prunes the labels behind c_best too, and elimination and fixing at a
    // gap above theta do nothing.
    auto par = make(StdThreadExecutor{}, true, -1e-6, true);
    solve(par);
    CHECK(par.bounds_cover_gap(-1e-6));
    CHECK_FALSE(par.bounds_cover_gap(5.0));
    CHECK_FALSE(par.bounds_cover_gap(5.0, true));
    par.eliminate_arcs(5.0);
    par.eliminate_arcs_label_based(5.0);
    CHECK(par.eliminated_bucket_arcs() == 0);
    CHECK(par.fix_buckets(5.0) == 0);

    // label_bounds labels at the gap and keeps pricing's midpoint.
    const double mid = par.midpoint();
    par.label_bounds(5.0);
    CHECK(par.midpoint() == mid);
    CHECK(par.bounds_cover_gap(5.0));
    CHECK(par.bounds_cover_gap(5.0, true));
    CHECK_FALSE(par.bounds_cover_gap(5.0 + 1e-3));

    auto at_gap = make(StdThreadExecutor{}, true, 5.0, true);
    solve(at_gap);
    CHECK(at_gap.bounds_cover_gap(5.0));
    CHECK(at_gap.bounds_cover_gap(5.0, true));
}

// ════════════════════════════════════════════════════════════════════
// Generalized R1C: denominators 2-8 (#86, #142)
// ════════════════════════════════════════════════════════════════════

namespace {

/// A DAG on `n` vertices (source 0, sink n-1), every arc taking one unit of
/// time, with rank-1 cuts given both as `R1Cut`s and as their definition
/// (d, numerators, the arcs that keep the sum), from which it prices paths
/// by enumeration. A subclass fills the arcs and cuts, then `finish_view`.
struct R1CBruteForce {
    int n = 0;
    std::vector<int> from, to;
    std::vector<double> cost, time_d;
    std::vector<double> tw_lb, tw_ub;
    const double* arc_res[1] = {};
    const double* v_lb[1] = {};
    const double* v_ub[1] = {};
    std::vector<R1Cut> cuts;
    std::vector<R1VertexCut> vertex_cuts;
    // Per cut: d and the numerator of each vertex (0 outside C).
    std::vector<int> den;
    std::vector<std::vector<int>> num;
    std::vector<std::vector<bool>> remembers;  // [cut][arc]
    ProblemView pv;

    R1CBruteForce() = default;
    R1CBruteForce(const R1CBruteForce&) = delete;
    R1CBruteForce& operator=(const R1CBruteForce&) = delete;

    /// Every arc takes 1, so a path's time is its arc count: an ub of n - 1
    /// puts the bidir midpoint mid-path, and joins carry bw cut state.
    void finish_view() {
        tw_lb.assign(static_cast<std::size_t>(n), 0.0);
        tw_ub.assign(static_cast<std::size_t>(n), n - 1.0);
        arc_res[0] = time_d.data();
        v_lb[0] = tw_lb.data();
        v_ub[0] = tw_ub.data();
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = n - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }

    /// Reduced cost of a path from the cut definition: per memory segment,
    /// ⌊Σ k_v / d⌋, priced at β = max(0, -σ).
    [[nodiscard]] double reduced_cost(const std::vector<int>& arcs) const {
        double rc = 0.0;
        for (int a : arcs) {
            rc += cost[static_cast<std::size_t>(a)];
        }
        for (std::size_t c = 0; c < cuts.size(); ++c) {
            int acc = 0;
            int coef = 0;
            for (int a : arcs) {
                if (!remembers[c][static_cast<std::size_t>(a)]) {
                    coef += acc / den[c];
                    acc = 0;
                }
                acc += num[c][static_cast<std::size_t>(to[static_cast<std::size_t>(a)])];
            }
            coef += acc / den[c];
            rc += std::max(0.0, -cuts[c].dual_value) * coef;
        }
        return rc;
    }

    /// Min reduced cost over every source-sink path, by enumeration.
    [[nodiscard]] double brute_force_min() const {
        double best = INF;
        std::vector<int> arcs;
        auto dfs = [&](auto&& self, int v) -> void {
            if (v == n - 1) {
                best = std::min(best, reduced_cost(arcs));
                return;
            }
            for (std::size_t a = 0; a < from.size(); ++a) {
                if (from[a] == v) {
                    arcs.push_back(static_cast<int>(a));
                    self(self, to[a]);
                    arcs.pop_back();
                }
            }
        };
        dfs(dfs, 0);
        return best;
    }

    /// Min cost over every source-sink path without the cuts.
    [[nodiscard]] double plain_min() const {
        double best = INF;
        auto dfs = [&](auto&& self, int v, double c) -> void {
            if (v == n - 1) {
                best = std::min(best, c);
                return;
            }
            for (std::size_t a = 0; a < from.size(); ++a) {
                if (from[a] == v) {
                    self(self, to[a], c + cost[a]);
                }
            }
        };
        dfs(dfs, 0, 0.0);
        return best;
    }
};

/// A random DAG on N vertices (source 0, sink N-1) with a mixed family of
/// rank-1 cuts — 1-, 2- and 3-bit — over random arc memories, or with
/// `vertex_memory` over random vertex memories, posed both as `R1VertexCut`s
/// and as `R1Cut`s on the arcs those memories induce (#144).
struct MixedR1CInstance : R1CBruteForce {
    static constexpr int N = 9;  // bidir midpoint 4

    explicit MixedR1CInstance(unsigned seed, bool vertex_memory = false) {
        n = N;
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (int i = 0; i < N - 1; ++i) {
            for (int j = i + 1; j < N; ++j) {
                if (j == i + 1 || unit(rng) < 0.45) {
                    from.push_back(i);
                    to.push_back(j);
                    cost.push_back(std::round(unit(rng) * 20.0) - 14.0);
                    time_d.push_back(1.0);
                }
            }
        }
        const int n_arcs = static_cast<int>(from.size());
        const int denominators[] = {2, 3, 4, 5, 7, 8, 2, 3};
        for (int d : denominators) {
            R1Cut cut;
            std::vector<int> k(N, 0);
            for (int v = 1; v < N - 1; ++v) {
                if (unit(rng) < 0.5) {
                    k[v] = 1 + static_cast<int>(rng() % static_cast<unsigned>(d - 1));
                    cut.base_set.push_back(v);
                    cut.multipliers.push_back(static_cast<double>(k[v]) / d);
                }
            }
            std::vector<bool> mem(static_cast<std::size_t>(n_arcs), false);
            if (vertex_memory) {
                // M' = memory ∪ C; an arc keeps the sum iff both ends are in M'.
                R1VertexCut vcut{.coefficients = {}, .denominator = d, .memory = {}};
                std::vector<bool> in_m(N, false);
                for (int v = 0; v < N; ++v) {
                    if (k[v] != 0) {
                        vcut.coefficients.emplace_back(v, k[v]);
                        in_m[v] = true;
                    } else if (unit(rng) < 0.5) {
                        vcut.memory.push_back(v);
                        in_m[v] = true;
                    }
                }
                for (int a = 0; a < n_arcs; ++a) {
                    const auto ua = static_cast<std::size_t>(a);
                    if (in_m[static_cast<std::size_t>(from[ua])] &&
                        in_m[static_cast<std::size_t>(to[ua])]) {
                        mem[ua] = true;
                        cut.memory_arcs.emplace_back(a, 0);
                    }
                }
                cut.dual_value = -std::round(unit(rng) * 12.0);
                vcut.dual = cut.dual_value;
                vertex_cuts.push_back(vcut);
            } else {
                for (int a = 0; a < n_arcs; ++a) {
                    if (unit(rng) < 0.75) {
                        mem[static_cast<std::size_t>(a)] = true;
                        cut.memory_arcs.emplace_back(a, 0);
                    }
                }
                cut.dual_value = -std::round(unit(rng) * 12.0);
            }
            cuts.push_back(cut);
            // The cut's own d: multipliers sharing a smaller one reduce to it,
            // which prices the same.
            den.push_back(d);
            num.push_back(k);
            remembers.push_back(mem);
        }
        finish_view();
    }
};

/// Labelling's best path prices as the enumeration's best, and every path it
/// returns prices as the cut definition says. Returns false, checking
/// nothing, when no path has a negative reduced cost. Counts in `long_paths`
/// the returned paths of 7 or more arcs. In bidir, a fw label stops past the
/// midpoint 4, at its fifth arc, and joins across its next arc with the bw
/// label there; from the seventh arc on, that bw label has visited an
/// interior vertex, so the join prices a nonzero bw cut state. With
/// `vertex_form`, prices `inst.vertex_cuts` instead of `inst.cuts`; with
/// `per_vertex`, sets `inst.cuts` through the `ProblemView` overload (the
/// per-vertex layout) instead of the global one. `best` gets the best path's
/// reduced cost.
template <std::size_t Words, bool vertex_form = false, bool per_vertex = false>
bool check_mixed_r1c(const MixedR1CInstance& inst, bool bidir, int& long_paths,
                     double* best_out = nullptr) {
    using Res = BasicR1CResource<Words>;
    using Pack = ResourcePack<Res>;
    Solver<Pack> solver(inst.pv, Pack{Res{}},
                        {.bucket_steps = {2.0, 0.0}, .bidirectional = bidir, .theta = 1e9});
    // With two words, 21 3-bit cuts at β = 0 fill bits 0-62 first, so on the
    // global layout the family's 1-bit cut takes bit 63 and the rest spill
    // into word 1.
    auto& r1c = solver.template resource<Res>();
    if constexpr (vertex_form) {
        std::vector<R1VertexCut> cuts;
        if constexpr (Words > 1) {
            cuts.assign(21, {.coefficients = {{1, 1}}, .denominator = 8, .memory = {}});
        }
        cuts.insert(cuts.end(), inst.vertex_cuts.begin(), inst.vertex_cuts.end());
        r1c.set_cuts(cuts, inst.pv);
    } else {
        std::vector<R1Cut> cuts;
        if constexpr (Words > 1) {
            for (int i = 0; i < 21; ++i) {
                cuts.push_back({.base_set = {1}, .multipliers = {1.0 / 8}, .memory_arcs = {}});
            }
        }
        cuts.insert(cuts.end(), inst.cuts.begin(), inst.cuts.end());
        if constexpr (per_vertex) {
            r1c.set_cuts(cuts, inst.pv);
        } else {
            r1c.set_cuts(cuts, inst.pv.n_vertices, inst.pv.n_arcs);
        }
    }
    if constexpr (Words > 1 && (vertex_form || per_vertex)) {
        // Per vertex: the 21 3-bit cuts fill bits 0-62 at vertex 1 alone.
        REQUIRE(r1c.field(20, 1).word == 0);
        REQUIRE(r1c.field(20, 1).shift == 60);
        REQUIRE(r1c.field(20, 2).word == -1);
    } else if constexpr (Words > 1) {
        REQUIRE(r1c.field(21).word == 0);
        REQUIRE(r1c.field(21).shift == 63);
        REQUIRE(r1c.field(r1c.n_active() - 1).word == 1);
    }
    solver.build();
    solver.set_stage(Stage::Exact);
    const auto paths = solver.solve();
    const double want = inst.brute_force_min();
    if (want >= 0.0) {
        return false;
    }
    REQUIRE(!paths.empty());
    double best = INF;
    for (const auto& p : paths) {
        CHECK(p.reduced_cost == approx(inst.reduced_cost(p.arcs)));
        best = std::min(best, p.reduced_cost);
        long_paths += p.arcs.size() >= 7 ? 1 : 0;
    }
    CHECK(best == approx(want));
    if (best_out != nullptr) {
        *best_out = best;
    }
    return true;
}

}  // namespace

TEST_CASE("R1C with denominators 2-8: labelling finds the brute-force best path") {
    int with_cut_cost = 0;
    int checked = 0;
    int long_mono = 0;
    int long_bidir = 0;
    int long_mono_pv = 0;  // per layout, so neither can lean on the other
    int long_bidir_pv = 0;
    for (unsigned seed = 1; seed <= 25; ++seed) {
        CAPTURE(seed);
        const MixedR1CInstance inst(seed);
        // Every width is in the family.
        R1CData data;
        data.set_cuts(inst.cuts, inst.pv.n_vertices, inst.pv.n_arcs);
        bool widths[4] = {};
        for (int c = 0; c < data.n_active(); ++c) {
            widths[data.field(c).width] = true;
        }
        CHECK((widths[1] && widths[2] && widths[3]));
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            int& long_paths = bidir ? long_bidir : long_mono;
            int& long_paths_pv = bidir ? long_bidir_pv : long_mono_pv;
            checked += check_mixed_r1c<1>(inst, bidir, long_paths) ? 1 : 0;
            checked += check_mixed_r1c<2>(inst, bidir, long_paths) ? 1 : 0;
            // Per-vertex layout: random arc memories leave arcs between two
            // vertices of a cut's M' that reset its sum.
            checked += check_mixed_r1c<1, false, true>(inst, bidir, long_paths_pv) ? 1 : 0;
            checked += check_mixed_r1c<2, false, true>(inst, bidir, long_paths_pv) ? 1 : 0;
        }
        // Count instances where the cuts change the best path's cost.
        if (inst.brute_force_min() > inst.plain_min() + 0.5) {
            ++with_cut_cost;
        }
    }
    CHECK(checked >= 160);      // most instances have a negative path
    CHECK(with_cut_cost >= 5);  // the cuts matter on a fair share of instances
    CHECK(long_bidir >= 5);     // bidir prices joins with a nonzero bw state
    CHECK(long_mono >= 5);
    CHECK(long_bidir_pv >= 5);
    CHECK(long_mono_pv >= 5);
}

TEST_CASE("R1C vertex memory: both cut forms price as the brute-force best path") {
    int checked = 0;
    int with_cut_cost = 0;
    int long_vertex = 0;  // per form, so neither can lean on the other
    int long_arc = 0;
    int long_vertex2 = 0;
    for (unsigned seed = 1; seed <= 25; ++seed) {
        CAPTURE(seed);
        const MixedR1CInstance inst(seed, true);
        REQUIRE(inst.vertex_cuts.size() == inst.cuts.size());
        for (bool bidir : {false, true}) {
            CAPTURE(bidir);
            double by_vertex = INF;
            double by_arc = INF;
            double by_vertex2 = INF;
            const bool any = check_mixed_r1c<1, true>(inst, bidir, long_vertex, &by_vertex);
            check_mixed_r1c<1, false>(inst, bidir, long_arc, &by_arc);
            check_mixed_r1c<2, true>(inst, bidir, long_vertex2, &by_vertex2);
            if (any) {
                ++checked;
                CHECK(by_vertex == approx(by_arc));
                CHECK(by_vertex2 == approx(by_arc));
            }
        }
        // Count instances where the cuts change the best path's cost.
        if (inst.brute_force_min() > inst.plain_min() + 0.5) {
            ++with_cut_cost;
        }
    }
    CHECK(checked >= 40);
    CHECK(with_cut_cost >= 5);
    CHECK(long_vertex >= 5);
    CHECK(long_arc >= 5);
    CHECK(long_vertex2 >= 5);
}

namespace {

/// A DAG on 14 vertices, arcs i → j for 1 ≤ j - i ≤ 3, with many local cuts
/// (#146): each over 2 or 3 consecutive interior vertices, its memory the
/// vertex on either side or not. Posed in both forms, the `R1Cut` one
/// remembering the arcs with both ends in M'. `tries` cuts are drawn, and
/// the ones `fit` finds no room for are dropped, so the kept ones fit per
/// vertex but need more than `64·Words` bits in all. A memory vertex is next
/// to a base-set one, and arc i → i + 1 is always there, so the arc form has
/// the same M', and a d no larger, and fits too.
struct LocalR1CInstance : R1CBruteForce {
    static constexpr int N = 14;
    int total_bits = 0;  // over the kept cuts

    LocalR1CInstance(unsigned seed, std::size_t words, int tries) {
        n = N;
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        for (int i = 0; i < N - 1; ++i) {
            for (int j = i + 1; j <= std::min(i + 3, N - 1); ++j) {
                if (j == i + 1 || unit(rng) < 0.7) {
                    from.push_back(i);
                    to.push_back(j);
                    cost.push_back(std::round(unit(rng) * 20.0) - 14.0);
                    time_d.push_back(1.0);
                }
            }
        }
        const int n_arcs = static_cast<int>(from.size());
        finish_view();
        const int denominators[] = {2, 3, 4, 5, 6, 7, 8};
        for (int t = 0; t < tries; ++t) {
            const int d = denominators[rng() % 7];
            const int len = 2 + static_cast<int>(rng() % 2);
            const int first = 1 + static_cast<int>(rng() % static_cast<unsigned>(N - 1 - len));
            std::vector<int> k(N, 0);
            std::vector<bool> in_m(N, false);
            R1Cut cut;
            R1VertexCut vcut{.coefficients = {}, .denominator = d, .memory = {}};
            for (int v = first; v < first + len; ++v) {
                k[static_cast<std::size_t>(v)] =
                    1 + static_cast<int>(rng() % static_cast<unsigned>(d - 1));
                vcut.coefficients.emplace_back(v, k[static_cast<std::size_t>(v)]);
                cut.base_set.push_back(v);
                cut.multipliers.push_back(static_cast<double>(k[static_cast<std::size_t>(v)]) / d);
                in_m[static_cast<std::size_t>(v)] = true;
            }
            for (int v : {first - 1, first + len}) {
                if (unit(rng) < 0.5) {
                    vcut.memory.push_back(v);
                    in_m[static_cast<std::size_t>(v)] = true;
                }
            }
            const double dual = -std::floor(unit(rng) * 3.0) / 2.0;  // β ∈ {0, 0.5, 1}
            std::vector<bool> mem(static_cast<std::size_t>(n_arcs), false);
            for (int a = 0; a < n_arcs; ++a) {
                const auto ua = static_cast<std::size_t>(a);
                if (in_m[static_cast<std::size_t>(from[ua])] &&
                    in_m[static_cast<std::size_t>(to[ua])]) {
                    mem[ua] = true;
                    cut.memory_arcs.emplace_back(a, 0);
                }
            }
            cut.dual_value = dual;
            vcut.dual = dual;
            cuts.push_back(cut);
            vertex_cuts.push_back(vcut);
            den.push_back(d);
            num.push_back(k);
            remembers.push_back(mem);
        }
        // Keep the cuts the per-vertex layout has room for (#147's fit).
        const R1CFit fit = words == 1 ? BasicR1CData<1>::fit(vertex_cuts, pv)
                                      : BasicR1CData<2>::fit(vertex_cuts, pv);
        std::size_t out = 0;
        for (std::size_t c = 0, u = 0; c < cuts.size(); ++c) {
            if (u < fit.unplaced.size() && std::cmp_equal(fit.unplaced[u], c)) {
                ++u;
                continue;
            }
            cuts[out] = cuts[c];
            vertex_cuts[out] = vertex_cuts[c];
            den[out] = den[c];
            num[out] = num[c];
            remembers[out] = remembers[c];
            constexpr int kWidth[] = {0, 0, 1, 2, 2, 3, 3, 3, 3};  // ⌈log2 d⌉, by hand
            total_bits += kWidth[den[c]];
            ++out;
        }
        cuts.resize(out);
        vertex_cuts.resize(out);
        den.resize(out);
        num.resize(out);
        remembers.resize(out);
    }
};

/// Labelling's best path on the per-vertex layout prices as the
/// enumeration's best, and every path it returns prices as the cut
/// definition says. Returns the best reduced cost (INF without paths).
template <std::size_t Words, bool vertex_form>
double check_local_r1c(const LocalR1CInstance& inst, bool bidir) {
    using Res = BasicR1CResource<Words>;
    using Pack = ResourcePack<Res>;
    Solver<Pack> solver(inst.pv, Pack{Res{}},
                        {.bucket_steps = {2.0, 0.0}, .bidirectional = bidir, .theta = 1e9});
    auto& r1c = solver.template resource<Res>();
    if constexpr (vertex_form) {
        r1c.set_cuts(inst.vertex_cuts, inst.pv);
    } else {
        r1c.set_cuts(inst.cuts, inst.pv);
    }
    REQUIRE(r1c.n_active() == static_cast<int>(inst.cuts.size()));
    solver.build();
    solver.set_stage(Stage::Exact);
    const auto paths = solver.solve();
    double best = INF;
    for (const auto& p : paths) {
        CHECK(p.reduced_cost == approx(inst.reduced_cost(p.arcs)));
        best = std::min(best, p.reduced_cost);
    }
    const double want = inst.brute_force_min();
    if (want < 0.0) {
        CHECK(best == approx(want));
    }
    return best;
}

/// The cuts that sit at different places at two vertices of their M', which
/// an arc between those vertices moves, and those at one place across it.
template <std::size_t Words>
std::pair<int, int> moved_kept_cuts(const LocalR1CInstance& inst) {
    BasicR1CData<Words> data;
    data.set_cuts(inst.vertex_cuts, inst.pv);
    int moved = 0;
    int kept = 0;
    for (int c = 0; c < data.n_active(); ++c) {
        std::set<std::pair<int, int>> places;
        for (int v = 0; v < inst.pv.n_vertices; ++v) {
            const auto f = data.field(c, v);
            if (f.word >= 0) {
                places.emplace(f.word, f.shift);
            }
        }
        moved += places.size() > 1 ? 1 : 0;
        kept += places.size() == 1 ? 1 : 0;
    }
    return {moved, kept};
}

}  // namespace

TEST_CASE("R1C per-vertex layout: more cuts than the words hold price as the brute force") {
    // 400 tries fill the vertices, so the gap-free packing lays most of them
    // out; 120 leave room, so the shared places do.
    int full_moved = 0;
    int light_moved = 0;
    int light_kept = 0;
    int full_kept = 0;
    int checked = 0;
    int with_cut_cost = 0;
    for (unsigned seed = 1; seed <= 8; ++seed) {
        CAPTURE(seed);
        for (std::size_t words : {1U, 2U}) {
            for (int tries : {400, 120}) {
                CAPTURE(words);
                CAPTURE(tries);
                const LocalR1CInstance inst(seed, words, tries);
                REQUIRE(inst.total_bits > static_cast<int>(64 * words));
                const auto [mv, kp] =
                    words == 1 ? moved_kept_cuts<1>(inst) : moved_kept_cuts<2>(inst);
                (tries == 400 ? full_moved : light_moved) += mv;
                (tries == 400 ? full_kept : light_kept) += kp;
                const double want = inst.brute_force_min();
                if (want < 0.0) {
                    ++checked;
                }
                if (want > inst.plain_min() + 0.25) {
                    ++with_cut_cost;
                }
                for (bool bidir : {false, true}) {
                    CAPTURE(bidir);
                    if (words == 1) {
                        check_local_r1c<1, true>(inst, bidir);
                        check_local_r1c<1, false>(inst, bidir);
                    } else {
                        check_local_r1c<2, true>(inst, bidir);
                        check_local_r1c<2, false>(inst, bidir);
                    }
                }
            }
        }
    }
    CAPTURE(full_moved);
    CAPTURE(light_moved);
    CAPTURE(light_kept);
    CAPTURE(full_kept);
    CHECK(checked >= 10);
    CHECK(with_cut_cost >= 4);
    CHECK(full_moved >= 20);  // arcs move fields, not only keep them in place
    // With room, the shared places keep cuts in one place across M' far more
    // often than the gap-free packing does (about 1.2 kept per move against
    // 0.04 on these seeds).
    CHECK(light_kept * full_moved > 10 * full_kept * light_moved);
}

// ════════════════════════════════════════════════════════════════════
// Acyclic bucket order (#221)
// ════════════════════════════════════════════════════════════════════

// The least time an arc off the source and sink takes in inst.
static double min_customer_time(const RandomTwInstance& inst) {
    double d = INF;
    for (int a = 0; a < inst.pv.n_arcs; ++a) {
        const int u = inst.from_v[a];
        const int v = inst.to_v[a];
        if (u != inst.pv.source && u != inst.pv.sink && v != inst.pv.source && v != inst.pv.sink) {
            d = std::min(d, inst.time_v[a]);
        }
    }
    return d;
}

TEST_CASE("acyclic_steps: no cyclic SCC, one pass each, same optimum (#221)") {
    using Pack = ResourcePack<NgPathResource>;
    int64_t default_cyclic = 0;
    int64_t default_after = 0;
    int compared = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 60; ++seed) {
                CAPTURE(bidir);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                  neighbors);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                std::vector<double> dual(n, 0.0);
                for (int v = 1; v < n - 1; ++v) {
                    dual[v] = U(rng) * 15;
                }
                std::vector<double> reduced(inst.cost_v);
                for (int a = 0; a < inst.pv.n_arcs; ++a) {
                    reduced[a] -= dual[inst.to_v[a]];
                }
                const double step1 = n_main == 2 ? 1.0 : 0.0;
                auto solve = [&](bool acyclic) {
                    BucketGraph<Pack, Exec> bg(inst.pv, Pack(ng),
                                               {.bucket_steps = {acyclic ? 0.0 : 2.0, step1},
                                                .theta = 1e9,
                                                .bidirectional = bidir,
                                                .acyclic_steps = acyclic},
                                               exec);
                    bg.build();
                    bg.update_arc_costs(reduced.data());
                    auto paths = bg.solve();
                    CHECK(bg.exact_complete());
                    for (auto dir : {Direction::Forward, Direction::Backward}) {
                        CAPTURE(static_cast<int>(dir));
                        if (acyclic) {
                            CHECK(bg.n_cyclic_sccs(dir) == 0);
                            CHECK(bg.dominated_after_extension(dir) == 0);
                        } else {
                            default_cyclic += bg.n_cyclic_sccs(dir);
                            default_after += bg.dominated_after_extension(dir);
                        }
                    }
                    if (acyclic) {
                        const double d = min_customer_time(inst);
                        CHECK(bg.bucket_steps()[0] < d);
                        CHECK(bg.bucket_steps()[0] == approx(d).epsilon(1e-8));
                        // Every SCC is one bucket and takes one pass.
                        CHECK(bg.scc_passes(Direction::Forward) == bg.n_buckets());
                        CHECK(bg.scc_passes(Direction::Backward) == (bidir ? bg.n_buckets() : 0));
                    }
                    return best_reduced_cost(paths);
                };
                const double ref = solve(false);
                const double got = solve(true);
                CHECK(got == approx(ref).epsilon(1e-9));
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);  // parallel bidir
    CHECK(compared == 360);
    // The default grid is cyclic here, so the check above means something.
    CHECK(default_cyclic > 0);
    CHECK(default_after > 0);
}

TEST_CASE("acyclic_steps: the Solver passes it on, and A+ keeps the grid acyclic (#221)") {
    RandomTwInstance inst(7, 1);
    Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.acyclic_steps = true});
    solver.set_stage(Stage::Exact);
    solver.build();
    solver.solve();
    CHECK(solver.n_cyclic_sccs(Direction::Forward) == 0);
    CHECK(solver.dominated_after_extension(Direction::Forward) == 0);
    CHECK(solver.scc_passes(Direction::Forward) > 0);

    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, {.acyclic_steps = true});
    bg.build();
    const double step = bg.bucket_steps()[0];
    CHECK(step < min_customer_time(inst));
    bg.double_xi();  // halves an explicit step: still under d
    bg.build();
    CHECK(bg.bucket_steps()[0] == approx(step / 2));
    bg.solve();
    CHECK(bg.n_cyclic_sccs(Direction::Forward) == 0);
    CHECK(bg.dominated_after_extension(Direction::Forward) == 0);
}

TEST_CASE("acyclic_steps: refusals and the arc-free case (#221)") {
    RandomTwInstance inst(3, 1);
    using Opts = BucketGraph<EmptyPack>::Options;
    CHECK_THROWS_AS(BucketGraph<EmptyPack>(inst.pv, EmptyPack{},
                                           Opts{.bucket_steps = {2.0, 0.0}, .acyclic_steps = true}),
                    std::invalid_argument);

    // A customer arc that takes no time can lie on a zero-length cycle.
    for (int a = 0; a < inst.pv.n_arcs; ++a) {
        if (inst.from_v[a] != 0 && inst.to_v[a] != inst.pv.n_vertices - 1) {
            inst.time_v[a] = 0.0;
            break;
        }
    }
    CHECK_THROWS_AS(BucketGraph<EmptyPack>(inst.pv, EmptyPack{}, Opts{.acyclic_steps = true}),
                    std::invalid_argument);
    CHECK_NOTHROW(BucketGraph<EmptyPack>(inst.pv, EmptyPack{}, Opts{}));

    // Only source and sink arcs: no cycle can form, so the ξ rule stays.
    int from[] = {0, 1};
    int to[] = {1, 2};
    double cost[] = {1.0, 1.0};
    double time_d[] = {0.0, 0.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};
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
    BucketGraph<EmptyPack> line(pv, EmptyPack{}, Opts{.theta = 1e9, .acyclic_steps = true});
    CHECK_FALSE(line.acyclic_step().has_value());
    line.build();
    auto paths = line.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == approx(2.0));

    // Symmetric mode returns to the depot: refused.
    pv.sink = 0;
    CHECK_THROWS_AS(
        BucketGraph<EmptyPack>(pv, EmptyPack{}, Opts{.symmetric = true, .acyclic_steps = true}),
        std::invalid_argument);
}

// ════════════════════════════════════════════════════════════════════
// Eager node-wide dominance (#222)
// ════════════════════════════════════════════════════════════════════

TEST_CASE("eager_dominance: same optimum, fewer labels kept (#222)") {
    using Pack = ResourcePack<NgPathResource>;
    int64_t kept_off = 0;
    int64_t kept_eager = 0;
    int compared = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 60; ++seed) {
                CAPTURE(bidir);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                  neighbors);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                std::vector<double> dual(n, 0.0);
                for (int v = 1; v < n - 1; ++v) {
                    dual[v] = U(rng) * 15;
                }
                std::vector<double> reduced(inst.cost_v);
                for (int a = 0; a < inst.pv.n_arcs; ++a) {
                    reduced[a] -= dual[inst.to_v[a]];
                }
                // Small steps, so a vertex has many buckets to compare across.
                const std::array<double, 2> steps = {1.0, n_main == 2 ? 1.0 : 0.0};
                auto solve = [&](bool eager, Stage stage, int64_t& kept, int64_t& created) {
                    BucketGraph<Pack, Exec> bg(inst.pv, Pack(ng),
                                               {.bucket_steps = steps,
                                                .theta = 1e9,
                                                .bidirectional = bidir,
                                                .stage = stage,
                                                .eager_dominance = eager},
                                               exec);
                    bg.build();
                    bg.update_arc_costs(reduced.data());
                    auto paths = bg.solve();
                    if (stage == Stage::Exact) {
                        CHECK(bg.exact_complete());
                    }
                    kept += bg.non_dominated_labels();
                    created += bg.labels_created();
                    return best_reduced_cost(paths);
                };
                int64_t ignored = 0;
                const double ref = solve(false, Stage::Exact, kept_off, ignored);
                const double got = solve(true, Stage::Exact, kept_eager, ignored);
                CHECK(got == approx(ref).epsilon(1e-9));
                // Heuristic1 keeps its lazy check and ignores the option: a
                // label that check finds dominated is not extended, so
                // skipping it there would create more labels.
                int64_t h1_off = 0;
                int64_t h1_eager = 0;
                const double h1_ref = solve(false, Stage::Heuristic1, ignored, h1_off);
                CHECK(solve(true, Stage::Heuristic1, ignored, h1_eager) == h1_ref);
                CHECK(h1_off > 0);
                CHECK(h1_eager == h1_off);
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);  // parallel bidir
    CHECK(compared == 360);
    // A label another bucket dominates is refused at insertion, not taken
    // out before its extension, so fewer are inserted.
    CAPTURE(kept_off);
    CAPTURE(kept_eager);
    CHECK(kept_eager < kept_off);
}

// The join's forward labels are checked against their vertex's other buckets
// first (#321). It drops joins and nothing else: the same labelling, and the
// paths returned are among those without it, the best one's cost included.
TEST_CASE("join_dominance: same labelling and optimum, dominated joins left out (#321)") {
    using Pack = ResourcePack<NgPathResource>;
    int compared = 0;
    int64_t fewer_paths = 0;
    // Labels kept out of the join: [bidir or symmetric][n_main - 1].
    std::array<std::array<int64_t, 2>, 2> marked{};
    auto run = [&]<typename Exec>(Exec exec, bool bidir, bool symmetric) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 40; ++seed) {
                CAPTURE(bidir);
                CAPTURE(symmetric);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<int> to_v = inst.to_v;
                ProblemView pv = inst.pv;
                if (symmetric) {
                    // One depot, one time window and symmetric loads, as in
                    // the release_dominated test below.
                    std::ranges::fill(inst.lb0, 0.0);
                    std::ranges::fill(inst.ub0, 60.0);
                    std::vector<double> dem(n, 0.0);
                    for (int a = 0; a < pv.n_arcs; ++a) {
                        dem[to_v[a]] = inst.load_v[a];
                    }
                    for (int a = 0; a < pv.n_arcs; ++a) {
                        inst.load_v[a] = (dem[inst.from_v[a]] + dem[to_v[a]]) / 2;
                    }
                    std::ranges::replace(to_v, n - 1, 0);
                    pv.sink = 0;
                    pv.arc_to = to_v.data();
                }
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                const NgPathResource ng(n, pv.n_arcs, inst.from_v.data(), to_v.data(), neighbors);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                std::vector<double> dual(n, 0.0);
                for (int v = 1; v < n - 1; ++v) {
                    dual[v] = U(rng) * 15;
                }
                std::vector<double> reduced(inst.cost_v);
                for (int a = 0; a < pv.n_arcs; ++a) {
                    reduced[a] -=
                        symmetric ? (dual[inst.from_v[a]] + dual[to_v[a]]) / 2 : dual[to_v[a]];
                }
                const std::array<double, 2> steps = {1.0, n_main == 2 ? 1.0 : 0.0};
                struct Run {
                    std::vector<std::vector<int>> arcs;  // sorted
                    double best = INF;
                    int64_t created = 0;
                    int64_t kept = 0;
                    int64_t checks = 0;
                    int64_t marked = 0;
                };
                auto solve = [&](bool join_dominance, Stage stage, bool eager) {
                    BucketGraph<Pack, Exec> bg(pv, Pack(ng),
                                               {.bucket_steps = steps,
                                                .theta = 1e9,
                                                .bidirectional = bidir,
                                                .symmetric = symmetric,
                                                .stage = stage,
                                                .eager_dominance = eager,
                                                .join_dominance = join_dominance,
                                                .cross_join = false},  // refused with it
                                               exec);
                    bg.build();
                    bg.update_arc_costs(reduced.data());
                    const auto paths = bg.solve();
                    check_cost_of_paths(bg, paths, false);
                    Run out;
                    out.best = best_reduced_cost(paths);
                    out.created = bg.labels_created();
                    out.kept = bg.non_dominated_labels();
                    out.checks = bg.dominance_checks();
                    out.marked = bg.join_dominated_labels();
                    for (const auto& p : paths) {
                        out.arcs.push_back(p.arcs);
                    }
                    std::ranges::sort(out.arcs);
                    return out;
                };
                const Run off = solve(false, Stage::Exact, false);
                const Run on = solve(true, Stage::Exact, false);
                CHECK(on.best == approx(off.best).epsilon(1e-9));
                CHECK(on.created == off.created);
                CHECK(on.kept == off.kept);
                CHECK(on.checks == off.checks);
                CHECK(std::ranges::includes(off.arcs, on.arcs));
                CHECK(off.marked == 0);
                fewer_paths += static_cast<int64_t>(off.arcs.size() - on.arcs.size());
                if (bidir) {
                    marked[symmetric ? 1 : 0][n_main - 1] += on.marked;
                } else {
                    CHECK(on.marked == 0);
                }

                // No effect elsewhere: the same paths, and none marked.
                auto unchanged = [&](Stage stage, bool eager) {
                    CAPTURE(static_cast<int>(stage));
                    CAPTURE(eager);
                    const Run ref = solve(false, stage, eager);
                    const Run got = solve(true, stage, eager);
                    CHECK(got.marked == 0);
                    CHECK(got.arcs == ref.arcs);
                    CHECK(got.created == ref.created);
                };
                unchanged(Stage::Exact, true);
                unchanged(Stage::Heuristic1, false);
                unchanged(Stage::Heuristic2, false);
                if (n == 6) {
                    unchanged(Stage::Enumerate, false);
                }
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false, false);
    run(SequentialExecutor{}, true, false);
    run(StdThreadExecutor{}, true, false);  // parallel bidir
    run(SequentialExecutor{}, true, true);
    CHECK(compared == 320);
    for (const auto& mode : marked) {
        for (const int64_t m : mode) {
            CHECK(m > 0);
        }
    }
    CHECK(fewer_paths > 0);
    CHECK_FALSE(BucketGraph<Pack>::Options{}.join_dominance);
    CHECK_FALSE(Solver<Pack>::Options{}.join_dominance);
}

namespace {

/// RandomTwInstance priced for the completion prune's tests: random duals, ng
/// sets of three, and for symmetric mode one window and mirrored loads, as in
/// the join_dominance test above.
struct PruneInstance {
    RandomTwInstance inst;
    std::vector<int> to_v;
    ProblemView pv;
    std::vector<std::vector<int>> neighbors;
    std::vector<double> reduced;
    std::array<double, 2> steps;

    PruneInstance(int seed, int n_main, bool symmetric)
        : inst(seed, n_main),
          to_v(inst.to_v),
          pv(inst.pv),
          neighbors(inst.pv.n_vertices),
          reduced(inst.cost_v),
          steps{1.0, n_main == 2 ? 1.0 : 0.0} {
        const int n = pv.n_vertices;
        if (symmetric) {
            std::ranges::fill(inst.lb0, 0.0);
            std::ranges::fill(inst.ub0, 60.0);
            std::vector<double> dem(n, 0.0);
            for (int a = 0; a < pv.n_arcs; ++a) {
                dem[to_v[a]] = inst.load_v[a];
            }
            for (int a = 0; a < pv.n_arcs; ++a) {
                inst.load_v[a] = (dem[inst.from_v[a]] + dem[to_v[a]]) / 2;
            }
            std::ranges::replace(to_v, n - 1, 0);
            pv.sink = 0;
            pv.arc_to = to_v.data();
        }
        for (int v = 0; v < n; ++v) {
            neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
        }
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        std::vector<double> dual(n, 0.0);
        for (int v = 1; v < n - 1; ++v) {
            dual[v] = U(rng) * 15;
        }
        for (int a = 0; a < pv.n_arcs; ++a) {
            reduced[a] -= symmetric ? (dual[inst.from_v[a]] + dual[to_v[a]]) / 2 : dual[to_v[a]];
        }
    }

    [[nodiscard]] ResourcePack<NgPathResource> pack() const {
        return ResourcePack<NgPathResource>(
            NgPathResource(pv.n_vertices, pv.n_arcs, inst.from_v.data(), to_v.data(), neighbors));
    }
};

}  // namespace

// Solves prune by cost + completion bound with it (#318), on by default at any
// thread count (#371): the same paths below theta with fewer labels, c_best
// covering theta and no more. Without early_completion_prune, which would leave
// it little to drop.
TEST_CASE("completion_prune: same paths below theta from fewer labels (#318)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    // How many fewer labels it creates: mono, bidir, symmetric, parallel bidir,
    // and bidir with balance_midpoint, on one thread and on two.
    std::array<int64_t, 6> saved{};
    std::array<int64_t, 6> saved_heuristic{};
    // Balanced solves the prune dropped labels of but left the midpoint of.
    int same_mid = 0;
    auto run = [&]<typename Exec>(Exec exec, int mode, bool parallel, bool balance = false) {
        const bool bidir = mode > 0;
        const bool symmetric = mode == 2;
        int arm = parallel ? 3 : mode;
        if (balance) {
            arm = parallel ? 5 : 4;
        }
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 10; ++seed) {
                CAPTURE(mode);
                CAPTURE(parallel);
                CAPTURE(balance);
                CAPTURE(n_main);
                CAPTURE(seed);
                const PruneInstance in(seed, n_main, symmetric);
                struct Run {
                    std::vector<std::vector<int>> arcs;  // sorted
                    double best = INF;
                    double best_after = INF;  // after elimination and fixing
                    double mid = INF;         // the midpoint labelled with
                    int64_t created = 0;
                };
                auto solve = [&](bool prune, double theta, Stage stage) {
                    BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                               {.bucket_steps = in.steps,
                                                .theta = theta,
                                                .bidirectional = bidir,
                                                .symmetric = symmetric,
                                                .stage = stage,
                                                .balance_midpoint = balance,
                                                .completion_prune = prune,
                                                .early_completion_prune = false},
                                               exec);
                    bg.build();
                    bg.update_arc_costs(in.reduced.data());
                    const auto paths = bg.solve();
                    check_cost_of_paths(bg, paths, false);
                    Run out;
                    out.best = best_reduced_cost(paths);
                    out.mid = bg.labelled_midpoint();
                    out.created = bg.labels_created();
                    for (const auto& p : paths) {
                        out.arcs.push_back(p.arcs);
                    }
                    std::ranges::sort(out.arcs);
                    if (stage == Stage::Exact) {
                        CHECK(bg.exact_complete());
                        CHECK(bg.bounds_cover_gap(theta));
                        // Its c_best says nothing of paths over theta.
                        CHECK(bg.bounds_cover_gap(theta + 1.0) == !prune);
                        if (bidir && !symmetric && seed % 2 == 1) {
                            bg.eliminate_arcs_label_based(theta);
                        } else {
                            bg.eliminate_arcs(theta);
                        }
                        bg.fix_buckets(theta);
                        out.best_after = best_reduced_cost(bg.solve());
                    }
                    return out;
                };
                const Run all = solve(false, 1e9, Stage::Exact);
                if (!(all.best < INF)) {
                    continue;
                }
                ++found;
                for (const double theta : {all.best + 0.5, all.best + 5.0, 1e9}) {
                    CAPTURE(theta);
                    const Run off = solve(false, theta, Stage::Exact);
                    const Run on = solve(true, theta, Stage::Exact);
                    CHECK(on.best == approx(all.best).epsilon(1e-9));
                    CHECK(on.best_after == approx(all.best).epsilon(1e-9));
                    // A balanced midpoint goes by the labels made, so the prune
                    // may move it, and with it which paths beside the best one
                    // dominance leaves.
                    CHECK((balance || on.mid == off.mid));
                    if (on.mid == off.mid) {
                        CHECK(on.arcs == off.arcs);
                        same_mid += static_cast<int>(balance && on.created < off.created);
                    }
                    // Fewer labels in all, not in each solve: a bucket whose
                    // bound is INF is never pruned, so a pruned label's
                    // victim there lives on.
                    saved[arm] += off.created - on.created;
                }
                // The heuristic stages prune too (#371). No worse path on these
                // instances, which heuristic dominance does not promise.
                for (const Stage stage : {Stage::Heuristic1, Stage::Heuristic2}) {
                    CAPTURE(static_cast<int>(stage));
                    const Run off = solve(false, all.best + 0.5, stage);
                    const Run on = solve(true, all.best + 0.5, stage);
                    CHECK(on.best <= off.best + 1e-9);
                    saved_heuristic[arm] += off.created - on.created;
                }
            }
        }
    };
    run(SequentialExecutor{}, 0, false);
    run(SequentialExecutor{}, 1, false);
    run(StdThreadExecutor{}, 1, true);
    run(SequentialExecutor{}, 2, false);
    run(SequentialExecutor{}, 1, false, true);
    run(StdThreadExecutor{}, 1, true, true);
    CHECK(found > 80);
    CHECK(same_mid > 0);
    for (const auto& per_arm : {saved, saved_heuristic}) {
        for (const int64_t s : per_arm) {
            CHECK(s > 0);
        }
    }
    CHECK(BucketGraph<Pack>::Options{}.completion_prune);
    CHECK(Solver<Pack>::Options{}.completion_prune);
}

// early_completion_prune skips only extensions whose label completion_prune
// drops at once, or whose label is a dead end, in a bucket of bound INF, which
// that leaves (#374). A dead end dominates only dead ends, so an exact solve
// keeps the same labels in all other buckets and returns the same paths, over
// whole arcs and after elimination, with its jump arcs, from fewer labels built.
TEST_CASE("early_completion_prune: the same paths from fewer labels built (#374)") {
    using Pack = ResourcePack<NgPathResource>;
    struct Kept {
        std::vector<std::vector<int>> arcs;  // of the paths, in their order
        std::vector<double> costs;
        std::vector<double> least;  // label cost by bucket of finite bound, fw then bw
        double mid = INF;
    };
    struct Run {
        Kept first;
        Kept after;  // elimination
        std::array<int64_t, 2> created{};
        int64_t jumps = 0;
    };
    int found = 0;
    // Solves compared though labels were saved, where the midpoint may move:
    // with balance_midpoint, and after elimination with mid_frac 0.
    std::array<int, 2> same_mid{};
    // Labels not built, by arm (mono, bidir, symmetric, parallel bidir, and
    // bidir with balance_midpoint and with mid_frac 0, each on one thread and
    // on two), before and after elimination, and the jump arcs of each arm.
    std::array<std::array<int64_t, 2>, 8> saved{};
    std::array<int64_t, 8> jumps{};
    auto run = [&]<typename Exec>(Exec exec, int arm) {
        const int mode = arm < 3 ? arm : 1;
        for (int seed = 0; seed < 20; ++seed) {
            CAPTURE(arm);
            CAPTURE(seed);
            const PruneInstance in(seed, 1 + seed % 2, mode == 2);
            auto solve = [&](bool early, double theta, Stage stage) {
                BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                           {.bucket_steps = in.steps,
                                            .theta = theta,
                                            .bidirectional = mode > 0,
                                            .symmetric = mode == 2,
                                            .stage = stage,
                                            .mid_frac = arm > 5 ? 0.0 : 0.5,
                                            .balance_midpoint = arm == 4 || arm == 5,
                                            .early_completion_prune = early},
                                           exec);
                bg.build();
                bg.update_arc_costs(in.reduced.data());
                auto kept = [&] {
                    Kept k;
                    const auto paths = bg.solve();
                    check_cost_of_paths(bg, paths, false);
                    for (const auto& p : paths) {
                        k.arcs.push_back(p.arcs);
                        k.costs.push_back(p.reduced_cost);
                    }
                    k.mid = bg.labelled_midpoint();
                    // In symmetric mode bw_c_best is c_best mirrored.
                    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                        if (bg.completion_bounds(Direction::Forward)[bi] < INF) {
                            k.least.push_back(bg.c_best(bi));
                        }
                        if (mode == 1 && bg.completion_bounds(Direction::Backward)[bi] < INF) {
                            k.least.push_back(bg.bw_c_best(bi));
                        }
                    }
                    return k;
                };
                Run out;
                out.first = kept();
                out.created[0] = bg.labels_created();
                if (stage == Stage::Exact) {
                    if (mode == 1 && seed % 4 > 1) {
                        bg.eliminate_arcs_label_based(theta);
                    } else {
                        bg.eliminate_arcs(theta);
                    }
                    out.jumps = bg.n_jump_arcs();
                    out.after = kept();
                    out.created[1] = bg.labels_created();
                }
                return out;
            };
            const auto all = solve(false, 1e9, Stage::Exact).first.costs;
            if (all.empty()) {
                continue;
            }
            const double best = std::ranges::min(all);
            ++found;
            for (const double over : {0.5, 5.0, 20.0}) {
                for (const Stage stage : {Stage::Heuristic1, Stage::Heuristic2, Stage::Exact}) {
                    CAPTURE(over);
                    CAPTURE(static_cast<int>(stage));
                    const Run off = solve(false, best + over, stage);
                    const Run on = solve(true, best + over, stage);
                    for (const int k : {0, 1}) {
                        CAPTURE(k);
                        const Kept& x = k == 0 ? on.first : on.after;
                        const Kept& y = k == 0 ? off.first : off.after;
                        // A dead end more is a label and dominance checks more,
                        // by which a balanced midpoint goes, and with mid_frac 0
                        // the next solve's.
                        const bool balanced = arm == 4 || arm == 5;
                        const bool may_move = balanced || (arm > 5 && k == 1);
                        CHECK((may_move || x.mid == y.mid));
                        // Heuristic dominance may let a dead end take out a
                        // label that is none.
                        if (stage == Stage::Exact && x.mid == y.mid) {
                            CHECK(x.arcs == y.arcs);
                            CHECK(x.costs == y.costs);
                            CHECK(x.least == y.least);
                            if (may_move && on.created[k] < off.created[k]) {
                                ++same_mid[balanced ? 0 : 1];
                            }
                        }
                        saved[arm][k] += off.created[k] - on.created[k];
                    }
                    jumps[arm] += on.jumps;
                }
            }
        }
    };
    run(SequentialExecutor{}, 0);
    run(SequentialExecutor{}, 1);
    run(SequentialExecutor{}, 2);
    run(StdThreadExecutor{}, 3);
    run(SequentialExecutor{}, 4);
    run(StdThreadExecutor{}, 5);
    run(SequentialExecutor{}, 6);
    run(StdThreadExecutor{}, 7);
    CHECK(found > 110);
    CHECK(same_mid[0] > 0);
    CHECK(same_mid[1] > 0);
    for (int arm = 0; arm < 8; ++arm) {
        CAPTURE(arm);
        CHECK(saved[arm][0] > 0);
        CHECK(saved[arm][1] > 0);
        CHECK(jumps[arm] > 0);
    }
    CHECK(BucketGraph<Pack>::Options{}.early_completion_prune);
    CHECK(Solver<Pack>::Options{}.early_completion_prune);
}

// Without completion_prune it does nothing, nor in an enumeration, which has
// its own prune; label_path_bounds(), which prunes whatever the options, skips
// labels with it and gives the same bounds, but for dead ends: the cost of one
// it does not build is missing from its vertex (#374, #388).
TEST_CASE("early_completion_prune: only where completion_prune acts (#374)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    std::array<int64_t, 3> saved{};  // by path bounds: mono, bidir, symmetric
    for (const int mode : {0, 1, 2}) {
        for (int seed = 0; seed < 20; ++seed) {
            CAPTURE(mode);
            CAPTURE(seed);
            const PruneInstance in(seed, 1 + seed % 2, mode == 2);
            auto graph = [&](bool early, double theta, Stage stage, bool prune = false) {
                auto bg = std::make_unique<BucketGraph<Pack>>(
                    in.pv, in.pack(),
                    BucketGraph<Pack>::Options{.bucket_steps = in.steps,
                                               .theta = theta,
                                               .bidirectional = mode > 0,
                                               .symmetric = mode == 2,
                                               .stage = stage,
                                               .completion_prune = prune,
                                               .early_completion_prune = early});
                bg->build();
                bg->update_arc_costs(in.reduced.data());
                return bg;
            };
            auto plain = graph(false, 1e9, Stage::Exact);
            const double best = best_reduced_cost(plain->solve());
            if (!(best < INF)) {
                continue;
            }
            ++found;
            const double gap = best + 0.5;
            for (const auto& [stage, prune] :
                 {std::pair(Stage::Exact, false), std::pair(Stage::Enumerate, false),
                  std::pair(Stage::Enumerate, true)}) {
                CAPTURE(static_cast<int>(stage));
                CAPTURE(prune);
                auto off = graph(false, gap, stage, prune);
                auto on = graph(true, gap, stage, prune);
                CHECK(off->solve().size() == on->solve().size());
                CHECK(off->labels_created() == on->labels_created());
            }
            auto off = graph(false, gap, Stage::Exact);
            auto on = graph(true, gap, Stage::Exact);
            const auto want_or = off->label_path_bounds(gap);
            const auto got_or = on->label_path_bounds(gap);
            REQUIRE(want_or.has_value());
            REQUIRE(got_or.has_value());
            const PathBounds want = want_or.value_or(PathBounds{});
            const PathBounds got = got_or.value_or(PathBounds{});
            CHECK(got.through == want.through);
            // A dead end leaves its cost only where it is built (#388), so
            // the vertex values may be higher, but not above a path below
            // the gap that goes over the vertex.
            for (int v = 0; v < in.pv.n_vertices; ++v) {
                CAPTURE(v);
                CHECK(got.prefix(v) >= want.prefix(v));
                CHECK(got.suffix(v) >= want.suffix(v));
            }
            for (int a = 0; a < in.pv.n_arcs; ++a) {
                if (want.through[a] < gap) {
                    CAPTURE(a);
                    for (const int v : {in.pv.arc_from[a], in.pv.arc_to[a]}) {
                        CHECK(got.prefix(v) + got.suffix(v) <= want.through[a] + 1e-6);
                    }
                }
            }
            CHECK(on->labels_created() <= off->labels_created());
            saved[mode] += off->labels_created() - on->labels_created();
        }
    }
    CHECK(found > 30);
    for (const int64_t s : saved) {
        CHECK(s > 0);
    }
}

// completion_from_backward holds a forward label against the joins the backward
// labels leave it, and no candidate below theta has a label that drops (#376).
// So an exact solve returns the same paths, from fewer forward labels, and the
// bounds elimination and fixing read stay those of the arcs.
TEST_CASE("completion_from_backward: the same paths from fewer forward labels (#376)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    std::array<std::array<int64_t, 2>, 2> saved{};  // by cross_join; before, after elimination
    int64_t jumps = 0;
    int several = 0;  // solves with a path beside the best
    for (int seed = 0; seed < 30; ++seed) {
        const PruneInstance in(seed, 1 + seed % 2, false);
        for (const bool cross : {false, true}) {
            CAPTURE(seed, cross);
            auto graph = [&](bool from_backward, double theta) {
                auto bg = std::make_unique<BucketGraph<Pack>>(
                    in.pv, in.pack(),
                    BucketGraph<Pack>::Options{.bucket_steps = in.steps,
                                               .theta = theta,
                                               .bidirectional = true,
                                               .stage = Stage::Exact,
                                               .cross_join = cross,
                                               .completion_from_backward = from_backward});
                bg->build();
                bg->update_arc_costs(in.reduced.data());
                return bg;
            };
            const double best = best_reduced_cost(graph(false, 1e9)->solve());
            if (!(best < INF)) {
                continue;
            }
            ++found;
            for (const double over : {0.5, 5.0, 20.0}) {
                CAPTURE(over);
                const double theta = best + over;
                auto off = graph(false, theta);
                auto on = graph(true, theta);
                const auto want = off->solve();
                const auto got = on->solve();
                CHECK(on->exact_complete());
                check_cost_of_paths(*on, got, false);
                REQUIRE(got.size() == want.size());
                for (std::size_t i = 0; i < got.size(); ++i) {
                    CHECK(got[i].arcs == want[i].arcs);
                    CHECK(got[i].reduced_cost == want[i].reduced_cost);
                }
                for (const Direction d : {Direction::Forward, Direction::Backward}) {
                    CHECK(std::ranges::equal(on->completion_bounds(d), off->completion_bounds(d)));
                }
                CHECK(on->non_dominated_labels(Direction::Backward) ==
                      off->non_dominated_labels(Direction::Backward));
                saved[cross ? 1 : 0][0] += off->labels_created() - on->labels_created();

                // Elimination by either kind of bound, then fixing, on the
                // labels each solve left: every path below theta stays.
                for (auto* bg : {off.get(), on.get()}) {
                    if (seed % 4 > 1) {
                        bg->eliminate_arcs_label_based(theta);
                    } else {
                        bg->eliminate_arcs(theta);
                    }
                    bg->fix_buckets(theta);
                }
                jumps += on->n_jump_arcs();
                for (auto* bg : {off.get(), on.get()}) {
                    const auto left = bg->solve();
                    REQUIRE(left.size() == want.size());
                    for (std::size_t i = 0; i < left.size(); ++i) {
                        CHECK(left[i].arcs == want[i].arcs);
                    }
                }
                several += want.size() > 1 ? 1 : 0;
                saved[cross ? 1 : 0][1] += off->labels_created() - on->labels_created();
            }
        }
    }
    CHECK(found > 30);
    CHECK(jumps > 0);
    CHECK(several > 30);
    for (const auto& by_cross : saved) {
        CHECK(by_cross[0] > 0);
        CHECK(by_cross[1] > 0);
    }
}

TEST_CASE("completion_from_backward: only where backward is labelled first (#376)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    auto run = [&]<typename Exec>(Exec exec, int mode, bool balance, Stage stage, bool prune) {
        for (int seed = 0; seed < 10; ++seed) {
            CAPTURE(mode, balance, prune, seed, static_cast<int>(stage));
            const PruneInstance in(seed, 1 + seed % 2, mode == 2);
            auto solve = [&](bool from_backward, double theta, Stage at) {
                BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                           {.bucket_steps = in.steps,
                                            .theta = theta,
                                            .bidirectional = mode > 0,
                                            .symmetric = mode == 2,
                                            .stage = at,
                                            .balance_midpoint = balance,
                                            .completion_prune = prune,
                                            .completion_from_backward = from_backward},
                                           exec);
                bg.build();
                bg.update_arc_costs(in.reduced.data());
                const auto paths = bg.solve();
                return std::tuple(paths.size(), best_reduced_cost(paths), bg.labels_created(),
                                  bg.dominance_checks());
            };
            const double best = std::get<1>(solve(false, 1e9, Stage::Exact));
            if (best < INF) {
                ++found;
                CHECK(solve(true, best + 5.0, stage) == solve(false, best + 5.0, stage));
            }
        }
    };
    run(SequentialExecutor{}, 0, false, Stage::Exact, true);
    run(SequentialExecutor{}, 2, false, Stage::Exact, true);
    run(StdThreadExecutor{}, 1, false, Stage::Exact, true);
    run(SequentialExecutor{}, 1, true, Stage::Exact, true);
    run(SequentialExecutor{}, 1, false, Stage::Exact, false);
    run(SequentialExecutor{}, 1, false, Stage::Enumerate, true);
    CHECK(found > 40);
}

// The join then takes labels left unextended below the midpoint, which the
// bounds from the backward labels do not count (take_partner_completion()).
// One bucket a vertex, as a cap cuts only an SCC of several buckets.
TEST_CASE("completion_from_backward: no effect once a cap cut the backward side (#376)") {
    using Pack = ResourcePack<NgPathResource>;
    int cut = 0;
    int64_t saved = 0;  // labels, where no cap cuts
    for (int seed = 0; seed < 20; ++seed) {
        const PruneInstance in(seed, 1 + seed % 2, false);
        // The best cost, the labels made, and those left backward.
        auto solve = [&](bool from_backward, double theta, int cap) {
            BucketGraph<Pack> bg(in.pv, in.pack(),
                                 {.bucket_steps = {100.0, seed % 2 == 1 ? 100.0 : 0.0},
                                  .theta = theta,
                                  .bidirectional = true,
                                  .stage = Stage::Exact,
                                  .max_scc_labels = cap,
                                  .completion_from_backward = from_backward});
            bg.build();
            bg.update_arc_costs(in.reduced.data());
            const double best = best_reduced_cost(bg.solve());
            return std::tuple(best, bg.labels_created(),
                              bg.non_dominated_labels(Direction::Backward));
        };
        constexpr int kNoCap = 500000;
        const double theta = std::get<0>(solve(false, 1e9, kNoCap)) + 5.0;
        if (!(theta < INF)) {
            continue;
        }
        const auto [best, made, whole] = solve(false, theta, kNoCap);
        saved += made - std::get<1>(solve(true, theta, kNoCap));
        for (const int cap : {1, 2, 4, 8, 16}) {
            CAPTURE(seed, cap);
            const auto off = solve(false, theta, cap);
            if (std::get<2>(off) < whole) {
                ++cut;
                CHECK(solve(true, theta, cap) == off);
            }
        }
    }
    CHECK(cut > 10);
    CHECK(saved > 0);
}

TEST_CASE("Solver passes completion_from_backward on (#376)") {
    using Pack = ResourcePack<NgPathResource>;
    std::array<int64_t, 2> labels{};
    for (int seed = 0; seed < 5; ++seed) {
        CAPTURE(seed);
        const PruneInstance in(seed, 1, false);
        auto solve = [&](bool on, double theta) {
            Solver<Pack> solver(
                in.pv, in.pack(),
                {.bucket_steps = in.steps, .theta = theta, .completion_from_backward = on});
            solver.set_stage(Stage::Exact);
            solver.build();
            solver.update_arc_costs(in.reduced);
            const double best = best_reduced_cost(solver.solve());
            return std::pair(best, solver.labels_created());
        };
        const double best = solve(false, 1e9).first;
        for (const bool on : {false, true}) {
            const auto [cost, created] = solve(on, best + 0.5);
            CHECK(cost == approx(best));
            labels[on] += created;
        }
    }
    CHECK(labels[1] < labels[0]);
    CHECK(BucketGraph<Pack>::Options{}.completion_from_backward);
    CHECK(Solver<Pack>::Options{}.completion_from_backward);
}

namespace {

/// A charge for the first arc of a kind on a path. Each half pays it, and the
/// join gives one back: a concatenation cost below 0, though no extension
/// lowers a cost.
struct ChargeOnceResource {
    using State = bool;
    const char* charged;  // by arc
    double charge;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return false; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int arc_id) const {
        const bool now = charged[arc_id] != 0;
        return {s || now, (now && !s) ? charge : 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*vertex*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State s1,
                                         State s2) const {
        return (s2 && !s1) ? charge : 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State s_fw,
                                            State s_bw) const {
        return (s_fw && s_bw) ? -charge : 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return -charge; }
};

/// A path 0 -> 1 -> ... of these consumptions, each arc at cost -1, in one
/// window [0, horizon] but for the source, which opens at source_lb.
struct LinePath {
    std::vector<int> from, to;
    std::vector<double> cost, use, lb, ub;
    std::array<const double*, 1> use_p{}, lb_p{}, ub_p{};
    ProblemView pv;

    LinePath(std::vector<double> consumption, double horizon, double source_lb = 0.0)
        : cost(consumption.size(), -1.0),
          use(std::move(consumption)),
          lb(use.size() + 1, 0.0),
          ub(use.size() + 1, horizon) {
        lb[0] = source_lb;
        for (int a = 0; a < static_cast<int>(use.size()); ++a) {
            from.push_back(a);
            to.push_back(a + 1);
        }
        use_p = {use.data()};
        lb_p = {lb.data()};
        ub_p = {ub.data()};
        pv.n_vertices = static_cast<int>(lb.size());
        pv.source = 0;
        pv.sink = pv.n_vertices - 1;
        pv.n_arcs = static_cast<int>(use.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.n_main_resources = 1;
        pv.arc_resource = use_p.data();
        pv.vertex_lb = lb_p.data();
        pv.vertex_ub = ub_p.data();
    }
    LinePath(const LinePath&) = delete;
    LinePath& operator=(const LinePath&) = delete;
    LinePath(LinePath&&) = delete;
    LinePath& operator=(LinePath&&) = delete;
    ~LinePath() = default;
};

/// The one path of `line`, at `best`, is found by a theta just over it,
/// whatever the step, the midpoint and cross_join.
template <typename Pack>
void check_line_kept(const LinePath& line, const Pack& pack, double best,
                     std::initializer_list<double> steps) {
    for (const bool on : {false, true}) {
        for (const bool cross : {false, true}) {
            for (const double step : steps) {
                for (const double mid : {0.1, 0.3, 0.5, 0.7, 0.75, 0.9}) {
                    CAPTURE(on, cross, step, mid);
                    BucketGraph<Pack> bg(line.pv, pack,
                                         {.bucket_steps = {step, 0.0},
                                          .theta = best + 1e-3,
                                          .bidirectional = true,
                                          .stage = Stage::Exact,
                                          .mid_frac = mid,
                                          .cross_join = cross,
                                          .completion_from_backward = on});
                    bg.build();
                    const auto paths = bg.solve();
                    REQUIRE(paths.size() == 1);
                    CHECK(paths[0].reduced_cost == approx(best));
                }
            }
        }
    }
}

}  // namespace

TEST_CASE("completion_from_backward: a partner a rounding error under the edge (#376)") {
    // As for arrival_prune (#351): 0.1 + 0.2 joins 0.7 - 0.4, a bucket below.
    REQUIRE(0.1 + 0.2 > 0.3);
    REQUIRE(0.7 - 0.4 < 0.3);
    const LinePath line({0.1, 0.2, 0.4}, 0.7);
    check_line_kept(line, EmptyPack{}, -3.0, {0.3, 0.1, 0.7});
}

// This only shows that the path stays. What the join's crossing arcs add to the
// source's bound can not lose it: past the midpoint the start label skips the
// prunes, and before it a prune only leaves the label unextended, which the join
// takes across an arc that crosses all the same.
TEST_CASE("completion_from_backward: a source that opens past the midpoint (#376)") {
    const LinePath line({10.0, 10.0, 10.0}, 100.0, 60.0);
    check_line_kept(line, EmptyPack{}, -3.0, {5.0, 100.0});
}

TEST_CASE("completion_from_backward: a window that closes before the midpoint (#376)") {
    // With the midpoint at 75 and cross_join, the label at 1 has a load of 70
    // and its one arc lands at 80, so it is left to the join. No bucket of 1
    // reaches the midpoint, so at a step of 5 the bound of the label's bucket is
    // the join across that arc alone.
    LinePath line({10.0, 10.0, 10.0}, 100.0, 60.0);
    line.ub[1] = 72.0;
    check_line_kept(line, EmptyPack{}, -3.0, {5.0, 100.0});
}

TEST_CASE("completion_from_backward: a join that lowers the cost (#376)") {
    // Both halves pay the charge of 2, and the join gives one back.
    const std::vector<char> charged(4, 1);
    const LinePath line({10.0, 10.0, 10.0, 10.0}, 40.0);
    check_line_kept(
        line, make_resource_pack(ChargeOnceResource{.charged = charged.data(), .charge = 2.0}),
        -2.0, {5.0, 40.0});
}

// Two kinds of labelling prune by the bounds whatever the option says (#371):
// enumeration and label_path_bounds(). Off, they make the labels they make on.
TEST_CASE("completion_prune off: enumeration and path bounds prune all the same (#371)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    std::array<int64_t, 3> saved{};  // by path bounds at a gap: mono, bidir, symmetric
    for (const int mode : {0, 1, 2}) {
        for (int seed = 0; seed < 20; ++seed) {
            CAPTURE(mode);
            CAPTURE(seed);
            const PruneInstance in(seed, 1 + seed % 2, mode == 2);
            auto graph = [&](bool prune, double theta, Stage stage) {
                auto bg = std::make_unique<BucketGraph<Pack>>(
                    in.pv, in.pack(),
                    BucketGraph<Pack>::Options{.bucket_steps = in.steps,
                                               .theta = theta,
                                               .bidirectional = mode > 0,
                                               .symmetric = mode == 2,
                                               .stage = stage,
                                               .completion_prune = prune});
                bg->build();
                bg->update_arc_costs(in.reduced.data());
                return bg;
            };
            auto plain = graph(false, 1e9, Stage::Exact);
            const double best = best_reduced_cost(plain->solve());
            if (!(best < INF)) {
                continue;
            }
            ++found;
            const double gap = best + 0.5;
            std::array<int64_t, 2> enumerated{};
            std::array<std::size_t, 2> n_paths{};
            std::array<int64_t, 2> bounded{};
            for (const bool prune : {false, true}) {
                auto en = graph(prune, gap, Stage::Enumerate);
                n_paths[prune] = en->solve().size();
                CHECK(en->enumeration_complete());
                enumerated[prune] = en->labels_created();
                auto pb = graph(prune, gap, Stage::Exact);
                CHECK(pb->label_path_bounds(gap));
                bounded[prune] = pb->labels_created();
            }
            CHECK(n_paths[0] == n_paths[1]);
            CHECK(enumerated[0] == enumerated[1]);
            CHECK(bounded[0] == bounded[1]);
            auto whole = graph(false, gap, Stage::Exact);
            CHECK(whole->label_path_bounds(INF));
            saved[mode] += whole->labels_created() - bounded[0];
        }
    }
    CHECK(found > 30);
    for (const int64_t s : saved) {
        CHECK(s > 0);
    }
}

// The defaults are the same settings at every thread count (#371): 1, 2 and 4
// threads make the same labels in mono and symmetric mode, at every stage, and
// bidirectionally the same backward ones. One thread labels backward first and
// also drops a forward label past the midpoint that no backward one completes,
// which two directions at once cannot ask, so it makes at most as many.
TEST_CASE("completion_prune: the same labels at 1, 2 and 4 threads (#371)") {
    using Pack = ResourcePack<NgPathResource>;
    struct Run {
        std::vector<std::vector<int>> arcs;  // sorted
        double best = INF;
        int64_t created = 0;
        int64_t backward = 0;  // kept
        bool covers_more = false;

        bool operator==(const Run&) const = default;
    };
    int found = 0;
    ThreadPool two(1);  // and the calling thread
    ThreadPool four(3);
    for (const int mode : {0, 1, 2}) {  // mono, bidir, symmetric
        for (int seed = 0; seed < 20; ++seed) {
            const int n_main = 1 + seed % 2;
            CAPTURE(mode);
            CAPTURE(seed);
            const PruneInstance in(seed, n_main, mode == 2);
            auto solve = [&]<typename Exec>(Exec exec, double theta, Stage stage) {
                BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                           {.bucket_steps = in.steps,
                                            .theta = theta,
                                            .bidirectional = mode > 0,
                                            .symmetric = mode == 2,
                                            .stage = stage},
                                           exec);
                bg.build();
                bg.update_arc_costs(in.reduced.data());
                Run out;
                for (const auto& p : bg.solve()) {
                    out.arcs.push_back(p.arcs);
                    out.best = std::min(out.best, p.reduced_cost);
                }
                std::ranges::sort(out.arcs);
                out.created = bg.labels_created();
                out.backward = bg.non_dominated_labels(Direction::Backward);
                out.covers_more = bg.bounds_cover_gap(theta + 1.0);
                return out;
            };
            const Run all = solve(SequentialExecutor{}, 1e9, Stage::Exact);
            if (!(all.best < INF)) {
                continue;
            }
            ++found;
            for (const Stage stage : {Stage::Heuristic1, Stage::Heuristic2, Stage::Exact}) {
                CAPTURE(static_cast<int>(stage));
                const double theta = all.best + 2.0;
                const Run on1 = solve(SequentialExecutor{}, theta, stage);
                const Run on2 = solve(ThreadPoolExecutor(two), theta, stage);
                const Run on4 = solve(ThreadPoolExecutor(four), theta, stage);
                CHECK_FALSE(on1.covers_more);
                CHECK(on2 == on4);
                if (mode == 1) {
                    CHECK(on1.backward == on2.backward);
                    CHECK(on1.created <= on2.created);
                    CHECK(on1.covers_more == on2.covers_more);
                    if (stage == Stage::Exact) {
                        CHECK(on1.best == approx(on2.best).epsilon(1e-9));
                    }
                } else {
                    CHECK(on1 == on2);
                }
            }
        }
    }
    CHECK(found > 30);
}

// Elimination and fixing at a gap over theta do on one thread what they do on
// two (#371): nothing on a BucketGraph until label_bounds(), then the same
// arcs and buckets, and a Solver labels at the gap itself. Bidirectionally also
// by labels, whose partners the solve drops at theta. completion_from_backward
// acts on one thread alone: with it fewer forward labels are left, so their
// least costs may rise and one thread remove more (#376).
TEST_CASE("completion_prune: a gap over theta on one thread as on two (#371)") {
    using Pack = ResourcePack<NgPathResource>;
    struct Reduced {
        int64_t arcs = 0;
        int buckets = 0;
        double best = INF;  // of the solve after it
    };
    std::array<int64_t, 4> arcs{};
    int buckets = 0;
    int more = 0;  // buckets by completion_from_backward
    ThreadPool pool(1);
    for (const int arm : {0, 1, 2, 3}) {  // mono, bidir, symmetric, bidir by labels
        const bool by_labels = arm == 3;
        const int mode = by_labels ? 1 : arm;
        auto eliminate = [&](auto& g, double gap) {
            if (by_labels) {
                g.eliminate_arcs_label_based(gap);
            } else {
                g.eliminate_arcs(gap);
            }
        };
        for (int seed = 0; seed < 20; ++seed) {
            CAPTURE(arm);
            CAPTURE(seed);
            const PruneInstance in(seed, 1 + seed % 2, mode == 2);
            BucketGraph<Pack> plain(in.pv, in.pack(),
                                    {.bucket_steps = in.steps,
                                     .theta = 1e9,
                                     .bidirectional = mode > 0,
                                     .symmetric = mode == 2,
                                     .stage = Stage::Exact,
                                     .completion_prune = false});
            plain.build();
            plain.update_arc_costs(in.reduced.data());
            const double best = best_reduced_cost(plain.solve());
            if (!(best < INF)) {
                continue;
            }
            const double theta = best + 0.5;
            const double gap = best + 3.0;
            auto on_graph = [&]<typename Exec>(Exec exec, bool from_backward) {
                BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                           {.bucket_steps = in.steps,
                                            .theta = theta,
                                            .bidirectional = mode > 0,
                                            .symmetric = mode == 2,
                                            .stage = Stage::Exact,
                                            .completion_from_backward = from_backward},
                                           exec);
                bg.build();
                bg.update_arc_costs(in.reduced.data());
                bg.solve();
                CHECK_FALSE(bg.bounds_cover_gap(gap, by_labels));
                eliminate(bg, gap);
                CHECK(bg.eliminated_bucket_arcs() == 0);
                CHECK(bg.fix_buckets(gap) == 0);
                bg.label_bounds(gap);
                CHECK(bg.bounds_cover_gap(gap, by_labels));
                Reduced out;
                // Before fixing: by labels it skips the buckets that closes.
                eliminate(bg, gap);
                out.buckets = bg.fix_buckets(gap);
                out.arcs = bg.eliminated_bucket_arcs();
                out.best = best_reduced_cost(bg.solve());
                return out;
            };
            auto on_solver = [&]<typename Exec>(Exec exec, bool from_backward) {
                Solver<Pack, Exec> solver(in.pv, in.pack(),
                                          {.bucket_steps = in.steps,
                                           .bidirectional = mode > 0,
                                           .symmetric = mode == 2,
                                           .theta = theta,
                                           .completion_from_backward = from_backward},
                                          exec);
                solver.set_stage(Stage::Exact);
                solver.build();
                solver.update_arc_costs(in.reduced);
                solver.solve();
                Reduced out;
                eliminate(solver, gap);
                out.buckets = solver.fix_buckets(gap);
                out.arcs = solver.eliminated_bucket_arcs();
                out.best = best_reduced_cost(solver.solve());
                return out;
            };
            const std::array<Reduced, 4> got = {
                on_graph(SequentialExecutor{}, false), on_graph(ThreadPoolExecutor(pool), true),
                on_solver(SequentialExecutor{}, false), on_solver(ThreadPoolExecutor(pool), true)};
            for (const Reduced& r : got) {
                CHECK(r.arcs == got[0].arcs);
                CHECK(r.buckets == got[0].buckets);
                CHECK(r.best == approx(best).epsilon(1e-9));
            }
            const Reduced graph = on_graph(SequentialExecutor{}, true);
            const Reduced solver = on_solver(SequentialExecutor{}, true);
            CHECK(graph.arcs == solver.arcs);
            CHECK(graph.buckets == solver.buckets);
            CHECK(graph.arcs >= got[0].arcs);
            CHECK(graph.buckets >= got[0].buckets);
            CHECK(graph.best == approx(best).epsilon(1e-9));
            CHECK(solver.best == approx(best).epsilon(1e-9));
            more += graph.buckets - got[0].buckets;
            if (mode != 1) {
                CHECK(graph.arcs == got[0].arcs);
                CHECK(graph.buckets == got[0].buckets);
            }
            arcs[arm] += got[0].arcs;
            buckets += got[0].buckets;
        }
    }
    CHECK(std::ranges::all_of(arcs, [](int64_t n) { return n > 0; }));
    CHECK(arcs[3] > arcs[1]);  // by labels it takes more
    CHECK(buckets > 0);
    CHECK(more > 0);
}

// Backward labels below the midpoint are dropped when made (#350): the same
// paths, fewer backward labels and no more forward ones, and elimination and
// fixing that still keep the best path.
TEST_CASE("drop_below_midpoint: same paths from fewer backward labels (#350)") {
    using Pack = ResourcePack<NgPathResource>;
    int found = 0;
    // Backward labels and dominance checks saved, by main resources.
    std::array<int64_t, 2> dropped{};
    std::array<int64_t, 2> checks_saved{};
    auto run = [&]<typename Exec>(Exec exec) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 40; ++seed) {
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                const NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                        neighbors);
                const std::array<double, 2> steps = {1.0, n_main == 2 ? 1.0 : 0.0};
                struct Run {
                    std::vector<std::vector<int>> arcs;  // sorted
                    double best = INF;
                    std::array<double, 2> best_after{INF, INF};
                    int64_t created = 0;
                    int64_t checks = 0;
                    int64_t fw = 0;
                    int64_t bw = 0;
                };
                auto solve = [&](bool drop, double mid_frac, double theta) {
                    BucketGraph<Pack, Exec> bg(inst.pv, Pack(ng),
                                               {.bucket_steps = steps,
                                                .theta = theta,
                                                .bidirectional = true,
                                                .mid_frac = mid_frac,
                                                .drop_below_midpoint = drop},
                                               exec);
                    bg.build();
                    const auto paths = bg.solve();
                    check_cost_of_paths(bg, paths, false);
                    CHECK(bg.exact_complete());
                    Run out;
                    out.best = best_reduced_cost(paths);
                    for (const auto& p : paths) {
                        out.arcs.push_back(p.arcs);
                    }
                    std::ranges::sort(out.arcs);
                    out.created = bg.labels_created();
                    out.checks = bg.dominance_checks();
                    out.fw = bg.non_dominated_labels(Direction::Forward);
                    out.bw = bg.non_dominated_labels(Direction::Backward);
                    // The second round eliminates and fixes from the labels of
                    // a solve on what the first one left.
                    for (double& after : out.best_after) {
                        if (seed % 2 == 1) {
                            bg.eliminate_arcs_label_based(theta);
                        } else {
                            bg.eliminate_arcs(theta);
                        }
                        bg.fix_buckets(theta);
                        after = best_reduced_cost(bg.solve());
                    }
                    return out;
                };
                for (const double mid_frac : {0.3, 0.5, 0.7}) {
                    CAPTURE(mid_frac);
                    const Run all = solve(false, mid_frac, 1e9);
                    if (!(all.best < INF)) {
                        continue;
                    }
                    ++found;
                    for (const double theta : {all.best + 0.5, 1e9}) {
                        CAPTURE(theta);
                        const Run off = solve(false, mid_frac, theta);
                        const Run on = solve(true, mid_frac, theta);
                        CHECK(on.arcs == off.arcs);
                        CHECK(on.best == approx(all.best).epsilon(1e-9));
                        for (const double after : on.best_after) {
                            CHECK(after == approx(all.best).epsilon(1e-9));
                        }
                        CHECK(on.created == off.created);
                        // A forward label past the midpoint is kept by the
                        // least backward cost at a next vertex, whatever its
                        // load, so without the labels dropped theta may
                        // refuse more of those.
                        if (theta == 1e9) {
                            CHECK(on.fw == off.fw);
                        } else {
                            CHECK(on.fw <= off.fw);
                        }
                        CHECK(on.bw <= off.bw);
                        CHECK(on.checks <= off.checks);
                        dropped[n_main - 1] += off.bw - on.bw;
                        checks_saved[n_main - 1] += off.checks - on.checks;
                    }
                }
            }
        }
    };
    run(SequentialExecutor{});
    run(StdThreadExecutor{});  // parallel bidir
    CHECK(found > 100);
    for (int i = 0; i < 2; ++i) {
        CHECK(dropped[i] > 0);
        CHECK(checks_saved[i] > 0);
    }
}

// A solve the label cap cuts claims nothing with the option either (#350): its
// paths are real ones, none under the optimum, and elimination and fixing
// leave the graph as it is.
TEST_CASE("drop_below_midpoint: a capped solve is not exact and proves nothing (#350)") {
    int paths_seen = 0;
    for (int seed = 0; seed < 60; ++seed) {
        CAPTURE(seed);
        // Open windows and one bucket a vertex: the customers are one SCC.
        RandomTwInstance inst(seed, 1);
        std::ranges::fill(inst.lb0, 0.0);
        std::ranges::fill(inst.ub0, 60.0);
        auto make = [&](int cap) {
            return BucketGraph<EmptyPack>(inst.pv, EmptyPack{},
                                          {.bucket_steps = {60.0, 0.0},
                                           .theta = 1e9,
                                           .bidirectional = true,
                                           .max_scc_labels = cap,
                                           .drop_below_midpoint = true});
        };
        auto whole = make(1000000);
        whole.build();
        const double best = best_reduced_cost(whole.solve());
        CHECK(whole.exact_complete());

        auto cut = make(1);
        cut.build();
        const auto paths = cut.solve();
        CHECK(cut.label_cap_hit());
        CHECK_FALSE(cut.exact_complete());
        check_cost_of_paths(cut, paths, false);
        CHECK(best_reduced_cost(paths) >= best - 1e-6);
        paths_seen += static_cast<int>(paths.size());
        cut.eliminate_arcs(best + 0.5);
        cut.eliminate_arcs_label_based(best + 0.5);
        cut.fix_buckets(best + 0.5);
        CHECK(cut.eliminated_bucket_arcs() == 0);
        CHECK(cut.n_fixed_buckets() == 0);
    }
    CHECK(paths_seen > 0);
}

// Only an exact, asymmetric, bidirectional solve at a fixed midpoint drops
// them (#350), and Solver passes the option on.
TEST_CASE("drop_below_midpoint: no effect in other stages and modes (#350)") {
    int64_t solver_dropped = 0;
    for (int seed = 0; seed < 20; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1);
        RandomTwInstance depot(seed, 1);
        std::ranges::replace(depot.to_v, depot.pv.n_vertices - 1, 0);
        depot.pv.sink = 0;
        struct Mode {
            bool bidir = true;
            bool symmetric = false;
            Stage stage = Stage::Exact;
            double mid_frac = 0.5;
            bool balance = false;
        };
        auto run = [](const ProblemView& pv, bool drop, const Mode& m) {
            BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                      {.bucket_steps = {2.0, 0.0},
                                       .theta = 0.0,
                                       .bidirectional = m.bidir,
                                       .symmetric = m.symmetric,
                                       .stage = m.stage,
                                       .mid_frac = m.mid_frac,
                                       .balance_midpoint = m.balance,
                                       .drop_below_midpoint = drop});
            bg.build();
            const auto paths = bg.solve();
            return std::tuple(paths.size(), best_reduced_cost(paths), bg.labels_created(),
                              bg.dominance_checks(), bg.non_dominated_labels());
        };
        for (const Mode& m : {Mode{.stage = Stage::Heuristic1}, Mode{.stage = Stage::Heuristic2},
                              Mode{.stage = Stage::Enumerate}, Mode{.bidir = false},
                              Mode{.mid_frac = 0.0}, Mode{.balance = true}}) {
            CAPTURE(static_cast<int>(m.stage));
            CAPTURE(m.bidir);
            CAPTURE(m.mid_frac);
            CAPTURE(m.balance);
            CHECK(run(inst.pv, true, m) == run(inst.pv, false, m));
        }
        const Mode symmetric{.symmetric = true};
        CHECK(run(depot.pv, true, symmetric) == run(depot.pv, false, symmetric));

        auto solver_labels = [&](bool drop) {
            Solver<EmptyPack> solver(inst.pv, EmptyPack{},
                                     {.bucket_steps = {2.0, 0.0},
                                      .bidirectional = true,
                                      .theta = 1e9,
                                      .drop_below_midpoint = drop});
            solver.set_stage(Stage::Exact);
            solver.build();
            const double best = best_reduced_cost(solver.solve());
            return std::pair(best, solver.non_dominated_labels(Direction::Backward));
        };
        const auto on = solver_labels(true);
        const auto off = solver_labels(false);
        CHECK(on.first == off.first);
        solver_dropped += off.second - on.second;
    }
    CHECK(solver_dropped > 0);
}

TEST_CASE("release_dominated and release_parents are on by default (#242, #248)") {
    using Pack = ResourcePack<NgPathResource>;
    CHECK(BucketGraph<Pack>::Options{}.release_dominated);
    CHECK(Solver<Pack>::Options{}.release_dominated);
    CHECK(BucketGraph<Pack>::Options{}.release_parents);
    CHECK(Solver<Pack>::Options{}.release_parents);
}

TEST_CASE("release_dominated, release_parents: same paths and counts, fewer slots (#231, #240)") {
    using Pack = ResourcePack<NgPathResource>;
    std::array<int64_t, kReleaseArms.size()> slots{};
    std::array<int64_t, kReleaseArms.size()> released{};
    int compared = 0;
    int enumerated = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir, bool symmetric) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 30; ++seed) {
                for (const bool eager : {false, true}) {
                    CAPTURE(bidir);
                    CAPTURE(symmetric);
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    CAPTURE(eager);
                    RandomTwInstance inst(seed, n_main);
                    const int n = inst.pv.n_vertices;
                    // Symmetric mode needs one depot: arcs into the sink
                    // copy go back to the source instead (#126). It joins fw
                    // labels with mirrored fw labels, so a window must be the
                    // same at every vertex and an arc must consume what its
                    // opposite does: one time window, and each arc's load
                    // half of its two ends' demands.
                    std::vector<int> to_v = inst.to_v;
                    ProblemView pv = inst.pv;
                    if (symmetric) {
                        std::ranges::fill(inst.lb0, 0.0);
                        std::ranges::fill(inst.ub0, 60.0);
                        std::vector<double> dem(n, 0.0);
                        for (int a = 0; a < pv.n_arcs; ++a) {
                            dem[to_v[a]] = inst.load_v[a];
                        }
                        for (int a = 0; a < pv.n_arcs; ++a) {
                            inst.load_v[a] = (dem[inst.from_v[a]] + dem[to_v[a]]) / 2;
                        }
                        std::ranges::replace(to_v, n - 1, 0);
                        pv.sink = 0;
                        pv.arc_to = to_v.data();
                    }
                    std::vector<std::vector<int>> neighbors(n);
                    for (int v = 0; v < n; ++v) {
                        neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                    }
                    NgPathResource ng(n, pv.n_arcs, inst.from_v.data(), to_v.data(), neighbors);
                    std::mt19937 rng(seed);
                    std::uniform_real_distribution<double> U(0, 1);
                    // Two rounds of duals: the second solve injects the
                    // first's warm labels, parents labelling never extended.
                    std::array<std::vector<double>, 2> reduced;
                    for (auto& r : reduced) {
                        r = inst.cost_v;
                        std::vector<double> dual(n, 0.0);
                        for (int v = 1; v < n - 1; ++v) {
                            dual[v] = U(rng) * 15;
                        }
                        // Symmetric mode needs an arc to cost what its
                        // opposite does: each end takes half its dual.
                        for (int a = 0; a < pv.n_arcs; ++a) {
                            r[a] -= symmetric ? (dual[inst.from_v[a]] + dual[to_v[a]]) / 2
                                              : dual[to_v[a]];
                        }
                    }
                    // Every arc takes at least 1 of time, so at step 1
                    // each bucket is its own SCC and no extended
                    // label is ever dropped. Odd seeds take coarse steps:
                    // cyclic SCCs, where release_parents frees parents.
                    const double step = seed % 2 == 0 ? 1.0 : 6.0;
                    const std::array<double, 2> steps = {step, n_main == 2 ? step / 2 : 0.0};
                    using BG = BucketGraph<Pack, Exec>;
                    struct Run {
                        std::vector<typename BG::Path> paths;
                        int64_t created = 0;
                        int64_t kept = 0;
                        int64_t checks = 0;
                        int64_t slots = 0;
                        int64_t released = 0;
                    };
                    auto solve = [&](const ReleaseArm& arm, Stage stage) {
                        CAPTURE(arm.dominated);
                        CAPTURE(arm.parents);
                        BG bg(pv, Pack(ng),
                              {.bucket_steps = steps,
                               .theta = 1e9,
                               .bidirectional = bidir,
                               .symmetric = symmetric,
                               .stage = stage,
                               .eager_dominance = eager,
                               .release_dominated = arm.dominated,
                               .release_parents = arm.parents},
                              exec);
                        bg.build();
                        std::vector<Run> runs;
                        for (const auto& r : reduced) {
                            bg.update_arc_costs(r.data());
                            Run out;
                            out.paths = bg.solve();
                            // Within rounding: the bidir join adds fw and bw costs.
                            check_cost_of_paths(bg, out.paths, false);
                            out.created = bg.labels_created();
                            out.kept = bg.non_dominated_labels();
                            out.checks = bg.dominance_checks();
                            out.slots = bg.label_slots();
                            out.released = bg.labels_released();
                            runs.push_back(std::move(out));
                            bg.save_warm_labels();
                        }
                        return runs;
                    };
                    // Enumerate keeps every label: only on the smallest
                    // instances (6 vertices), where that stays cheap.
                    const bool small = n == 6;
                    for (const Stage stage :
                         {Stage::Exact, Stage::Heuristic1, Stage::Heuristic2, Stage::Enumerate}) {
                        if (stage == Stage::Enumerate && !small) {
                            continue;
                        }
                        CAPTURE(static_cast<int>(stage));
                        std::array<std::vector<Run>, kReleaseArms.size()> arms;
                        for (std::size_t a = 0; a < kReleaseArms.size(); ++a) {
                            arms[a] = solve(kReleaseArms[a], stage);
                        }
                        const auto& off = arms[0];
                        for (std::size_t a = 1; a < kReleaseArms.size(); ++a) {
                            CAPTURE(a);
                            const auto& on = arms[a];
                            for (std::size_t k = 0; k < off.size(); ++k) {
                                CAPTURE(k);
                                REQUIRE(on[k].paths.size() == off[k].paths.size());
                                for (std::size_t i = 0; i < off[k].paths.size(); ++i) {
                                    CHECK(on[k].paths[i].arcs == off[k].paths[i].arcs);
                                    CHECK(on[k].paths[i].reduced_cost ==
                                          off[k].paths[i].reduced_cost);
                                }
                                CHECK(on[k].created == off[k].created);
                                CHECK(on[k].kept == off[k].kept);
                                CHECK(on[k].checks == off[k].checks);
                                // Each arm gives back what the one before
                                // it does, and maybe more.
                                CHECK(on[k].slots <= arms[a - 1][k].slots);
                                CHECK(on[k].released >= arms[a - 1][k].released);
                            }
                        }
                        for (std::size_t a = 0; a < kReleaseArms.size(); ++a) {
                            for (const auto& r : arms[a]) {
                                slots[a] += r.slots;
                                released[a] += r.released;
                            }
                        }
                        if (stage == Stage::Enumerate) {
                            ++enumerated;
                        }
                    }
                    ++compared;
                }
            }
        }
    };
    run(SequentialExecutor{}, false, false);
    run(SequentialExecutor{}, true, false);
    run(StdThreadExecutor{}, true, false);  // parallel bidir: bw labels in their own pool
    run(SequentialExecutor{}, true, true);  // symmetric labels bidirectionally anyway
    CHECK(compared == 480);
    CHECK(enumerated == 80);  // 5 seeds of 6 vertices, both n_main and eager, 4 runs
    CAPTURE(slots[0]);
    CAPTURE(slots[1]);
    CAPTURE(slots[2]);
    CAPTURE(released[1]);
    CAPTURE(released[2]);
    CHECK(slots[1] < slots[0]);
    CHECK(slots[2] < slots[1]);
    CHECK(released[2] > released[1]);
}

TEST_CASE("release_parents frees an extended label once its last child is freed (#240)") {
    // One bucket per vertex. 1 and 4 make a cycle, so one SCC holds both
    // buckets, walked 1 then 4. Pass 1 extends A = 0→1 (cost 0, time 5)
    // and places its child B = A→2 (0, 6) in vertex 2's bucket; then C =
    // 0→4 (-10, 1) extends to A' = C→1 (-10, 2), which drops A from its
    // bucket, extended and with one child. Pass 2 extends A' to B' (-10, 3),
    // which drops B, never extended: release_dominated frees B, and
    // release_parents frees A after it, its last child gone.
    int from[] = {0, 0, 1, 4, 1, 2};
    int to[] = {1, 4, 4, 1, 2, 3};
    double cost[] = {0.0, -10.0, 0.0, 0.0, 0.0, 0.0};
    double time_d[] = {5.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0, 0, 0, 0, 0};
    double tw_ub[] = {100, 100, 100, 100, 100};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};
    ProblemView pv;
    pv.n_vertices = 5;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 6;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    std::array<int64_t, kReleaseArms.size()> released{};
    for (std::size_t a = 0; a < kReleaseArms.size(); ++a) {
        CAPTURE(a);
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.bucket_steps = {200.0, 1.0},
                                   .theta = 1e9,
                                   .stage = Stage::Exact,
                                   .release_dominated = kReleaseArms[a].dominated,
                                   .release_parents = kReleaseArms[a].parents});
        bg.build();
        REQUIRE(bg.n_buckets() == 5);
        const auto paths = bg.solve();
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == approx(-10.0));
        CHECK(paths[0].arcs == std::vector<int>{1, 3, 4, 5});
        released[a] = bg.labels_released();
    }
    CHECK(released[1] == released[0] + 1);  // B
    CHECK(released[2] == released[1] + 1);  // and A, through B's free
}

TEST_CASE("release_parents: same results through a parallel compaction (#240)") {
    // The bw post-pass compacts every bucket, in parallel from 1024 on: its
    // frees then wait for the tasks to end (free_compacted_tails).
    using Pack = ResourcePack<NgPathResource>;
    for (int seed = 0; seed < 3; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1, 45);
        // One wide window, so the grid passes 1024 buckets at a step of 2.5.
        std::ranges::fill(inst.lb0, 0.0);
        std::ranges::fill(inst.ub0, 60.0);
        const int n = inst.pv.n_vertices;
        std::vector<std::vector<int>> neighbors(n);
        for (int v = 0; v < n; ++v) {
            neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
        }
        NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
        std::vector<double> reduced = inst.cost_v;
        for (int a = 0; a < inst.pv.n_arcs; ++a) {
            reduced[a] -= 8.0 * (inst.to_v[a] != n - 1);
        }
        using BG = BucketGraph<Pack, StdThreadExecutor>;
        struct Run {
            std::vector<BG::Path> paths;
            int64_t created = 0;
            int64_t kept = 0;
            int64_t slots = 0;
            int64_t released = 0;
        };
        auto solve = [&](bool parents) {
            // Coarse steps, so SCCs are cyclic and dominance marks extended
            // labels in the bucket being walked: they stay until compaction.
            BG bg(inst.pv, Pack(ng),
                  {.bucket_steps = {2.5, 0.0},
                   .max_paths = 50,  // of millions below theta
                   .theta = 0.0,
                   .bidirectional = true,
                   .stage = Stage::Exact,
                   .release_parents = parents});
            bg.build();
            REQUIRE(bg.n_buckets() >= 1024);
            bg.update_arc_costs(reduced.data());
            Run out;
            out.paths = bg.solve();
            out.created = bg.labels_created();
            out.kept = bg.non_dominated_labels();
            out.slots = bg.label_slots();
            out.released = bg.labels_released();
            return out;
        };
        const Run off = solve(false);
        const Run on = solve(true);
        // Compaction takes out extended labels too, freed once childless,
        // which release_dominated keeps.
        CHECK(on.released > off.released);
        REQUIRE(on.paths.size() == off.paths.size());
        for (std::size_t i = 0; i < off.paths.size(); ++i) {
            CHECK(on.paths[i].arcs == off.paths[i].arcs);
            CHECK(on.paths[i].reduced_cost == off.paths[i].reduced_cost);
        }
        CHECK(on.created == off.created);
        CHECK(on.kept == off.kept);
        CHECK(on.slots <= off.slots);
    }
}

TEST_CASE("shrink_label_columns: same paths and counts, fewer column bytes (#234)") {
    using Pack = ResourcePack<NgPathResource>;
    // On by default since #249.
    CHECK(BucketGraph<Pack>::Options{}.shrink_label_columns);
    CHECK(Solver<Pack>::Options{}.shrink_label_columns);
    int64_t bytes_off = 0;
    int64_t bytes_on = 0;
    int compared = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 20; ++seed) {
                CAPTURE(bidir);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                  neighbors);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                // Two rounds of duals: the second solve starts from the
                // first's columns, trimmed or not.
                std::array<std::vector<double>, 2> reduced;
                for (auto& r : reduced) {
                    r = inst.cost_v;
                    std::vector<double> dual(n, 0.0);
                    for (int v = 1; v < n - 1; ++v) {
                        dual[v] = U(rng) * 15;
                    }
                    for (int a = 0; a < inst.pv.n_arcs; ++a) {
                        r[a] -= dual[inst.to_v[a]];
                    }
                }
                // Wide buckets, so that some hold more labels than the floor.
                const std::array<double, 2> steps = {20.0, n_main == 2 ? 20.0 : 0.0};
                using BG = BucketGraph<Pack, Exec>;
                struct Run {
                    std::vector<typename BG::Path> paths;
                    int64_t created = 0;
                    int64_t kept = 0;
                    int64_t checks = 0;
                    int64_t bytes = 0;
                };
                auto solve = [&](bool shrink, Stage stage, bool parents = false) {
                    BG bg(inst.pv, Pack(ng),
                          {.bucket_steps = steps,
                           .theta = 1e9,
                           .bidirectional = bidir,
                           .stage = stage,
                           .shrink_label_columns = shrink,
                           .release_parents = parents},
                          exec);
                    bg.build();
                    std::vector<Run> runs;
                    for (const auto& r : reduced) {
                        bg.update_arc_costs(r.data());
                        Run out;
                        out.paths = bg.solve();
                        check_cost_of_paths(bg, out.paths, false);
                        out.created = bg.labels_created();
                        out.kept = bg.non_dominated_labels();
                        out.checks = bg.dominance_checks();
                        out.bytes = bg.label_column_bytes();
                        runs.push_back(std::move(out));
                    }
                    return runs;
                };
                for (const Stage stage : {Stage::Exact, Stage::Heuristic1, Stage::Heuristic2}) {
                    CAPTURE(static_cast<int>(stage));
                    const auto off = solve(false, stage);
                    const auto on = solve(true, stage);
                    // With release_parents, compaction trims a column only
                    // after freeing its tail (#240), to the same room.
                    const auto on_rp = solve(true, stage, true);
                    for (std::size_t k = 0; k < off.size(); ++k) {
                        CAPTURE(k);
                        REQUIRE(on[k].paths.size() == off[k].paths.size());
                        REQUIRE(on_rp[k].paths.size() == off[k].paths.size());
                        for (std::size_t i = 0; i < off[k].paths.size(); ++i) {
                            CHECK(on[k].paths[i].arcs == off[k].paths[i].arcs);
                            CHECK(on[k].paths[i].reduced_cost == off[k].paths[i].reduced_cost);
                            CHECK(on_rp[k].paths[i].arcs == off[k].paths[i].arcs);
                            CHECK(on_rp[k].paths[i].reduced_cost == off[k].paths[i].reduced_cost);
                        }
                        CHECK(on[k].created == off[k].created);
                        CHECK(on[k].kept == off[k].kept);
                        CHECK(on[k].checks == off[k].checks);
                        CHECK(on_rp[k].created == off[k].created);
                        CHECK(on_rp[k].kept == off[k].kept);
                        CHECK(on_rp[k].checks == off[k].checks);
                        CHECK(on_rp[k].bytes == on[k].bytes);
                        // Only the first solve: a trimmed column regrows by
                        // doubling and may pass the untrimmed one's room.
                        if (k == 0) {
                            CHECK(on[k].bytes <= off[k].bytes);
                        }
                        bytes_off += off[k].bytes;
                        bytes_on += on[k].bytes;
                    }
                }
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);
    CHECK(compared == 120);
    CAPTURE(bytes_off);
    CAPTURE(bytes_on);
    CHECK(bytes_on < bytes_off);
}

TEST_CASE("grow_label_blocks: same paths and counts, fewer pool bytes (#235)") {
    using Pack = ResourcePack<NgPathResource>;
    // On by default since #250.
    CHECK(BucketGraph<Pack>::Options{}.grow_label_blocks);
    CHECK(Solver<Pack>::Options{}.grow_label_blocks);
    std::size_t bytes_off = 0;
    std::size_t bytes_on = 0;
    int compared = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            for (int seed = 0; seed < 20; ++seed) {
                CAPTURE(bidir);
                CAPTURE(n_main);
                CAPTURE(seed);
                RandomTwInstance inst(seed, n_main);
                const int n = inst.pv.n_vertices;
                std::vector<std::vector<int>> neighbors(n);
                for (int v = 0; v < n; ++v) {
                    neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                }
                NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                  neighbors);
                std::mt19937 rng(seed);
                std::uniform_real_distribution<double> U(0, 1);
                std::vector<double> reduced = inst.cost_v;
                for (int a = 0; a < inst.pv.n_arcs; ++a) {
                    reduced[a] -= U(rng) * 15;
                }
                using BG = BucketGraph<Pack, Exec>;
                struct Run {
                    std::vector<typename BG::Path> paths;
                    int64_t created = 0;
                    int64_t kept = 0;
                    int64_t checks = 0;
                    int64_t slots = 0;
                    std::size_t bytes = 0;
                };
                auto solve = [&](bool grow, Stage stage, bool parents) {
                    BG bg(inst.pv, Pack(ng),
                          {.theta = 1e9,
                           .bidirectional = bidir,
                           .stage = stage,
                           .release_parents = parents,
                           .grow_label_blocks = grow},
                          exec);
                    bg.build();
                    bg.update_arc_costs(reduced.data());
                    Run out;
                    out.paths = bg.solve();
                    check_cost_of_paths(bg, out.paths, false);
                    out.created = bg.labels_created();
                    out.kept = bg.non_dominated_labels();
                    out.checks = bg.dominance_checks();
                    out.slots = bg.label_slots();
                    out.bytes = bg.label_pool_bytes();
                    return out;
                };
                for (const Stage stage : {Stage::Exact, Stage::Heuristic1, Stage::Heuristic2}) {
                    CAPTURE(static_cast<int>(stage));
                    for (const bool parents : {false, true}) {
                        CAPTURE(parents);
                        const Run off = solve(false, stage, parents);
                        const Run on = solve(true, stage, parents);
                        REQUIRE(on.paths.size() == off.paths.size());
                        for (std::size_t i = 0; i < off.paths.size(); ++i) {
                            CHECK(on.paths[i].arcs == off.paths[i].arcs);
                            CHECK(on.paths[i].reduced_cost == off.paths[i].reduced_cost);
                        }
                        CHECK(on.created == off.created);
                        CHECK(on.kept == off.kept);
                        CHECK(on.checks == off.checks);
                        CHECK(on.slots == off.slots);
                        bytes_off += off.bytes;
                        bytes_on += on.bytes;
                    }
                }
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);
    CHECK(compared == 120);
    CAPTURE(bytes_off);
    CAPTURE(bytes_on);
    CHECK(bytes_on < bytes_off);
}

namespace {

/// What a solve with Options::scan_index_from must leave as it was, and the
/// bytes of the label columns, which grow only where a bucket has an index.
struct ScanIndexRun {
    std::vector<std::vector<int>> arcs;
    std::vector<double> costs;
    std::array<int64_t, 3> counts{};  // labels created and kept, dominance checks
    std::size_t bytes = 0;

    template <typename BG>
    explicit ScanIndexRun(BG& bg) {
        const auto paths = bg.solve();
        check_cost_of_paths(bg, paths, false);
        for (const auto& p : paths) {
            arcs.push_back(p.arcs);
            costs.push_back(p.reduced_cost);
        }
        counts = {bg.labels_created(), bg.non_dominated_labels(), bg.dominance_checks()};
        bytes = bg.label_column_bytes();
    }
};

}  // namespace

// The scan index (#369) answers the scan of a bucket as its cost order does:
// the same labels, checks and paths, from one label on and from the default.
TEST_CASE("scan_index_from: the same labels, checks and paths (#369)") {
    using Pack = ResourcePack<NgPathResource>;
    // Runs whose buckets had an index, by threshold and arm (mono, bidir,
    // symmetric, parallel bidir).
    std::array<std::array<int, 4>, 2> indexed{};
    int found = 0;
    auto run = [&]<typename Exec>(Exec exec, int arm) {
        const int mode = arm < 3 ? arm : 1;
        for (int seed = 0; seed < 16; ++seed) {
            CAPTURE(arm);
            CAPTURE(seed);
            PruneInstance in(seed, 1 + seed % 2, mode == 2);
            // ng sets of all sizes: every vertex remembers every other.
            for (auto& near : in.neighbors) {
                near.resize(in.pv.n_vertices);
                std::ranges::iota(near, 0);
            }
            // From fine buckets to one or two a vertex, which hold many labels.
            const double step = seed % 4 < 2 ? 6.0 : 60.0;
            auto solve = [&](std::size_t from) {
                BucketGraph<Pack, Exec> bg(in.pv, in.pack(),
                                           {.bucket_steps = {step, in.steps[1] * step},
                                            .theta = 1e9,
                                            .bidirectional = mode > 0,
                                            .symmetric = mode == 2,
                                            .stage = Stage::Exact,
                                            .scan_index_from = from},
                                           exec);
                bg.build();
                bg.update_arc_costs(in.reduced.data());
                return ScanIndexRun(bg);
            };
            const ScanIndexRun off = solve(0);
            found += off.arcs.empty() ? 0 : 1;
            for (const int k : {0, 1}) {
                CAPTURE(k);
                const ScanIndexRun on = solve(k == 0 ? 1 : 64);
                CHECK(on.arcs == off.arcs);
                CHECK(on.costs == off.costs);
                CHECK(on.counts == off.counts);
                indexed[k][arm] += on.bytes > off.bytes ? 1 : 0;
            }
        }
    };
    run(SequentialExecutor{}, 0);
    run(SequentialExecutor{}, 1);
    run(SequentialExecutor{}, 2);
    run(StdThreadExecutor{}, 3);
    CHECK(found > 40);
    for (int arm = 0; arm < 4; ++arm) {
        CAPTURE(arm);
        CHECK(indexed[0][arm] > 0);
        CHECK(indexed[1][arm] > 0);
    }
    CHECK(BucketGraph<Pack>::Options{}.scan_index_from == 64);
    CHECK(Solver<Pack>::Options{}.scan_index_from == 64);
}

// No bucket gets an index while a cut is active or in a heuristic stage. The
// graph is solved again as cuts and stage change, as column generation does:
// no labelling reads or keeps the index of the one before.
TEST_CASE("scan_index_from: off with cuts and in the heuristic stages (#369)") {
    using Res = BasicR1CResource<1>;
    using Pack = ResourcePack<NgPathResource, Res>;
    const PruneInstance in(5, 1, false);
    const NgPathResource ng(in.pv.n_vertices, in.pv.n_arcs, in.inst.from_v.data(), in.to_v.data(),
                            in.neighbors);
    const std::vector<R1VertexCut> cuts = {
        {.coefficients = {{1, 1}, {2, 1}, {3, 1}}, .denominator = 2, .memory = {4, 5}, .dual = -2}};
    auto graph = [&](std::size_t from) {
        return BucketGraph<Pack>(in.pv, Pack(ng, Res{}),
                                 {.bucket_steps = {60.0, 0.0},
                                  .theta = 1e9,
                                  .stage = Stage::Exact,
                                  .scan_index_from = from});
    };
    auto on = graph(1);
    auto off = graph(0);
    on.build();
    off.build();
    struct Step {
        Stage stage;
        bool with_cuts;
    };
    // An index is left by every exact step without cuts: one of each kind
    // follows such a step.
    const auto steps = std::to_array<Step>({{.stage = Stage::Exact, .with_cuts = true},
                                            {.stage = Stage::Exact, .with_cuts = false},
                                            {.stage = Stage::Exact, .with_cuts = false},
                                            {.stage = Stage::Heuristic1, .with_cuts = false},
                                            {.stage = Stage::Exact, .with_cuts = false},
                                            {.stage = Stage::Heuristic2, .with_cuts = false},
                                            {.stage = Stage::Exact, .with_cuts = false},
                                            {.stage = Stage::Exact, .with_cuts = true}});
    for (const Step& step : steps) {
        CAPTURE(static_cast<int>(step.stage));
        CAPTURE(step.with_cuts);
        const std::span<const R1VertexCut> active(cuts.data(), step.with_cuts ? cuts.size() : 0);
        const bool acts = step.stage == Stage::Exact && !step.with_cuts;
        for (auto* bg : {&on, &off}) {
            bg->template resource<Res>().set_cuts(active, in.pv);
            bg->update_arc_costs(in.reduced.data());
            bg->set_stage(step.stage);
        }
        const ScanIndexRun x(on);
        const ScanIndexRun y(off);
        CHECK(x.arcs == y.arcs);
        CHECK(x.costs == y.costs);
        CHECK(x.counts == y.counts);
        CHECK((x.bytes > y.bytes) == acts);
        // label_path_bounds() labels in Stage::Exact whatever the stage, and
        // goes by the cuts there are now, not by the solve before it.
        if (step.stage == Stage::Exact) {
            for (auto* bg : {&on, &off}) {
                bg->template resource<Res>().set_cuts(active.first(0), in.pv);
                bg->update_arc_costs(in.reduced.data());
                CHECK(bg->label_path_bounds(1e9));
            }
            CHECK(on.labels_created() == off.labels_created());
            CHECK(on.dominance_checks() == off.dominance_checks());
            CHECK(on.label_column_bytes() > off.label_column_bytes());
        }
    }
}

// Sets of 32 and more share the index's last group. A chain leads every path
// over vertices 0 to kDense, and between the last seven every order is open, so
// the sets there hold from about 30 to 38 vertices.
TEST_CASE("scan_index_from: ng sets past the last size group (#369)") {
    using Ng = NgSetResource<2>;
    using Pack = ResourcePack<Ng>;
    constexpr int kN = 39;
    constexpr int kDense = 30;
    std::size_t longest = 0;
    for (int seed = 0; seed < 8; ++seed) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        std::vector<int> from_v;
        std::vector<int> to_v;
        std::vector<double> cost_v;
        std::vector<double> time_v;
        auto add_arc = [&](int u, int v) {
            from_v.push_back(u);
            to_v.push_back(v);
            cost_v.push_back(U(rng) * 10 - 6);
            time_v.push_back(1 + U(rng));
        };
        for (int v = 0; v < kDense; ++v) {
            add_arc(v, v + 1);
        }
        for (int u = kDense; u < kN - 1; ++u) {
            for (int v = kDense + 1; v < kN; ++v) {
                if (u != v) {
                    add_arc(u, v);
                }
            }
        }
        const std::vector<double> lb(kN, 0.0);
        const std::vector<double> ub(kN, 100.0);
        const std::array<const double*, 1> arc_res{time_v.data()};
        const std::array<const double*, 1> v_lb{lb.data()};
        const std::array<const double*, 1> v_ub{ub.data()};
        ProblemView pv;
        pv.n_vertices = kN;
        pv.source = 0;
        pv.sink = kN - 1;
        pv.n_arcs = static_cast<int>(from_v.size());
        pv.arc_from = from_v.data();
        pv.arc_to = to_v.data();
        pv.arc_base_cost = cost_v.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = 1;
        std::vector<std::vector<int>> neighbors(kN, std::vector<int>(kN));
        for (auto& near : neighbors) {
            std::ranges::iota(near, 0);
        }
        auto solve = [&](std::size_t from) {
            BucketGraph<Pack> bg(pv, Pack(Ng(kN, pv.n_arcs, from_v.data(), to_v.data(), neighbors)),
                                 {.bucket_steps = {100.0, 0.0},
                                  .theta = 1e9,
                                  .stage = Stage::Exact,
                                  .scan_index_from = from});
            bg.build();
            bg.update_arc_costs(cost_v.data());
            return ScanIndexRun(bg);
        };
        const ScanIndexRun off = solve(0);
        const ScanIndexRun on = solve(1);
        CHECK(on.arcs == off.arcs);
        CHECK(on.costs == off.costs);
        CHECK(on.counts == off.counts);
        CHECK(on.bytes > off.bytes);
        for (const auto& arcs : off.arcs) {
            longest = std::max(longest, arcs.size());
        }
    }
    CHECK(longest > 34);
}

TEST_CASE("release_dominated, release_parents: same results with rank-1 cuts (#240)") {
    // R1C's domination cost is negative, so dominance and the frees it
    // drives differ from ng alone.
    using Res = BasicR1CResource<1>;
    using Pack = ResourcePack<NgPathResource, Res>;
    std::array<int64_t, kReleaseArms.size()> released{};
    int compared = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (int seed = 0; seed < 12; ++seed) {
            CAPTURE(bidir);
            CAPTURE(seed);
            RandomTwInstance inst(seed, 1);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            const NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(),
                                    neighbors);
            // A few 3-SRCs over the customers 1..n-2, each remembering
            // every other customer, at negative duals.
            std::mt19937 rng(seed);
            std::vector<R1VertexCut> cuts;
            for (int c = 0; c < 4; ++c) {
                std::vector<int> customers(n - 2);
                std::ranges::iota(customers, 1);
                std::ranges::shuffle(customers, rng);
                R1VertexCut cut{.coefficients = {}, .denominator = 2, .memory = {}};
                for (int i = 0; i < 3; ++i) {
                    cut.coefficients.emplace_back(customers[i], 1);
                }
                cut.memory.assign(customers.begin() + 3, customers.end());
                cut.dual = -1.0 - c;
                cuts.push_back(std::move(cut));
            }
            std::vector<double> reduced = inst.cost_v;
            std::uniform_real_distribution<double> U(0, 1);
            std::vector<double> dual(n, 0.0);
            for (int v = 1; v < n - 1; ++v) {
                dual[v] = U(rng) * 15;
            }
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                reduced[a] -= dual[inst.to_v[a]];
            }
            // Odd seeds take coarse steps: cyclic SCCs (see above).
            const std::array<double, 2> steps = {seed % 2 == 0 ? 1.0 : 6.0, 0.0};
            using BG = BucketGraph<Pack, Exec>;
            struct Run {
                std::vector<typename BG::Path> paths;
                int64_t created = 0;
                int64_t kept = 0;
                int64_t checks = 0;
                int64_t slots = 0;
                int64_t released = 0;
            };
            for (const Stage stage : {Stage::Exact, Stage::Heuristic2}) {
                CAPTURE(static_cast<int>(stage));
                std::array<Run, kReleaseArms.size()> arms;
                for (std::size_t a = 0; a < kReleaseArms.size(); ++a) {
                    BG bg(inst.pv, Pack(ng, Res{}),
                          {.bucket_steps = steps,
                           .theta = 1e9,
                           .bidirectional = bidir,
                           .stage = stage,
                           .release_dominated = kReleaseArms[a].dominated,
                           .release_parents = kReleaseArms[a].parents},
                          exec);
                    bg.template resource<Res>().set_cuts(cuts, inst.pv);
                    bg.build();
                    bg.update_arc_costs(reduced.data());
                    Run& out = arms[a];
                    out.paths = bg.solve();
                    check_cost_of_paths(bg, out.paths, false);
                    out.created = bg.labels_created();
                    out.kept = bg.non_dominated_labels();
                    out.checks = bg.dominance_checks();
                    out.slots = bg.label_slots();
                    out.released = bg.labels_released();
                    released[a] += out.released;
                }
                const Run& off = arms[0];
                for (std::size_t a = 1; a < kReleaseArms.size(); ++a) {
                    CAPTURE(a);
                    const Run& on = arms[a];
                    REQUIRE(on.paths.size() == off.paths.size());
                    for (std::size_t i = 0; i < off.paths.size(); ++i) {
                        CHECK(on.paths[i].arcs == off.paths[i].arcs);
                        CHECK(on.paths[i].reduced_cost == off.paths[i].reduced_cost);
                    }
                    CHECK(on.created == off.created);
                    CHECK(on.kept == off.kept);
                    CHECK(on.checks == off.checks);
                    CHECK(on.slots <= arms[a - 1].slots);
                    CHECK(on.released >= arms[a - 1].released);
                }
                ++compared;
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);  // parallel bidir
    CHECK(compared == 72);
    CAPTURE(released[1]);
    CAPTURE(released[2]);
    CHECK(released[2] > released[1]);
}

TEST_CASE("eager_dominance: unset follows the grid, a set value wins (#226)") {
    using detail::resolve_eager_dominance;
    // On with two main resources since #294; the rule holds with it either way.
    CHECK(kEagerDominanceOn2d);
    for (const bool on_in_2d : {false, true}) {
        CAPTURE(on_in_2d);
        CHECK_FALSE(resolve_eager_dominance(std::nullopt, 1, on_in_2d));
        CHECK(resolve_eager_dominance(std::nullopt, 2, on_in_2d) == on_in_2d);
        for (const int n_main : {1, 2}) {
            CAPTURE(n_main);
            CHECK(resolve_eager_dominance(true, n_main, on_in_2d));
            CHECK_FALSE(resolve_eager_dominance(false, n_main, on_in_2d));
        }
    }

    using Pack = ResourcePack<NgPathResource>;
    using BG = BucketGraph<Pack>;
    int sensitive = 0;  // 2D seeds where on and off label differently
    for (int n_main = 1; n_main <= 2; ++n_main) {
        const bool grid_default = n_main == 2 && kEagerDominanceOn2d;
        for (int seed = 0; seed < 20; ++seed) {
            CAPTURE(n_main);
            CAPTURE(seed);
            RandomTwInstance inst(seed, n_main);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
            const std::array<double, 2> steps = {1.0, n_main == 2 ? 1.0 : 0.0};
            struct Run {
                bool in_force;
                int64_t created;
                int64_t kept;
            };
            auto solve = [&](std::optional<bool> setting) {
                BG bg(inst.pv, Pack(ng),
                      {.bucket_steps = steps,
                       .theta = 1e9,
                       .bidirectional = true,
                       .eager_dominance = setting});
                const bool in_force = bg.eager_dominance();
                bg.build();
                bg.solve();
                CHECK(bg.exact_complete());
                return Run{.in_force = in_force,
                           .created = bg.labels_created(),
                           .kept = bg.non_dominated_labels()};
            };
            const Run unset = solve(std::nullopt);
            const Run on = solve(true);
            const Run off = solve(false);
            CHECK(unset.in_force == grid_default);
            CHECK(on.in_force);
            CHECK_FALSE(off.in_force);
            // Unset labels exactly as the grid's default set explicitly.
            const Run& same = grid_default ? on : off;
            CHECK(unset.created == same.created);
            CHECK(unset.kept == same.kept);
            if (n_main == 2 && (on.created != off.created || on.kept != off.kept)) {
                ++sensitive;
            }

            // Solver forwards the setting and the default.
            Solver<Pack> unset_solver(inst.pv, Pack(ng), {.bucket_steps = steps});
            CHECK(unset_solver.eager_dominance() == grid_default);
            Solver<Pack> set_solver(inst.pv, Pack(ng),
                                    {.bucket_steps = steps, .eager_dominance = !grid_default});
            CHECK(set_solver.eager_dominance() == !grid_default);
        }
    }
    CHECK(sensitive > 0);
}

TEST_CASE("eager and join dominance: R1C's cost, against the brute force (#222, #321)") {
    // R1C adds a domination cost: a label dominates one in another bucket
    // only when cheaper by the duals of the cuts it is behind on.
    using Res = BasicR1CResource<1>;
    using Pack = ResourcePack<Res>;
    int checked = 0;
    int64_t marked = 0;
    for (unsigned seed = 1; seed <= 8; ++seed) {
        const LocalR1CInstance inst(seed, 1, 120);
        const double want = inst.brute_force_min();
        // Mono, then bidirectional, with eager dominance; then the check
        // before the join instead.
        for (int arm = 0; arm < 3; ++arm) {
            CAPTURE(seed);
            CAPTURE(arm);
            const bool eager = arm < 2;
            Solver<Pack> solver(inst.pv, Pack{Res{}},
                                {.bucket_steps = {1.0, 0.0},
                                 .bidirectional = arm > 0,
                                 .theta = 1e9,
                                 .eager_dominance = eager,
                                 .join_dominance = !eager});
            solver.template resource<Res>().set_cuts(inst.vertex_cuts, inst.pv);
            solver.build();
            solver.set_stage(Stage::Exact);
            double best = INF;
            for (const auto& p : solver.solve()) {
                CHECK(p.reduced_cost == approx(inst.reduced_cost(p.arcs)));
                best = std::min(best, p.reduced_cost);
            }
            CHECK((eager ? solver.join_dominated_labels() : 0) == 0);
            marked += solver.join_dominated_labels();
            if (want < 0.0) {
                CHECK(best == approx(want));
                ++checked;
            }
        }
    }
    CHECK(checked >= 6);
    CHECK(marked > 0);
}

// A solve's paths as (reduced cost, arcs), sorted, so two solves compare
// whatever order their buckets give them in.
using NgPathKey = std::pair<double, std::vector<int>>;

template <typename Ng, typename Exec>
static std::vector<NgPathKey> ng_solve_keys(const RandomTwInstance& inst,
                                            const std::vector<std::vector<int>>& neighbors,
                                            const std::vector<double>& reduced, int n_main,
                                            bool bidir, bool eager, Exec exec) {
    using Pack = ResourcePack<Ng>;
    BucketGraph<Pack, Exec> bg(inst.pv,
                               Pack(Ng(inst.pv.n_vertices, inst.pv.n_arcs, inst.from_v.data(),
                                       inst.to_v.data(), neighbors)),
                               {.bucket_steps = {2.0, n_main == 2 ? 2.0 : 0.0},
                                .theta = 1e9,
                                .bidirectional = bidir,
                                .eager_dominance = eager},
                               exec);
    bg.build();
    bg.update_arc_costs(reduced.data());
    auto paths = bg.solve();
    CHECK(bg.exact_complete());
    std::vector<NgPathKey> keys;
    keys.reserve(paths.size());
    for (const auto& p : paths) {
        keys.emplace_back(p.reduced_cost, p.arcs);
    }
    std::ranges::sort(keys);
    return keys;
}

// Duals on the customers make cycles negative, which ng must cut.
static std::vector<double> ng_reduced_costs(const RandomTwInstance& inst, int seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> U(0, 1);
    const int n = inst.pv.n_vertices;
    std::vector<double> dual(n, 0.0);
    for (int v = 1; v < n - 1; ++v) {
        dual[v] = U(rng) * 15;
    }
    std::vector<double> reduced(inst.cost_v);
    for (int a = 0; a < inst.pv.n_arcs; ++a) {
        reduced[a] -= dual[inst.to_v[a]];
    }
    return reduced;
}

// The global ng set is the local remap in another form (#223): with the same
// ng sets every solve, mono, bidir and parallel bidir on a 1D and a 2D grid,
// returns the same paths at the same costs, through the batch insert as well
// (the BucketGraph default stage is Exact), with and without eager dominance.
TEST_CASE("NgSetResource solves as NgPathResource does (#223)") {
    int compared = 0;
    int n_paths = 0;
    auto run = [&]<typename Exec>(Exec exec, bool bidir) {
        for (bool eager : {false, true}) {
            for (int n_main = 1; n_main <= 2; ++n_main) {
                for (int seed = 0; seed < 60; ++seed) {
                    CAPTURE(bidir);
                    CAPTURE(eager);
                    CAPTURE(n_main);
                    CAPTURE(seed);
                    RandomTwInstance inst(seed, n_main);
                    const int n = inst.pv.n_vertices;
                    std::vector<std::vector<int>> neighbors(n);
                    for (int v = 0; v < n; ++v) {
                        neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
                    }
                    const auto reduced = ng_reduced_costs(inst, seed);
                    const auto ref = ng_solve_keys<NgPathResource>(inst, neighbors, reduced, n_main,
                                                                   bidir, eager, exec);
                    CHECK(ng_solve_keys<NgSetResource<1>>(inst, neighbors, reduced, n_main, bidir,
                                                          eager, exec) == ref);
                    CHECK(ng_solve_keys<NgSetResource<2>>(inst, neighbors, reduced, n_main, bidir,
                                                          eager, exec) == ref);
                    n_paths += static_cast<int>(ref.size());
                    ++compared;
                }
            }
        }
    };
    run(SequentialExecutor{}, false);
    run(SequentialExecutor{}, true);
    run(StdThreadExecutor{}, true);  // parallel bidir
    CHECK(compared == 720);
    CHECK(n_paths > 2000);
}

// Past 64 vertices the second word holds memories: ng sets that cross the
// word boundary, on a capacity-limited instance of 90 vertices.
TEST_CASE("NgSetResource<2> solves as NgPathResource does past 64 vertices (#223)") {
    constexpr int kN = 90;
    for (int n_main = 1; n_main <= 2; ++n_main) {
        for (bool bidir : {false, true}) {
            CAPTURE(n_main);
            CAPTURE(bidir);
            RandomTwInstance inst(5, n_main, kN);
            std::vector<std::vector<int>> neighbors(kN);
            for (int v = 0; v < kN; ++v) {
                for (int k = 0; k < 8; ++k) {
                    neighbors[v].push_back((v + k) % kN);
                }
            }
            const auto reduced = ng_reduced_costs(inst, 5);
            const bool eager = bidir;  // eager dominance on the bidir solves
            const auto ref = ng_solve_keys<NgPathResource>(inst, neighbors, reduced, n_main, bidir,
                                                           eager, SequentialExecutor{});
            CHECK(!ref.empty());
            CHECK(ng_solve_keys<NgSetResource<2>>(inst, neighbors, reduced, n_main, bidir, eager,
                                                  SequentialExecutor{}) == ref);
            CHECK_THROWS_AS(NgSetResource<1>(kN, inst.pv.n_arcs, inst.from_v.data(),
                                             inst.to_v.data(), neighbors),
                            std::invalid_argument);
        }
    }
}

TEST_CASE("concurrent_setup: same SCCs, completion bounds and results (#257)") {
    // Each direction's SCCs and completion bounds under one parallel_invoke
    // must match fw then bw: the same SCC ids and order, the same bounds,
    // paths, elimination and fixing. Coarse steps give cyclic SCCs (checked
    // below), and every arc not into the sink has a negative reduced cost,
    // so each holds a negative cycle: time, which every arc consumes, bounds
    // its laps, and its completions come from lap_shortest_paths (#121).
    using Pack = ResourcePack<NgPathResource>;
    int cyclic_runs = 0;
    auto run = [&cyclic_runs]<typename Exec>(
                   Exec exec, const RandomTwInstance& inst, const NgPathResource& ng,
                   const std::vector<double>& reduced, Stage stage, bool parallel_bidir) {
        using BG = BucketGraph<Pack, Exec>;
        struct Run {
            std::vector<int> fw_scc, bw_scc, fw_order, bw_order;
            std::vector<double> fw_comp, bw_comp;
            std::vector<typename BG::Path> paths;
            int64_t eliminated = 0;
            int fixed = 0;
            int cyclic = 0;
        };
        auto solve = [&](bool concurrent) {
            BG bg(inst.pv, Pack(ng),
                  {.bucket_steps = {4.0, 0.0},
                   .max_paths = 20,
                   .theta = 0.0,
                   .bidirectional = true,
                   .parallel_bidir = parallel_bidir,
                   .stage = stage,
                   .max_enum_labels = 20000,  // a cut enumeration is still deterministic
                   .concurrent_setup = concurrent},
                  exec);
            bg.build();
            bg.update_arc_costs(reduced.data());
            Run out;
            const auto copy = [](auto span) { return std::vector(span.begin(), span.end()); };
            out.fw_scc = copy(bg.bucket_scc_ids(Direction::Forward));
            out.bw_scc = copy(bg.bucket_scc_ids(Direction::Backward));
            out.fw_order = copy(bg.scc_order(Direction::Forward));
            out.bw_order = copy(bg.scc_order(Direction::Backward));
            out.cyclic =
                bg.n_cyclic_sccs(Direction::Forward) + bg.n_cyclic_sccs(Direction::Backward);
            out.paths = bg.solve();
            out.fw_comp = copy(bg.completion_bounds(Direction::Forward));
            out.bw_comp = copy(bg.completion_bounds(Direction::Backward));
            if (stage != Stage::Enumerate) {
                bg.eliminate_arcs(50.0);
                bg.fix_buckets(50.0);
                out.eliminated = bg.eliminated_bucket_arcs();
                out.fixed = bg.n_fixed_buckets();
            }
            return out;
        };
        const Run off = solve(false);
        const Run on = solve(true);
        CHECK(on.fw_scc == off.fw_scc);
        CHECK(on.bw_scc == off.bw_scc);
        CHECK(on.fw_order == off.fw_order);
        CHECK(on.bw_order == off.bw_order);
        REQUIRE_FALSE(off.fw_comp.empty());
        REQUIRE_FALSE(off.bw_comp.empty());
        CHECK(on.fw_comp == off.fw_comp);
        CHECK(on.bw_comp == off.bw_comp);
        REQUIRE(on.paths.size() == off.paths.size());
        for (std::size_t i = 0; i < off.paths.size(); ++i) {
            CHECK(on.paths[i].reduced_cost == off.paths[i].reduced_cost);
            CHECK(on.paths[i].arcs == off.paths[i].arcs);
        }
        CHECK(on.eliminated == off.eliminated);
        CHECK(on.fixed == off.fixed);
        cyclic_runs += static_cast<int>(off.cyclic > 0);
    };
    ThreadPool pool(2);
    for (int seed = 0; seed < 6; ++seed) {
        CAPTURE(seed);
        RandomTwInstance inst(seed, 1, 25);
        const int n = inst.pv.n_vertices;
        std::vector<std::vector<int>> neighbors(n);
        for (int v = 0; v < n; ++v) {
            neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
        }
        NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
        std::vector<double> reduced = inst.cost_v;
        for (int a = 0; a < inst.pv.n_arcs; ++a) {
            if (inst.to_v[a] != n - 1) {
                reduced[a] -= 15.0;  // past the longest arc, hypot(10, 10)
                REQUIRE(reduced[a] < 0.0);
                REQUIRE(inst.time_v[a] > 0.0);
            }
        }
        for (Stage stage : {Stage::Exact, Stage::Heuristic2, Stage::Enumerate}) {
            for (bool parallel_bidir : {false, true}) {
                CAPTURE(static_cast<int>(stage));
                CAPTURE(parallel_bidir);
                run(StdThreadExecutor{}, inst, ng, reduced, stage, parallel_bidir);
                run(ThreadPoolExecutor(pool), inst, ng, reduced, stage, parallel_bidir);
            }
        }
    }
    CHECK(cyclic_runs > 0);
    CHECK(BucketGraph<Pack>::Options{}.concurrent_setup);  // on by default (#367)
    CHECK(Solver<Pack>::Options{}.concurrent_setup);
}

TEST_CASE("arc_costs_at_build: same arc costs and results (#258)") {
    // With the option build() lays every bucket arc at the current costs and
    // the first solve skips the refresh; what each solve reads must be as
    // with it off: every bucket and jump arc's cost, the paths, elimination
    // and fixing. Reduced costs are set before the build (laid then), after
    // it (refreshed by the solve) or not at all (the base costs), then
    // changed before a rebuild, and a reset_elimination() follows (#175).
    using Pack = ResourcePack<NgPathResource>;
    using BG = BucketGraph<Pack>;
    enum class Costs : std::uint8_t { None, BeforeBuild, AfterBuild };
    struct Run {
        std::vector<double> arc_costs;  // bucket then jump arcs, fw then bw
        std::vector<std::vector<int>> paths;
        std::vector<double> path_costs;
        int64_t eliminated = 0;
        int fixed = 0;
        int n_jump = 0;
        bool operator==(const Run&) const = default;
    };
    // Every arc's cost, CHECKed against `current`, the costs it must have.
    const auto arc_costs = [](const BG& bg, const double* current, int* n_jump = nullptr) {
        std::vector<double> out;
        int stale = 0;
        for (Direction dir : {Direction::Forward, Direction::Backward}) {
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                for (const auto& ba : bg.bucket_arcs(bi, dir)) {
                    stale += static_cast<int>(ba.cost != current[ba.arc_id]);
                    out.push_back(ba.cost);
                }
                for (const auto& ja : bg.jump_arcs(bi, dir)) {
                    stale += static_cast<int>(ja.cost != current[ja.arc_id]);
                    out.push_back(ja.cost);
                    if (n_jump != nullptr) {
                        ++*n_jump;
                    }
                }
            }
        }
        CHECK(stale == 0);
        return out;
    };
    int jump_runs = 0;
    for (int seed = 0; seed < 4; ++seed) {
        for (int n_main : {1, 2}) {
            RandomTwInstance inst(seed, n_main, 16);
            const int n = inst.pv.n_vertices;
            std::vector<std::vector<int>> neighbors(n);
            for (int v = 0; v < n; ++v) {
                neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
            }
            NgPathResource ng(n, inst.pv.n_arcs, inst.from_v.data(), inst.to_v.data(), neighbors);
            std::vector<double> reduced = inst.cost_v;
            for (int a = 0; a < inst.pv.n_arcs; ++a) {
                if (inst.to_v[a] != n - 1) {
                    reduced[a] -= 15.0;  // past the longest arc, hypot(10, 10)
                }
            }
            std::vector<double> reduced2 = reduced;
            for (double& c : reduced2) {
                c += 4.0;
            }
            for (bool bidir : {false, true}) {
                for (Costs costs : {Costs::None, Costs::BeforeBuild, Costs::AfterBuild}) {
                    CAPTURE(seed);
                    CAPTURE(n_main);
                    CAPTURE(bidir);
                    CAPTURE(static_cast<int>(costs));
                    auto solve = [&](bool at_build) {
                        BG bg(inst.pv, Pack(ng),
                              {.max_paths = 20,
                               .theta = 0.0,
                               .bidirectional = bidir,
                               .stage = Stage::Exact,
                               .completion_prune = false,  // elimination below is over theta
                               .arc_costs_at_build = at_build});
                        std::vector<Run> runs;
                        const double* current = inst.cost_v.data();
                        const auto record = [&] {
                            Run r;
                            for (const auto& p : bg.solve()) {
                                r.paths.push_back(p.arcs);
                                r.path_costs.push_back(p.reduced_cost);
                            }
                            r.arc_costs = arc_costs(bg, current, &r.n_jump);
                            bg.eliminate_arcs(50.0);
                            bg.fix_buckets(50.0);
                            r.eliminated = bg.eliminated_bucket_arcs();
                            r.fixed = bg.n_fixed_buckets();
                            runs.push_back(std::move(r));
                        };
                        if (costs == Costs::BeforeBuild) {
                            bg.update_arc_costs(reduced.data());
                            current = reduced.data();
                        }
                        // Laid at the current costs, or with the option off at the
                        // base ones (#379).
                        const auto check_laid = [&] {
                            (void)arc_costs(bg, at_build ? current : inst.cost_v.data());
                        };
                        bg.build();
                        check_laid();
                        if (costs == Costs::AfterBuild) {
                            bg.update_arc_costs(reduced.data());
                            current = reduced.data();
                        }
                        record();
                        record();  // after elimination: jump arcs
                        bg.update_arc_costs(reduced2.data());
                        current = reduced2.data();
                        bg.build();
                        check_laid();
                        record();
                        bg.reset_elimination();
                        check_laid();
                        record();
                        return runs;
                    };
                    const std::vector<Run> off = solve(false);
                    const std::vector<Run> on = solve(true);
                    REQUIRE(on.size() == off.size());
                    for (std::size_t i = 0; i < off.size(); ++i) {
                        CAPTURE(i);
                        CHECK(on[i] == off[i]);
                    }
                    jump_runs += static_cast<int>(off[1].n_jump > 0);
                }
            }
        }
    }
    CHECK(jump_runs > 0);                           // some elimination left jump arcs to check
    CHECK_FALSE(BG::Options{}.arc_costs_at_build);  // off by default (#379)
    CHECK_FALSE(Solver<Pack>::Options{}.arc_costs_at_build);
}

TEST_CASE("arc_costs_at_build: the first solve after build() does not refresh (#258)") {
    // Shown by a change made in place after build() with no
    // update_arc_costs(), which the contract leaves unseen: off, the first
    // solve's refresh still picks it up; on, there is none, and every arc
    // keeps the cost build() laid.
    RandomTwInstance inst(0, 1, 16);
    for (bool bidir : {false, true}) {
        for (bool at_build : {false, true}) {
            CAPTURE(bidir);
            CAPTURE(at_build);
            std::vector<double> rc = inst.cost_v;
            BucketGraph<ResourcePack<>> bg(
                inst.pv, ResourcePack<>{},
                {.bidirectional = bidir, .stage = Stage::Exact, .arc_costs_at_build = at_build});
            bg.update_arc_costs(rc.data());
            bg.build();
            const std::vector<double> laid = rc;
            for (double& c : rc) {
                c -= 1.0;
            }
            (void)bg.solve();
            const std::vector<double>& expected = at_build ? laid : rc;
            int arcs = 0;
            int other = 0;
            for (Direction dir : {Direction::Forward, Direction::Backward}) {
                for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                    for (const auto& ba : bg.bucket_arcs(bi, dir)) {
                        ++arcs;
                        other += static_cast<int>(ba.cost != expected[ba.arc_id]);
                    }
                }
            }
            REQUIRE(arcs > 0);
            CHECK(other == 0);
        }
    }
}

TEST_CASE("scc_c_best: same bounds, counts and results, solve after solve (#339)") {
    // Updating c_best and the vertex minima from the SCC's own buckets must
    // match the walk over the whole vertex: every bucket's bound, the label
    // and check counts, the paths, elimination and fixing, in every mode and
    // stage. The second solve's costs are higher, so a vertex minimum left
    // from the first would be too low, and sequential bidir would keep fw
    // labels its prune past the midpoint drops; the third solves after
    // elimination, the fourth on a grid rebuilt with per-vertex steps. The
    // coarse steps put several buckets of one vertex in one SCC (checked
    // below), so their order in it matters.
    using Pack = ResourcePack<NgPathResource>;
    enum class Mode : std::uint8_t { Mono, Bidir, Symmetric };
    int same_vertex_runs = 0;
    int cost_sensitive = 0;
    struct Run {
        std::vector<double> c_best;  // each bucket's fw and bw
        std::vector<std::vector<int>> paths;
        std::vector<double> path_costs;
        int64_t created = 0;
        int64_t kept = 0;
        int64_t checks = 0;
        int64_t eliminated = 0;
        int fixed = 0;
        bool operator==(const Run&) const = default;
    };
    // Whether some fw SCC holds two buckets of one vertex.
    const auto shares_vertex = [](const auto& bg) {
        const auto scc = bg.bucket_scc_ids(Direction::Forward);
        std::set<std::pair<int, int>> seen;
        for (int bi = 0; bi < bg.n_buckets(); ++bi) {
            if (!seen.emplace(scc[bi], bg.bucket(bi).vertex).second) {
                return true;
            }
        }
        return false;
    };
    auto run = [&]<typename Exec>(Exec exec, Mode mode, Stage stage, int n_main, int seed) {
        CAPTURE(static_cast<int>(mode));
        CAPTURE(static_cast<int>(stage));
        CAPTURE(n_main);
        CAPTURE(seed);
        RandomTwInstance inst(seed, n_main, 14);
        const int n = inst.pv.n_vertices;
        ProblemView pv = inst.pv;
        std::vector<int> to_v = inst.to_v;
        if (mode == Mode::Symmetric) {
            // One depot, equal windows and symmetric loads; the times and
            // costs are symmetric already.
            std::ranges::fill(inst.lb0, 0.0);
            std::ranges::fill(inst.ub0, 60.0);
            std::vector<double> dem(n, 0.0);
            for (int a = 0; a < pv.n_arcs; ++a) {
                dem[to_v[a]] = inst.load_v[a];
            }
            for (int a = 0; a < pv.n_arcs; ++a) {
                inst.load_v[a] = (dem[inst.from_v[a]] + dem[to_v[a]]) / 2;
            }
            std::ranges::replace(to_v, n - 1, 0);
            pv.sink = 0;
            pv.arc_to = to_v.data();
        }
        std::vector<std::vector<int>> neighbors(n);
        for (int v = 0; v < n; ++v) {
            neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
        }
        const NgPathResource ng(n, pv.n_arcs, inst.from_v.data(), to_v.data(), neighbors);
        // Each arc takes half of each end's dual: symmetric.
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> U(0, 1);
        std::vector<double> dual(n, 0.0);
        for (int v = 1; v < n - 1; ++v) {
            dual[v] = U(rng) * 15;
        }
        std::vector<double> reduced = inst.cost_v;
        for (int a = 0; a < pv.n_arcs; ++a) {
            reduced[a] -= (dual[inst.from_v[a]] + dual[to_v[a]]) / 2;
        }
        // The base costs, without the duals: far higher, near theta.
        const std::vector<double>& reduced2 = inst.cost_v;
        std::vector<std::array<double, 2>> vertex_steps(n);
        for (int v = 0; v < n; ++v) {
            vertex_steps[v] = {1.0 + v % 4, n_main == 2 ? 1.0 + v % 3 : 0.0};
        }
        if (mode == Mode::Symmetric) {
            std::ranges::fill(vertex_steps, std::array{3.0, n_main == 2 ? 1.0 : 0.0});
        }
        for (double step : {0.5, 6.0}) {
            CAPTURE(step);
            bool same_vertex = false;
            auto solve = [&](bool scc_c_best) {
                BucketGraph<Pack, Exec> bg(pv, Pack(ng),
                                           {.bucket_steps = {step, n_main == 2 ? 2.0 : 0.0},
                                            .max_paths = 50,
                                            .theta = 0.0,
                                            .bidirectional = mode != Mode::Mono,
                                            .symmetric = mode == Mode::Symmetric,
                                            .stage = stage,
                                            .max_enum_labels = 5000,
                                            .scc_c_best = scc_c_best},
                                           exec);
                bg.build();
                same_vertex = shares_vertex(bg);
                std::vector<Run> runs;
                const auto record = [&] {
                    Run r;
                    for (const auto& p : bg.solve()) {
                        r.paths.push_back(p.arcs);
                        r.path_costs.push_back(p.reduced_cost);
                    }
                    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                        r.c_best.push_back(bg.c_best(bi));
                        r.c_best.push_back(bg.bw_c_best(bi));
                    }
                    r.created = bg.labels_created();
                    r.kept = bg.non_dominated_labels();
                    r.checks = bg.dominance_checks();
                    if (stage == Stage::Exact) {
                        bg.eliminate_arcs(5.0);
                        bg.fix_buckets(5.0);
                    }
                    r.eliminated = bg.eliminated_bucket_arcs();
                    r.fixed = bg.n_fixed_buckets();
                    runs.push_back(std::move(r));
                };
                bg.update_arc_costs(reduced.data());
                record();
                bg.reset_elimination();
                bg.update_arc_costs(reduced2.data());
                record();
                record();
                bg.set_vertex_bucket_steps(vertex_steps);
                bg.build();
                record();
                return runs;
            };
            const std::vector<Run> off = solve(false);
            const std::vector<Run> on = solve(true);
            REQUIRE(on.size() == off.size());
            for (std::size_t i = 0; i < off.size(); ++i) {
                CAPTURE(i);
                CHECK(on[i] == off[i]);
            }
            same_vertex_runs += static_cast<int>(same_vertex);
            cost_sensitive += static_cast<int>(off[0].created != off[1].created);
        }
    };
    for (Stage stage : {Stage::Exact, Stage::Heuristic1, Stage::Heuristic2, Stage::Enumerate}) {
        for (int n_main : {1, 2}) {
            for (int seed = 0; seed < (stage == Stage::Exact ? 20 : 5); ++seed) {
                for (Mode mode : {Mode::Mono, Mode::Bidir, Mode::Symmetric}) {
                    run(SequentialExecutor{}, mode, stage, n_main, seed);
                }
                run(StdThreadExecutor{}, Mode::Bidir, stage, n_main, seed);  // parallel bidir
            }
        }
    }
    CHECK(same_vertex_runs > 0);
    CHECK(cost_sensitive > 0);
}

TEST_CASE("skip_batch_sorts: same labels, checks and paths, solve after solve (#352)") {
    // The labels one extension step makes come in arc order. Shuffled arcs put
    // them out of bucket order, parallel ones (cheaper but longer) put several
    // in one bucket, and more than 16 in a batch, and the jump arcs of the
    // solves after elimination bring in more of a vertex. No two costs tie, so
    // the runs must agree exactly, in every mode, on both grids, with eager
    // dominance on and off.
    using Pack = ResourcePack<NgPathResource>;
    enum class Mode : std::uint8_t { Mono, Bidir, Symmetric };
    struct Run {
        std::vector<std::vector<int>> paths;
        std::vector<double> path_costs;
        int64_t created = 0;
        int64_t kept = 0;
        int64_t checks = 0;
        int64_t extended_dominated = 0;
        int64_t eliminated = 0;
        int fixed = 0;
        bool operator==(const Run&) const = default;
    };
    int64_t jump_arcs = 0;
    std::size_t n_paths = 0;
    auto run = [&]<typename Exec>(Exec exec, Mode mode, int n_main, bool eager, int seed) {
        CAPTURE(static_cast<int>(mode));
        CAPTURE(n_main);
        CAPTURE(eager);
        CAPTURE(seed);
        RandomTwInstance inst(seed, n_main, 16);
        const int n = inst.pv.n_vertices;
        ProblemView pv = inst.pv;
        std::vector<double> dem(n, 0.0);
        for (int a = 0; a < pv.n_arcs; ++a) {
            dem[inst.to_v[a]] = inst.load_v[a];
        }
        if (mode == Mode::Symmetric) {  // one depot, equal windows, loads halved
            std::ranges::fill(inst.lb0, 0.0);
            std::ranges::fill(inst.ub0, 60.0);
            for (int a = 0; a < pv.n_arcs; ++a) {
                inst.load_v[a] = (dem[inst.from_v[a]] + dem[inst.to_v[a]]) / 2;
            }
            std::ranges::replace(inst.to_v, n - 1, 0);
            pv.sink = 0;
        }
        // Two of three pairs of ends get a second arc, the same both ways.
        std::vector<int> order;
        for (int a = 0; a < pv.n_arcs; ++a) {
            order.push_back(a);
            if ((inst.from_v[a] + inst.to_v[a]) % 3 != 0) {
                order.push_back(pv.n_arcs + a);
            }
        }
        std::mt19937 rng(seed);
        std::ranges::shuffle(order, rng);
        std::vector<int> from;
        std::vector<int> to;
        std::vector<double> cost;
        std::vector<double> time;
        std::vector<double> load;
        for (int k : order) {
            const int a = k % pv.n_arcs;
            const bool second = k >= pv.n_arcs;
            from.push_back(inst.from_v[a]);
            to.push_back(inst.to_v[a]);
            cost.push_back(inst.cost_v[a] - (second ? 0.3 * inst.time_v[a] : 0.0));
            time.push_back(inst.time_v[a] * (second ? 1.2 : 1.0));
            load.push_back(inst.load_v[a]);
        }
        const std::array<const double*, 2> arc_res{time.data(), load.data()};
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.arc_resource = arc_res.data();
        std::vector<std::vector<int>> neighbors(n);
        for (int v = 0; v < n; ++v) {
            neighbors[v] = {v, (v + 1) % n, (v + 2) % n};
        }
        const NgPathResource ng(n, pv.n_arcs, from.data(), to.data(), neighbors);
        auto solve = [&](bool skip) {
            BucketGraph<Pack, Exec> bg(pv, Pack(ng),
                                       {.bucket_steps = {3.0, n_main == 2 ? 2.0 : 0.0},
                                        .max_paths = 50,
                                        .theta = 0.0,
                                        .bidirectional = mode != Mode::Mono,
                                        .symmetric = mode == Mode::Symmetric,
                                        .stage = Stage::Exact,
                                        .eager_dominance = eager,
                                        .completion_prune = false,  // cuts over theta below
                                        .skip_batch_sorts = skip},
                                       exec);
            bg.build();
            std::vector<Run> runs;
            for (int i = 0; i < 3; ++i) {
                Run r;
                for (const auto& p : bg.solve()) {
                    r.paths.push_back(p.arcs);
                    r.path_costs.push_back(p.reduced_cost);
                }
                r.created = bg.labels_created();
                r.kept = bg.non_dominated_labels();
                r.checks = bg.dominance_checks();
                r.extended_dominated = bg.dominated_after_extension(Direction::Forward) +
                                       bg.dominated_after_extension(Direction::Backward);
                bg.eliminate_arcs(5.0);
                bg.fix_buckets(5.0);
                r.eliminated = bg.eliminated_bucket_arcs();
                r.fixed = bg.n_fixed_buckets();
                runs.push_back(std::move(r));
            }
            for (int bi = 0; bi < bg.n_buckets(); ++bi) {
                jump_arcs += std::ssize(bg.jump_arcs(bi, Direction::Forward));
            }
            return runs;
        };
        const std::vector<Run> off = solve(false);
        const std::vector<Run> on = solve(true);
        REQUIRE(on.size() == off.size());
        for (std::size_t i = 0; i < off.size(); ++i) {
            CAPTURE(i);
            CHECK(on[i] == off[i]);
            n_paths += off[i].paths.size();
        }
    };
    for (int n_main : {1, 2}) {
        for (bool eager : {false, true}) {
            for (int seed = 0; seed < 10; ++seed) {
                for (Mode mode : {Mode::Mono, Mode::Bidir, Mode::Symmetric}) {
                    run(SequentialExecutor{}, mode, n_main, eager, seed);
                }
                run(StdThreadExecutor{}, Mode::Bidir, n_main, eager, seed);  // parallel bidir
            }
        }
    }
    CHECK(jump_arcs > 0);
    CHECK(n_paths > 0);
}

TEST_CASE("Symmetric mode returns no empty depot path under a positive theta (#263)") {
    // Depot 0 (source == sink) and vertex 1: the one tour is 0→1→0 at 28.
    // The start label at the depot costs 0, and was returned as a path []
    // whenever theta > 0.
    int from[] = {0, 1};
    int to[] = {1, 0};
    double cost[] = {14.0, 14.0};
    double time_d[] = {1.0, 1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {14.0, 14.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 2;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    for (double theta : {27.125, 30.0}) {
        CAPTURE(theta);
        BucketGraph<EmptyPack> bg(
            pv, EmptyPack{},
            {.theta = theta, .bidirectional = true, .symmetric = true, .stage = Stage::Exact});
        bg.build();
        const auto paths = bg.solve();
        for (const auto& p : paths) {
            CHECK(!p.arcs.empty());
        }
        CHECK(paths.size() == (theta > 28.0 ? 1U : 0U));
    }
}

TEST_CASE("Symmetric 2D solve after save_warm_labels returns each tour once (#266)") {
    // Depot 2 (source == sink), vertices 0 and 1; tours 2→0→2 at 12 and
    // 2→1→2 at 38. A 2048-byte memory cap stops labelling before it extends
    // the warm labels; warm injection extended them along their warm arcs
    // without marking them extended, so the join took the start label
    // across 2→0 and the label at 0 across 0→2, each besides the warm sink
    // label: one tour three times.
    int from[] = {0, 2, 1, 2};
    int to[] = {2, 0, 2, 1};
    double cost[] = {6.0, 6.0, 19.0, 19.0};
    double r0[] = {1.0, 1.0, 2.0, 2.0};
    double r1[] = {0.0, 0.0, 0.0, 0.0};
    double lb[] = {0.0, 0.0, 0.0};
    double ub0[] = {11.0, 11.0, 11.0};
    double ub1[] = {7.0, 7.0, 7.0};
    const double* arc_res[] = {r0, r1};
    const double* v_lb[] = {lb, lb};
    const double* v_ub[] = {ub0, ub1};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 2;
    pv.sink = 2;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 2;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 2;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.theta = 15.125,
                               .bidirectional = true,
                               .symmetric = true,
                               .parallel_bidir = false,
                               .stage = Stage::Exact,
                               .max_label_bytes = 2048,
                               .grow_label_blocks = false});
    bg.build();
    const auto first = bg.solve();
    REQUIRE(first.size() == 1);
    CHECK(first[0].reduced_cost == approx(12.0));
    bg.save_warm_labels(0.7);
    const auto second = bg.solve();
    CHECK(bg.memory_cap_hit());
    REQUIRE(second.size() == 1);
    CHECK(second[0].arcs == std::vector<int>{1, 0});
    CHECK(second[0].reduced_cost == approx(12.0));
}

TEST_CASE("Capped solve after save_warm_labels returns each path once (#275)") {
    // Customers 1 and 2 form a cycle, so they share an SCC, which the cap
    // leaves with labels unextended. The sink labels are the cheapest, so
    // save_warm_labels keeps some whose prefixes it does not save. Those
    // prefixes were not inserted, labelling made its own label of the same
    // walk, the cap left it unextended, and the join took it across the arc
    // to the sink besides the warm sink label.
    int from[] = {0, 0, 1, 2, 1, 2};
    int to[] = {1, 2, 2, 1, 3, 3};
    double cost[] = {10.0, 10.0, -1.0, -1.0, -20.0, -20.0};
    double r0[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double lb[] = {0.0, 0.0, 0.0, 0.0};
    double ub[] = {12.0, 12.0, 12.0, 12.0};
    const double* arc_res[] = {r0};
    const double* v_lb[] = {lb};
    const double* v_ub[] = {ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = 6;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {12.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .parallel_bidir = false,
                               .stage = Stage::Exact,
                               .max_scc_labels = 3});
    bg.build();
    (void)bg.solve();
    bg.save_warm_labels(0.5);
    const auto paths = bg.solve();
    CHECK(bg.label_cap_hit());
    REQUIRE(!paths.empty());
    std::set<std::vector<int>> distinct;
    for (const auto& p : paths) {
        CAPTURE(p.arcs);
        CHECK(distinct.insert(p.arcs).second);
    }
}

TEST_CASE("Capped solve returns a path once when its warm label is dominated (#275)") {
    // The warm label of 0→1→2→1 is dominated by 0→1, in another bucket of the
    // vertex, and a label so marked dominates none. Labelling then made a
    // second label of the walk, the cap left it unextended, and the join took
    // it across the arcs its warm children had already taken. So labelling
    // must not extend a warm parent along its warm arc again.
    int from[] = {0, 1, 1, 2, 2};
    int to[] = {1, 2, 3, 1, 3};
    double cost[] = {3.0, -1.0, -14.0, -2.0, -7.0};
    double next_cost[] = {-3.0, 0.0, -9.0, 3.0, -15.0};
    double r0[] = {3.0, 3.0, 3.0, 0.0, 1.0};
    double lb[] = {0.0, 0.0, 0.0, 0.0};
    double ub[] = {12.0, 12.0, 12.0, 12.0};
    const double* arc_res[] = {r0};
    const double* v_lb[] = {lb};
    const double* v_ub[] = {ub};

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

    BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                              {.bucket_steps = {4.0, 1.0},
                               .theta = 1e9,
                               .bidirectional = true,
                               .parallel_bidir = false,
                               .stage = Stage::Exact,
                               .max_scc_labels = 2});
    bg.build();
    (void)bg.solve();
    bg.save_warm_labels(0.7);
    bg.update_arc_costs(next_cost);
    const auto paths = bg.solve();
    CHECK(bg.label_cap_hit());
    REQUIRE(!paths.empty());
    std::set<std::vector<int>> distinct;
    for (const auto& p : paths) {
        CAPTURE(p.arcs);
        CHECK(distinct.insert(p.arcs).second);
    }
}

TEST_CASE("Bidir keeps a path that fills a window whose step rounds (#269)") {
    // 1→2→0→3 ends at the ub of every window it meets at its last steps. Of
    // 10 buckets of 0.3 on [0, 3], the last ended at 9 * 0.3 + 0.3 < 3, so
    // the backward arcs out of it were tested from below 3 and not built.
    int from[] = {0, 1, 2};
    int to[] = {3, 2, 0};
    double cost[] = {0.0, 1.0, 0.0};
    double r0[] = {1.0, 4.0, 2.0};
    double r1[] = {0.0, 1.0, 2.0};
    double lb0[] = {0.0, 0.0, 0.0, 4.0};
    double ub0[] = {7.0, 7.0, 7.0, 7.0};
    double lb1[] = {3.0, 0.0, 1.0, 0.0};
    double ub1[] = {3.0, 3.0, 1.0, 3.0};
    const double* arc_res[] = {r0, r1};
    const double* v_lb[] = {lb0, lb1};
    const double* v_ub[] = {ub0, ub1};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 1;
    pv.sink = 3;
    pv.n_arcs = 3;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 2;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 2;

    for (const Stage stage : {Stage::Exact, Stage::Enumerate}) {
        for (const bool bidir : {false, true}) {
            CAPTURE(static_cast<int>(stage));
            CAPTURE(bidir);
            BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                      {.theta = 1.125, .bidirectional = bidir, .stage = stage});
            bg.build();
            const auto paths = bg.solve();
            REQUIRE(paths.size() == 1);
            CHECK(paths[0].arcs == std::vector<int>{1, 2, 0});
            CHECK(paths[0].reduced_cost == approx(1.0));
        }
    }
}

TEST_CASE("Symmetric mode returns each tour once, in canonical orientation (#268)") {
    // Depot 0 (source == sink), customers 1, 2, 3, an arc each way between
    // every pair, alike both ways. The depot arcs cost 0, so a one-customer
    // tour costs 0 and is not returned; the windows end at 5, so no tour
    // visits three customers or one twice. That leaves three negative tours,
    // each reachable in both orientations, the cheaper ones ending later so
    // that none dominates another at the depot. Before #268 a solve
    // returned each twice, reversed.
    int from[] = {0, 1, 0, 2, 0, 3, 1, 2, 1, 3, 2, 3};
    int to[] = {1, 0, 2, 0, 3, 0, 2, 1, 3, 1, 3, 2};
    double cost[] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, -1.0, -2.0, -2.0, -3.0, -3.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.5, 2.5, 3.0, 3.0};
    double tw_lb[] = {0.0, 0.0, 0.0, 0.0};
    double tw_ub[] = {5.0, 5.0, 5.0, 5.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 12;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    // The three tours in canonical orientation, cheapest first.
    const std::vector<std::vector<int>> tours = {{0, 2, 3, 0}, {0, 1, 3, 0}, {0, 1, 2, 0}};
    // A cut enumeration returns at most `expected`, not the cheapest.
    using Path = BucketGraph<EmptyPack>::Path;
    auto check_paths = [&](const std::vector<Path>& paths, std::size_t expected, bool cut) {
        if (cut) {
            REQUIRE(!paths.empty());
            REQUIRE(paths.size() <= expected);
        } else {
            REQUIRE(paths.size() == expected);
        }
        std::set<std::vector<int>> seen;
        for (const auto& p : paths) {
            const auto& v = p.vertices;
            CAPTURE(v);
            REQUIRE(v.size() == p.arcs.size() + 1);
            for (std::size_t k = 0; k < p.arcs.size(); ++k) {
                CHECK(from[p.arcs[k]] == v[k]);
                CHECK(to[p.arcs[k]] == v[k + 1]);
            }
            CHECK(!std::ranges::lexicographical_compare(std::views::reverse(v), v));
            CHECK(seen.insert(v).second);
            double arc_sum = 0.0;
            for (int a : p.arcs) {
                arc_sum += cost[a];
            }
            CHECK(p.reduced_cost == approx(arc_sum));
        }
        // The cheapest `expected` tours, each once.
        for (std::size_t k = 0; !cut && k < expected; ++k) {
            CAPTURE(k);
            CHECK(seen.contains(tours[k]));
        }
    };

    for (const bool bidir : {false, true}) {
        for (const Stage stage : {Stage::Exact, Stage::Enumerate}) {
            for (const int max_paths : {0, 2}) {
                CAPTURE(bidir);
                CAPTURE(static_cast<int>(stage));
                CAPTURE(max_paths);
                BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                          {.bucket_steps = {1.0, 1.0},
                                           .max_paths = max_paths,
                                           .bidirectional = bidir,
                                           .symmetric = true,
                                           .stage = stage});
                bg.build();
                check_paths(bg.solve(), max_paths == 0 ? tours.size() : 2U,
                            stage == Stage::Enumerate && max_paths > 0);
                if (stage == Stage::Enumerate) {
                    CHECK(bg.enumeration_complete() == (max_paths == 0));
                }
            }
        }
    }

    // max_built_paths counts tours, not candidates (#324): each tour is
    // among them once per orientation, and k tours come back, not k/2.
    // Enumeration ignores it. Pruned to it (#332), the join keeps 2k
    // candidates, both orientations of k tours: with only k, the two of one
    // tour would crowd out the next.
    for (const Stage stage : {Stage::Exact, Stage::Enumerate}) {
        for (const int k : {1, 2, 3, 4}) {
            int64_t all_candidates = 0;
            for (const bool prune : {false, true}) {
                CAPTURE(static_cast<int>(stage));
                CAPTURE(k);
                CAPTURE(prune);
                BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                          {.bucket_steps = {1.0, 1.0},
                                           .max_built_paths = k,
                                           .prune_to_built_paths = prune,
                                           .symmetric = true,
                                           .stage = stage});
                bg.build();
                const std::size_t expected = stage == Stage::Enumerate
                                                 ? tours.size()
                                                 : std::min<std::size_t>(k, tours.size());
                check_paths(bg.solve(), expected, false);
                CHECK(bg.exact_complete());
                if (!prune) {
                    all_candidates = bg.path_candidates();
                } else if (stage == Stage::Enumerate) {
                    CHECK(bg.path_candidates() == all_candidates);
                } else if (k == 1) {
                    CHECK(bg.path_candidates() < all_candidates);
                }
            }
        }
    }
}

TEST_CASE("Symmetric tours over alike parallel arcs stay apart when canonical (#268)") {
    // Depot 0 and customer 1, two alike arcs each way: four walks 0→1→0.
    // A walk and its reverse pair arcs 0 with 1 and 2 with 3 (rank by id),
    // so [0 3] and [2 1] are one tour and [0 1], [2 3] one each. Turning a
    // walk around by mirror_arc, which takes the lowest id, made [0 3] and
    // [2 1] into [0 1], so enumeration lost a tour.
    int from[] = {0, 1, 0, 1};
    int to[] = {1, 0, 1, 0};
    double cost[] = {-1.0, -1.0, -1.0, -1.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0};
    double tw_ub[] = {2.0, 2.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 4;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    for (const bool bidir : {false, true}) {
        CAPTURE(bidir);
        BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                  {.bucket_steps = {1.0, 1.0},
                                   .bidirectional = bidir,
                                   .symmetric = true,
                                   .stage = Stage::Enumerate});
        bg.build();
        std::set<std::vector<int>> got;
        for (const auto& p : bg.solve()) {
            CHECK(got.insert(p.arcs).second);
        }
        CHECK(bg.enumeration_complete());
        CHECK(got == std::set<std::vector<int>>{{0, 1}, {0, 3}, {2, 3}});
    }
}

TEST_CASE("Symmetric joins reach every tour over alike parallel arcs once (#268)") {
    // Depot 0, customers 1 and 2: two alike arcs each way between the depot
    // and each customer, one each way between the customers. Arc 2k and
    // 2k+1 are each other's reverse. A join's reversed half took the lowest
    // id for every arc back, so tour [2 8 7] (0→1 by arc 2, 2→0 by 7) was
    // never returned and others came back four times. Classes, keyed by
    // arcs and reverse: 0→1→0 and 0→2→0 three each, 0→1→2→0 four.
    int from[] = {0, 1, 0, 1, 0, 2, 0, 2, 1, 2};
    int to[] = {1, 0, 1, 0, 2, 0, 2, 0, 2, 1};
    double cost[] = {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
    double time_d[] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double tw_lb[] = {0.0, 0.0, 0.0};
    double tw_ub[] = {3.0, 3.0, 3.0};
    const double* arc_res[] = {time_d};
    const double* v_lb[] = {tw_lb};
    const double* v_ub[] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 10;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    auto key = [](const std::vector<int>& arcs) {
        std::vector<int> back;
        for (int a : std::views::reverse(arcs)) {
            back.push_back(a ^ 1);
        }
        return std::min(arcs, back);
    };
    // Reduced costs equal to the base ones, but an arc's reverse an ulp
    // apart, as duals summed in the other order may make them.
    double rc[10];
    for (int a = 0; a < 10; ++a) {
        rc[a] = (a % 2 == 0) ? -1.0 : std::nextafter(-1.0, 0.0);
    }
    for (const bool rounded : {false, true}) {
        for (const bool bidir : {false, true}) {
            for (const int max_paths : {0, 3}) {
                CAPTURE(rounded);
                CAPTURE(bidir);
                CAPTURE(max_paths);
                BucketGraph<EmptyPack> bg(pv, EmptyPack{},
                                          {.bucket_steps = {1.0, 1.0},
                                           .max_paths = max_paths,
                                           .theta = 0.0,
                                           .bidirectional = bidir,
                                           .symmetric = true,
                                           .stage = Stage::Enumerate});
                bg.build();
                if (rounded) {
                    bg.update_arc_costs(rc);
                }
                std::set<std::vector<int>> got;
                for (const auto& p : bg.solve()) {
                    CHECK(got.insert(key(p.arcs)).second);
                    CHECK(!std::ranges::lexicographical_compare(std::views::reverse(p.vertices),
                                                                p.vertices));
                }
                if (max_paths == 0) {
                    CHECK(bg.enumeration_complete());
                    CHECK(got.size() == 10U);
                } else {
                    // A cut enumeration, not the cheapest, but three
                    // distinct: a tour has two copies at most, so the 2K
                    // kept hold K distinct.
                    CHECK(!bg.enumeration_complete());
                    CHECK(got.size() == 3U);
                }
            }
        }
    }
}

TEST_CASE("Symmetric 2D join reads a bucket by its own bound (#270)") {
    // Depot 1 (source == sink) and vertex 0 with a self-loop: the tours
    // 1→0→…→0→1 with up to 3 loops fit r0 (2 + 2 loops of 9) and all fill r1
    // (3 + 3 of 6). A label at 0 is low on r0 but at the middle of r1, so the
    // mirror bucket's c_best does not cover it, and the join skipped it.
    int from[] = {0, 1, 0};
    int to[] = {1, 0, 0};
    double r0[] = {1.0, 1.0, 2.0};
    double r1[] = {3.0, 3.0, 0.0};
    double lb[] = {0.0, 0.0};
    double ub0[] = {9.0, 9.0};
    double ub1[] = {6.0, 6.0};
    const double* arc_res[] = {r0, r1};
    const double* v_lb[] = {lb, lb};
    const double* v_ub[] = {ub0, ub1};

    const auto solve = [&](double loop_cost, double theta, Stage stage) {
        const double cost[] = {1.0, 1.0, loop_cost};
        ProblemView pv;
        pv.n_vertices = 2;
        pv.source = 1;
        pv.sink = 1;
        pv.n_arcs = 3;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 2;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 2;
        BucketGraph<EmptyPack> bg(
            pv, EmptyPack{},
            {.theta = theta, .bidirectional = true, .symmetric = true, .stage = stage});
        bg.build();
        auto paths = bg.solve();
        CHECK(bg.exact_complete());
        return paths;
    };

    // Enumerate: every tour, each its own reverse, once.
    auto all = solve(3.0, 22.125, Stage::Enumerate);
    std::ranges::sort(all, {}, [](const auto& p) { return p.arcs.size(); });
    REQUIRE(all.size() == 4);
    for (std::size_t loops = 0; loops < 4; ++loops) {
        CAPTURE(loops);
        std::vector<int> tour(loops + 2, 2);
        tour.front() = 1;
        tour.back() = 0;
        CHECK(all[loops].arcs == tour);
        CHECK(all[loops].reduced_cost == approx(2.0 + (3.0 * static_cast<double>(loops))));
    }

    // Exact: with the loop gaining, the best tour takes all three.
    const auto best = solve(-3.0, 0.0, Stage::Exact);
    REQUIRE(!best.empty());
    CHECK(best[0].reduced_cost == approx(-7.0));
}

namespace {

/// A view over owned arrays, windows [0, ub[r]] at every vertex: for the
/// negative-consumption tests (#271).
struct ChainInstance {
    std::vector<int> from;
    std::vector<int> to;
    std::vector<double> cost;
    std::vector<std::vector<double>> cons;  // one a resource, all main
    std::vector<std::vector<double>> lbs;
    std::vector<std::vector<double>> ubs;
    std::vector<const double*> res_ptrs;
    std::vector<const double*> lb_ptrs;
    std::vector<const double*> ub_ptrs;
    ProblemView pv;

    ChainInstance(int n, int source, int sink, std::vector<int> f, std::vector<int> t,
                  std::vector<std::vector<double>> c, std::span<const double> ub)
        : from(std::move(f)), to(std::move(t)), cost(from.size(), -1.0), cons(std::move(c)) {
        for (std::size_t r = 0; r < cons.size(); ++r) {
            lbs.emplace_back(n, 0.0);
            ubs.emplace_back(n, ub[r]);
        }
        for (std::size_t r = 0; r < cons.size(); ++r) {
            res_ptrs.push_back(cons[r].data());
            lb_ptrs.push_back(lbs[r].data());
            ub_ptrs.push_back(ubs[r].data());
        }
        pv.n_vertices = n;
        pv.source = source;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = static_cast<int>(cons.size());
        pv.arc_resource = res_ptrs.data();
        pv.vertex_lb = lb_ptrs.data();
        pv.vertex_ub = ub_ptrs.data();
        pv.n_main_resources = pv.n_resources;
    }
    ChainInstance(const ChainInstance&) = delete;
    ChainInstance& operator=(const ChainInstance&) = delete;
};

/// Solves `pv` with bidirectional labelling asked for, in Exact and Enumerate,
/// again after elimination and fixing, and checks each time that `arcs`
/// comes back once and nothing else does.
template <typename Pack, typename Exec>
void check_only_path(const ProblemView& pv, const Pack& pack, const Exec& exec,
                     const typename BucketGraph<Pack, Exec>::Options& opts, bool expect_bidir,
                     const std::vector<int>& arcs) {
    const double best = -static_cast<double>(arcs.size());
    const auto check = [&](const std::vector<typename BucketGraph<Pack, Exec>::Path>& paths) {
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].arcs == arcs);
        CHECK(paths[0].reduced_cost == approx(best));
    };
    // 0 nothing between the solves, 1 eliminate_arcs, 2 label-based, 3 fixing.
    for (int between = 0; between < 4; ++between) {
        CAPTURE(between);
        auto o = opts;
        o.stage = Stage::Exact;
        BucketGraph<Pack, Exec> bg(pv, pack, o, exec);
        CHECK(bg.bidirectional() == expect_bidir);
        bg.build();
        for (int k = 0; k < 3; ++k) {
            CAPTURE(k);
            check(bg.solve());
            CHECK(bg.exact_complete());
            // θ is 0 here, so a gap between best and it: the path stays.
            const double gap = best + 0.125;
            if (between == 1) {
                bg.eliminate_arcs(gap);
            } else if (between == 2) {
                bg.eliminate_arcs_label_based(gap);
            } else if (between == 3) {
                bg.fix_buckets(gap);
            }
        }
        bg.set_stage(Stage::Enumerate);
        check(bg.solve());
        CHECK(bg.enumeration_complete());
    }
}

}  // namespace

TEST_CASE("Bidir with a negative first main resource labels forward only (#271)") {
    // 0 → 1 → 2 → 3 → 4, windows [0, 12]. Forward 7, 7, 5, 12 is past the
    // midpoint 6 at once, so the join needed a bw label at 2, but the one at 3
    // is 5, below 6, and was not extended: no path, reported complete. A
    // rounding error under 0 counts as negative; 0 itself keeps bidir.
    const std::array<double, 1> ub = {12.0};
    const std::vector<int> path = {0, 1, 2, 3};
    for (const double drop : {-2.0, 0.0, -1e-17}) {
        CAPTURE(drop);
        const ChainInstance inst(5, 0, 4, {0, 1, 2, 3}, {1, 2, 3, 4},
                                 {{7.0, 0.0, drop, 5.0 - drop}}, ub);
        const bool both = drop == 0.0;
        for (const double frac : {0.0, 0.5}) {
            CAPTURE(frac);
            for (const double step : {0.0, 1.0, 20.0}) {
                CAPTURE(step);
                for (const bool parallel : {false, true}) {
                    CAPTURE(parallel);
                    check_only_path(inst.pv, EmptyPack{}, SequentialExecutor{},
                                    {.bucket_steps = {step, 0.0},
                                     .theta = 0.0,
                                     .bidirectional = true,
                                     .parallel_bidir = parallel,
                                     .mid_frac = frac},
                                    both, path);
                    check_only_path(inst.pv, EmptyPack{}, StdThreadExecutor{},
                                    {.bucket_steps = {step, 0.0},
                                     .theta = 0.0,
                                     .bidirectional = true,
                                     .parallel_bidir = parallel,
                                     .mid_frac = frac},
                                    both, path);
                }
            }
        }
        Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {});
        CHECK(solver.bidirectional() == both);
        Solver<EmptyPack> mono(inst.pv, EmptyPack{}, {.bidirectional = false});
        CHECK_FALSE(mono.bidirectional());
    }
}

TEST_CASE("A negative second main resource keeps bidir on and right (#271)") {
    // The same chain, the falling resource second: the midpoint reads only
    // the first, which never falls.
    const std::array<double, 2> ub = {12.0, 12.0};
    const std::vector<int> path = {0, 1, 2, 3};
    const ChainInstance inst(5, 0, 4, {0, 1, 2, 3}, {1, 2, 3, 4},
                             {{3.0, 3.0, 3.0, 3.0}, {7.0, 0.0, -2.0, 7.0}}, ub);
    for (const double frac : {0.0, 0.5}) {
        CAPTURE(frac);
        for (const double step : {0.0, 1.0, 20.0}) {
            CAPTURE(step);
            check_only_path(inst.pv, EmptyPack{}, SequentialExecutor{},
                            {.bucket_steps = {step, step},
                             .theta = 0.0,
                             .bidirectional = true,
                             .mid_frac = frac},
                            true, path);
            check_only_path(inst.pv, EmptyPack{}, StdThreadExecutor{},
                            {.bucket_steps = {step, step},
                             .theta = 0.0,
                             .bidirectional = true,
                             .mid_frac = frac},
                            true, path);
        }
    }
}

TEST_CASE("Symmetric mode with a negative consumption keeps its tour (#271)") {
    // Depot 0, edges 0-1: 7, 1-2: 0, 2-3: -2, 3-0: 7 (arcs 0 to 3 one way
    // round, 4 to 7 the other), windows [0, 12] and ng sets of every vertex but
    // the depot, which they would keep a tour from returning to. One way
    // gives 7, 7, 5, 12 and the other 7, 5, 5, 12: both are past the midpoint
    // 6 at their first vertex, where the halves met nowhere. Forward only, the
    // tour still comes back once, in its canonical orientation (#268).
    const std::array<double, 1> ub = {12.0};
    const ChainInstance inst(4, 0, 0, {0, 1, 2, 3, 0, 3, 2, 1}, {1, 2, 3, 0, 3, 2, 1, 0},
                             {{7.0, 0.0, -2.0, 7.0, 7.0, -2.0, 0.0, 7.0}}, ub);
    const std::vector<std::vector<int>> full(4, {1, 2, 3});
    using NgPack = ResourcePack<NgPathResource>;
    const NgPack pack(NgPathResource(4, inst.pv.n_arcs, inst.pv.arc_from, inst.pv.arc_to, full));
    for (const double step : {0.0, 1.0, 20.0}) {
        CAPTURE(step);
        check_only_path(
            inst.pv, pack, SequentialExecutor{},
            {.bucket_steps = {step, 0.0}, .theta = 0.0, .bidirectional = true, .symmetric = true},
            false, {0, 1, 2, 3});
        check_only_path(
            inst.pv, pack, StdThreadExecutor{},
            {.bucket_steps = {step, 0.0}, .theta = 0.0, .bidirectional = true, .symmetric = true},
            false, {0, 1, 2, 3});
    }
}

namespace {

/// Solves `inst` as its arrays now stand, after elimination and fixing too,
/// and checks against a solver made anew: the same mode, and the same paths at
/// the same costs, `n_paths` of them.
template <typename Exec>
void check_rebuilt(Solver<EmptyPack, Exec>& solver, const ChainInstance& inst,
                   const typename Solver<EmptyPack, Exec>::Options& opts, std::size_t n_paths) {
    Solver<EmptyPack, Exec> fresh(inst.pv, EmptyPack{}, opts);
    fresh.build();
    CHECK(solver.bidirectional() == fresh.bidirectional());
    for (auto* s : {&solver, &fresh}) {
        CAPTURE(s == &fresh);
        s->set_stage(Stage::Exact);
        for (int k = 0; k < 2; ++k) {
            CAPTURE(k);
            const auto paths = s->solve();
            CHECK(s->exact_complete());
            REQUIRE(paths.size() == n_paths);
            if (n_paths > 0) {
                CHECK(paths[0].arcs == std::vector<int>{0, 1, 2, 3, 4, 5});
                CHECK(paths[0].reduced_cost == approx(-6.0));
            }
            s->eliminate_arcs(-5.5);
            s->fix_buckets(-5.5);
        }
    }
}

}  // namespace

TEST_CASE("A rebuild over changed consumptions finds the best path (#277)") {
    // A chain of six arcs, windows [0, 20]: no path at first, one once the
    // consumptions change. The midpoint offsets of the first ones are above
    // the new consumptions, so the two halves met at no arc: no path, reported
    // complete. Shrunk from two random cases of flowty/flowty#383; in the
    // second the new ones are negative, so the mode changes with them.
    struct Change {
        std::vector<double> first;
        std::vector<double> second;
    };
    const std::array<Change, 2> changes = {{
        {.first = {4, 3, 3, 3, 8, 6}, .second = {0, 3, 8, 3, 1, 3}},
        {.first = {3, 9, 6, 9, 9, 9}, .second = {3, 9, 6, -3, -5, 9}},
    }};
    const std::array<double, 1> ub = {20.0};
    const auto run = [&]<typename Exec>(const Change& c, bool parallel, double step,
                                        Exec /*exec*/) {
        ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5}, {1, 2, 3, 4, 5, 6}, {c.first}, ub);
        const typename Solver<EmptyPack, Exec>::Options opts{
            .bucket_steps = {step, 0.0}, .parallel_bidir = parallel, .theta = 0.0};
        Solver<EmptyPack, Exec> solver(inst.pv, EmptyPack{}, opts);
        solver.build();
        check_rebuilt(solver, inst, opts, 0);
        // There and back twice: the mode asked for outlives a forward-only
        // build, and what one build ruled out does not outlive the next.
        for (int round = 0; round < 2; ++round) {
            CAPTURE(round);
            std::ranges::copy(c.second, inst.cons[0].begin());
            solver.build();
            check_rebuilt(solver, inst, opts, 1);
            std::ranges::copy(c.first, inst.cons[0].begin());
            solver.build();
            check_rebuilt(solver, inst, opts, 0);
        }
    };
    for (std::size_t i = 0; i < changes.size(); ++i) {
        CAPTURE(i);
        for (const bool parallel : {false, true}) {
            CAPTURE(parallel);
            for (const double step : {0.0, 1.0, 20.0}) {
                CAPTURE(step);
                run(changes[i], parallel, step, SequentialExecutor{});
                run(changes[i], parallel, step, StdThreadExecutor{});
            }
        }
    }
}

TEST_CASE("A rebuild turns bidir off and on with the consumptions (#277)") {
    const std::array<double, 1> ub = {20.0};
    ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5}, {1, 2, 3, 4, 5, 6}, {{3, 3, 3, 3, 3, 3}}, ub);
    const auto check = [](BucketGraph<EmptyPack>& bg, bool both) {
        CHECK(bg.bidirectional() == both);
        bg.build();
        const auto paths = bg.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(-6.0));
        CHECK(bg.exact_complete());
    };
    const BucketGraph<EmptyPack>::Options opts{
        .theta = 0.0, .bidirectional = true, .stage = Stage::Exact};
    BucketGraph<EmptyPack> bg(inst.pv, EmptyPack{}, opts);
    check(bg, true);
    CHECK_FALSE(bg.scc_order(Direction::Backward).empty());
    CHECK_FALSE(bg.completion_bounds(Direction::Backward).empty());

    // The change counts from the build on, not before it.
    inst.cons[0][2] = -1.0;
    CHECK(bg.bidirectional());
    bg.build();
    check(bg, false);
    // Nothing backward is left of the bidirectional build, and the label
    // counts are those of a graph that never was bidirectional.
    CHECK(bg.scc_order(Direction::Backward).empty());
    CHECK(bg.bucket_scc_ids(Direction::Backward).empty());
    CHECK(bg.n_cyclic_sccs(Direction::Backward) == 0);
    CHECK(bg.completion_bounds(Direction::Backward).empty());
    CHECK(bg.n_bw_labels_pruned() == 0);
    BucketGraph<EmptyPack> fresh(inst.pv, EmptyPack{}, opts);
    check(fresh, false);
    CHECK(bg.labels_created() == fresh.labels_created());

    inst.cons[0][2] = 0.0;
    CHECK_FALSE(bg.bidirectional());
    bg.build();
    check(bg, true);
    CHECK_FALSE(bg.scc_order(Direction::Backward).empty());

    // Not asked for, it never comes on.
    auto forward = opts;
    forward.bidirectional = false;
    BucketGraph<EmptyPack> mono(inst.pv, EmptyPack{}, forward);
    check(mono, false);
}

TEST_CASE("A rebuild reads changed windows and disposability (#277)") {
    const std::array<double, 1> ub = {20.0};
    ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5}, {1, 2, 3, 4, 5, 6}, {{3, 3, 3, 3, 3, 3}}, ub);
    // Two ways from 0 to 2, the second one cheaper and using less.
    inst.from.insert(inst.from.end(), {0});
    inst.to.insert(inst.to.end(), {2});
    inst.cost.insert(inst.cost.end(), {-5.0});
    inst.cons[0].insert(inst.cons[0].end(), {1.0});
    inst.res_ptrs[0] = inst.cons[0].data();
    std::array<bool, 1> exact_use = {false};
    inst.pv.n_arcs = 7;
    inst.pv.arc_from = inst.from.data();
    inst.pv.arc_to = inst.to.data();
    inst.pv.arc_base_cost = inst.cost.data();
    inst.pv.resource_nondisposable = exact_use.data();

    // The paths' costs, cheapest first.
    const auto costs = [](Solver<EmptyPack>& solver) {
        solver.build();
        solver.set_stage(Stage::Exact);
        std::vector<double> out;
        for (const auto& p : solver.solve()) {
            out.push_back(p.reduced_cost);
        }
        CHECK(solver.exact_complete());
        return out;
    };
    using Costs = std::vector<double>;
    for (const bool both : {true, false}) {
        CAPTURE(both);
        Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.bidirectional = both, .theta = 0.0});
        CHECK(costs(solver) == Costs{-9.0});
        inst.ubs[0][6] = 5.0;  // closed before either can arrive, at 13 or 18
        CHECK(costs(solver).empty());
        inst.ubs[0][6] = 15.0;
        CHECK(costs(solver) == Costs{-9.0});
        inst.lbs[0][2] = 10.0;  // a wait to 10, and 12 more
        CHECK(costs(solver).empty());
        inst.lbs[0][2] = 0.0;
        inst.ubs[0][6] = 20.0;
        CHECK(costs(solver) == Costs{-9.0});
    }
    // A label dominates only one of its own use once the resource is
    // non-disposable: the dearer path, of another use, comes back too.
    Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.bidirectional = false, .theta = 0.0});
    CHECK(costs(solver) == Costs{-9.0});
    exact_use[0] = true;
    CHECK(costs(solver) == Costs{-9.0, -6.0});
    exact_use[0] = false;
    CHECK(costs(solver) == Costs{-9.0});
}

TEST_CASE("A refused rebuild keeps the mode, the offsets and the proof (#277)") {
    // A window too wide for the grid (#161), set with other consumptions: with
    // a negative one, which would turn bidir off, or with larger ones, whose
    // midpoint offsets would lose the path at the old numbers.
    const std::array<double, 1> ub = {20.0};
    const std::vector<double> old = {0, 3, 8, 3, 1, 3};
    const std::array<std::vector<double>, 2> refused = {{{0, 3, -1, 3, 1, 3}, {4, 3, 3, 3, 8, 6}}};
    for (const auto& other : refused) {
        CAPTURE(other[2]);
        ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5}, {1, 2, 3, 4, 5, 6}, {old}, ub);
        Solver<EmptyPack> solver(inst.pv, EmptyPack{}, {.bucket_steps = {1.0, 0.0}, .theta = 0.0});
        solver.build();
        solver.set_stage(Stage::Exact);
        REQUIRE(solver.solve().size() == 1);

        std::ranges::copy(other, inst.cons[0].begin());
        inst.ubs[0][3] = 1e12;
        CHECK_THROWS_AS(solver.build(), std::invalid_argument);
        CHECK(solver.bidirectional());
        CHECK(solver.exact_complete());

        // With the old numbers back it goes on as if nothing had happened.
        std::ranges::copy(old, inst.cons[0].begin());
        inst.ubs[0][3] = 20.0;
        solver.eliminate_arcs(-5.5);
        solver.fix_buckets(-5.5);
        const auto paths = solver.solve();
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(-6.0));
        CHECK(solver.exact_complete());
    }
}

TEST_CASE("A rebuild follows the view to other arrays (#277)") {
    // The chain of the first case above, and its changed numbers in arrays of
    // their own. The old ones are overwritten with NaN once the view has left
    // them, so a read of one shows. The second resource is the pack's.
    const std::array<double, 2> ub = {20.0, 20.0};
    for (const bool tables : {false, true}) {
        CAPTURE(tables);
        ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5}, {1, 2, 3, 4, 5, 6},
                           {{4, 3, 3, 3, 8, 6}, {1, 1, 1, 1, 1, 1}}, ub);
        inst.pv.n_main_resources = 1;
        using Pack = ResourcePack<SideResources>;
        Solver<Pack> solver(inst.pv, Pack(SideResources(inst.pv, 1, 1)), {.theta = 0.0});
        solver.build();
        solver.set_stage(Stage::Exact);
        CHECK(solver.solve().empty());

        std::vector<std::vector<double>> cons = {{0, 3, 8, 3, 1, 3}, {2, 2, 2, 2, 2, 2}};
        std::vector<std::vector<double>> lbs(2, std::vector<double>(7, 0.0));
        std::vector<std::vector<double>> ubs(2, std::vector<double>(7, 19.0));
        std::vector<double> cost(6, 2.0);
        std::vector<const double*> cons_ptrs = {cons[0].data(), cons[1].data()};
        std::vector<const double*> lb_ptrs = {lbs[0].data(), lbs[1].data()};
        std::vector<const double*> ub_ptrs = {ubs[0].data(), ubs[1].data()};
        if (tables) {
            // Other tables: SideResources keeps the old ones, so a new one.
            inst.pv.arc_resource = cons_ptrs.data();
            inst.pv.vertex_lb = lb_ptrs.data();
            inst.pv.vertex_ub = ub_ptrs.data();
            solver.resource<SideResources>() = SideResources(inst.pv, 1, 1);
            std::ranges::fill(inst.res_ptrs, nullptr);
            std::ranges::fill(inst.lb_ptrs, nullptr);
            std::ranges::fill(inst.ub_ptrs, nullptr);
        } else {
            std::ranges::copy(cons_ptrs, inst.res_ptrs.begin());
            std::ranges::copy(lb_ptrs, inst.lb_ptrs.begin());
            std::ranges::copy(ub_ptrs, inst.ub_ptrs.begin());
        }
        inst.pv.arc_base_cost = cost.data();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        std::ranges::fill(inst.cost, nan);
        for (auto* arrays : {&inst.cons, &inst.lbs, &inst.ubs}) {
            for (auto& values : *arrays) {
                std::ranges::fill(values, nan);
            }
        }

        const std::vector<double> reduced(6, -1.0);
        solver.update_arc_costs(reduced);
        solver.build();
        const auto paths = solver.solve();
        CHECK(solver.exact_complete());
        REQUIRE(paths.size() == 1);
        CHECK(paths[0].reduced_cost == approx(-6.0));
        CHECK(paths[0].original_cost == approx(12.0));

        // The pack's resource reads the new arrays too.
        cons[1][0] = 10.0;
        solver.build();
        CHECK(solver.solve().empty());
        CHECK(solver.exact_complete());
    }
}

TEST_CASE("A rebuild follows a side resource's flags where it keeps them (#277)") {
    // Two ways from 0 to 2, the second one cheaper and using less of both
    // resources: the dearer path comes back only once the side resource, the
    // pack's, is non-disposable.
    const std::array<double, 2> ub = {20.0, 20.0};
    ChainInstance inst(7, 0, 6, {0, 1, 2, 3, 4, 5, 0}, {1, 2, 3, 4, 5, 6, 2},
                       {{3, 3, 3, 3, 3, 3, 1}, {1, 1, 1, 1, 1, 1, 1}}, ub);
    inst.cost[6] = -5.0;
    inst.pv.n_main_resources = 1;
    std::array<bool, 2> flags = {false, false};
    inst.pv.resource_nondisposable = flags.data();
    using Pack = ResourcePack<SideResources>;
    Solver<Pack> solver(inst.pv, Pack(SideResources(inst.pv, 1, 1)),
                        {.bidirectional = false, .theta = 0.0});
    const auto costs = [&] {
        solver.build();
        solver.set_stage(Stage::Exact);
        std::vector<double> out;
        for (const auto& p : solver.solve()) {
            out.push_back(p.reduced_cost);
        }
        CHECK(solver.exact_complete());
        return out;
    };
    using Costs = std::vector<double>;
    CHECK(costs() == Costs{-9.0});
    flags[1] = true;  // in place: seen
    CHECK(costs() == Costs{-9.0, -6.0});
    flags[1] = false;
    CHECK(costs() == Costs{-9.0});
    // Another array: seen once the resource is assigned anew (docs/cpp.md).
    const std::array<bool, 2> other = {false, true};
    inst.pv.resource_nondisposable = other.data();
    solver.resource<SideResources>() = SideResources(inst.pv, 1, 1);
    CHECK(costs() == Costs{-9.0, -6.0});
}
