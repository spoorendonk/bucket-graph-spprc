#include "approx.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/cumulative_cost.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/resources/pickup_delivery.h>
#include <bgspprc/resources/side.h>
#include <bgspprc/resources/standard.h>
#include <bgspprc/solver.h>
#include <bit>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <random>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace bgspprc;

// ── StandardResource ──

TEST_CASE("StandardResource init_state forward") {
    //  source=0, sink=2, 3 vertices
    double consumption[] = {1.0, 2.0, 3.0};
    double lb[] = {0.0, 5.0, 10.0};
    double ub[] = {100.0, 50.0, 30.0};

    StandardResource res(consumption, lb, ub, 0, 2, 3);

    CHECK(res.init_state(Direction::Forward) == 0.0);    // lb[source]
    CHECK(res.init_state(Direction::Backward) == 30.0);  // ub[sink]
}

TEST_CASE("StandardResource extend") {
    double consumption[] = {5.0, 3.0};
    double lb[] = {0.0, 0.0, 0.0};
    double ub[] = {100.0, 100.0, 100.0};

    StandardResource res(consumption, lb, ub, 0, 2, 2);

    auto [s1, c1] = res.extend_along_arc(Direction::Forward, 10.0, 0);
    CHECK(s1 == 15.0);
    CHECK(c1 == 0.0);

    auto [s2, c2] = res.extend_along_arc(Direction::Forward, 10.0, 1);
    CHECK(s2 == 13.0);
    CHECK(c2 == 0.0);
}

TEST_CASE("StandardResource extend backward") {
    double consumption[] = {5.0, 3.0};
    double lb[] = {0.0, 0.0, 0.0};
    double ub[] = {100.0, 100.0, 100.0};

    StandardResource res(consumption, lb, ub, 0, 2, 2);

    // Backward extension subtracts consumption
    auto [s1, c1] = res.extend_along_arc(Direction::Backward, 50.0, 0);
    CHECK(s1 == 45.0);
    CHECK(c1 == 0.0);

    auto [s2, c2] = res.extend_along_arc(Direction::Backward, 50.0, 1);
    CHECK(s2 == 47.0);
    CHECK(c2 == 0.0);
}

TEST_CASE("StandardResource extend_to_vertex forward") {
    double consumption[] = {5.0};
    double lb[] = {0.0, 10.0};
    double ub[] = {100.0, 50.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // Within bounds, no clamping needed
    auto [s1, c1] = res.extend_to_vertex(Direction::Forward, 25.0, 1);
    CHECK(s1 == 25.0);
    CHECK(c1 == 0.0);

    // Below lb → clamp up
    auto [s2, c2] = res.extend_to_vertex(Direction::Forward, 5.0, 1);
    CHECK(s2 == 10.0);
    CHECK(c2 == 0.0);

    // Above ub → infeasible
    auto [s3, c3] = res.extend_to_vertex(Direction::Forward, 60.0, 1);
    CHECK(c3 >= INF);
}

TEST_CASE("StandardResource extend_to_vertex backward") {
    double consumption[] = {5.0};
    double lb[] = {0.0, 10.0};
    double ub[] = {100.0, 50.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // Within bounds, no clamping needed
    auto [s1, c1] = res.extend_to_vertex(Direction::Backward, 25.0, 1);
    CHECK(s1 == 25.0);
    CHECK(c1 == 0.0);

    // Above ub → clamp down
    auto [s2, c2] = res.extend_to_vertex(Direction::Backward, 60.0, 1);
    CHECK(s2 == 50.0);
    CHECK(c2 == 0.0);

    // Below lb → infeasible
    auto [s3, c3] = res.extend_to_vertex(Direction::Backward, 5.0, 1);
    CHECK(c3 >= INF);
}

TEST_CASE("A load may pass its window by EPS and no more (#348)") {
    const double lb[] = {0.0, 0.5};
    const double ub[] = {1.0, 0.8};
    const double consumption[] = {0.1};
    const StandardResource std_res(consumption, lb, ub, 0, 1, 1);

    const double* arc_res[] = {consumption};
    const double* v_lb[] = {lb};
    const double* v_ub[] = {ub};
    const int from[] = {0};
    const int to[] = {1};
    ProblemView pv;
    pv.n_vertices = 2;
    pv.source = 0;
    pv.sink = 1;
    pv.n_arcs = 1;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    const SideResources side(pv, 0, 1);

    const auto cost = [&](Direction dir, double q) {
        SideResources::State s{};
        s[0] = q;
        const double c = side.extend_to_vertex(dir, s, 1).second;
        CHECK(std_res.extend_to_vertex(dir, q, 1).second == c);
        return c;
    };
    CHECK(cost(Direction::Forward, 0.8 + 0.5 * EPS) == 0.0);
    CHECK(cost(Direction::Forward, 0.8 + 2.0 * EPS) >= INF);
    CHECK(cost(Direction::Backward, 0.5 - 0.5 * EPS) == 0.0);
    CHECK(cost(Direction::Backward, 0.5 - 2.0 * EPS) >= INF);
}

TEST_CASE("StandardResource domination_cost forward") {
    double consumption[] = {1.0};
    double lb[] = {0.0, 0.0};
    double ub[] = {100.0, 100.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // s1 <= s2 → feasible (0.0)
    CHECK(res.domination_cost(Direction::Forward, 0, 5.0, 10.0) == 0.0);
    CHECK(res.domination_cost(Direction::Forward, 0, 10.0, 10.0) == 0.0);

    // s1 > s2 → infeasible (INF)
    CHECK(res.domination_cost(Direction::Forward, 0, 15.0, 10.0) >= INF);

    // Exact, no EPS: a window cuts at one load (#114)
    CHECK(res.domination_cost(Direction::Forward, 0, 0.1 + 0.2, 0.3) >= INF);
}

TEST_CASE("StandardResource domination_cost backward") {
    double consumption[] = {1.0};
    double lb[] = {0.0, 0.0};
    double ub[] = {100.0, 100.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // s1 >= s2 → feasible (0.0)
    CHECK(res.domination_cost(Direction::Backward, 0, 50.0, 40.0) == 0.0);
    CHECK(res.domination_cost(Direction::Backward, 0, 50.0, 50.0) == 0.0);

    // s1 < s2 → infeasible (INF)
    CHECK(res.domination_cost(Direction::Backward, 0, 30.0, 40.0) >= INF);

    // Exact, no EPS: a window cuts at one load (#114)
    CHECK(res.domination_cost(Direction::Backward, 0, 0.3, 0.1 + 0.2) >= INF);
}

TEST_CASE("StandardResource concatenation_cost asymmetric") {
    double consumption[] = {1.0};
    double lb[] = {0.0, 0.0};
    double ub[] = {100.0, 50.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // s_fw <= s_bw → feasible
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 1, 20.0, 30.0) == 0.0);
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 1, 30.0, 30.0) == 0.0);

    // s_fw > s_bw → infeasible
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 1, 35.0, 30.0) >= INF);

    // EPS boundary
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 1, 30.0 + 0.5e-9, 30.0) == 0.0);
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 1, 30.0 + 2e-9, 30.0) >= INF);
}

TEST_CASE("StandardResource concatenation_cost symmetric") {
    double consumption[] = {1.0};
    double lb[] = {0.0, 0.0};
    double ub[] = {100.0, 50.0};

    StandardResource res(consumption, lb, ub, 0, 1, 1);

    // s_fw + s_bw <= ub[vertex] → feasible
    CHECK(res.concatenation_cost(Symmetry::Symmetric, 1, 20.0, 25.0) == 0.0);
    CHECK(res.concatenation_cost(Symmetry::Symmetric, 1, 25.0, 25.0) == 0.0);

    // s_fw + s_bw > ub[vertex] → infeasible
    CHECK(res.concatenation_cost(Symmetry::Symmetric, 1, 30.0, 25.0) >= INF);

    // EPS boundary: ub[1] = 50.0, so 25.5 + 24.5 = 50.0 is feasible
    CHECK(res.concatenation_cost(Symmetry::Symmetric, 1, 25.0, 25.0 + 0.5e-9) == 0.0);
    CHECK(res.concatenation_cost(Symmetry::Symmetric, 1, 25.0, 25.0 + 2e-9) >= INF);
}

// ── ResourcePack ──

TEST_CASE("EmptyPack operations") {
    EmptyPack pack;
    auto states = pack.init_states(Direction::Forward);
    static_assert(std::tuple_size_v<decltype(states)> == 0);

    auto [new_states, cost] = pack.extend_along_arc(Direction::Forward, states, 0);
    CHECK(cost == 0.0);

    auto [vtx_states, vtx_cost] = pack.extend_to_vertex(Direction::Forward, states, 0);
    CHECK(vtx_cost == 0.0);
}

TEST_CASE("ResourcePack label_state_size") {
    CHECK(EmptyPack::label_state_size() == sizeof(std::tuple<>));
    CHECK(ResourcePack<NgPathResource>::label_state_size() == sizeof(std::tuple<uint32_t>));
}

TEST_CASE("ResourcePack with StandardResource") {
    double consumption[] = {2.0, 3.0};
    double lb[] = {0.0, 0.0, 0.0};
    double ub[] = {100.0, 100.0, 100.0};

    auto pack = make_resource_pack(StandardResource(consumption, lb, ub, 0, 2, 2));

    auto states = pack.init_states(Direction::Forward);
    CHECK(std::get<0>(states) == 0.0);

    auto [new_states, cost] = pack.extend_along_arc(Direction::Forward, states, 0);
    CHECK(std::get<0>(new_states) == 2.0);
    CHECK(cost == 0.0);

    auto [vtx_states, vtx_cost] = pack.extend_to_vertex(Direction::Forward, new_states, 1);
    CHECK(std::get<0>(vtx_states) == 2.0);  // within bounds, no clamp
    CHECK(vtx_cost == 0.0);

    // StandardResource is conservatively non-symmetric
    CHECK(pack.symmetric() == false);
}

// ════════════════════════════════════════════════════════════════
// NgPathResource — local bit mapping tests (DESTINATION MARKING)
// ════════════════════════════════════════════════════════════════

// Helper: build a small graph with ng-neighborhoods for testing.
//
// Graph: 5 vertices (0=source, 4=sink), complete-ish arcs.
//
//   0 → 1  (arc 0)     1 → 2  (arc 2)     2 → 3  (arc 5)
//   0 → 2  (arc 1)     1 → 3  (arc 3)     2 → 4  (arc 6)
//                       1 → 4  (arc 4)     3 → 4  (arc 7)
//                       2 → 1  (arc 8)     3 → 1  (arc 9)
//
// ng-neighbors (size 3): each vertex knows itself + 2 nearest.
//
static NgPathResource make_ng5() {
    static int from[] = {0, 0, 1, 1, 1, 2, 2, 3, 2, 3};
    static int to[] = {1, 2, 2, 3, 4, 3, 4, 4, 1, 1};
    // 10 arcs
    std::vector<std::vector<int>> neighbors = {
        {0, 1, 2},  // v0: {0, 1, 2}
        {1, 0, 2},  // v1: {1, 0, 2}
        {2, 1, 3},  // v2: {2, 1, 3}
        {3, 2, 1},  // v3: {3, 2, 1}
        {4, 3, 2},  // v4: {4, 3, 2}
    };
    return {5, 10, from, to, neighbors};
}

TEST_CASE("NgPathResource: bit_map assigns local positions") {
    auto ng = make_ng5();

    // v0's neighbors are {0,1,2} → bit positions 0,1,2
    CHECK(ng.bit_map[0 * 5 + 0] == 0);   // 0 in v0's set at pos 0
    CHECK(ng.bit_map[0 * 5 + 1] == 1);   // 1 in v0's set at pos 1
    CHECK(ng.bit_map[0 * 5 + 2] == 2);   // 2 in v0's set at pos 2
    CHECK(ng.bit_map[0 * 5 + 3] == -1);  // 3 not in v0's set
    CHECK(ng.bit_map[0 * 5 + 4] == -1);  // 4 not in v0's set

    // v2's neighbors are {2,1,3} → bit positions 0,1,2
    CHECK(ng.bit_map[2 * 5 + 2] == 0);   // 2 at pos 0
    CHECK(ng.bit_map[2 * 5 + 1] == 1);   // 1 at pos 1
    CHECK(ng.bit_map[2 * 5 + 3] == 2);   // 3 at pos 2
    CHECK(ng.bit_map[2 * 5 + 0] == -1);  // 0 not in v2's set
}

TEST_CASE("NgPathResource: self_bit is at position k (number of neighbors)") {
    auto ng = make_ng5();

    // Each vertex has 3 ng-neighbors → self_bit = 3
    for (int v = 0; v < 5; ++v) {
        CHECK(ng.self_bit_[v] == 3);
    }
}

TEST_CASE("NgPathResource: init_state returns zero") {
    auto ng = make_ng5();

    CHECK(ng.init_state(Direction::Forward) == 0ULL);
    CHECK(ng.init_state(Direction::Backward) == 0ULL);
}

TEST_CASE("NgPathResource: extend_to_vertex sets self bit") {
    auto ng = make_ng5();

    auto [s, c] = ng.extend_to_vertex(Direction::Forward, 0ULL, 2);
    CHECK(c == 0.0);
    // v2's self_bit_ = 3, and v2 ∈ N(v2) at position 0 → both bits set
    CHECK(s == ((1ULL << 3) | (1ULL << 0)));

    // Idempotent
    auto [s2, c2] = ng.extend_to_vertex(Direction::Forward, s, 2);
    CHECK(s2 == s);
}

TEST_CASE(
    "NgPathResource: forward extend remaps via the bit table including "
    "self-bit") {
    auto ng = make_ng5();

    // Start at v0 with self bit set (as BucketGraph would do)
    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    // s0 = 1<<3 (v0's self bit)

    // Extend arc 0: 0→1. The bit table maps v0's self bit
    // (self_bit_[0]=3) to bit_map[1*5+0]=1 at v1.
    // This replaces the old mark_mask.
    auto [s1, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    CHECK(c1 == 0.0);

    // v0 should be mapped to v1's ordering
    int8_t v0_in_v1 = ng.bit_map[1 * 5 + 0];
    CHECK(v0_in_v1 >= 0);
    CHECK((s1 & (1ULL << v0_in_v1)) != 0);

    // Self bit for v0 should NOT be present (it was remapped)
    // But v1's self bit should NOT be set either (extend doesn't mark
    // destination)
    CHECK((s1 & (1ULL << ng.self_bit_[1])) == 0);
}

// The remap read straight off bit_map, one candidate vertex at a time: the
// label at u extends to v, and each vertex visited in u's order that is in
// N(v) is visited in v's order, u itself through u's self bit.
static std::pair<uint32_t, double> reference_ng_extend(const NgPathData& ng, uint32_t s, int u,
                                                       int v) {
    const int n = ng.n_vertices_;
    const auto pos = [&](int of, int w) { return ng.bit_map[static_cast<size_t>(of) * n + w]; };
    if (pos(u, v) >= 0 && (s >> pos(u, v) & 1U) != 0) {
        return {0U, INF};
    }
    uint32_t out = 0;
    for (int w = 0; w < n; ++w) {
        if (pos(u, w) >= 0 && pos(v, w) >= 0 && (s >> pos(u, w) & 1U) != 0) {
            out |= uint32_t{1} << pos(v, w);
        }
    }
    if (pos(v, u) >= 0 && (s >> ng.self_bit_[u] & 1U) != 0) {
        out |= uint32_t{1} << pos(v, u);
    }
    return {out, 0.0};
}

TEST_CASE("NgPathResource: remap matches bit_map on random ng sets") {
    // Random sets of every size up to full (31 neighbors and the self bit
    // fill all 32 bits), so self bits sit at different positions and most
    // arcs share some neighbors in another order. v is often in its own set
    // (a self-loop is then forbidden), and NgPathData cuts the longest lists
    // to kMaxNgNeighbors.
    constexpr int kN = 40;
    constexpr std::array<int, 6> kSizes = {0, 1, 3, 17, kMaxNgNeighbors, kMaxNgNeighbors + 4};
    std::mt19937 rng(216);
    std::vector<std::vector<int>> neighbors(kN);
    for (int v = 0; v < kN; ++v) {
        std::vector<int> others(kN);
        std::ranges::iota(others, 0);
        std::ranges::shuffle(others, rng);
        others.resize(kSizes[v % kSizes.size()]);
        // Every other round of sizes, the lists also repeat an entry and hold
        // ids out of range, which NgPathData skips. Draws are taken one per
        // statement, so every compiler builds the same lists.
        if ((v / kSizes.size()) % 2 == 0 && !others.empty()) {
            for (const int extra : {-1, kN, -2}) {
                const size_t at = rng() % (others.size() + 1);
                const int id = extra == -2 ? others[rng() % others.size()] : extra;
                others.insert(others.begin() + static_cast<std::ptrdiff_t>(at), id);
            }
        }
        neighbors[v] = others;
    }
    // One list repeats a neighbor of the arc's target 40 times: before #216
    // its arcs ran past 32 shift pairs, and the remap of its self bit was cut.
    neighbors[0].assign(40, 1);
    neighbors[2] = {1, 0};
    std::vector<int> from;
    std::vector<int> to;
    for (int u = 0; u < kN; ++u) {
        for (int v = 0; v < kN; ++v) {
            from.push_back(u);
            to.push_back(v);
        }
    }
    const int n_arcs = static_cast<int>(from.size());
    const NgPathResource ng(kN, n_arcs, from.data(), to.data(), neighbors);

    // Arc 0→2 (index 2) carries 0's self bit (31) to 0's place in N(2).
    CHECK(ng.self_bit_[0] == kMaxNgNeighbors);
    CHECK(ng.extend_along_arc(Direction::Forward, uint32_t{1} << kMaxNgNeighbors, 2) ==
          std::pair<uint32_t, double>{uint32_t{1} << 1, 0.0});

    std::uniform_int_distribution<uint32_t> bits;
    for (int a = 0; a < n_arcs; ++a) {
        for (int k = 0; k < 8; ++k) {
            // Dense states, and sparse ones, which mostly pass the check as
            // most extensions do.
            uint32_t s = bits(rng);
            if (k % 2 == 1) {
                s &= bits(rng) & bits(rng);
            }
            CHECK(ng.extend_along_arc(Direction::Forward, s, a) ==
                  reference_ng_extend(ng, s, from[a], to[a]));
            CHECK(ng.extend_along_arc(Direction::Backward, s, a) ==
                  reference_ng_extend(ng, s, to[a], from[a]));
        }
    }
}

// ── NgSetResource: the global n-bit memory (#223) ──

/// The vertices a local state at v stands for, as a global set: bit p is the
/// vertex NgPathData put at p in v's order, and the self bit is v.
template <std::size_t W>
static std::array<uint64_t, W> decode_local(const NgPathData& ng, uint32_t s, int v) {
    std::array<uint64_t, W> out{};
    auto put = [&](int w) { out[w / 64] |= uint64_t{1} << (w % 64); };
    const int n = ng.n_vertices_;
    for (int w = 0; w < n; ++w) {
        const int8_t p = ng.bit_map[static_cast<std::size_t>(v) * n + w];
        if (p >= 0 && ((s >> p) & 1U) != 0) {
            put(w);
        }
    }
    if (((s >> ng.self_bit_[v]) & 1U) != 0) {
        put(v);
    }
    return out;
}

/// Random walks over a complete digraph (self-loops included) with random ng
/// sets, some holding v itself, repeats and ids out of range: every global
/// state is the local one's vertex set, every refusal is the same, and so is
/// every domination and concatenation verdict between states at one vertex.
template <std::size_t W>
static void check_ng_set_matches_local(int n, unsigned seed) {
    std::mt19937 rng(seed);
    std::vector<std::vector<int>> neighbors(n);
    for (int v = 0; v < n; ++v) {
        std::vector<int> others(n);
        std::ranges::iota(others, 0);
        std::ranges::shuffle(others, rng);
        others.resize(static_cast<std::size_t>(v % 9) * 2);  // 0..16 entries
        if (v % 3 == 0 && !others.empty()) {
            others.push_back(others.front());
            others.push_back(-1);
            others.push_back(n);
        }
        neighbors[v] = others;
    }
    std::vector<int> from;
    std::vector<int> to;
    for (int u = 0; u < n; ++u) {
        for (int v = 0; v < n; ++v) {
            from.push_back(u);
            to.push_back(v);
        }
    }
    const int n_arcs = static_cast<int>(from.size());
    const NgPathResource local(n, n_arcs, from.data(), to.data(), neighbors);
    const NgSetResource<W> global(n, n_arcs, from.data(), to.data(), neighbors);
    using G = NgSetResource<W>::State;

    // States at each vertex, per direction, after extend_to_vertex.
    std::array<std::vector<std::vector<std::pair<uint32_t, G>>>, 2> at;
    for (auto& d : at) {
        d.resize(n);
    }
    int refused = 0;
    for (int walk = 0; walk < 400; ++walk) {
        const auto dir = walk % 2 == 0 ? Direction::Forward : Direction::Backward;
        int v = static_cast<int>(rng() % n);
        uint32_t l = local.extend_to_vertex(dir, local.init_state(dir), v).first;
        G g = global.extend_to_vertex(dir, global.init_state(dir), v).first;
        for (int step = 0; step < 12; ++step) {
            CHECK(g == decode_local<W>(local, l, v));
            at[walk % 2][v].emplace_back(l, g);
            const int w = static_cast<int>(rng() % n);
            // Forward from v the arc is v→w; backward it is w→v, read to→from.
            const int a = dir == Direction::Forward ? v * n + w : w * n + v;
            auto [l2, lcost] = local.extend_along_arc(dir, l, a);
            auto [g2, gcost] = global.extend_along_arc(dir, g, a);
            REQUIRE(lcost == gcost);
            if (lcost == INF) {
                ++refused;
                continue;
            }
            CHECK(g2 == decode_local<W>(local, l2, w));
            // The arc's end before extend_to_vertex is what the join reads.
            for (const auto& [lb, gb] : at[1 - walk % 2][w]) {
                CHECK(local.concatenation_cost(Symmetry::Asymmetric, w, l2, lb) ==
                      global.concatenation_cost(Symmetry::Asymmetric, w, g2, gb));
            }
            v = w;
            l = local.extend_to_vertex(dir, l2, v).first;
            g = global.extend_to_vertex(dir, g2, v).first;
        }
    }
    CHECK(refused > 5);
    int pairs = 0;
    for (const auto& d : at) {
        for (int v = 0; v < n; ++v) {
            for (const auto& [l1, g1] : d[v]) {
                for (const auto& [l2, g2] : d[v]) {
                    CHECK(local.domination_cost(Direction::Forward, v, l1, l2) ==
                          global.domination_cost(Direction::Forward, v, g1, g2));
                    ++pairs;
                }
            }
        }
    }
    CHECK(pairs > 1000);
}

TEST_CASE("NgSetResource: one word matches the local remap on random walks (#223)") {
    check_ng_set_matches_local<1>(40, 223);
    check_ng_set_matches_local<1>(64, 224);
}

TEST_CASE("NgSetResource: two words match the local remap on random walks (#223)") {
    check_ng_set_matches_local<2>(100, 225);
    check_ng_set_matches_local<2>(20, 226);
}

TEST_CASE("NgSetResource: refuses a view past its bits, keeps ng sets past 31 (#223)") {
    std::vector<int> from = {0};
    std::vector<int> to = {1};
    const std::vector<std::vector<int>> none;
    CHECK_THROWS_AS(NgSetResource<1>(65, 1, from.data(), to.data(), none), std::invalid_argument);
    CHECK_NOTHROW(NgSetResource<1>(64, 1, from.data(), to.data(), none));
    CHECK_THROWS_AS(NgSetResource<2>(129, 1, from.data(), to.data(), none), std::invalid_argument);

    // Vertex 0's set lists 1..40; the local form keeps 1..31 of them. A walk
    // 40 → 0 → 40: the global set refuses the return, the local one allows it.
    constexpr int kN = 41;
    std::vector<std::vector<int>> neighbors(kN);
    for (int w = 1; w < kN; ++w) {
        neighbors[0].push_back(w);
    }
    neighbors[40] = {0};
    from = {40, 0};
    to = {0, 40};
    const NgSetResource<1> global(kN, 2, from.data(), to.data(), neighbors);
    const NgPathResource local(kN, 2, from.data(), to.data(), neighbors);
    const auto fw = Direction::Forward;
    auto g = global.extend_to_vertex(fw, {}, 40).first;
    g = global.extend_along_arc(fw, g, 0).first;
    g = global.extend_to_vertex(fw, g, 0).first;
    CHECK(global.extend_along_arc(fw, g, 1).second == INF);
    auto l = local.extend_to_vertex(fw, 0U, 40).first;
    l = local.extend_along_arc(fw, l, 0).first;
    l = local.extend_to_vertex(fw, l, 0).first;
    CHECK(local.extend_along_arc(fw, l, 1).second == 0.0);
}

TEST_CASE("NgSetView: matches the owning resource and is 8 bytes (#223)") {
    static_assert(sizeof(NgSetView<2>) == sizeof(void*));
    static_assert(Resource<NgSetView<2>>);
    static_assert(Resource<NgSetResource<1>>);
    static_assert(detail::NgResourceIndex<ResourcePack<NgSetView<2>>>::has_ng);
    static_assert(std::is_same_v<detail::NgResourceIndex<ResourcePack<NgSetResource<3>>>::Key,
                                 std::array<uint64_t, 3>>);
    static_assert(
        std::is_same_v<detail::NgResourceIndex<ResourcePack<NgPathResource>>::Key, uint32_t>);
    std::vector<int> from = {0, 1, 2};
    std::vector<int> to = {1, 2, 0};
    const std::vector<std::vector<int>> neighbors = {{1, 2}, {0, 2}, {0, 1}};
    const NgSetResource<2> owned(3, 3, from.data(), to.data(), neighbors);
    const NgSetView<2> view = owned.view();
    for (const auto dir : {Direction::Forward, Direction::Backward}) {
        for (int v = 0; v < 3; ++v) {
            const auto s = owned.extend_to_vertex(dir, owned.init_state(dir), v).first;
            CHECK(view.extend_to_vertex(dir, view.init_state(dir), v).first == s);
            for (int a = 0; a < 3; ++a) {
                CHECK(view.extend_along_arc(dir, s, a) == owned.extend_along_arc(dir, s, a));
            }
        }
    }
}

TEST_CASE("NgPathResource: extend + extend_to_vertex compose correctly") {
    auto ng = make_ng5();

    // Simulate what BucketGraph does: init → extend_to_vertex(source) → extend →
    // extend_to_vertex(target)
    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);     // mark source v0
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);  // arc 0→1
    REQUIRE(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);  // mark v1

    // v0 should be mapped in v1's ordering
    int8_t v0_in_v1 = ng.bit_map[1 * 5 + 0];
    CHECK(v0_in_v1 >= 0);
    CHECK((s1 & (1ULL << v0_in_v1)) != 0);

    // v1's self bit should be set
    CHECK((s1 & (1ULL << ng.self_bit_[1])) != 0);
}

TEST_CASE("NgPathResource: forward extend transforms bits across vertices") {
    auto ng = make_ng5();

    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);

    // Extend 0→1 (arc 0), mark v1, then 1→2 (arc 2)
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    REQUIRE(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 2);
    CHECK(c2 == 0.0);

    // At v2 (after arc, before extend_to_vertex): v1 should be mapped
    // v1 ∈ N(v2) at bit_map[2*5+1]=1
    int8_t v1_in_v2 = ng.bit_map[2 * 5 + 1];
    CHECK(v1_in_v2 >= 0);
    CHECK((s2_arc & (1ULL << v1_in_v2)) != 0);  // v1 mapped

    // v0 was at v1 (bit_map[1*5+0]=1). Is v0 ∈ N(v2)? bit_map[2*5+0] = -1. No
    // remap.
    int8_t v0_in_v2 = ng.bit_map[2 * 5 + 0];
    CHECK(v0_in_v2 == -1);
}

TEST_CASE("NgPathResource: forward revisit detection") {
    auto ng = make_ng5();

    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);

    // Path: 0→1 (arc 0), 1→2 (arc 2), 2→1 (arc 8) should be infeasible.
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    REQUIRE(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 2);
    REQUIRE(c2 == 0.0);
    auto [s2, ignored_cost2] = ng.extend_to_vertex(Direction::Forward, s2_arc, 2);

    // Try 2→1 (arc 8). v1 is in v2's ng-set. v1 was visited (its bit is set
    // in v2's ordering from the remap). The self-bit shift pair for arc 1→2
    // mapped self_bit_[1] → v1's position in v2. So check detects v1 visited.
    auto [s3, c3] = ng.extend_along_arc(Direction::Forward, s2, 8);
    CHECK(c3 == INF);  // infeasible: revisiting v1
}

TEST_CASE("NgPathResource: visit outside ng-set is allowed") {
    auto ng = make_ng5();

    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);

    // Path: 0→1 (arc 0), 1→3 (arc 3), 3→1 (arc 9)
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    REQUIRE(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    // Arc 3: 1→3. v3 not in v1's ng-set → check_mask = 0 → no block.
    int8_t v3_in_v1 = ng.bit_map[1 * 5 + 3];
    CHECK(v3_in_v1 == -1);  // v3 NOT in v1's ng-set

    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 3);
    CHECK(c2 == 0.0);  // feasible
    auto [s2, ignored_cost2] = ng.extend_to_vertex(Direction::Forward, s2_arc, 3);

    // At v3: v1 should be mapped (self-bit shift pair: self_bit_[1] →
    // bit_map[3*5+1])
    int8_t v1_in_v3 = ng.bit_map[3 * 5 + 1];
    CHECK(v1_in_v3 >= 0);
    CHECK((s2 & (1ULL << v1_in_v3)) != 0);  // v1 mapped at v3

    // Arc 9: 3→1. v1 is in v3's ng-set and v1 was visited → infeasible.
    auto [s3, c3] = ng.extend_along_arc(Direction::Forward, s2, 9);
    CHECK(c3 == INF);  // infeasible: v1 forbidden at v3
}

TEST_CASE("NgPathResource: backward extend") {
    auto ng = make_ng5();

    auto [s0, _] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);  // mark sink v4

    // Arc 7: 3→4 (from=3, to=4). Backward: label at v4, extending to v3.
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Backward, s0, 7);
    CHECK(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Backward, s1_arc, 3);  // mark v3

    // v4's self bit was set. Self-bit shift pair for arc 7 backward:
    // (self_bit_[4]=3, bit_map[3*5+4]). v4 ∉ N(v3) → no shift pair added.
    // So v4 is NOT tracked at v3 (v4 not in v3's ng-set).

    // Extend arc 5: 2→3. Backward: label at v3, extending to v2.
    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Backward, s1, 5);
    CHECK(c2 == 0.0);

    // At v2: v3 should be mapped (self-bit shift pair: self_bit_[3] →
    // bit_map[2*5+3])
    int8_t v3_in_v2 = ng.bit_map[2 * 5 + 3];
    CHECK(v3_in_v2 >= 0);
    CHECK((s2_arc & (1ULL << v3_in_v2)) != 0);
}

TEST_CASE("NgPathResource: backward revisit detection") {
    auto ng = make_ng5();

    auto [s0, _] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);  // mark v4

    // Start fresh: backward on arc 6 (from=2, to=4): at v4, go to v2.
    auto [sb1_arc, cb1] = ng.extend_along_arc(Direction::Backward, s0, 6);
    REQUIRE(cb1 == 0.0);
    auto [sb1, ignored_cost] = ng.extend_to_vertex(Direction::Backward, sb1_arc, 2);  // mark v2

    // Now at v2. Backward on arc 2 (from=1, to=2): at v2, go to v1.
    auto [sb2_arc, cb2] = ng.extend_along_arc(Direction::Backward, sb1, 2);
    REQUIRE(cb2 == 0.0);
    auto [sb2, ignored_cost2] = ng.extend_to_vertex(Direction::Backward, sb2_arc, 1);  // mark v1

    // At v1: v2 should be mapped (self-bit shift pair: self_bit_[2] →
    // bit_map[1*5+2])
    int8_t v2_in_v1 = ng.bit_map[1 * 5 + 2];
    CHECK(v2_in_v1 >= 0);
    CHECK((sb2 & (1ULL << v2_in_v1)) != 0);

    // Try backward on arc 8 (from=2, to=1): at v1, go to v2 (revisit!).
    // bw.check_mask for arc 8 is the bit bit_map[to=1][from=2] = v2 in v1's set.
    // v2 is mapped → should be infeasible.
    auto [sb3, cb3] = ng.extend_along_arc(Direction::Backward, sb2, 8);
    CHECK(cb3 == INF);  // infeasible: revisiting v2
}

// ── Domination ──

TEST_CASE("NgPathResource: domination subset check") {
    auto ng = make_ng5();

    // At same vertex, states use same local bit positions.
    uint64_t fewer = 0b0010;  // one neighbor bit set
    uint64_t more = 0b0110;   // two neighbor bits set (superset)
    uint64_t disjoint = 0b0001;

    // fewer ⊆ more → can dominate
    CHECK(ng.domination_cost(Direction::Forward, 1, fewer, more) == 0.0);
    // more ⊄ fewer → cannot dominate
    CHECK(ng.domination_cost(Direction::Forward, 1, more, fewer) == INF);
    // disjoint ⊄ more → cannot dominate
    CHECK(ng.domination_cost(Direction::Forward, 1, disjoint, more) == INF);
    // empty set ⊆ anything → can dominate
    CHECK(ng.domination_cost(Direction::Forward, 1, 0ULL, more) == 0.0);
    // same set → can dominate (equal is subset)
    CHECK(ng.domination_cost(Direction::Forward, 1, more, more) == 0.0);

    // Direction doesn't matter for domination
    CHECK(ng.domination_cost(Direction::Backward, 1, fewer, more) == 0.0);
    CHECK(ng.domination_cost(Direction::Backward, 1, more, fewer) == INF);
}

TEST_CASE("NgPathResource: domination after multi-hop extend") {
    auto ng = make_ng5();

    // Path A: 0→1→2 (two hops, visits 0 and 1)
    auto [sA0, _a0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [sA1_arc, cA1] = ng.extend_along_arc(Direction::Forward, sA0, 0);  // 0→1
    REQUIRE(cA1 == 0.0);
    auto [sA1, _a1] = ng.extend_to_vertex(Direction::Forward, sA1_arc, 1);
    auto [sA2_arc, cA2] = ng.extend_along_arc(Direction::Forward, sA1, 2);  // 1→2
    REQUIRE(cA2 == 0.0);
    auto [sA2, _a2] = ng.extend_to_vertex(Direction::Forward, sA2_arc, 2);

    // Path B: 0→2 (one hop, visits only 0)
    auto [sB0, _b0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [sB1_arc, cB1] = ng.extend_along_arc(Direction::Forward, sB0, 1);  // 0→2
    REQUIRE(cB1 == 0.0);
    auto [sB1, _b1] = ng.extend_to_vertex(Direction::Forward, sB1_arc, 2);

    // At v2: both have self bit set. B has fewer other visited vertices → B
    // dominates A
    CHECK(ng.domination_cost(Direction::Forward, 2, sB1, sA2) == 0.0);
    // A does NOT dominate B (A has superset of visited vertices)
    CHECK(ng.domination_cost(Direction::Forward, 2, sA2, sB1) == INF);
}

TEST_CASE("NgPathResource: domination transitivity") {
    auto ng = make_ng5();

    uint64_t s0 = 0b000;  // empty
    uint64_t s1 = 0b010;  // {bit 1}
    uint64_t s2 = 0b110;  // {bit 1, bit 2}

    // s0 ⊆ s1 ⊆ s2 → chain holds
    CHECK(ng.domination_cost(Direction::Forward, 1, s0, s1) == 0.0);
    CHECK(ng.domination_cost(Direction::Forward, 1, s1, s2) == 0.0);
    CHECK(ng.domination_cost(Direction::Forward, 1, s0, s2) == 0.0);

    // Reverse: none holds
    CHECK(ng.domination_cost(Direction::Forward, 1, s2, s1) == INF);
    CHECK(ng.domination_cost(Direction::Forward, 1, s1, s0) == INF);
}

TEST_CASE("NgPathResource: domination with disjoint bits") {
    auto ng = make_ng5();

    uint64_t sa = 0b001;
    uint64_t sb = 0b010;

    // Neither dominates the other
    CHECK(ng.domination_cost(Direction::Forward, 1, sa, sb) == INF);
    CHECK(ng.domination_cost(Direction::Forward, 1, sb, sa) == INF);
}

TEST_CASE("NgPathResource: domination after extend preserves subset") {
    auto ng = make_ng5();

    // Two labels at v1 with s1 ⊆ s2. After extending both through same arc,
    // the subset relationship should hold at the target vertex.
    // Both have self bit for v1 set (as they're at v1)
    uint64_t self1 = 1ULL << ng.self_bit_[1];
    uint64_t s1_at_v1 = self1;  // just self bit
    // v0 in v1's ordering: bit_map[1*5+0]=1 → bit 1 set
    uint64_t s2_at_v1 = self1 | (1ULL << ng.bit_map[1 * 5 + 0]);  // self + v0 visited

    CHECK(ng.domination_cost(Direction::Forward, 1, s1_at_v1, s2_at_v1) == 0.0);

    // Extend both through arc 2 (1→2)
    auto [ext1, c1] = ng.extend_along_arc(Direction::Forward, s1_at_v1, 2);
    REQUIRE(c1 == 0.0);
    auto [ext2, c2] = ng.extend_along_arc(Direction::Forward, s2_at_v1, 2);
    REQUIRE(c2 == 0.0);

    // ext1 ⊆ ext2 should still hold at v2
    CHECK(ng.domination_cost(Direction::Forward, 2, ext1, ext2) == 0.0);
}

// ── Concatenation ──

TEST_CASE("NgPathResource: concatenation rejects shared visited vertices") {
    auto ng = make_ng5();

    // Disjoint bits → ok
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, 0b0010, 0b0100) == 0.0);
    // Overlapping → cycle
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, 0b0010, 0b0010) == INF);
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, 0b0111, 0b0001) == INF);
    // Empty fw → ok
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, 0ULL, 0b1111) == 0.0);
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, 0ULL, 0ULL) == 0.0);
}

// ── Across-arc Concatenation via extend + concatenation_cost ──

TEST_CASE("NgPathResource: across-arc via extend + concat detects overlap") {
    auto ng = make_ng5();

    // Arc 2: 1→2. Test across-arc concatenation of fw@v1 + bw@v2.

    // fw state at v1 with self bit set (fresh from source, extended to v1)
    auto [fw_at_v1, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);

    // bw state at v2 with self bit set
    auto [bw_at_v2, ignored_cost] = ng.extend_to_vertex(Direction::Backward, 0ULL, 2);

    // Extend fw through arc 2 (1→2): remaps v1's self bit → v1's pos in v2's
    // ordering Does NOT set v2's self bit (that's extend_to_vertex's job, not
    // done for concatenation)
    auto [ext, ec] = ng.extend_along_arc(Direction::Forward, fw_at_v1, 2);
    REQUIRE(ec == 0.0);

    // ext has v1 mapped in v2's ordering, but NOT v2's self bit.
    // bw has v2's self bit set. No overlap → feasible.
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, ext, bw_at_v2) == 0.0);

    // Now make bw have v1 visited in v2's ordering too
    int8_t v1_in_v2 = ng.bit_map[2 * 5 + 1];
    REQUIRE(v1_in_v2 >= 0);
    uint64_t bw_with_v1 = bw_at_v2 | (1ULL << v1_in_v2);

    // v1 in extended fw and v1 in bw → overlap → cycle
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, ext, bw_with_v1) == INF);
}

TEST_CASE("NgPathResource: across-arc extend detects j visited in fw") {
    auto ng = make_ng5();

    // Arc 2: 1→2. If v2 was already visited in fw path, extend should fail.

    // fw state at v1 with v2 marked (v2 ∈ N(v1) at bit_map[1*5+2]=2)
    int8_t v2_in_v1 = ng.bit_map[1 * 5 + 2];
    REQUIRE(v2_in_v1 >= 0);
    uint64_t fw_with_v2 = (1ULL << ng.self_bit_[1]) | (1ULL << v2_in_v1);

    // Extend through arc 2 (1→2): check_mask has v2 in v1's set → v2 is set → INF
    auto [ext, ec] = ng.extend_along_arc(Direction::Forward, fw_with_v2, 2);
    CHECK(ec == INF);
}

TEST_CASE("NgPathResource: across-arc allows disjoint paths") {
    auto ng = make_ng5();

    // Arc 5: 2→3. fw@v2, bw@v3.
    // fw: visited v0, v1, v2
    auto [s0, _0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);  // 0→1
    REQUIRE(c1 == 0.0);
    auto [s1, _1] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);
    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 2);  // 1→2
    REQUIRE(c2 == 0.0);
    auto [s2, _2] = ng.extend_to_vertex(Direction::Forward, s2_arc, 2);

    // bw: visited v4, v3
    auto [sb0, _b0] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);
    auto [sb1_arc, cb1] = ng.extend_along_arc(Direction::Backward, sb0,
                                              7);  // arc 7: 3→4, bw: v4→v3
    REQUIRE(cb1 == 0.0);
    auto [sb1, _b1] = ng.extend_to_vertex(Direction::Backward, sb1_arc, 3);

    // Extend fw through arc 5 (2→3): maps v2's self bit to v3's ordering
    auto [ext_fw, ext_cost] = ng.extend_along_arc(Direction::Forward, s2, 5);
    REQUIRE(ext_cost == 0.0);

    // Check concatenation at v3: extended fw vs bw → paths are 0→1→2→3 and 4→3
    // ext_fw does NOT have v3's self bit. bw has v3's self bit.
    // Other vertices: v2 mapped in v3's ordering by fw. v4 in bw but v4 ∉ N(v3)
    // so not tracked. No vertex visited in both → feasible
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 3, ext_fw, sb1) == 0.0);
}

TEST_CASE("NgPathResource: splice with shared intermediate vertex") {
    auto ng = make_ng5();

    // Across-arc splice on arc 2 (1→2): fw@v1, bw@v2.
    // Both paths visit v1 — should be detected as infeasible.

    // fw at v1 with self bit set
    auto [fw_at_v1, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);

    // bw at v2 with v1 marked in v2's ordering (v1 visited in bw path)
    auto [bw_base, ignored_cost] = ng.extend_to_vertex(Direction::Backward, 0ULL, 2);
    int8_t v1_in_v2 = ng.bit_map[2 * 5 + 1];
    REQUIRE(v1_in_v2 >= 0);
    uint64_t bw_at_v2 = bw_base | (1ULL << v1_in_v2);

    // Extend fw through arc 2 (1→2): maps v1's self bit → v1's pos in v2's
    // ordering
    auto [ext_fw, ext_cost] = ng.extend_along_arc(Direction::Forward, fw_at_v1, 2);
    REQUIRE(ext_cost == 0.0);

    // ext_fw has v1 mapped, bw has v1 marked → overlap → infeasible
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, ext_fw, bw_at_v2) == INF);
}

// ── Empty ng-neighbors degrades to no enforcement ──

TEST_CASE("NgPathResource: empty neighbors = no elementarity") {
    int from[] = {0, 1, 2, 1};
    int to[] = {1, 2, 1, 0};
    std::vector<std::vector<int>> neighbors(3);  // all empty

    NgPathResource ng(3, 4, from, to, neighbors);

    auto s0 = ng.init_state(Direction::Forward);
    CHECK(s0 == 0ULL);

    // self_bit_ for each vertex is 0 (no neighbors)
    CHECK(ng.self_bit_[0] == 0);

    // extend_to_vertex sets bit 0 (self bit)
    auto [sv, _] = ng.extend_to_vertex(Direction::Forward, s0, 0);
    CHECK(sv == 1ULL);

    // Extend 0→1→2→1 — no cycle block because no ng-neighbors
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, sv, 0);
    CHECK(c1 == 0.0);
    auto [s1, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 1);
    CHECK(c2 == 0.0);
    auto [s2, ignored_cost2] = ng.extend_to_vertex(Direction::Forward, s2_arc, 2);

    // Revisit v1 — allowed (no check bits since empty ng-sets)
    auto [s3_arc, c3] = ng.extend_along_arc(Direction::Forward, s2, 2);
    CHECK(c3 == 0.0);
}

// ── ResourcePack with NgPathResource ──

TEST_CASE("ResourcePack<NgPathResource> composes correctly") {
    auto ng = make_ng5();
    auto pack = make_resource_pack(std::move(ng));

    auto states = pack.init_states(Direction::Forward);
    CHECK(std::get<0>(states) == 0ULL);

    // extend_to_vertex to mark source
    auto [vtx_states, vtx_cost] = pack.extend_to_vertex(Direction::Forward, states, 0);
    CHECK(vtx_cost == 0.0);
    CHECK(std::get<0>(vtx_states) != 0ULL);  // self bit set

    // Extend arc 0 (0→1): remaps v0's self bit
    auto [s1, c1] = pack.extend_along_arc(Direction::Forward, vtx_states, 0);
    CHECK(c1 == 0.0);
    CHECK(std::get<0>(s1) != 0ULL);  // v0 mapped

    // Domination: init state (no bits) dominates extended state (has bits)
    CHECK(pack.domination_cost(Direction::Forward, 1, states, s1) == 0.0);
    CHECK(pack.domination_cost(Direction::Forward, 1, s1, states) == INF);
}

// ════════════════════════════════════════════════════════════════
// Concatenation invariant: extend_along_arc does NOT set destination self bit
// ════════════════════════════════════════════════════════════════

TEST_CASE("NgPathResource: extend_along_arc omits destination self bit") {
    auto ng = make_ng5();

    // Label at v1 with self bit set
    auto [s1, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);
    CHECK((s1 & (1ULL << ng.self_bit_[1])) != 0);

    // Extend arc 2: 1→2. After extend_along_arc, state is at v2's ordering
    // but v2's self bit must NOT be set.
    auto [s2_arc, c] = ng.extend_along_arc(Direction::Forward, s1, 2);
    REQUIRE(c == 0.0);
    CHECK((s2_arc & (1ULL << ng.self_bit_[2])) == 0);  // no self bit for v2

    // After extend_to_vertex, it IS set.
    auto [s2, ignored_cost] = ng.extend_to_vertex(Direction::Forward, s2_arc, 2);
    CHECK((s2 & (1ULL << ng.self_bit_[2])) != 0);
}

TEST_CASE(
    "NgPathResource: concatenation correctness — no double-count at splice "
    "vertex") {
    auto ng = make_ng5();

    // Forward label at v2 with visited {v0, v1, v2}
    auto [fw0, _0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [fw1_arc, c1] = ng.extend_along_arc(Direction::Forward, fw0, 0);  // 0→1
    REQUIRE(c1 == 0.0);
    auto [fw1, _1] = ng.extend_to_vertex(Direction::Forward, fw1_arc, 1);
    auto [fw2_arc, c2] = ng.extend_along_arc(Direction::Forward, fw1, 2);  // 1→2
    REQUIRE(c2 == 0.0);
    auto [fw2, _2] = ng.extend_to_vertex(Direction::Forward, fw2_arc, 2);

    // Backward label at v3 with visited {v4, v3}
    auto [bw0, _b0] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);
    auto [bw1_arc, cb1] = ng.extend_along_arc(Direction::Backward, bw0, 7);  // 3→4 bw
    REQUIRE(cb1 == 0.0);
    auto [bw1, _b1] = ng.extend_to_vertex(Direction::Backward, bw1_arc, 3);

    // Across-arc splice on arc 5 (2→3):
    // extend_along_arc fw@v2 through arc → state at v3's ordering, NO v3 self bit
    auto [ext, ec] = ng.extend_along_arc(Direction::Forward, fw2, 5);
    REQUIRE(ec == 0.0);
    CHECK((ext & (1ULL << ng.self_bit_[3])) == 0);  // no self bit for v3

    // bw@v3 HAS v3's self bit. No overlap at v3 → feasible concatenation.
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 3, ext, bw1) == 0.0);
}

// ════════════════════════════════════════════════════════════════
// Self-bit loss when from ∉ N(to)
// ════════════════════════════════════════════════════════════════

TEST_CASE("NgPathResource: self-bit lost when vertex not in target ng-set") {
    auto ng = make_ng5();
    // v4's ng-neighbors are {4, 3, 2}. v0 ∉ N(v4), v1 ∉ N(v4).
    // v0's ng-neighbors are {0, 1, 2}. v4 ∉ N(v0).

    // Build a custom graph to test: vertex with no relationship to target.
    // Use make_ng5: v0's neighbors = {0,1,2}. v4's neighbors = {4,3,2}.
    // Arc 4: 1→4.
    // v1's self_bit_ = 3. Is v1 ∈ N(v4)? bit_map[4*5+1] should be -1.
    CHECK(ng.bit_map[4 * 5 + 1] == -1);  // v1 ∉ N(v4)

    // Label at v1 with self bit set
    auto [s1, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);
    CHECK((s1 & (1ULL << ng.self_bit_[1])) != 0);

    // Extend arc 4 (1→4). v1 ∉ N(v4), so no self-bit shift pair was added.
    // v1's self bit should be LOST at v4.
    auto [s4_arc, c] = ng.extend_along_arc(Direction::Forward, s1, 4);
    REQUIRE(c == 0.0);

    // v1 is not tracked at v4 (not in v4's ng-set)
    CHECK(ng.bit_map[4 * 5 + 1] == -1);
    // State should have no trace of v1 (self bit was not remapped)
    // Only bits that could be set are for vertices in both N(v1) and N(v4).
    // Common: v2 ∈ N(v1) at pos 2, v2 ∈ N(v4) at pos 2. But v2 wasn't visited.
    // So state should be 0.
    CHECK(s4_arc == 0ULL);
}

// ════════════════════════════════════════════════════════════════
// Multi-hop backward composition
// ════════════════════════════════════════════════════════════════

TEST_CASE("NgPathResource: multi-hop backward tracks all visited vertices") {
    auto ng = make_ng5();

    // Backward path: v4 → v3 → v2 → v1 (arcs 7, 5, 8 in reverse)
    auto [s0, _0] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);

    // Arc 7: 3→4. Backward: v4→v3.
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Backward, s0, 7);
    REQUIRE(c1 == 0.0);
    auto [s1, _1] = ng.extend_to_vertex(Direction::Backward, s1_arc, 3);

    // v4 ∉ N(v3) = {3,2,1}, so v4's self bit lost. But v3's self bit set.
    CHECK((s1 & (1ULL << ng.self_bit_[3])) != 0);

    // Arc 5: 2→3. Backward: v3→v2.
    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Backward, s1, 5);
    REQUIRE(c2 == 0.0);
    auto [s2, _2] = ng.extend_to_vertex(Direction::Backward, s2_arc, 2);

    // At v2: v3 should be tracked (v3 ∈ N(v2)={2,1,3} at pos 2)
    int8_t v3_in_v2 = ng.bit_map[2 * 5 + 3];
    CHECK(v3_in_v2 >= 0);
    CHECK((s2 & (1ULL << v3_in_v2)) != 0);
    // v2's self bit set
    CHECK((s2 & (1ULL << ng.self_bit_[2])) != 0);

    // Arc 8: 2→1. Backward: v2→v1. But wait — bw.check_mask for arc 8 is
    // the bit bit_map[to=1][from=2], that of v2 in v1's ng-set.
    // v2 ∈ N(v2) is at v2's ordering. But we need v2 at the CURRENT label's
    // vertex (v2). bw for arc 8: label is at to=1? No — backward on arc 8
    // (from=2, to=1) means label at to=1, extending to from=2. That's v1→v2, not
    // v2→v1. For v2→v1 backward we need an arc where from=1, to=2 traversed
    // backward. That's arc 2 (1→2), traversed backward = v2→v1.

    auto [s3_arc, c3] = ng.extend_along_arc(Direction::Backward, s2, 2);
    REQUIRE(c3 == 0.0);
    auto [s3, _3] = ng.extend_to_vertex(Direction::Backward, s3_arc, 1);

    // At v1: v2 should be tracked (v2 ∈ N(v1)={1,0,2} at pos 2)
    int8_t v2_in_v1 = ng.bit_map[1 * 5 + 2];
    CHECK(v2_in_v1 >= 0);
    CHECK((s3 & (1ULL << v2_in_v1)) != 0);

    // v3 was at v2 (pos 2). Is v3 ∈ N(v1)? bit_map[1*5+3] = -1. Not tracked.
    CHECK(ng.bit_map[1 * 5 + 3] == -1);

    // v1's self bit set
    CHECK((s3 & (1ULL << ng.self_bit_[1])) != 0);

    // Now try to revisit v2: backward on arc 8 (from=2, to=1) = v1→v2.
    // bw.check_mask is the bit bit_map[1*5+2] = v2 in v1's ng-set. v2 is marked →
    // infeasible.
    auto [s4, c4] = ng.extend_along_arc(Direction::Backward, s3, 8);
    CHECK(c4 == INF);
}

// ════════════════════════════════════════════════════════════════
// Mixed ResourcePack: StandardResource + NgPathResource
// ════════════════════════════════════════════════════════════════

TEST_CASE("Mixed ResourcePack extend_to_vertex composes correctly") {
    double consumption[] = {2.0, 3.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double lb[] = {0.0, 0.0, 0.0, 0.0, 0.0};
    double ub[] = {100.0, 100.0, 100.0, 100.0, 100.0};

    auto ng = make_ng5();
    auto pack = make_resource_pack(StandardResource(consumption, lb, ub, 0, 4, 10), std::move(ng));

    auto states = pack.init_states(Direction::Forward);
    CHECK(std::get<0>(states) == 0.0);   // StandardResource: lb[source]
    CHECK(std::get<1>(states) == 0ULL);  // NgPath: empty

    // extend_to_vertex: StandardResource is no-op, NgPath sets self bit
    auto [vtx_states, vtx_cost] = pack.extend_to_vertex(Direction::Forward, states, 0);
    CHECK(vtx_cost == 0.0);
    CHECK(std::get<0>(vtx_states) == 0.0);   // unchanged
    CHECK(std::get<1>(vtx_states) != 0ULL);  // self bit set

    // extend_along_arc: StandardResource adds consumption, NgPath remaps
    auto [arc_states, arc_cost] = pack.extend_along_arc(Direction::Forward, vtx_states, 0);
    CHECK(arc_cost == 0.0);
    CHECK(std::get<0>(arc_states) == 2.0);   // q += consumption[0]
    CHECK(std::get<1>(arc_states) != 0ULL);  // v0 remapped to v1's ordering

    // extend_to_vertex at v1
    auto [v1_states, v1_cost] = pack.extend_to_vertex(Direction::Forward, arc_states, 1);
    CHECK(v1_cost == 0.0);
    CHECK(std::get<0>(v1_states) == 2.0);  // still unchanged
    // NgPath: v1's self bit now set
    auto ng_state = std::get<1>(v1_states);
    NgPathResource ng2 = make_ng5();
    CHECK((ng_state & (1ULL << ng2.self_bit_[1])) != 0);
}

// ════════════════════════════════════════════════════════════════
// NgPathResource — Edge-case tests for (arc type, neighborhood config, state)
// ════════════════════════════════════════════════════════════════

TEST_CASE(
    "NgPathResource: extend_to_vertex v not in own ng-set sets only self "
    "bit") {
    // 3 vertices, neighbors[1] = {0, 2} — v1 NOT in its own ng-set
    int from[] = {0, 1};
    int to[] = {1, 2};
    std::vector<std::vector<int>> neighbors = {{0}, {0, 2}, {2}};
    NgPathResource ng(3, 2, from, to, neighbors);

    CHECK(ng.bit_map[1 * 3 + 0] == 0);   // v0 in N(v1) at pos 0
    CHECK(ng.bit_map[1 * 3 + 2] == 1);   // v2 in N(v1) at pos 1
    CHECK(ng.bit_map[1 * 3 + 1] == -1);  // v1 NOT in N(v1)
    CHECK(ng.self_bit_[1] == 2);         // 2 neighbors → self bit at pos 2

    auto [s, c] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);
    CHECK(c == 0.0);
    // Only self bit set — no neighbor-self bit since v1 ∉ N(v1)
    CHECK(s == (1ULL << 2));
}

TEST_CASE("NgPathResource: self-loop blocked when v is in own ng-set") {
    // 3 vertices, neighbors[1] = {0, 1, 2}, self-loop arc 1→1
    int from[] = {0, 1, 1};
    int to[] = {1, 1, 2};
    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}};
    NgPathResource ng(3, 3, from, to, neighbors);

    CHECK(ng.bit_map[1 * 3 + 1] == 1);  // v1 in N(v1) at pos 1
    CHECK(ng.self_bit_[1] == 3);        // 3 neighbors → self bit at 3

    // extend_to_vertex sets self bit + neighbor-self bit
    auto [s, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);
    CHECK(s == ((1ULL << 3) | (1ULL << 1)));  // self bit + neighbor-self bit

    // Self-loop arc (index 1): fw.check_mask is bit bit_map[1*3+1] = 1, which is set
    auto [s2, c] = ng.extend_along_arc(Direction::Forward, s, 1);
    CHECK(c == INF);
}

TEST_CASE("NgPathResource: self-loop allowed when v not in own ng-set") {
    // 3 vertices, neighbors[1] = {0, 2} (v1 NOT in own ng-set), self-loop 1→1
    int from[] = {0, 1, 1};
    int to[] = {1, 1, 2};
    std::vector<std::vector<int>> neighbors = {{0}, {0, 2}, {2}};
    NgPathResource ng(3, 3, from, to, neighbors);

    CHECK(ng.bit_map[1 * 3 + 1] == -1);  // v1 NOT in N(v1)
    CHECK(ng.self_bit_[1] == 2);

    auto [s, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 1);
    CHECK(s == (1ULL << 2));  // only self bit

    // Self-loop arc (index 1): fw.check_mask = 0 → no check → pass
    auto [s2, c] = ng.extend_along_arc(Direction::Forward, s, 1);
    CHECK(c == 0.0);
}

TEST_CASE("NgPathResource: backward self-loop blocked when v is in own ng-set") {
    // Same graph as "self-loop blocked" test but backward direction
    int from[] = {0, 1, 1};
    int to[] = {1, 1, 2};
    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}};
    NgPathResource ng(3, 3, from, to, neighbors);

    auto [s, _] = ng.extend_to_vertex(Direction::Backward, 0ULL, 1);
    CHECK(s == ((1ULL << 3) | (1ULL << 1)));

    // bw.check_mask for self-loop arc 1→1 is bit bit_map[1*3+1] = 1, which is set
    auto [s2, c] = ng.extend_along_arc(Direction::Backward, s, 1);
    CHECK(c == INF);
}

TEST_CASE("NgPathResource: to in N(from) but bit unset passes") {
    auto ng = make_ng5();

    // v1 ∈ N(v0) at pos 1. State at v0 after extend_to_vertex(0) only.
    // v1's bit (pos 1) is NOT set → extend should pass.
    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);

    // Verify v1 is indeed a neighbor of v0
    CHECK(ng.bit_map[0 * 5 + 1] >= 0);

    // Verify v1's bit is not set
    int8_t v1_pos = ng.bit_map[0 * 5 + 1];
    CHECK((s0 & (1ULL << v1_pos)) == 0);

    // Extend arc 0 (0→1): v1 is neighbor but not visited → pass
    auto [s1, c] = ng.extend_along_arc(Direction::Forward, s0, 0);
    CHECK(c == 0.0);
}

TEST_CASE(
    "NgPathResource: backward extend, to not in N(from) — self-bit "
    "lost") {
    auto ng = make_ng5();

    // Arc 4 (from=1, to=4). Backward: label at v4, extending to v1.
    // bit_map[4*5+1] = -1: v1 ∉ N(v4), so bw.check_mask = 0 → no check
    CHECK(ng.bit_map[4 * 5 + 1] == -1);

    auto [s0, _] = ng.extend_to_vertex(Direction::Backward, 0ULL, 4);

    // v4's self bit and neighbor-self bit should be set
    CHECK((s0 & (1ULL << ng.self_bit_[4])) != 0);

    auto [s1, c] = ng.extend_along_arc(Direction::Backward, s0, 4);
    CHECK(c == 0.0);

    // v4 ∉ N(v1), so v4's self-bit shift pair wasn't added → state should be 0
    // (only shared neighbors could survive, but v4's self bit is lost)
    CHECK(s1 == 0ULL);
}

TEST_CASE(
    "NgPathResource: asymmetric neighborhoods — from not in N(to) but "
    "to in N(from)") {
    // 3 vertices. neighbors[0] = {1} (just v1), neighbors[1] = {} (empty)
    int from[] = {0, 1};
    int to[] = {1, 2};
    std::vector<std::vector<int>> neighbors = {{1}, {}, {}};
    NgPathResource ng(3, 2, from, to, neighbors);

    // v1 ∈ N(v0) at pos 0
    CHECK(ng.bit_map[0 * 3 + 1] == 0);
    // v0 ∉ N(v1) (N(v1) is empty)
    CHECK(ng.bit_map[1 * 3 + 0] == -1);
    CHECK(ng.self_bit_[0] == 1);  // 1 neighbor → self bit at 1

    auto [s0, _] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    // self_bit_[0]=1 set. v0∈N(v0)? bit_map[0*3+0]=-1 → no neighbor-self.
    CHECK(s0 == (1ULL << 1));

    // Extend arc 0 (0→1): check v1 at pos 0 → NOT set → pass
    auto [s1, c] = ng.extend_along_arc(Direction::Forward, s0, 0);
    CHECK(c == 0.0);

    // No bits survive: v0's self-bit not remapped (v0∉N(v1)), no shared neighbors
    CHECK(s1 == 0ULL);
}

TEST_CASE("NgPathResource: self-loop remap preserves other neighbor bits") {
    // 3 vertices, all fully connected neighborhoods, arcs: 0→1, 1→1 (self-loop)
    int from[] = {0, 1};
    int to[] = {1, 1};
    std::vector<std::vector<int>> neighbors = {{0, 1, 2}, {0, 1, 2}, {0, 1, 2}};
    NgPathResource ng(3, 2, from, to, neighbors);

    // bit_map[v*3+w] = w for all v (symmetric, same ordering)
    CHECK(ng.bit_map[1 * 3 + 0] == 0);
    CHECK(ng.bit_map[1 * 3 + 1] == 1);
    CHECK(ng.bit_map[1 * 3 + 2] == 2);
    CHECK(ng.self_bit_[1] == 3);

    // Path: extend_to_vertex(0) → arc 0→1 → extend_to_vertex(1)
    auto [s0, _0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    REQUIRE(c1 == 0.0);
    auto [s1, _1] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    // v0 mapped at bit 0, v1 self bit at 3, v1 neighbor-self at 1
    CHECK((s1 & (1ULL << 0)) != 0);  // v0
    CHECK((s1 & (1ULL << 3)) != 0);  // v1 self
    CHECK((s1 & (1ULL << 1)) != 0);  // v1 neighbor-self

    // Self-loop should be blocked (v1 neighbor-self bit at pos 1 is set)
    auto [s2, c2] = ng.extend_along_arc(Direction::Forward, s1, 1);
    CHECK(c2 == INF);

    // Now test: artificially clear the v1-as-neighbor bit (pos 1) but keep v0's
    // bit. This simulates a state where we're at v1 but haven't marked v1 as
    // neighbor-visited.
    uint64_t artificial = (1ULL << 0) | (1ULL << 3);  // v0 at pos 0, self bit 3
    auto [s3, c3] = ng.extend_along_arc(Direction::Forward, artificial, 1);
    CHECK(c3 == 0.0);  // check bit 1 not set → pass

    // After remap through self-loop (identity for neighbor bits, self-bit→pos 1):
    // bit 0 (v0) → pair (0,0) → bit 0 survives
    // bit 3 (self) → pair (3,1) → bit 1
    CHECK((s3 & (1ULL << 0)) != 0);  // v0 survives
    CHECK((s3 & (1ULL << 1)) != 0);  // self remapped to neighbor-self pos
}

TEST_CASE("NgPathResource: domination with v not in own ng-set") {
    // neighbors[1] = {0, 2} (v1 NOT in N(v1)). self_bit_[1] = 2.
    int from[] = {0};
    int to[] = {1};
    std::vector<std::vector<int>> neighbors = {{0}, {0, 2}, {2}};
    NgPathResource ng(3, 1, from, to, neighbors);

    CHECK(ng.self_bit_[1] == 2);
    CHECK(ng.bit_map[1 * 3 + 1] == -1);  // v1 NOT in N(v1)

    // Two labels at v1, both with self-bit set
    uint64_t self_only = (1ULL << 2);                   // just self bit
    uint64_t self_plus_v0 = (1ULL << 2) | (1ULL << 0);  // self + v0 visited

    // Fewer bits dominates more bits
    CHECK(ng.domination_cost(Direction::Forward, 1, self_only, self_plus_v0) == 0.0);
    // More bits cannot dominate fewer
    CHECK(ng.domination_cost(Direction::Forward, 1, self_plus_v0, self_only) == INF);
    // Equal → dominates
    CHECK(ng.domination_cost(Direction::Forward, 1, self_only, self_only) == 0.0);
}

TEST_CASE(
    "NgPathResource: concatenation trivially passes when fw state is "
    "empty after remap") {
    // N(0)={0,1}, N(1)={1}, N(2)={2}. Arcs: 0→1, 1→2.
    // After extending 0→1→2, fw state becomes 0 (no shared neighbors).
    int from[] = {0, 1};
    int to[] = {1, 2};
    std::vector<std::vector<int>> neighbors = {{0, 1}, {1}, {2}};
    NgPathResource ng(3, 2, from, to, neighbors);

    CHECK(ng.self_bit_[0] == 2);  // 2 neighbors
    CHECK(ng.self_bit_[1] == 1);  // 1 neighbor
    CHECK(ng.self_bit_[2] == 1);  // 1 neighbor

    // fw path: source v0, extend to v1, extend to v2
    auto [s0, _0] = ng.extend_to_vertex(Direction::Forward, 0ULL, 0);
    auto [s1_arc, c1] = ng.extend_along_arc(Direction::Forward, s0, 0);
    REQUIRE(c1 == 0.0);
    auto [s1, _1] = ng.extend_to_vertex(Direction::Forward, s1_arc, 1);

    // Extend arc 1 (1→2): v1∉N(v2), v2∉N(v1) → no check, no shared neighbors
    auto [s2_arc, c2] = ng.extend_along_arc(Direction::Forward, s1, 1);
    CHECK(c2 == 0.0);
    CHECK(s2_arc == 0ULL);  // all bits lost — no overlap possible

    // bw label at v2 with self bit set
    auto [bw, _b] = ng.extend_to_vertex(Direction::Backward, 0ULL, 2);
    CHECK(bw != 0ULL);

    // Concatenation: 0 & bw = 0 → always feasible
    CHECK(ng.concatenation_cost(Symmetry::Asymmetric, 2, s2_arc, bw) == 0.0);
}

// ════════════════════════════════════════════════════════════════
// Solver-level tests with NgPathResource
// ════════════════════════════════════════════════════════════════

// Helper: 4-vertex graph with a negative-cost cycle.
//
//   0 --(-5)--> 1 --(-5)--> 2 --(-5)--> 1  (cycle!)  --> 3
//   0 --( 1)--> 3  (direct)
//
// Without ng-path: solver exploits the 1→2→1 cycle.
// With full ng-path: cycle is blocked, best elementary = -9.

static ProblemView make_cycle_pv(int* from, int* to, double* cost, double* time_d, double* tw_lb,
                                 double* tw_ub, const double** arc_res, const double** v_lb,
                                 const double** v_ub) {
    from[0] = 0;
    to[0] = 1;
    cost[0] = -5.0;
    time_d[0] = 1.0;
    from[1] = 0;
    to[1] = 3;
    cost[1] = 1.0;
    time_d[1] = 1.0;
    from[2] = 1;
    to[2] = 2;
    cost[2] = -5.0;
    time_d[2] = 1.0;
    from[3] = 2;
    to[3] = 1;
    cost[3] = -5.0;
    time_d[3] = 1.0;
    from[4] = 1;
    to[4] = 3;
    cost[4] = 1.0;
    time_d[4] = 1.0;
    from[5] = 2;
    to[5] = 3;
    cost[5] = 1.0;
    time_d[5] = 1.0;

    tw_lb[0] = 0;
    tw_lb[1] = 0;
    tw_lb[2] = 0;
    tw_lb[3] = 0;
    tw_ub[0] = 100;
    tw_ub[1] = 100;
    tw_ub[2] = 100;
    tw_ub[3] = 100;

    arc_res[0] = time_d;
    v_lb[0] = tw_lb;
    v_ub[0] = tw_ub;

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
    return pv;
}

using NgPack = ResourcePack<NgPathResource>;

static auto make_full_neighbors(int n) {
    std::vector<std::vector<int>> neighbors(n);
    for (int v = 0; v < n; ++v) {
        neighbors[v].resize(n);
        // Put self first, then others
        neighbors[v][0] = v;
        for (int w = 0, pos = 1; w < n; ++w) {
            if (w != v) {
                neighbors[v][pos++] = w;
            }
        }
    }
    return neighbors;
}

// Helper: verify all paths are elementary (no repeated vertices).
static void check_elementary(const auto& paths) {
    for (auto& p : paths) {
        auto& v = p.vertices;
        for (size_t i = 0; i < v.size(); ++i) {
            for (size_t j = i + 1; j < v.size(); ++j) {
                CHECK(v[i] != v[j]);
            }
        }
    }
}

TEST_CASE("Solver: ng-path blocks cycles, mono and bidir agree") {
    int from[6];
    int to[6];
    double cost[6];
    double time_d[6];
    double tw_lb[4];
    double tw_ub[4];
    const double* arc_res[1];
    const double* v_lb[1];
    const double* v_ub[1];
    auto pv = make_cycle_pv(from, to, cost, time_d, tw_lb, tw_ub, arc_res, v_lb, v_ub);

    auto neighbors = make_full_neighbors(4);

    // Mono
    NgPathResource ng_m(4, 6, from, to, neighbors);
    Solver<NgPack> mono(pv, make_resource_pack(std::move(ng_m)),
                        {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    mono.build();
    mono.set_stage(Stage::Exact);
    auto mono_paths = mono.solve();

    REQUIRE(!mono_paths.empty());
    CHECK(mono_paths[0].reduced_cost == approx(-9.0));
    check_elementary(mono_paths);

    // Bidir — must agree
    NgPathResource ng_b(4, 6, from, to, neighbors);
    Solver<NgPack> bidir(pv, make_resource_pack(std::move(ng_b)),
                         {.bucket_steps = {10.0, 1.0}, .bidirectional = true, .theta = 1e9});
    bidir.build();
    bidir.set_stage(Stage::Exact);
    auto bidir_paths = bidir.solve();

    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost == approx(-9.0));
    check_elementary(bidir_paths);
}

// ── NgPathView: the borrowing split (flowty/flowty#58) ──

static_assert(Resource<NgPathView>);
static_assert(sizeof(NgPathView) == sizeof(void*));
static_assert(!std::is_default_constructible_v<NgPathView>);  // would dereference null
static_assert(std::is_trivially_copyable_v<NgPathView>);
// BucketGraph finds the ng resource by duck-typing compress_state; the view
// must still be found, or it silently loses the ng-bit pre-filter.
static_assert(detail::NgResourceIndex<ResourcePack<NgPathView>>::has_ng);
static_assert(detail::NgResourceIndex<ResourcePack<NgPathResource>>::has_ng);
// No view of a temporary.
static_assert(!std::is_constructible_v<NgPathView, NgPathData&&>);

TEST_CASE("NgPathView: matches the owning resource on every operation") {
    const auto ng = make_ng5();
    const NgPathView view = ng.view();
    // States over the local bits of a 3-neighbor set plus the self bit.
    for (uint32_t s = 0; s < 16; ++s) {
        for (auto dir : {Direction::Forward, Direction::Backward}) {
            for (int a = 0; a < 10; ++a) {
                CHECK(view.extend_along_arc(dir, s, a) == ng.extend_along_arc(dir, s, a));
            }
            for (int v = 0; v < 5; ++v) {
                CHECK(view.extend_to_vertex(dir, s, v) == ng.extend_to_vertex(dir, s, v));
                CHECK(view.compress_state(s, v) == ng.compress_state(s, v));
                for (uint32_t s2 = 0; s2 < 16; ++s2) {
                    CHECK(view.domination_cost(dir, v, s, s2) == ng.domination_cost(dir, v, s, s2));
                }
            }
        }
        for (uint32_t s2 = 0; s2 < 16; ++s2) {
            CHECK(view.concatenation_cost(Symmetry::Symmetric, 0, s, s2) ==
                  ng.concatenation_cost(Symmetry::Symmetric, 0, s, s2));
        }
    }
    CHECK(view.symmetric() == ng.symmetric());
    CHECK(view.init_state(Direction::Forward) == ng.init_state(Direction::Forward));
    CHECK(view.min_domination_cost() == ng.min_domination_cost());
}

TEST_CASE("Solver: borrowed ng data solves like the owning resource") {
    int from[6];
    int to[6];
    double cost[6];
    double time_d[6];
    double tw_lb[4];
    double tw_ub[4];
    const double* arc_res[1];
    const double* v_lb[1];
    const double* v_ub[1];
    auto pv = make_cycle_pv(from, to, cost, time_d, tw_lb, tw_ub, arc_res, v_lb, v_ub);

    // Built once, borrowed by both solvers.
    const NgPathData ng_data(4, 6, from, to, make_full_neighbors(4));
    using ViewPack = ResourcePack<NgPathView>;
    for (const bool bidirectional : {false, true}) {
        CAPTURE(bidirectional);
        Solver<ViewPack> solver(
            pv, ViewPack(NgPathView(ng_data)),
            {.bucket_steps = {10.0, 1.0}, .bidirectional = bidirectional, .theta = 1e9});
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == approx(-9.0));
        check_elementary(paths);
    }
}

TEST_CASE("Solver: without ng-path, cycles are exploited") {
    int from[6];
    int to[6];
    double cost[6];
    double time_d[6];
    double tw_lb[4];
    double tw_ub[4];
    const double* arc_res[1];
    const double* v_lb[1];
    const double* v_ub[1];
    auto pv = make_cycle_pv(from, to, cost, time_d, tw_lb, tw_ub, arc_res, v_lb, v_ub);

    Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost < -9.0 - 1e-6);
}

TEST_CASE("Solver: bidir across-arc splice finds optimal elementary path") {
    // 6 vertices, source=0, sink=5.
    // Optimal elementary: 0→1→3→5 (cost=-21), crosses bidir midpoint.
    // Arcs:       cost     time
    // 0→1 (0)    -10       25
    // 0→2 (1)     -1        1
    // 1→3 (2)    -10       30    ← crosses midpoint
    // 2→3 (3)     -1        1
    // 2→4 (4)     -1        1
    // 3→5 (5)     -1       25
    // 4→5 (6)     -1        1

    const int N = 7;
    int from[N] = {0, 0, 1, 2, 2, 3, 4};
    int to[N] = {1, 2, 3, 3, 4, 5, 5};
    double cost[N] = {-10, -1, -10, -1, -1, -1, -1};
    double time_d[N] = {25, 1, 30, 1, 1, 25, 1};
    double tw_lb[6] = {0, 0, 0, 0, 0, 0};
    double tw_ub[6] = {100, 100, 100, 100, 100, 100};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 6;
    pv.source = 0;
    pv.sink = 5;
    pv.n_arcs = N;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    auto neighbors = make_full_neighbors(6);

    // Mono
    NgPathResource ng_m(6, N, from, to, neighbors);
    Solver<NgPack> mono(pv, make_resource_pack(std::move(ng_m)),
                        {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    mono.build();
    mono.set_stage(Stage::Exact);
    auto mono_paths = mono.solve();
    REQUIRE(!mono_paths.empty());
    CHECK(mono_paths[0].reduced_cost == approx(-21.0));
    check_elementary(mono_paths);

    // Bidir must find same cost via across-arc splice
    NgPathResource ng_b(6, N, from, to, neighbors);
    Solver<NgPack> bidir(pv, make_resource_pack(std::move(ng_b)),
                         {.bucket_steps = {10.0, 1.0}, .bidirectional = true, .theta = 1e9});
    bidir.build();
    bidir.set_stage(Stage::Exact);
    auto bidir_paths = bidir.solve();
    REQUIRE(!bidir_paths.empty());
    CHECK(bidir_paths[0].reduced_cost <= mono_paths[0].reduced_cost + 1e-6);
    check_elementary(bidir_paths);
}

TEST_CASE("Solver: bidir with cycle + concatenation") {
    // 5 vertices, source=0, sink=4.
    // Negative cycle 1→2→1 plus the optimal path must cross bidir midpoint.
    //
    // Arcs:           cost    time
    // 0→1 (0)         -10      20
    // 0→3 (1)          -1       1
    // 1→2 (2)         -10      15    ← crosses midpoint
    // 2→1 (3)         -10       1    (cycle back)
    // 1→4 (4)           1      30
    // 2→4 (5)           1      30
    // 3→4 (6)          -1       1
    //
    // Without ng: cycle 1→2→1→2→... exploited.
    // With ng: best elementary = 0→1→2→4 (cost = -10 + -10 + 1 = -19)
    // The 1→2 arc crosses midpoint → bidir needs across-arc splice.

    const int N = 7;
    int from[N] = {0, 0, 1, 2, 1, 2, 3};
    int to[N] = {1, 3, 2, 1, 4, 4, 4};
    double cost[N] = {-10, -1, -10, -10, 1, 1, -1};
    double time_d[N] = {20, 1, 15, 1, 30, 30, 1};
    double tw_lb[5] = {0, 0, 0, 0, 0};
    double tw_ub[5] = {100, 100, 100, 100, 100};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 5;
    pv.source = 0;
    pv.sink = 4;
    pv.n_arcs = N;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    auto neighbors = make_full_neighbors(5);

    // Without ng: cycle exploited
    {
        Solver<EmptyPack> solver(pv, EmptyPack{}, {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost < -19.0 - 1e-6);
    }

    // Mono with ng: elementary optimum
    double mono_best;
    {
        NgPathResource ng(5, N, from, to, neighbors);
        Solver<NgPack> solver(pv, make_resource_pack(std::move(ng)),
                              {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();
        REQUIRE(!paths.empty());
        mono_best = paths[0].reduced_cost;
        CHECK(mono_best == approx(-19.0));
        check_elementary(paths);
    }

    // Bidir with ng: must agree
    {
        NgPathResource ng(5, N, from, to, neighbors);
        Solver<NgPack> solver(pv, make_resource_pack(std::move(ng)),
                              {.bucket_steps = {10.0, 1.0}, .bidirectional = true, .theta = 1e9});
        solver.build();
        solver.set_stage(Stage::Exact);
        auto paths = solver.solve();
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost <= mono_best + 1e-6);
        check_elementary(paths);
    }
}

// ════════════════════════════════════════════════════════════════
// CumulativeCostResource (R^cc) — Meta-Solver 2026 §5
// ════════════════════════════════════════════════════════════════

TEST_CASE("CumulativeCostResource: init_state") {
    double travel[] = {1.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    auto sf = res.init_state(Direction::Forward);
    CHECK(sf.S == 0.0);
    CHECK(sf.T_or_W == 0.0);

    auto sb = res.init_state(Direction::Backward);
    CHECK(sb.S == 0.0);
    CHECK(sb.T_or_W == 0.0);
}

TEST_CASE("CumulativeCostResource: extend_along_arc forward") {
    // Arc 0: travel_time=3, weight=2
    // Arc 1: travel_time=5, weight=1
    double travel[] = {3.0, 5.0};
    double wt[] = {2.0, 1.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 2);

    // Start: S=0, T=0. Extend arc 0: delta = w*(T+l) = 2*(0+3) = 6
    auto [s1, c1] = res.extend_along_arc(Direction::Forward, {.S = 0.0, .T_or_W = 0.0}, 0);
    CHECK(s1.S == approx(6.0));
    CHECK(s1.T_or_W == approx(3.0));
    CHECK(c1 == approx(6.0));

    // Continue: S=6, T=3. Extend arc 1: delta = 1*(3+5) = 8
    auto [s2, c2] = res.extend_along_arc(Direction::Forward, s1, 1);
    CHECK(s2.S == approx(14.0));
    CHECK(s2.T_or_W == approx(8.0));
    CHECK(c2 == approx(8.0));
}

TEST_CASE("CumulativeCostResource: extend_along_arc backward") {
    // Arc 0: travel_time=3, weight=2
    double travel[] = {3.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    // Start: S=0, W=0. Extend arc 0: delta = (W+w)*l = (0+2)*3 = 6
    auto [s1, c1] = res.extend_along_arc(Direction::Backward, {.S = 0.0, .T_or_W = 0.0}, 0);
    CHECK(s1.S == approx(6.0));
    CHECK(s1.T_or_W == approx(2.0));  // W' = 0 + 2
    CHECK(c1 == approx(6.0));
}

TEST_CASE("CumulativeCostResource: extend_to_vertex is no-op") {
    double travel[] = {1.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    auto [s, c] = res.extend_to_vertex(Direction::Forward, {.S = 5.0, .T_or_W = 3.0}, 1);
    CHECK(s.S == 5.0);
    CHECK(s.T_or_W == 3.0);
    CHECK(c == 0.0);
}

TEST_CASE("CumulativeCostResource: domination_cost forward") {
    double travel[] = {1.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    // Forward: max(0, T1-T2) * W_max. S is in the label costs already, so
    // it is not compared (#252).
    // s1={S=5, T=3}, s2={S=2, T=1}: max(0,3-1)*10 = 20
    CHECK(res.domination_cost(Direction::Forward, 0, {5.0, 3.0}, {2.0, 1.0}) == approx(20.0));

    // When T1 < T2: max(0, T1-T2)*W_max = 0, whatever S1 - S2
    CHECK(res.domination_cost(Direction::Forward, 0, {5.0, 1.0}, {2.0, 3.0}) == approx(0.0));
    CHECK(res.domination_cost(Direction::Forward, 0, {0.0, 1.0}, {2.0, 1.0}) == approx(0.0));

    // Equal states → 0
    CHECK(res.domination_cost(Direction::Forward, 0, {5.0, 3.0}, {5.0, 3.0}) == approx(0.0));
}

TEST_CASE("CumulativeCostResource: domination_cost backward") {
    double travel[] = {1.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    // Backward: max(0, W1-W2) * T_max
    // s1={S=5, W=3}, s2={S=2, W=1}: max(0,3-1)*20 = 40
    CHECK(res.domination_cost(Direction::Backward, 0, {5.0, 3.0}, {2.0, 1.0}) == approx(40.0));
    CHECK(res.domination_cost(Direction::Backward, 0, {0.0, 1.0}, {2.0, 3.0}) == approx(0.0));
}

TEST_CASE("CumulativeCostResource: concatenation_cost") {
    double travel[] = {1.0};
    double wt[] = {2.0};
    CumulativeCostResource res(travel, wt, 10.0, 20.0, 1);

    // T_fw * W_bw
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 0, {0.0, 4.0}, {0.0, 3.0}) == approx(12.0));
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 0, {0.0, 0.0}, {0.0, 5.0}) == approx(0.0));
}

TEST_CASE("ResourcePack<CumulativeCostResource> extend + domination") {
    double travel[] = {3.0, 5.0};
    double wt[] = {2.0, 1.0};
    auto pack = make_resource_pack(CumulativeCostResource(travel, wt, 10.0, 20.0, 2));

    auto states = pack.init_states(Direction::Forward);
    auto& s0 = std::get<0>(states);
    CHECK(s0.S == 0.0);
    CHECK(s0.T_or_W == 0.0);

    auto [s1, c1] = pack.extend_along_arc(Direction::Forward, states, 0);
    CHECK(c1 == approx(6.0));
    CHECK(std::get<0>(s1).S == approx(6.0));

    // Domination: init (0,0) vs extended (6,3) → max(0,0-3)*10 = 0
    CHECK(pack.domination_cost(Direction::Forward, 0, states, s1) == approx(0.0));
    // Extended vs init → max(0,3-0)*10 = 30
    CHECK(pack.domination_cost(Direction::Forward, 0, s1, states) == approx(30.0));
}

// ════════════════════════════════════════════════════════════════
// PickupDeliveryResource (R^spd) — Meta-Solver 2026 §6
// ════════════════════════════════════════════════════════════════

TEST_CASE("PickupDeliveryResource: init_state") {
    double pk[] = {0.0, 1.0, 2.0};
    double dl[] = {0.0, 3.0, 1.0};
    PickupDeliveryResource res(pk, dl, 10.0, 3);

    auto sf = res.init_state(Direction::Forward);
    CHECK(sf.P == 0.0);
    CHECK(sf.D == 10.0);

    auto sb = res.init_state(Direction::Backward);
    CHECK(sb.P == 10.0);
    CHECK(sb.D == 0.0);
}

TEST_CASE("PickupDeliveryResource: extend_to_vertex forward feasible") {
    double pk[] = {0.0, 3.0, 2.0};
    double dl[] = {0.0, 1.0, 4.0};
    PickupDeliveryResource res(pk, dl, 10.0, 3);

    // Start: P=0, D=10. Visit v1: p=3, d=1.
    // P' = 0+3 = 3, D' = min(10-1, 10-3) = min(9, 7) = 7
    auto [s1, c1] = res.extend_to_vertex(Direction::Forward, {.P = 0.0, .D = 10.0}, 1);
    CHECK(c1 == 0.0);
    CHECK(s1.P == approx(3.0));
    CHECK(s1.D == approx(7.0));
}

TEST_CASE("PickupDeliveryResource: extend_to_vertex forward infeasible pickup") {
    double pk[] = {0.0, 8.0};
    double dl[] = {0.0, 0.0};
    PickupDeliveryResource res(pk, dl, 10.0, 2);

    // P=5, D=5. Visit v1: p=8. P+p = 13 > Q=10 → infeasible
    auto [s, c] = res.extend_to_vertex(Direction::Forward, {.P = 5.0, .D = 5.0}, 1);
    CHECK(c >= INF);
}

TEST_CASE("PickupDeliveryResource: extend_to_vertex forward infeasible delivery") {
    double pk[] = {0.0, 0.0};
    double dl[] = {0.0, 7.0};
    PickupDeliveryResource res(pk, dl, 10.0, 2);

    // P=0, D=5. Visit v1: d=7. d > D → infeasible
    auto [s, c] = res.extend_to_vertex(Direction::Forward, {.P = 0.0, .D = 5.0}, 1);
    CHECK(c >= INF);
}

TEST_CASE("PickupDeliveryResource: extend_to_vertex backward feasible") {
    double pk[] = {0.0, 2.0, 3.0};
    double dl[] = {0.0, 1.0, 4.0};
    PickupDeliveryResource res(pk, dl, 10.0, 3);

    // Start bw: P_bar=10, D_bar=0. Visit v2: p=3, d=4.
    // D_bar' = 0+4 = 4, P_bar' = min(10-3, 10-4) = min(7, 6) = 6
    auto [s1, c1] = res.extend_to_vertex(Direction::Backward, {.P = 10.0, .D = 0.0}, 2);
    CHECK(c1 == 0.0);
    CHECK(s1.P == approx(6.0));
    CHECK(s1.D == approx(4.0));
}

TEST_CASE("PickupDeliveryResource: extend_to_vertex backward infeasible") {
    double pk[] = {0.0, 8.0};
    double dl[] = {0.0, 0.0};
    PickupDeliveryResource res(pk, dl, 10.0, 2);

    // P_bar=5, D_bar=3. Visit v1: p=8. p > P_bar → infeasible
    auto [s, c] = res.extend_to_vertex(Direction::Backward, {.P = 5.0, .D = 3.0}, 1);
    CHECK(c >= INF);
}

TEST_CASE("PickupDeliveryResource: extend_along_arc is no-op") {
    double pk[] = {0.0, 1.0};
    double dl[] = {0.0, 2.0};
    PickupDeliveryResource res(pk, dl, 10.0, 2);

    auto [s, c] = res.extend_along_arc(Direction::Forward, {.P = 3.0, .D = 7.0}, 0);
    CHECK(s.P == 3.0);
    CHECK(s.D == 7.0);
    CHECK(c == 0.0);
}

TEST_CASE("PickupDeliveryResource: domination_cost forward") {
    double pk[] = {0.0};
    double dl[] = {0.0};
    PickupDeliveryResource res(pk, dl, 10.0, 1);

    // P1 <= P2 and D1 >= D2 → 0 (s1 dominates)
    CHECK(res.domination_cost(Direction::Forward, 0, {2.0, 8.0}, {3.0, 7.0}) == 0.0);
    // P1 > P2 → INF
    CHECK(res.domination_cost(Direction::Forward, 0, {4.0, 8.0}, {3.0, 7.0}) == INF);
    // D1 < D2 → INF
    CHECK(res.domination_cost(Direction::Forward, 0, {2.0, 6.0}, {3.0, 7.0}) == INF);
    // Equal → 0
    CHECK(res.domination_cost(Direction::Forward, 0, {3.0, 7.0}, {3.0, 7.0}) == 0.0);
    // Exact, no EPS: s1 one rounding error worse on P or D does not dominate (#114)
    CHECK(res.domination_cost(Direction::Forward, 0, {0.1 + 0.2, 7.0}, {0.3, 7.0}) == INF);
    CHECK(res.domination_cost(Direction::Forward, 0, {3.0, 0.3}, {3.0, 0.1 + 0.2}) == INF);
}

TEST_CASE("PickupDeliveryResource: domination_cost backward") {
    double pk[] = {0.0};
    double dl[] = {0.0};
    PickupDeliveryResource res(pk, dl, 10.0, 1);

    // D_bar1 <= D_bar2 and P_bar1 >= P_bar2 → 0
    CHECK(res.domination_cost(Direction::Backward, 0, {8.0, 2.0}, {7.0, 3.0}) == 0.0);
    // D_bar1 > D_bar2 → INF
    CHECK(res.domination_cost(Direction::Backward, 0, {8.0, 4.0}, {7.0, 3.0}) == INF);
    // P_bar1 < P_bar2 → INF
    CHECK(res.domination_cost(Direction::Backward, 0, {6.0, 2.0}, {7.0, 3.0}) == INF);
    // Exact, no EPS (#114)
    CHECK(res.domination_cost(Direction::Backward, 0, {7.0, 0.1 + 0.2}, {7.0, 0.3}) == INF);
    CHECK(res.domination_cost(Direction::Backward, 0, {0.3, 3.0}, {0.1 + 0.2, 3.0}) == INF);
}

TEST_CASE("PickupDeliveryResource: concatenation_cost") {
    double pk[] = {0.0};
    double dl[] = {0.0};
    PickupDeliveryResource res(pk, dl, 10.0, 1);

    // Compatible: P_fw <= P_bar_bw and D_bar_bw <= D_fw
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 0, {3.0, 7.0}, {5.0, 2.0}) == 0.0);
    // P_fw > P_bar_bw → INF
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 0, {6.0, 7.0}, {5.0, 2.0}) == INF);
    // D_bar_bw > D_fw → INF
    CHECK(res.concatenation_cost(Symmetry::Asymmetric, 0, {3.0, 4.0}, {5.0, 5.0}) == INF);
}

TEST_CASE("ResourcePack<PickupDeliveryResource> through solver-like sequence") {
    double pk[] = {0.0, 3.0, 2.0, 0.0};
    double dl[] = {0.0, 1.0, 4.0, 0.0};
    auto pack = make_resource_pack(PickupDeliveryResource(pk, dl, 10.0, 4));

    auto states = pack.init_states(Direction::Forward);
    auto& s0 = std::get<0>(states);
    CHECK(s0.P == 0.0);
    CHECK(s0.D == 10.0);

    // extend_to_vertex at source (v0: p=0, d=0)
    auto [vs0, vc0] = pack.extend_to_vertex(Direction::Forward, states, 0);
    CHECK(vc0 == 0.0);

    // extend_along_arc (no-op for PD)
    auto [as1, ac1] = pack.extend_along_arc(Direction::Forward, vs0, 0);
    CHECK(ac1 == 0.0);

    // extend_to_vertex at v1: p=3, d=1
    auto [vs1, vc1] = pack.extend_to_vertex(Direction::Forward, as1, 1);
    CHECK(vc1 == 0.0);
    CHECK(std::get<0>(vs1).P == approx(3.0));
    CHECK(std::get<0>(vs1).D == approx(7.0));

    // Domination: fresh state dominates consumed state
    CHECK(pack.domination_cost(Direction::Forward, 1, states, vs1) == 0.0);
    CHECK(pack.domination_cost(Direction::Forward, 1, vs1, states) == INF);
}

// ════════════════════════════════════════════════════════════════
// Solver-level: R^cc changes optimal path via cumulative cost
// ════════════════════════════════════════════════════════════════

TEST_CASE("Solver: CumulativeCostResource changes optimal path") {
    // 4 vertices: source=0, sink=3
    // Path A: 0→1→3  base_cost = -1 + -1 = -2, but heavy first arc
    // Path B: 0→2→3  base_cost = -1 + -1 = -2, but light first arc
    //
    // Without R^cc: both paths cost -2, either is optimal.
    // With R^cc: Path A has higher cumulative cost because heavy weight
    // arrives early, so Path B should be preferred.
    //
    // Arcs:       cost   time  weight
    // 0→1 (0)     -1      5     10    (heavy)
    // 0→2 (1)     -1      5      1    (light)
    // 1→3 (2)     -1      5      1
    // 2→3 (3)     -1      5      1

    const int NA = 4;
    int from[NA] = {0, 0, 1, 2};
    int to[NA] = {1, 2, 3, 3};
    double cost[NA] = {-1.0, -1.0, -1.0, -1.0};
    double time_d[NA] = {5.0, 5.0, 5.0, 5.0};
    double tw_lb[4] = {0, 0, 0, 0};
    double tw_ub[4] = {100, 100, 100, 100};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = NA;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double travel[NA] = {5.0, 5.0, 5.0, 5.0};
    double wt[NA] = {10.0, 1.0, 1.0, 1.0};

    using CcPack = ResourcePack<CumulativeCostResource>;
    CumulativeCostResource cc(travel, wt, 12.0, 100.0, NA);
    Solver<CcPack> solver(pv, make_resource_pack(cc), {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    // Path A cumulative: arc0 delta=10*(0+5)=50, arc2 delta=1*(5+5)=10 → total=60
    //   total cost = -2 + 60 = 58
    // Path B cumulative: arc1 delta=1*(0+5)=5,  arc3 delta=1*(5+5)=10 → total=15
    //   total cost = -2 + 15 = 13
    // Best path should be B with total cost 13
    CHECK(paths[0].reduced_cost == approx(13.0));
    // Verify it's path B: 0→2→3
    REQUIRE(paths[0].vertices.size() == 3);
    CHECK(paths[0].vertices[0] == 0);
    CHECK(paths[0].vertices[1] == 2);
    CHECK(paths[0].vertices[2] == 3);
}

// ════════════════════════════════════════════════════════════════
// Solver-level: R^spd blocks paths that violate capacity
// ════════════════════════════════════════════════════════════════

TEST_CASE("Solver: PickupDeliveryResource blocks capacity-violating paths") {
    // 4 vertices: source=0, sink=3, Q=5
    // Path A: 0→1→3  cheaper but v1 has pickup=6 > Q=5 → infeasible
    // Path B: 0→2→3  feasible (v2 has pickup=2, delivery=1)
    //
    // Arcs:       cost   time
    // 0→1 (0)     -10     1
    // 0→2 (1)     -1      1
    // 1→3 (2)     -10     1
    // 2→3 (3)     -1      1

    const int NA = 4;
    int from[NA] = {0, 0, 1, 2};
    int to[NA] = {1, 2, 3, 3};
    double cost[NA] = {-10.0, -1.0, -10.0, -1.0};
    double time_d[NA] = {1.0, 1.0, 1.0, 1.0};
    double tw_lb[4] = {0, 0, 0, 0};
    double tw_ub[4] = {100, 100, 100, 100};

    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};

    ProblemView pv;
    pv.n_vertices = 4;
    pv.source = 0;
    pv.sink = 3;
    pv.n_arcs = NA;
    pv.arc_from = from;
    pv.arc_to = to;
    pv.arc_base_cost = cost;
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    double pk[4] = {0.0, 6.0, 2.0, 0.0};  // v1 pickup=6 exceeds Q=5
    double dl[4] = {0.0, 0.0, 1.0, 0.0};

    using PdPack = ResourcePack<PickupDeliveryResource>;
    PickupDeliveryResource pd(pk, dl, 5.0, 4);
    Solver<PdPack> solver(pv, make_resource_pack(pd), {.bucket_steps = {10.0, 1.0}, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();

    REQUIRE(!paths.empty());
    // Path A (0→1→3, cost=-20) is blocked by PD. Path B (0→2→3, cost=-2) is best.
    CHECK(paths[0].reduced_cost == approx(-2.0));
    REQUIRE(paths[0].vertices.size() == 3);
    CHECK(paths[0].vertices[0] == 0);
    CHECK(paths[0].vertices[1] == 2);
    CHECK(paths[0].vertices[2] == 3);
}

// ── SideResources: a view's resources past the grid's (#119) ──

namespace {

// 0->1->3 (cost 2) and 0->2->3 (cost 4). Resource 0 (time) is the grid's and
// binds nothing; resource 1 (a budget of 3) is the view's only other one, and
// 0->1 alone spends 5 of it.
struct SideInstance {
    int from[4] = {0, 1, 0, 2};
    int to[4] = {1, 3, 2, 3};
    double cost[4] = {1, 1, 2, 2};
    double time_d[4] = {1, 1, 1, 1};
    double budget_d[4] = {5, 1, 1, 1};
    double time_lb[4] = {0, 0, 0, 0};
    double time_ub[4] = {100, 100, 100, 100};
    double budget_lb[4] = {0, 0, 0, 0};
    double budget_ub[4] = {3, 3, 3, 3};
    const double* arc_res[2] = {time_d, budget_d};
    const double* v_lb[2] = {time_lb, budget_lb};
    const double* v_ub[2] = {time_ub, budget_ub};

    [[nodiscard]] ProblemView view() const {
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
        pv.n_main_resources = 1;
        return pv;
    }
};

template <typename Pack>
auto best_paths(const ProblemView& pv, Pack pack, bool bidir) {
    Solver<Pack> solver(pv, std::move(pack), {.bidirectional = bidir, .theta = 1e9});
    solver.build();
    solver.set_stage(Stage::Exact);
    return solver.solve();
}

}  // namespace

TEST_CASE("SideResources enforces the view resources the grid never reads") {
    const SideInstance inst;
    const ProblemView pv = inst.view();

    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        // The grid alone takes 0->1->3, over the budget.
        auto unenforced = best_paths(pv, EmptyPack{}, bidir);
        REQUIRE(!unenforced.empty());
        CHECK(unenforced[0].reduced_cost == approx(2.0));

        auto paths = best_paths(pv, make_resource_pack(SideResources(pv, 1, 1)), bidir);
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == approx(4.0));
        CHECK(paths[0].vertices == std::vector<int>{0, 2, 3});
    }
}

TEST_CASE("BucketGraph refuses a view without readable main resources") {
    const SideInstance inst;

    SECTION("no main resource") {
        ProblemView pv = inst.view();
        pv.n_main_resources = 0;
        CHECK_THROWS_AS(Solver<EmptyPack>(pv, EmptyPack{}), std::invalid_argument);
    }
    SECTION("fewer resources than main ones") {
        ProblemView pv = inst.view();
        pv.n_resources = 1;
        pv.n_main_resources = 2;
        CHECK_THROWS_AS(Solver<EmptyPack>(pv, EmptyPack{}), std::invalid_argument);
    }
    SECTION("no arc consumptions") {
        ProblemView pv = inst.view();
        pv.arc_resource = nullptr;
        CHECK_THROWS_AS(Solver<EmptyPack>(pv, EmptyPack{}), std::invalid_argument);
    }
    SECTION("no lower bounds") {
        ProblemView pv = inst.view();
        pv.vertex_lb = nullptr;
        CHECK_THROWS_AS(Solver<EmptyPack>(pv, EmptyPack{}), std::invalid_argument);
    }
    SECTION("no vertex windows") {
        ProblemView pv = inst.view();
        pv.vertex_ub = nullptr;
        CHECK_THROWS_AS(Solver<EmptyPack>(pv, EmptyPack{}), std::invalid_argument);
    }
    SECTION("more than two main resources are read as two") {
        ProblemView pv = inst.view();
        pv.n_main_resources = 3;
        CHECK_NOTHROW(Solver<EmptyPack>(pv, EmptyPack{}));
    }
}

TEST_CASE("SideResources is symmetric only with one window from 0, disposable, one depot") {
    const std::array<int, 4> from = {0, 1, 1, 2};
    const std::array<int, 4> to = {1, 0, 2, 1};
    const std::array<double, 4> cost = {0.0, 0.0, 0.0, 0.0};
    const std::array<double, 4> use = {1.0, 1.0, 1.0, 1.0};
    std::array<double, 3> lb = {0.0, 0.0, 0.0};
    std::array<double, 3> ub = {4.0, 4.0, 4.0};
    const std::array<const double*, 1> arcs = {use.data()};
    const std::array<const double*, 1> lbs = {lb.data()};
    const std::array<const double*, 1> ubs = {ub.data()};
    std::array<bool, 1> nondisposable = {false};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 0;
    pv.n_arcs = 4;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arcs.data();
    pv.vertex_lb = lbs.data();
    pv.vertex_ub = ubs.data();
    pv.resource_nondisposable = nondisposable.data();
    CHECK(SideResources(pv, 0, 1).symmetric());
    ub[2] = 3.0;
    CHECK_FALSE(SideResources(pv, 0, 1).symmetric());
    ub[2] = 4.0;
    lb[1] = 1.0;
    CHECK_FALSE(SideResources(pv, 0, 1).symmetric());
    lb[1] = 0.0;
    nondisposable[0] = true;
    CHECK_FALSE(SideResources(pv, 0, 1).symmetric());
    nondisposable[0] = false;
    pv.sink = 2;
    CHECK_FALSE(SideResources(pv, 0, 1).symmetric());
}

TEST_CASE("SideResources refuses resources outside the view, and outlives it") {
    const SideInstance inst;
    const ProblemView pv = inst.view();

    CHECK_THROWS_AS(SideResources(pv, 1, 2), std::invalid_argument);
    CHECK_THROWS_AS(SideResources(pv, -1, 1), std::invalid_argument);
    CHECK_THROWS_AS(SideResources(pv, 0, kMaxSideResources + 1), std::invalid_argument);
    CHECK_NOTHROW(SideResources(pv, 2, 0));

    // Built from a temporary view: it keeps the arrays, not the view.
    auto pack = make_resource_pack(SideResources(inst.view(), 1, 1));
    auto paths = best_paths(pv, std::move(pack), false);
    REQUIRE(!paths.empty());
    CHECK(paths[0].reduced_cost == approx(4.0));
}

TEST_CASE("relax_for_join refuses only what every merged state does (#336)") {
    // The contract of RelaxesForJoin, on random states and the odd ones out:
    // a NaN passes every compare, so a bucket with one must not be refused.
    constexpr int kSides = 2;
    const double arc[] = {0.0};
    const double lb[] = {0.0};
    const double ub[] = {10.0};
    const double* arcs[] = {arc, arc};
    const double* lbs[] = {lb, lb};
    const double* ubs[] = {ub, ub};
    ProblemView pv;
    pv.n_vertices = 1;
    pv.n_arcs = 1;
    pv.n_resources = kSides;
    pv.arc_resource = arcs;
    pv.vertex_lb = lbs;
    pv.vertex_ub = ubs;
    const StandardResource standard(arc, lb, ub, 0, 0, 1);
    const SideResources side(pv, 0, kSides);
    static_assert(RelaxesForJoin<StandardResource>);
    static_assert(RelaxesForJoin<SideResources>);

    std::mt19937 rng(336);
    std::uniform_int_distribution<int> amount(0, 10);
    std::uniform_int_distribution<int> odd(0, 39);
    auto draw = [&] {
        switch (odd(rng)) {
            case 0:
                return std::nan("");
            case 1:
                return INF;
            case 2:
                return NEG_INF;
            default:
                return static_cast<double>(amount(rng));
        }
    };
    int refused_standard = 0;
    int refused_side = 0;
    for (const Symmetry sym : {Symmetry::Asymmetric, Symmetry::Symmetric}) {
        for (int trial = 0; trial < 5000; ++trial) {
            const int n_states = 1 + trial % 4;
            std::vector<double> amounts(n_states);
            std::vector<SideResources::State> states(n_states);
            for (int k = 0; k < n_states; ++k) {
                amounts[k] = draw();
                for (int i = 0; i < kSides; ++i) {
                    states[k][i] = draw();
                }
            }
            double acc = amounts[0];
            SideResources::State side_acc = states[0];
            for (int k = 1; k < n_states; ++k) {
                standard.relax_for_join(sym, acc, amounts[k]);
                side.relax_for_join(sym, side_acc, states[k]);
            }
            const double fw = draw();
            const SideResources::State side_fw{draw(), draw()};
            if (standard.concatenation_cost(sym, 0, fw, acc) >= INF) {
                ++refused_standard;
                for (const double s : amounts) {
                    CHECK(standard.concatenation_cost(sym, 0, fw, s) >= INF);
                }
            }
            if (side.concatenation_cost(sym, 0, side_fw, side_acc) >= INF) {
                ++refused_side;
                for (const auto& s : states) {
                    CHECK(side.concatenation_cost(sym, 0, side_fw, s) >= INF);
                }
            }
        }
    }
    CHECK(refused_standard > 0);
    CHECK(refused_side > 0);
}

// ── Generalized R1C (#86, #142) ──

namespace {

// A cut over `vertices`, each with multiplier k/d, remembered on `arcs`.
R1Cut make_r1cut(std::vector<int> vertices, const std::vector<int>& numerators, int d, double dual,
                 const std::vector<int>& arcs) {
    R1Cut cut;
    cut.base_set = std::move(vertices);
    for (int k : numerators) {
        cut.multipliers.push_back(static_cast<double>(k) / d);
    }
    for (int a : arcs) {
        cut.memory_arcs.emplace_back(a, 0);
    }
    cut.dual_value = dual;
    return cut;
}

// Cut `cut`'s field in a state at `vertex` (ignored on the global layout);
// 0 where the cut has no slot there.
template <std::size_t Words>
uint64_t field_value(const BasicR1CData<Words>& data, int cut, const R1CState<Words>& s,
                     int vertex = 0) {
    const auto f = data.field(cut, vertex);
    if (f.word < 0) {
        return 0;
    }
    const uint64_t word = BasicR1CView<Words>::word(s, static_cast<std::size_t>(f.word));
    return (word >> f.shift) & ((1ULL << f.width) - 1);
}

// A state at `vertex` (ignored on the global layout) with each cut's field
// set to `values[c]`, skipping the cuts that have no slot there.
template <std::size_t Words>
R1CState<Words> with_fields(const BasicR1CData<Words>& data, const std::vector<uint64_t>& values,
                            int vertex = 0) {
    R1CState<Words> s{};
    for (int c = 0; c < data.n_active(); ++c) {
        const auto f = data.field(c, vertex);
        if (f.word < 0) {
            continue;
        }
        const uint64_t bits = values[static_cast<std::size_t>(c)] << f.shift;
        if constexpr (Words == 1) {
            s |= bits;
        } else {
            s[static_cast<std::size_t>(f.word)] |= bits;
        }
    }
    return s;
}

// Lowest bit of each `width`-bit field of a word packed full of them.
uint64_t low_bits(int width) {
    uint64_t low = 0;
    for (int b = 0; b + width <= 64; b += width) {
        low |= 1ULL << b;
    }
    return low;
}

}  // namespace

TEST_CASE("R1C packed exceeds tests match a scalar reference") {
    using View = BasicR1CView<1>;
    for (int width : {2, 3}) {
        CAPTURE(width);
        const uint64_t low = low_bits(width);
        const uint64_t field_mask = (1ULL << width) - 1;
        auto exceeds = [&](uint64_t a, uint64_t b) {
            return width == 2 ? View::exceeds2(a, b, low) : View::exceeds3(a, b, low);
        };
        // Every pair of field values, in every field position.
        for (uint64_t x = 0; x <= field_mask; ++x) {
            for (uint64_t y = 0; y <= field_mask; ++y) {
                for (int b = 0; b + width <= 64; b += width) {
                    const uint64_t got = exceeds(x << b, y << b);
                    CHECK(got == (x > y ? 1ULL << b : 0ULL));
                }
            }
        }
        // Random full words against a field-by-field comparison.
        std::mt19937_64 rng(86U + static_cast<unsigned>(width));
        const uint64_t used = width == 2 ? ~0ULL : (1ULL << 63) - 1;  // 21 3-bit fields
        for (int t = 0; t < 2000; ++t) {
            const uint64_t a = rng() & used;
            const uint64_t b = rng() & used;
            uint64_t want = 0;
            for (int p = 0; p + width <= 64; p += width) {
                if (((a >> p) & field_mask) > ((b >> p) & field_mask)) {
                    want |= 1ULL << p;
                }
            }
            CHECK(exceeds(a, b) == want);
        }
    }
}

TEST_CASE("R1C layout: denominators pick 1-, 2- and 3-bit fields, packed in cut order") {
    std::vector<R1Cut> cuts;
    for (int d = 2; d <= kR1CMaxDenominator; ++d) {
        cuts.push_back(make_r1cut({1}, {1}, d, -1.0, {}));
    }
    R1CData data;
    data.set_cuts(cuts, 3, 2);
    REQUIRE(data.n_active() == 7);
    const int widths[] = {1, 2, 2, 3, 3, 3, 3};
    int shift = 0;
    for (int c = 0; c < 7; ++c) {
        CAPTURE(c);
        CHECK(data.field(c).denominator == c + 2);
        CHECK(data.field(c).width == widths[c]);
        CHECK(data.field(c).word == 0);
        CHECK(data.field(c).shift == shift);
        shift += widths[c];
    }

    // 2/4 is 1/2: the smallest common denominator, one bit.
    R1CData halves;
    halves.set_cuts(std::vector{make_r1cut({1, 2}, {2, 2}, 4, -1.0, {})}, 3, 2);
    CHECK(halves.field(0).denominator == 2);
    CHECK(halves.field(0).width == 1);
}

TEST_CASE("R1C layout: 64 one-bit cuts are bits 0..63; fields never straddle words") {
    std::vector<R1Cut> sr32(64, make_r1cut({1, 2, 3}, {1, 1, 1}, 2, -1.0, {0}));
    R1CData data;
    data.set_cuts(sr32, 5, 2);
    for (int c = 0; c < 64; ++c) {
        CHECK(data.field(c).shift == c);
    }
    sr32.push_back(sr32.back());
    CHECK_THROWS_AS(data.set_cuts(sr32, 5, 2), std::invalid_argument);
    CHECK(data.n_active() == 64);  // a refused set_cuts keeps the previous cuts

    // 21 three-bit cuts fill one word; a 22nd throws, or takes word 1 of two.
    std::vector<R1Cut> sr55(22, make_r1cut({1, 2, 3, 4, 5}, {1, 1, 1, 1, 1}, 5, -1.0, {}));
    CHECK_THROWS_AS(data.set_cuts(sr55, 7, 2), std::invalid_argument);
    BasicR1CData<2> wide;
    wide.set_cuts(sr55, 7, 2);
    CHECK(wide.field(20).word == 0);
    CHECK(wide.field(20).shift == 60);
    CHECK(wide.field(21).word == 1);
    CHECK(wide.field(21).shift == 0);

    // A 2-bit field after 63 one-bit ones starts the next word.
    std::vector<R1Cut> mixed(63, make_r1cut({1}, {1}, 2, -1.0, {}));
    mixed.push_back(make_r1cut({1}, {1}, 3, -1.0, {}));
    wide.set_cuts(mixed, 3, 2);
    CHECK(wide.field(63).word == 1);
    CHECK(wide.field(63).shift == 0);
}

TEST_CASE("R1C refuses malformed cuts") {
    R1CData data;
    auto refuses = [&](const R1Cut& cut, int n_vertices = 4, int n_arcs = 3) {
        CHECK_THROWS_AS(data.set_cuts(std::vector{cut}, n_vertices, n_arcs), std::invalid_argument);
    };
    R1Cut sizes = make_r1cut({1, 2}, {1}, 2, -1.0, {});
    sizes.multipliers.push_back(0.5);
    sizes.multipliers.push_back(0.5);
    refuses(sizes);
    refuses(make_r1cut({1}, {0}, 2, -1.0, {}));        // p = 0
    refuses(make_r1cut({1}, {2}, 2, -1.0, {}));        // p = 1
    refuses(make_r1cut({1}, {3}, 10, -1.0, {}));       // 3/10: no d <= 8
    refuses(make_r1cut({1, 2}, {1, 1}, 9, -1.0, {}));  // 1/9
    refuses(make_r1cut({4}, {1}, 2, -1.0, {}));        // vertex out of range
    refuses(make_r1cut({-1}, {1}, 2, -1.0, {}));
    refuses(make_r1cut({1}, {1}, 2, -1.0, {3}));  // arc out of range
    refuses(make_r1cut({1}, {1}, 2, std::nan(""), {}));
    R1Cut nan_p = make_r1cut({1}, {1}, 2, -1.0, {});
    nan_p.multipliers[0] = std::nan("");
    refuses(nan_p);
    CHECK(data.n_active() == 0);
    CHECK_NOTHROW(data.set_cuts(std::vector{make_r1cut({1}, {1}, 3, 5.0, {2})}, 4, 3));
    CHECK(data.beta(0) == 0.0);  // a positive dual clamps to β = 0
}

namespace {

// A path 0 → 1 → 2 → 3 → 4 (arcs 0-3) plus arcs 0 → 2 (4) and 1 → 3 (5).
struct R1CLine {
    std::vector<int> from = {0, 1, 2, 3, 0, 1};
    std::vector<int> to = {1, 2, 3, 4, 2, 3};
    ProblemView pv;
    R1CLine() {
        pv.n_vertices = 5;
        pv.source = 0;
        pv.sink = 4;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
    }
};

// Calls `set` and returns what it threw; fails the test if it did not throw.
template <typename F>
R1CError refusal(F&& set) {
    try {
        set();
    } catch (const R1CError& e) {
        return e;
    }
    FAIL("set_cuts did not throw");
    return {R1CErrc::InvalidCut, "", -2, -2};
}

}  // namespace

TEST_CASE("R1CError carries the code, cut and vertex of each refusal") {
    const R1CLine line;
    R1CData data;
    auto arc_form = [&](const R1Cut& bad) {
        const std::vector<R1Cut> cuts = {make_r1cut({1}, {1}, 2, -1.0, {}), bad};
        return refusal([&] { data.set_cuts(cuts, 5, 6); });
    };
    auto check = [](const R1CError& e, R1CErrc code, int cut, int vertex) {
        CHECK(e.code == code);
        CHECK(e.cut == cut);
        CHECK(e.vertex == vertex);
    };
    R1Cut sizes = make_r1cut({1, 2}, {1}, 2, -1.0, {});
    check(arc_form(sizes), R1CErrc::InvalidCut, 1, -1);
    check(arc_form(make_r1cut({1, 3}, {1, 2}, 2, -1.0, {})), R1CErrc::InvalidCut, 1, 3);  // p = 1
    check(arc_form(make_r1cut({1, 2}, {3, 1}, 10, -1.0, {})), R1CErrc::InvalidCut, 1, -1);
    check(arc_form(make_r1cut({1, 7}, {1, 1}, 2, -1.0, {})), R1CErrc::InvalidCut, 1, 7);
    check(arc_form(make_r1cut({1}, {1}, 2, -1.0, {6})), R1CErrc::InvalidCut, 1, -1);
    check(arc_form(make_r1cut({1}, {1}, 2, std::nan(""), {})), R1CErrc::InvalidCut, 1, -1);
    {
        const std::vector<R1Cut> full(65, make_r1cut({1}, {1}, 2, -1.0, {}));
        check(refusal([&] { data.set_cuts(full, 5, 6); }), R1CErrc::TooManyCounters, 64, -1);
    }

    auto vertex_form = [&](const R1VertexCut& bad) {
        const std::vector<R1VertexCut> cuts = {
            {.coefficients = {{1, 1}}, .memory = {}, .dual = -1.0}, bad};
        return refusal([&] { data.set_cuts(cuts, line.pv); });
    };
    check(vertex_form({.coefficients = {{1, 1}}, .denominator = 1, .memory = {}}),
          R1CErrc::InvalidCut, 1, -1);
    check(vertex_form({.coefficients = {{1, 1}}, .denominator = 9, .memory = {}}),
          R1CErrc::InvalidCut, 1, -1);
    check(vertex_form({.coefficients = {{1, 1}, {2, 3}}, .denominator = 3, .memory = {}}),
          R1CErrc::InvalidCut, 1, 2);
    check(vertex_form({.coefficients = {{2, 0}}, .denominator = 3, .memory = {}}),
          R1CErrc::InvalidCut, 1, 2);
    check(vertex_form({.coefficients = {{5, 1}}, .memory = {}}), R1CErrc::InvalidCut, 1, 5);
    check(vertex_form({.coefficients = {{-1, 1}}, .memory = {}}), R1CErrc::InvalidCut, 1, -1);
    check(vertex_form({.coefficients = {{1, 1}}, .memory = {2, 9}}), R1CErrc::InvalidCut, 1, 9);
    check(vertex_form({.coefficients = {{1, 1}}, .memory = {}, .dual = std::nan("")}),
          R1CErrc::InvalidCut, 1, -1);
    {
        const std::vector<R1VertexCut> full(
            22, {.coefficients = {{1, 1}}, .denominator = 5, .memory = {}});
        check(refusal([&] { data.set_cuts(full, line.pv); }), R1CErrc::TooManyCounters, 21, 1);
    }
    CHECK(data.n_active() == 0);  // every refusal kept the previous (empty) cuts

    // Still a std::invalid_argument, for callers that catch that.
    const std::vector<R1VertexCut> bad = {{.coefficients = {{1, 2}}, .memory = {}}};
    CHECK_THROWS_AS(data.set_cuts(bad, line.pv), std::invalid_argument);
}

TEST_CASE("R1C vertex memory keeps the sum on arcs with both ends in memory or the cut") {
    const R1CLine line;
    // 2/4 + 2/4 + 2/4 over {1, 2, 3}, memory {2}: M' = {1, 2, 3}. The
    // denominator stays 4 (two bits), not reduced to 2.
    const std::vector<R1VertexCut> cuts = {
        {.coefficients = {{1, 2}, {3, 2}, {2, 2}}, .denominator = 4, .memory = {2}, .dual = -3.0},
        // A vertex listed twice sums: 1/3 + 1/3 at vertex 2; memory {0}: M' = {0, 2}.
        {.coefficients = {{2, 1}, {2, 1}}, .denominator = 3, .memory = {0}, .dual = -1.0},
    };
    R1CResource r1c;
    r1c.set_cuts(cuts, line.pv);
    REQUIRE(r1c.n_active() == 2);
    CHECK(r1c.field(0).denominator == 4);
    CHECK(r1c.field(0).width == 2);
    CHECK(r1c.field(1).denominator == 3);

    const std::vector<uint64_t> full = {3, 2};
    const std::vector<std::vector<uint64_t>> kept = {
        {0, 0},  // 0 → 1: 0 ∉ M'_0 = {1, 2, 3} and 1 ∉ M'_1 = {0, 2}
        {3, 0},  // 1 → 2
        {3, 0},  // 2 → 3
        {0, 0},  // 3 → 4
        {0, 2},  // 0 → 2: in M'_1 only
        {3, 0},  // 1 → 3
    };
    for (int a = 0; a < line.pv.n_arcs; ++a) {
        CAPTURE(a);
        const int tail = line.from[static_cast<std::size_t>(a)];
        const int head = line.to[static_cast<std::size_t>(a)];
        // A cut with no slot at the tail has nothing to keep.
        const auto s = with_fields(r1c, full, tail);
        const auto [t, cost] = r1c.extend_along_arc(Direction::Forward, s, a);
        CHECK(cost == 0.0);
        CHECK(field_value(r1c, 0, t, head) == kept[static_cast<std::size_t>(a)][0]);
        CHECK(field_value(r1c, 1, t, head) == kept[static_cast<std::size_t>(a)][1]);
    }

    // Vertex 2 adds 2/4 to cut 0 and 2/3 to cut 1.
    auto [t, cost] = r1c.extend_to_vertex(Direction::Forward, with_fields(r1c, {2, 2}, 2), 2);
    CHECK(field_value(r1c, 0, t, 2) == 0);
    CHECK(field_value(r1c, 1, t, 2) == 1);
    CHECK(cost == approx(4.0));
}

TEST_CASE("R1C per-vertex layout gives a cut one place across its M' where it can") {
    const R1CLine line;
    // A = {1, 2} d 2, B = {2, 3} d 3, C = {1, 3} + memory {2} d 2.
    const std::vector<R1VertexCut> cuts = {
        {.coefficients = {{1, 1}, {2, 1}}, .memory = {}, .dual = -1.0},
        {.coefficients = {{2, 1}, {3, 1}}, .denominator = 3, .memory = {}, .dual = -2.0},
        {.coefficients = {{1, 1}, {3, 1}}, .memory = {2}, .dual = -4.0},
    };
    R1CResource r1c;
    r1c.set_cuts(cuts, line.pv);
    REQUIRE(r1c.per_vertex());
    auto at = [&](int c, int v) {
        const auto f = r1c.field(c, v);
        return f.word < 0 ? -1 : f.shift;
    };
    // Each cut takes the lowest place free at all of its M': A bit 0, B
    // bits 1-2 (bit 0 is A's at vertex 2), C bit 3.
    CHECK(at(0, 1) == 0);
    CHECK(at(0, 2) == 0);
    CHECK(at(1, 2) == 1);
    CHECK(at(1, 3) == 1);
    CHECK(at(2, 1) == 3);
    CHECK(at(2, 2) == 3);
    CHECK(at(2, 3) == 3);
    CHECK(at(1, 1) == -1);
    CHECK(at(0, 3) == -1);
    CHECK(at(0, 0) == -1);
    CHECK(at(0, 4) == -1);

    const uint64_t a = 1;          // A = 1
    const uint64_t b = 2ULL << 1;  // B = 2
    const uint64_t c = 1ULL << 3;  // C = 1
    auto along = [&](Direction dir, uint64_t s, int arc) {
        const auto [t, cost] = r1c.extend_along_arc(dir, s, arc);
        CHECK(cost == 0.0);
        return t;
    };
    // Arc 1 → 2 keeps A and C in place; B is reset.
    CHECK(along(Direction::Forward, a | c, 1) == (a | c));
    CHECK(along(Direction::Backward, a | b | c, 1) == (a | c));
    // Arc 2 → 3 drops A and keeps B and C.
    CHECK(along(Direction::Forward, a | b | c, 2) == (b | c));
    CHECK(along(Direction::Backward, b | c, 2) == (b | c));
    // Arc 1 → 3 keeps only C.
    CHECK(along(Direction::Forward, a | c, 5) == c);
    CHECK(along(Direction::Backward, b | c, 5) == c);
    // Arcs out of the cuts' vertices keep nothing.
    CHECK(along(Direction::Forward, a | c, 0) == 0);
    CHECK(along(Direction::Forward, b | c, 3) == 0);

    // Vertex 2 adds 1 to A (toggle) and to B; C has no coefficient there.
    {
        const auto [t, cost] = r1c.extend_to_vertex(Direction::Forward, uint64_t{0}, 2);
        CHECK(t == (a | (1ULL << 1)));
        CHECK(cost == 0.0);
        const auto [u, cost2] = r1c.extend_to_vertex(Direction::Forward, a | b, 2);
        CHECK(u == 0);
        CHECK(cost2 == approx(3.0));  // A and B both reach d
    }
    // Dominance and the join read the vertex's own layout: bits 1-2 are B's
    // at vertices 2 and 3 and nobody's at vertex 1.
    CHECK(r1c.domination_cost(Direction::Forward, 2, b | c, 0) == approx(6.0));
    CHECK(r1c.domination_cost(Direction::Forward, 1, b | c, 0) == approx(4.0));
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 3, 1ULL << 1, 2ULL << 1) == approx(2.0));
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 1, 1ULL << 1, 2ULL << 1) == 0.0);
}

TEST_CASE("R1C per-vertex layout falls back to cursor packing where a shared place fragments") {
    const R1CLine line;
    // 62 cuts on {2} take bits 0-61 there; C = {1, 2} then shares bit 62,
    // which leaves vertex 1 holes 21 three-bit fields (d 5) cannot all use,
    // though 1 + 63 bits fit. Packing each vertex with its own cursor, as
    // before #150, takes every cut: C at bit 0 of vertex 1 and 62 of 2.
    std::vector<R1VertexCut> cuts(62, {.coefficients = {{2, 1}}, .memory = {}});
    cuts.push_back({.coefficients = {{1, 1}, {2, 1}}, .memory = {}});
    cuts.insert(cuts.end(), 21, {.coefficients = {{1, 1}}, .denominator = 5, .memory = {}});
    CHECK(R1CData::fit(cuts, line.pv).unplaced.empty());
    R1CResource r1c;
    CHECK_NOTHROW(r1c.set_cuts(cuts, line.pv));
    REQUIRE(r1c.n_active() == 84);
    CHECK(r1c.field(62, 1).shift == 0);
    CHECK(r1c.field(62, 2).shift == 62);
    CHECK(r1c.field(83, 1).shift == 61);
}

TEST_CASE("R1C per-vertex layout still fits a set that fit with one cut dropped") {
    // A separator drops inactive cuts from a set it was given room for, so
    // that must not fail. Shared first-fit alone does not keep this (with
    // two words, dropping one cut could leave holes the rest no longer
    // fit); the gap-free packing that decides room does.
    const R1CLine line;
    for (unsigned seed = 1; seed <= 30; ++seed) {
        CAPTURE(seed);
        std::mt19937 rng(seed);
        std::vector<R1VertexCut> drawn;
        for (int t = 0; t < 120; ++t) {
            R1VertexCut cut{
                .coefficients = {}, .denominator = 2 + static_cast<int>(rng() % 7), .memory = {}};
            const int a = 1 + static_cast<int>(rng() % 3);
            const int b = 1 + static_cast<int>(rng() % 3);
            cut.coefficients.emplace_back(std::min(a, b), 1);
            if (a != b) {
                cut.coefficients.emplace_back(std::max(a, b), 1);
            }
            drawn.push_back(cut);
        }
        const R1CFit all = BasicR1CData<2>::fit(drawn, line.pv);
        std::vector<R1VertexCut> placed;
        for (std::size_t c = 0, u = 0; c < drawn.size(); ++c) {
            if (u < all.unplaced.size() && std::cmp_equal(all.unplaced[u], c)) {
                ++u;
            } else {
                placed.push_back(drawn[c]);
            }
        }
        REQUIRE(!all.unplaced.empty());  // drawn past the room
        REQUIRE(BasicR1CData<2>::fit(placed, line.pv).unplaced.empty());
        for (std::size_t drop = 0; drop < placed.size(); ++drop) {
            CAPTURE(drop);
            std::vector<R1VertexCut> rest = placed;
            rest.erase(rest.begin() + static_cast<std::ptrdiff_t>(drop));
            CHECK(BasicR1CData<2>::fit(rest, line.pv).unplaced.empty());
        }
    }
}

TEST_CASE("R1C per-vertex layout moves a field kept at different places") {
    const R1CLine line;
    // At β = 0: 32 cuts on {1, 3} take bits 0-31 there, then 32 on {2, 3}
    // bits 32-63, as 0-31 are taken at 3. D = {1, 2} d 3 finds no place
    // free at both 1 and 2, so it takes bits 32-33 at 1 and 0-1 at 2.
    std::vector<R1VertexCut> cuts(32, {.coefficients = {{1, 1}, {3, 1}}, .memory = {}});
    cuts.insert(cuts.end(), 32, {.coefficients = {{2, 1}, {3, 1}}, .memory = {}});
    cuts.push_back(
        {.coefficients = {{1, 1}, {2, 1}}, .denominator = 3, .memory = {}, .dual = -5.0});
    R1CResource r1c;
    r1c.set_cuts(cuts, line.pv);
    CHECK(r1c.field(31, 1).shift == 31);
    CHECK(r1c.field(32, 2).shift == 32);
    CHECK(r1c.field(32, 3).shift == 32);
    CHECK(r1c.field(64, 1).shift == 32);
    CHECK(r1c.field(64, 2).shift == 0);

    const uint64_t at1 = 0xFFFF'FFFFULL;        // the {1, 3} cuts, all 1
    const uint64_t at2 = 0xFFFF'FFFFULL << 32;  // the {2, 3} cuts, all 1
    const uint64_t d1 = 2ULL << 32;             // D = 2 at vertex 1
    const uint64_t d2 = 2;                      // D = 2 at vertex 2
    // Arc 1 → 2 keeps D alone, moving it; the cuts at one end only reset.
    CHECK(r1c.extend_along_arc(Direction::Forward, at1 | d1, 1).first == d2);
    CHECK(r1c.extend_along_arc(Direction::Backward, at2 | d2, 1).first == d1);
    // Arc 1 → 3 keeps the {1, 3} cuts in place and drops D.
    CHECK(r1c.extend_along_arc(Direction::Forward, at1 | d1, 5).first == at1);

    // Its β is read at its place at each vertex, past 32 fields at 1.
    CHECK(r1c.domination_cost(Direction::Forward, 1, at1 | d1, at1) == approx(5.0));
    CHECK(r1c.domination_cost(Direction::Forward, 2, at2 | d2, at2) == approx(5.0));
    CHECK(r1c.domination_cost(Direction::Forward, 1, at1 | d1, d1) == 0.0);
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 1, 1ULL << 32, d1) == approx(5.0));
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 2, 1, d2) == approx(5.0));
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 2, 1, 1) == 0.0);
    // Vertex 2 toggles the {2, 3} cuts and lifts D to d.
    const auto [t, cost] = r1c.extend_to_vertex(Direction::Forward, d2, 2);
    CHECK(t == at2);
    CHECK(cost == approx(5.0));
}

TEST_CASE("R1C per-vertex layout bounds the bits per vertex, not in all") {
    const R1CLine line;
    const R1Cut at1 = make_r1cut({1}, {1}, 2, -1.0, {});
    const R1Cut at3 = make_r1cut({3}, {1}, 2, -1.0, {});
    std::vector<R1Cut> cuts(64, at1);
    cuts.insert(cuts.end(), 64, at3);
    R1CData data;
    // 128 one-bit cuts: too many for one word globally, 64 per vertex fit.
    {
        const auto e = refusal([&] { data.set_cuts(cuts, 5, 6); });
        CHECK(e.code == R1CErrc::TooManyCounters);
        CHECK(e.cut == 64);
        CHECK(e.vertex == -1);
    }
    CHECK_NOTHROW(data.set_cuts(cuts, line.pv));
    CHECK(data.n_active() == 128);
    CHECK(data.field(127, 3).shift == 63);

    // A memory arc's ends get a slot too: arc 0 → 1 puts this cut at vertex
    // 1 as well, which is full.
    cuts.push_back(make_r1cut({3}, {1}, 2, -1.0, {0}));
    const auto e = refusal([&] { data.set_cuts(cuts, line.pv); });
    CHECK(e.code == R1CErrc::TooManyCounters);
    CHECK(e.cut == 128);
    CHECK(e.vertex == 1);
    CHECK(data.n_active() == 128);  // the refusal kept the previous cuts

    // The vertex form names the vertex likewise: here 2, where the 64 sit.
    std::vector<R1VertexCut> vcuts(64, {.coefficients = {{2, 1}}, .memory = {}});
    vcuts.push_back({.coefficients = {{3, 1}}, .memory = {2}});
    const auto ve = refusal([&] { data.set_cuts(vcuts, line.pv); });
    CHECK(ve.code == R1CErrc::TooManyCounters);
    CHECK(ve.cut == 64);
    CHECK(ve.vertex == 2);
}

namespace {

// fit agrees with set_cuts: the set is accepted iff nothing is unplaced, and
// otherwise refused at the first unplaced cut, at the lowest vertex where it
// found no room; the placed cuts alone are accepted.
template <typename Cut>
bool check_fit_agrees(const std::vector<Cut>& cuts, const ProblemView& pv) {
    const R1CFit fit = R1CData::fit(cuts, pv);
    REQUIRE(std::cmp_equal(fit.bit_fails.size(), pv.n_vertices));
    CHECK(std::ranges::is_sorted(fit.unplaced));
    CHECK(std::accumulate(fit.bit_fails.begin(), fit.bit_fails.end(), 0) >=
          std::ssize(fit.unplaced));
    R1CData data;
    if (fit.unplaced.empty()) {
        CHECK_NOTHROW(data.set_cuts(cuts, pv));
        return false;
    }
    const auto e = refusal([&] { data.set_cuts(cuts, pv); });
    CHECK(e.code == R1CErrc::TooManyCounters);
    CHECK(e.cut == fit.unplaced.front());
    REQUIRE(e.vertex >= 0);
    REQUIRE(e.vertex < pv.n_vertices);
    CHECK(fit.bit_fails[static_cast<std::size_t>(e.vertex)] > 0);
    for (int fails : fit.bit_fails) {
        CHECK(fails <= std::ssize(fit.unplaced));
    }
    std::vector<Cut> placed;
    for (std::size_t c = 0, u = 0; c < cuts.size(); ++c) {
        if (u < fit.unplaced.size() && std::cmp_equal(fit.unplaced[u], c)) {
            ++u;
        } else {
            placed.push_back(cuts[c]);
        }
    }
    CHECK_NOTHROW(data.set_cuts(placed, pv));
    CHECK(std::cmp_equal(data.n_active(), placed.size()));
    CHECK(R1CData::fit(placed, pv).unplaced.empty());
    return true;
}

}  // namespace

TEST_CASE("R1C fit reports the cuts with no room and where, as set_cuts packs") {
    const R1CLine line;

    SECTION("arc form") {
        // Vertex 1 takes 60 one-bit cuts, then a 3-bit field at 60..62.
        std::vector<R1Cut> cuts(60, make_r1cut({1}, {1}, 2, -1.0, {}));
        cuts.push_back(make_r1cut({1, 2}, {1, 2}, 5, -1.0, {}));  // 60: d 5, fits
        cuts.push_back(make_r1cut({1, 3}, {1, 1}, 3, -1.0, {}));  // 61: 2 bits, not at 1
        cuts.push_back(make_r1cut({1}, {1}, 2, -1.0, {}));        // 62: bit 63, fits
        cuts.push_back(make_r1cut({3}, {1}, 2, -1.0, {0}));       // 63: arc 0 → 1, full
        cuts.push_back(make_r1cut({1}, {1}, 2, -1.0, {}));        // 64: full
        cuts.push_back(make_r1cut({3}, {1}, 3, -1.0, {}));  // 65: slot 0 at 3, as 61 took none
        const R1CFit fit = R1CData::fit(cuts, line.pv);
        CHECK(fit.unplaced == std::vector<int>{61, 63, 64});
        CHECK(fit.bit_fails == std::vector<int>{0, 3, 0, 0, 0});
        CHECK(check_fit_agrees(cuts, line.pv));

        // The placed cuts keep their slots: 60 → 60, 62 → 61, 65 → 62.
        std::vector<R1Cut> placed(cuts.begin(), cuts.begin() + 61);
        placed.push_back(cuts[62]);
        placed.push_back(cuts[65]);
        R1CData data;
        data.set_cuts(placed, line.pv);
        CHECK(data.field(60, 1).shift == 60);
        CHECK(data.field(60, 2).shift == 60);  // one place at 1 and 2
        CHECK(data.field(61, 1).shift == 63);
        CHECK(data.field(62, 3).word == 0);
        CHECK(data.field(62, 3).shift == 0);
    }

    SECTION("vertex form") {
        // 64 one-bit cuts fill vertex 2, 64 more fill vertex 3.
        std::vector<R1VertexCut> cuts(64, {.coefficients = {{2, 1}}, .memory = {}});
        cuts.insert(cuts.end(), 64, {.coefficients = {{3, 1}}, .memory = {}});
        cuts.push_back({.coefficients = {{2, 1}, {3, 1}}, .memory = {}});  // 128: full at 2 and 3
        cuts.push_back({.coefficients = {{1, 1}}, .memory = {2}});         // 129: full at 2
        cuts.push_back(
            {.coefficients = {{1, 2}}, .denominator = 3, .memory = {}});  // 130: fits at 1
        const R1CFit fit = R1CData::fit(cuts, line.pv);
        CHECK(fit.unplaced == std::vector<int>{128, 129});
        CHECK(fit.bit_fails == std::vector<int>{0, 0, 2, 1, 0});
        CHECK(check_fit_agrees(cuts, line.pv));
        const auto e = refusal([&] {
            R1CData data;
            data.set_cuts(cuts, line.pv);
        });
        CHECK(e.vertex == 2);
    }

    SECTION("random sets agree with set_cuts, both forms") {
        std::mt19937 rng(147);
        auto pick = [&](int lo, int hi) { return std::uniform_int_distribution(lo, hi)(rng); };
        int refused = 0;  // sets with a cut unplaced: both outcomes must occur
        constexpr int kTrials = 200;
        for (int trial = 0; trial < kTrials; ++trial) {
            std::vector<R1Cut> arc_cuts;
            std::vector<R1VertexCut> vertex_cuts;
            const int n = pick(10, 60);
            for (int c = 0; c < n; ++c) {
                const int d = pick(2, 8);
                std::vector<int> vs;
                std::vector<int> ks;
                std::vector<std::pair<int, int>> coefs;
                for (int v = 1; v <= 3; ++v) {
                    if (pick(0, 1) == 1) {
                        vs.push_back(v);
                        ks.push_back(pick(1, d - 1));
                        coefs.emplace_back(v, ks.back());
                    }
                }
                std::vector<int> arcs;
                std::vector<int> memory;
                for (int a = 0; a < line.pv.n_arcs; ++a) {
                    if (pick(0, 3) == 0) {
                        arcs.push_back(a);
                    }
                }
                for (int v = 0; v < line.pv.n_vertices; ++v) {
                    if (pick(0, 3) == 0) {
                        memory.push_back(v);
                    }
                }
                arc_cuts.push_back(make_r1cut(vs, ks, d, -1.0, arcs));
                vertex_cuts.push_back({.coefficients = coefs, .denominator = d, .memory = memory});
            }
            refused += static_cast<int>(check_fit_agrees(arc_cuts, line.pv));
            refused += static_cast<int>(check_fit_agrees(vertex_cuts, line.pv));
        }
        CHECK(refused > kTrials / 10);
        CHECK(refused < 2 * kTrials - (kTrials / 10));
    }

    SECTION("a malformed cut throws InvalidCut") {
        const std::vector<R1VertexCut> bad = {{.coefficients = {{1, 2}}, .memory = {}}};
        CHECK(refusal([&] { (void)R1CData::fit(bad, line.pv); }).code == R1CErrc::InvalidCut);
    }
}

TEST_CASE("R1C extension adds numerators and pays beta per multiple of the denominator") {
    // Vertices 1..3 on a line, every arc remembered. One cut per denominator
    // 3, 5 and 7 with numerators (1, 2, 2), (3, 4, 2), (5, 6, 3), and a 3-SRC.
    const std::vector<int> all_arcs = {0, 1, 2};
    const std::vector<R1Cut> cuts = {
        make_r1cut({1, 2, 3}, {1, 2, 2}, 3, -1.0, all_arcs),
        make_r1cut({1, 2, 3}, {3, 4, 2}, 5, -10.0, all_arcs),
        make_r1cut({1, 2, 3}, {5, 6, 3}, 7, -100.0, all_arcs),
        make_r1cut({1, 2, 3}, {1, 1, 1}, 2, -1000.0, all_arcs),
    };
    R1CData data;
    data.set_cuts(cuts, 4, 3);
    const R1CView view(data);
    const int num[4][3] = {{1, 2, 2}, {3, 4, 2}, {5, 6, 3}, {1, 1, 1}};
    const int den[4] = {3, 5, 7, 2};
    const double beta[4] = {1.0, 10.0, 100.0, 1000.0};

    // Walk 1, 2, 3, 1, 2, 3 and check every field and cost against the sums.
    uint64_t s = view.init_state(Direction::Forward);
    int sum[4] = {};
    const int walk[] = {1, 2, 3, 1, 2, 3};
    for (int v : walk) {
        CAPTURE(v);
        auto [s_arc, c_arc] = view.extend_along_arc(Direction::Forward, s, v - 1);
        CHECK(s_arc == s);
        CHECK(c_arc == 0.0);
        auto [next, cost] = view.extend_to_vertex(Direction::Forward, s_arc, v);
        double want = 0.0;
        for (int c = 0; c < 4; ++c) {
            const int before = sum[c] / den[c];
            sum[c] += num[c][v - 1];
            const int crossed = (sum[c] / den[c]) - before;  // multiples of d passed
            want += beta[c] * crossed;
            CHECK(field_value(data, c, next) == static_cast<uint64_t>(sum[c] % den[c]));
        }
        CHECK(cost == approx(want));
        s = next;
    }

    // A vertex listed twice adds both, as pull-rcspp does: 1/2 + 1/2 pays β on
    // every visit; 2/5 + 2/5 + 2/5 = 6/5 pays β once and leaves 1/5.
    R1CData twice;
    twice.set_cuts(std::vector{make_r1cut({1, 1}, {1, 1}, 2, -3.0, {})}, 2, 1);
    const R1CView tv(twice);
    auto [t1, tc1] = tv.extend_to_vertex(Direction::Forward, 0, 1);
    CHECK(t1 == 0);
    CHECK(tc1 == 3.0);
    R1CData thrice;
    thrice.set_cuts(std::vector{make_r1cut({1, 1, 1}, {2, 2, 2}, 5, -4.0, {})}, 2, 1);
    const R1CView hv(thrice);
    auto [h1, hc1] = hv.extend_to_vertex(Direction::Forward, 0, 1);
    CHECK(field_value(thrice, 0, h1) == 1);
    CHECK(hc1 == 4.0);
}

TEST_CASE("R1C leaving the memory clears only the cuts that do not remember the arc") {
    // Cut 0 (d = 3) remembers arc 0, cut 1 (d = 5) arc 1, cut 2 (d = 2) both.
    const std::vector<R1Cut> cuts = {
        make_r1cut({1}, {2}, 3, -1.0, {0}),
        make_r1cut({1}, {4}, 5, -1.0, {1}),
        make_r1cut({1}, {1}, 2, -1.0, {0, 1}),
    };
    R1CData data;
    data.set_cuts(cuts, 3, 2);
    const R1CView view(data);
    auto [s, cost] = view.extend_to_vertex(Direction::Forward, 0, 1);
    CHECK(cost == 0.0);
    REQUIRE(s == with_fields(data, {2, 4, 1}));
    CHECK(view.extend_along_arc(Direction::Forward, s, 0).first == with_fields(data, {2, 0, 1}));
    CHECK(view.extend_along_arc(Direction::Backward, s, 1).first == with_fields(data, {0, 4, 1}));
}

TEST_CASE("R1C domination cost is the beta of each cut the dominator is ahead on") {
    // One cut per denominator, distinct β; every pair of states of the 2-, 3-
    // and 5-denominator cuts, against the scalar sum and a brute-force bound.
    const std::vector<R1Cut> cuts = {
        make_r1cut({1}, {1}, 2, -1.0, {}),
        make_r1cut({1}, {1}, 3, -2.0, {}),
        make_r1cut({1}, {1}, 5, -4.0, {}),
        make_r1cut({1}, {1}, 8, -8.0, {}),
    };
    R1CData data;
    data.set_cuts(cuts, 2, 1);
    const R1CView view(data);
    const int den[4] = {2, 3, 5, 8};
    for (uint64_t a0 = 0; a0 < 2; ++a0) {
        for (uint64_t a1 = 0; a1 < 3; ++a1) {
            for (uint64_t a2 = 0; a2 < 5; ++a2) {
                for (uint64_t b0 = 0; b0 < 2; ++b0) {
                    for (uint64_t b1 = 0; b1 < 3; ++b1) {
                        for (uint64_t b2 = 0; b2 < 5; ++b2) {
                            for (uint64_t a3 : {0ULL, 3ULL, 7ULL}) {
                                const uint64_t b3 = 3;
                                const std::vector<uint64_t> a = {a0, a1, a2, a3};
                                const std::vector<uint64_t> b = {b0, b1, b2, b3};
                                double want = 0.0;
                                for (int c = 0; c < 4; ++c) {
                                    // Brute force: the most more coefficient a
                                    // completion adding x can cost a than b.
                                    int worst = 0;
                                    for (int x = 0; x < 2 * den[c]; ++x) {
                                        const auto ai = static_cast<int>(a[c]);
                                        const auto bi = static_cast<int>(b[c]);
                                        worst = std::max(worst,
                                                         ((ai + x) / den[c]) - ((bi + x) / den[c]));
                                    }
                                    want += data.beta(c) * worst;
                                }
                                CHECK(view.domination_cost(Direction::Forward, 1,
                                                           with_fields(data, a),
                                                           with_fields(data, b)) == want);
                            }
                        }
                    }
                }
            }
        }
    }
    CHECK(view.min_domination_cost() == 0.0);
}

namespace {

// Charges `cost` in every dominance test, and has no limit to stop at.
struct FlatCharge {
    using State = double;
    double cost = 0.0;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0.0; }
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
        return cost;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State /*s_fw*/,
                                            State /*s_bw*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return cost; }
};

// What the sums with a limit did, over every pair and limit tried.
struct LimitCount {
    int wrong_sum = 0;      // not the whole sum within the limit, or not over it
    int wrong_verdict = 0;  // another answer to c1 + sum <= limit
    int other_bits = 0;     // the whole sum is not sum_by_word's, to the bit
    int stopped = 0;        // a sum less than the whole one
    int passed = 0;
    int failed = 0;
};

// The domination cost at vertex 1 by the cuts' values: the β of each cut whose
// first value is larger, added up by word and in a word by bit, as the sum
// without a limit always was.
template <std::size_t Words>
double sum_by_word(const BasicR1CResource<Words>& r1c, const std::vector<uint64_t>& v1,
                   const std::vector<uint64_t>& v2) {
    std::array<std::array<double, 64>, Words> at{};
    for (int c = 0; c < static_cast<int>(v1.size()); ++c) {
        const auto i = static_cast<std::size_t>(c);
        if (v1[i] > v2[i]) {
            const auto f = r1c.field(c, 1);
            at[static_cast<std::size_t>(f.word)][static_cast<std::size_t>(f.shift)] = r1c.beta(c);
        }
    }
    double sum = 0.0;
    for (const auto& word : at) {
        sum += std::accumulate(word.begin(), word.end(), 0.0);
    }
    return sum;
}

template <std::size_t Words>
void count_limited(const BasicR1CResource<Words>& r1c, int n_cuts, const std::vector<int>& den,
                   std::mt19937_64& rng, LimitCount& count) {
    using R1C = BasicR1CResource<Words>;
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const FlatCharge charge{.cost = 0.7};
    const ResourcePack<R1C> alone(r1c);
    const ResourcePack<FlatCharge, R1C> after(charge, r1c);
    const ResourcePack<R1C, FlatCharge> before(r1c, charge);
    auto draw = [&] {
        std::vector<uint64_t> values(static_cast<std::size_t>(n_cuts));
        for (int c = 0; c < n_cuts; ++c) {
            values[c] = rng() % static_cast<uint64_t>(den[c]);
        }
        return values;
    };
    auto try_pack = [&](const auto& pack, const auto& s1, const auto& s2) {
        const auto fw = Direction::Forward;
        const double whole = pack.domination_cost(fw, 1, s1, s2);
        for (const double scale : {1.0, 1e4, 1e8, -1e8, 1e12}) {
            const double c1 = scale * (1.0 + unit(rng));
            std::vector<double> limits = {c1 + (whole * unit(rng)), c1 + (whole * 1.5)};
            // Limits on both sides of a tie, by ulps: with the whole sum, and
            // with what it is at some cut on the way. There a test that rounds
            // another way, as sum > limit - c1 does, stops at a sum that still
            // passes, and the cuts not added yet would have failed it.
            const double part = pack.domination_cost(fw, 1, s1, s2, 0.0, whole * unit(rng));
            for (const double tie : {c1 + whole, c1 + part}) {
                limits.push_back(tie);
                double up = tie;
                double down = tie;
                for (int i = 0; i < 6; ++i) {
                    up = std::nextafter(up, INF);
                    down = std::nextafter(down, -INF);
                    limits.push_back(up);
                    limits.push_back(down);
                }
            }
            for (const double limit : limits) {
                const double sum = pack.domination_cost(fw, 1, s1, s2, c1, limit);
                const bool dominates = c1 + whole <= limit;
                const bool right = dominates ? sum == whole : c1 + sum > limit && sum <= whole;
                count.wrong_sum += right ? 0 : 1;
                count.wrong_verdict += (c1 + sum <= limit) == dominates ? 0 : 1;
                count.stopped += sum < whole ? 1 : 0;
                ++(dominates ? count.passed : count.failed);
            }
        }
    };
    for (int t = 0; t < 200; ++t) {
        const auto va = draw();
        const auto vb = draw();
        const auto a = with_fields<Words>(r1c, va, 1);
        const auto b = with_fields<Words>(r1c, vb, 1);
        const double want = sum_by_word(r1c, va, vb);
        count.other_bits += r1c.domination_cost(Direction::Forward, 1, a, b) == want ? 0 : 1;
        try_pack(alone, std::tuple{a}, std::tuple{b});
        try_pack(after, std::tuple{0.0, a}, std::tuple{0.0, b});
        try_pack(before, std::tuple{a, 0.0}, std::tuple{b, 0.0});
    }
}

template <std::size_t Words>
void check_limited(unsigned seed) {
    CAPTURE(Words);
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const std::vector<int> from = {0, 1};
    const std::vector<int> to = {1, 2};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = 2;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    for (int set = 0; set < 4; ++set) {
        // 1-, 2- and 3-bit fields until every word has some, with room for the
        // 2 bits a word may lose at its end; a few β are 0.
        std::vector<R1Cut> cuts;
        std::vector<int> den;
        for (int bits = 0; bits < (static_cast<int>(Words) * 62) - 2;) {
            const int d = std::array{2, 2, 3, 4, 5, 8}[rng() % 6];
            den.push_back(d);
            const double dual = rng() % 8 == 0 ? 0.0 : -10.0 * unit(rng);
            cuts.push_back(make_r1cut({1}, {1}, d, dual, {0}));
            bits += std::bit_width(static_cast<unsigned>(d - 1));
        }
        const int n_cuts = static_cast<int>(cuts.size());
        for (const bool per_vertex : {false, true}) {
            CAPTURE(per_vertex);
            BasicR1CResource<Words> r1c;
            if (per_vertex) {
                r1c.set_cuts(cuts, pv);
            } else {
                r1c.set_cuts(cuts, 3, 2);
            }
            REQUIRE(r1c.field(n_cuts - 1, 1).word == static_cast<int>(Words) - 1);
            LimitCount count;
            count_limited<Words>(r1c, n_cuts, den, rng, count);
            CHECK(count.wrong_sum == 0);
            CHECK(count.wrong_verdict == 0);
            CHECK(count.other_bits == 0);
            CHECK(count.stopped > 1000);
            CHECK(count.passed > 1000);
            CHECK(count.failed > 1000);
        }
    }
}

}  // namespace

TEST_CASE("R1C domination cost stops over the limit with the same verdict (#373)") {
    check_limited<1>(373);
    check_limited<2>(374);
    check_limited<4>(375);
    check_limited<12>(376);
}

TEST_CASE("A pack's domination costs only add when no resource's can be negative (#373)") {
    static_assert(LimitsDomination<R1CResource>);
    static_assert(LimitsDomination<R1CView>);
    static_assert(!LimitsDomination<FlatCharge>);
    CHECK(EmptyPack{}.domination_costs_only_add());
    CHECK(make_resource_pack(R1CResource{}, FlatCharge{.cost = 2.0}).domination_costs_only_add());
    // A least sum of 0 with a credit in it: the charge before it may pass the
    // limit and the credit bring the sum back.
    const auto offset = make_resource_pack(FlatCharge{.cost = 2.0}, FlatCharge{.cost = -2.0});
    CHECK(offset.min_domination_cost() == 0.0);
    CHECK_FALSE(offset.domination_costs_only_add());
}

TEST_CASE("R1C splice cost is beta times floor((fw + bw) / d) per cut") {
    const std::vector<R1Cut> cuts = {
        make_r1cut({1}, {1}, 2, -1.0, {}),
        make_r1cut({1}, {1}, 4, -2.0, {}),
        make_r1cut({1}, {1}, 7, -4.0, {}),
    };
    R1CData data;
    data.set_cuts(cuts, 2, 1);
    const R1CView view(data);
    const int den[3] = {2, 4, 7};
    for (uint64_t f0 = 0; f0 < 2; ++f0) {
        for (uint64_t f1 = 0; f1 < 4; ++f1) {
            for (uint64_t f2 = 0; f2 < 7; ++f2) {
                for (uint64_t b0 = 0; b0 < 2; ++b0) {
                    for (uint64_t b1 = 0; b1 < 4; ++b1) {
                        for (uint64_t b2 = 0; b2 < 7; ++b2) {
                            const std::vector<uint64_t> f = {f0, f1, f2};
                            const std::vector<uint64_t> b = {b0, b1, b2};
                            double want = 0.0;
                            for (int c = 0; c < 3; ++c) {
                                const uint64_t crossed =
                                    (f[c] + b[c]) / static_cast<uint64_t>(den[c]);
                                want += data.beta(c) * static_cast<double>(crossed);
                            }
                            CHECK(view.concatenation_cost(Symmetry::Asymmetric, 1,
                                                          with_fields(data, f),
                                                          with_fields(data, b)) == want);
                        }
                    }
                }
            }
        }
    }
}

TEST_CASE("R1C on two words: a field in the second word extends, dominates and splices") {
    // 21 three-bit cuts fill word 0; cut 21 (d = 3) lands in word 1.
    std::vector<R1Cut> cuts(21, make_r1cut({2}, {1}, 5, -1.0, {0}));
    cuts.push_back(make_r1cut({1}, {2}, 3, -6.0, {0}));
    BasicR1CResource<2> r1c;
    r1c.set_cuts(cuts, 3, 1);
    REQUIRE(r1c.field(21).word == 1);
    using State = BasicR1CResource<2>::State;
    static_assert(std::is_same_v<State, std::array<uint64_t, 2>>);

    auto [s1, c1] = r1c.extend_to_vertex(Direction::Forward, r1c.init_state(Direction::Forward), 1);
    CHECK(c1 == 0.0);
    CHECK(s1 == State{0, 2});
    auto [s2, c2] = r1c.extend_to_vertex(Direction::Forward, s1, 1);
    CHECK(c2 == 6.0);  // 2 + 2 = 4 reaches 3 once
    CHECK(s2 == State{0, 1});
    CHECK(r1c.extend_along_arc(Direction::Forward, s2, 0).first == s2);

    CHECK(r1c.domination_cost(Direction::Forward, 1, s1, s2) == 6.0);
    CHECK(r1c.domination_cost(Direction::Forward, 1, s2, s1) == 0.0);
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 1, s1, s2) == 6.0);
    CHECK(r1c.concatenation_cost(Symmetry::Asymmetric, 1, s2, s2) == 0.0);
    static_assert(Resource<BasicR1CResource<2>>);
    static_assert(Resource<BasicR1CView<2>>);
}
