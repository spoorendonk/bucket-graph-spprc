#pragma once

#include "../types.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <utility>
#include <vector>

namespace bgspprc {

/// Ng-path resource for elementarity relaxation using LOCAL bit positions.
///
/// Split by ownership (flowty/flowty#58): `NgPathData` owns the derived bit
/// maps and per-arc tables, built once; `NgPathView` is the resource proper,
/// 8 bytes, borrowing a `const NgPathData*` so a caller (e.g. a BCP core) can
/// build the data once and hand the same tables to several solvers.
/// `NgPathResource` is the owning form: the data plus the view's methods.
///
/// Each vertex v assigns local bit positions 0..k-1 to its k ng-neighbors,
/// plus bit k = **self bit** representing v itself. State is a uint32_t
/// (max 31 neighbors, covers ng=8/16/24).
///
/// Destination marking (Meta-Solver 2026 §4.2.2):
///   - `init_state()` → 0 (BucketGraph calls extend_to_vertex to mark
///     source/sink)
///   - `extend_along_arc(fw, s, a)` → extendAlongArc: check forbidden, remap
///     bits, do NOT mark
///   - `extend_to_vertex(fw, s, v)` → extendToVertex: set v's self bit
///
/// When extending arc i→j forward:
///   1. Check: is j forbidden? (j ∈ N(i) and j's bit set in i's state)
///   2. Remap: transform bits from i's ordering to j's ordering through the
///      arc's bit table (the self bit maps to i's position in N(j), if any)
///   3. Do NOT mark j — that's done by extend_to_vertex.
///
/// Concatenation correctness: across-arc (i,j) extends fw@i through arc (no
/// self bit set for j), then checks concatenation_cost with bw@j (which has
/// j's self bit set). Since fw doesn't have j's self bit, j isn't
/// double-counted.

/// The most entries of an ng set the state has bits for, beside the self bit.
/// NgPathData ignores the entries after them.
inline constexpr int kMaxNgNeighbors = 31;

/// Derived ng-path data: local bit maps and per-arc transforms. Owns its
/// arrays; borrowed by `NgPathView`.
struct NgPathData {
    /// One direction of an arc, from the label's vertex u to the vertex v it
    /// extends to: the ng check and the remap from u's bit order to v's.
    struct ArcRemap {
        uint32_t check_mask = 0;  // v's bit in u's order, 0 if v ∉ N(u)
        uint32_t from_mask = 0;   // u's bits that have a position in v's order
        /// to_bit[b]: v's bit for u's bit b, read only for b in from_mask.
        std::array<int8_t, kMaxNgNeighbors + 1> to_bit{};

        void add(int8_t from_bit, int8_t to) {
            to_bit[from_bit] = to;
            from_mask |= uint32_t{1} << from_bit;
        }
    };

    /// Per-arc precomputed transform data for both directions.
    struct ArcInfo {
        ArcRemap fw;  // extending from→to
        ArcRemap bw;  // extending to→from (traversing the arc in reverse)
    };

    int n_vertices_;
    int n_arcs_;

    // bit_map[v * n_vertices + w] = local bit position of w in v's ng-set, or -1
    std::vector<int8_t> bit_map;  // flat [n_vertices × n_vertices]

    // self_bit_[v] = bit position of v's self bit = number of ng-neighbors
    std::vector<int8_t> self_bit_;  // [n_vertices]

    // Per-arc precomputed transforms
    std::vector<ArcInfo> arc_info;  // [n_arcs]

    // neighbors_[v] = list of vertex IDs in v's ng-neighborhood
    std::vector<std::vector<int>> neighbors_;

    NgPathData() : n_vertices_(0), n_arcs_(0) {}

    NgPathData(int n_vertices, int n_arcs, const int* arc_from, const int* arc_to,
               const std::vector<std::vector<int>>& neighbors)
        : n_vertices_(n_vertices), n_arcs_(n_arcs), neighbors_(neighbors) {
        // Build bit_map: for each vertex v, assign local positions to its neighbors
        bit_map.assign(static_cast<size_t>(n_vertices) * n_vertices, -1);

        // Ensure neighbors_ is sized correctly (may be empty for no-ng instances)
        if (neighbors_.size() < static_cast<size_t>(n_vertices)) {
            neighbors_.resize(n_vertices);
        }

        self_bit_.resize(n_vertices);
        for (int v = 0; v < n_vertices; ++v) {
            int8_t pos = 0;
            for (int w : neighbors_[v]) {
                if (w >= 0 && w < n_vertices && pos < kMaxNgNeighbors) {
                    bit_map[static_cast<size_t>(v) * n_vertices + w] = pos++;
                }
            }
            self_bit_[v] = pos;  // next available bit = number of ng-neighbors
        }

        // Precompute arc_info
        arc_info.resize(n_arcs);
        for (int a = 0; a < n_arcs; ++a) {
            int from = arc_from[a];
            int to = arc_to[a];
            auto& ai = arc_info[a];

            ai.fw = make_remap(from, to);  // extending from→to
            ai.bw = make_remap(to, from);  // extending to→from (reverse traversal)
        }
    }

private:
    /// The remap for extending a label at u to v.
    [[nodiscard]] ArcRemap make_remap(int u, int v) const {
        const auto pos = [&](int of, int w) {
            return bit_map[static_cast<size_t>(of) * n_vertices_ + w];
        };
        ArcRemap r;
        // check: is v in u's ng-set?
        if (int8_t check = pos(u, v); check >= 0) {
            r.check_mask = uint32_t{1} << check;
        }
        // each of u's neighbors in v's ng-set keeps its visited bit
        for (int w : neighbors_[u]) {
            if (w < 0 || w >= n_vertices_) {
                continue;
            }
            int8_t from_pos = pos(u, w);
            int8_t to_pos = pos(v, w);
            if (from_pos >= 0 && to_pos >= 0) {
                r.add(from_pos, to_pos);
            }
        }
        // u's self bit → u's position in v's ordering: "I was at u" becomes
        // "u is visited" in v's bit layout
        if (int8_t u_in_v = pos(v, u); u_in_v >= 0) {
            r.add(self_bit_[u], u_in_v);
        }
        return r;
    }
};

/// Borrowing ng-path resource over caller-owned `NgPathData`. The data must
/// outlive the view. `compress_state` is what lets BucketGraph find it as the
/// ng resource of a pack (it duck-types that member).
class NgPathView {
public:
    using State = uint32_t;

    // No default: a view must borrow something.
    NgPathView() = delete;
    explicit NgPathView(const NgPathData& data) noexcept : data_(&data) {}
    NgPathView(const NgPathData&&) = delete;

    /// Ng-path resource is always symmetric (Meta-Solver 2026 §4.2.2).
    [[nodiscard]] bool symmetric() const { return true; }

    /// Initialize state: empty (BucketGraph calls extend_to_vertex to mark
    /// source/sink).
    [[nodiscard]] State init_state(Direction /*dir*/) const { return 0U; }

    /// extendAlongArc: transform bit vector from source ordering to target
    /// ordering. Does NOT mark the destination vertex — that's done by
    /// extend_to_vertex.
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, State s,
                                                            int arc_id) const {
        // Forward: arc from→to, label at from, extending to to. Backward: the
        // arc traversed as to→from, label at to, extending to from.
        const auto& ai = data_->arc_info[arc_id];
        const NgPathData::ArcRemap& r = dir == Direction::Forward ? ai.fw : ai.bw;

        // Is the target forbidden? (in the label vertex's ng-set, bit set)
        if (s & r.check_mask) {
            return {0U, INF};
        }

        // Remap only the set bits that survive the arc: a test per table
        // entry mispredicts, as the state bits are as good as random (#216).
        uint32_t new_s = 0;
        for (uint32_t b = s & r.from_mask; b != 0; b &= b - 1) {
            new_s |= uint32_t{1} << r.to_bit[std::countr_zero(b)];
        }
        return {new_s, 0.0};
    }

    /// extendToVertex: set the destination vertex's self bit, and also
    /// mark vertex in its own ng-neighborhood (if v ∈ N(v)) so that
    /// self-loop arcs are correctly detected by extend_along_arc's check.
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int vertex) const {
        s |= (uint32_t{1} << data_->self_bit_[vertex]);
        int8_t self_as_neighbor =
            data_->bit_map[static_cast<size_t>(vertex) * data_->n_vertices_ + vertex];
        if (self_as_neighbor >= 0) {
            s |= (uint32_t{1} << self_as_neighbor);
        }
        return {s, 0.0};
    }

    /// Domination: L1 dominates L2 only if L1's visited set is subset of L2's.
    /// Same vertex → same local mapping (including self bit, which is always set
    /// in both), so direct bitwise comparison works.
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, State s1,
                                         State s2) const {
        if (s1 & ~s2) {
            return INF;
        }
        return 0.0;
    }

    /// Lower bound on domination_cost: 0 (subset check returns 0 or INF).
    [[nodiscard]] double min_domination_cost() const { return 0.0; }

    /// Concatenation: across-arc (i,j) produces fw state at j via
    /// extend_along_arc only (no self bit for j), while bw state at j has j's
    /// self bit set. Any common bit means a vertex visited in both directions →
    /// cycle.
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, State s_fw,
                                            State s_bw) const {
        if (s_fw & s_bw) {
            return INF;
        }
        return 0.0;
    }

    /// Strip self bit from state for SoA storage (all labels in a bucket share
    /// the same vertex, so the self bit is always 1 — redundant for dominance).
    [[nodiscard]] uint32_t compress_state(State s, int vertex) const {
        return s & ~(uint32_t{1} << data_->self_bit_[vertex]);
    }

    /// Whether every move vertex → vertex out of a state at vertex is
    /// refused: when vertex is in its own ng set (within the first
    /// kMaxNgNeighbors entries), since extend_to_vertex then sets the bit
    /// the self-loop's check mask tests. Otherwise the loop is allowed, as
    /// at a vertex past the data. BucketGraph leaves refused loops out of
    /// its completion bounds (#246).
    [[nodiscard]] bool refuses_self_loop(int vertex) const {
        return vertex >= 0 && vertex < data_->n_vertices_ &&
               data_->bit_map[static_cast<size_t>(vertex) * data_->n_vertices_ + vertex] >= 0;
    }

    /// Calls f(w, bit) for each w != vertex the state at vertex has a bit
    /// for, `bit` holding it alone: what Options::ng_reachability needs
    /// (#338). An entry listed twice in the ng set comes twice.
    template <typename F>
    void for_each_ng_member(int vertex, F&& f) const {
        if (vertex < 0 || vertex >= data_->n_vertices_) {
            return;
        }
        for (const int w : data_->neighbors_[vertex]) {
            if (w < 0 || w >= data_->n_vertices_ || w == vertex) {
                continue;
            }
            const int8_t bit = data_->bit_map[static_cast<size_t>(vertex) * data_->n_vertices_ + w];
            if (bit >= 0) {
                f(w, uint32_t{1} << bit);
            }
        }
    }

private:
    const NgPathData* data_ = nullptr;  // not owned
};

/// Owning ng-path resource: `NgPathData` plus the resource methods, forwarded
/// to a view over itself.
struct NgPathResource : NgPathData {
    using State = NgPathView::State;
    using NgPathData::NgPathData;

    /// The borrowing view. Deleted on an rvalue, so a view of a temporary is a
    /// compile error rather than a dangle.
    [[nodiscard]] NgPathView view() const& noexcept { return NgPathView(*this); }
    [[nodiscard]] NgPathView view() const&& = delete;

    [[nodiscard]] bool symmetric() const { return view().symmetric(); }
    [[nodiscard]] State init_state(Direction dir) const { return view().init_state(dir); }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, State s,
                                                            int arc_id) const {
        return view().extend_along_arc(dir, s, arc_id);
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction dir, State s,
                                                            int vertex) const {
        return view().extend_to_vertex(dir, s, vertex);
    }
    [[nodiscard]] double domination_cost(Direction dir, int vertex, State s1, State s2) const {
        return view().domination_cost(dir, vertex, s1, s2);
    }
    [[nodiscard]] double min_domination_cost() const { return view().min_domination_cost(); }
    [[nodiscard]] double concatenation_cost(Symmetry sym, int vertex, State s_fw,
                                            State s_bw) const {
        return view().concatenation_cost(sym, vertex, s_fw, s_bw);
    }
    [[nodiscard]] uint32_t compress_state(State s, int vertex) const {
        return view().compress_state(s, vertex);
    }
    [[nodiscard]] bool refuses_self_loop(int vertex) const {
        return view().refuses_self_loop(vertex);
    }
    template <typename F>
    void for_each_ng_member(int vertex, F&& f) const {
        view().for_each_ng_member(vertex, std::forward<F>(f));
    }
};

}  // namespace bgspprc
