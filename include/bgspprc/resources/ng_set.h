#pragma once

#include "../types.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace bgspprc {

/// Ng-path resource over a GLOBAL bit set: one bit per vertex id, in W 64-bit
/// words (#223). The alternative to `NgPathResource`'s local remap: an
/// extension tests one bit and ANDs W words with the target's ng set, with
/// no remapping, and dominance is a W-word subset test. The state grows with
/// the graph, not with |N|, so it serves views of up to 64·W vertices; the
/// constructor refuses larger ones, for which `NgPathResource` is the
/// fallback.
///
/// It gives the same memories as the local remap, so costs match bit for
/// bit, with one difference: `NgPathData` keeps only the first
/// `kMaxNgNeighbors` entries of an ng set, and this keeps them all.
///
/// Destination marking as in `NgPathResource` (Meta-Solver 2026 §4.2.2):
/// `extend_along_arc` tests the target and intersects the memory with its ng
/// set, and `extend_to_vertex` sets the vertex's own bit. A state at vertex
/// v is therefore a subset of N(v) ∪ {v}, which is what makes the one-bit
/// test the local form's: the target's bit can be set only when the target
/// is in N(v), or is v itself, which the check mask covers.
///
/// Split by ownership like `NgPathData`/`NgPathView`: `NgSetData` owns the
/// masks, `NgSetView` borrows them (8 bytes), `NgSetResource` owns and
/// forwards.
template <std::size_t W>
struct NgSetData {
    static_assert(W >= 1, "an ng set needs at least one word");

    using Bits = std::array<uint64_t, W>;

    /// The most vertices a view may have.
    static constexpr int kMaxVertices = static_cast<int>(64 * W);

    /// One direction of an arc, from the label's vertex u to the vertex v it
    /// extends to.
    struct Move {
        uint64_t check_mask = 0;  // v's bit if v ∈ N(u), else 0
        uint32_t check_word = 0;  // the word check_mask is in
        int32_t to = 0;           // v
    };

    struct ArcInfo {
        Move fw;  // extending from→to
        Move bw;  // extending to→from (traversing the arc in reverse)
    };

    int n_vertices_ = 0;
    int n_arcs_ = 0;

    /// ng_mask_[v] = N(v) as a set of vertex bits.
    std::vector<Bits> ng_mask_;
    /// self_mask_[v] = v's bit, plus nothing else.
    std::vector<Bits> self_mask_;
    std::vector<ArcInfo> arc_info;

    NgSetData() = default;

    /// Throws std::invalid_argument for more than kMaxVertices vertices.
    /// Entries of `neighbors` outside [0, n_vertices) are ignored, as
    /// NgPathData ignores them.
    NgSetData(int n_vertices, int n_arcs, const int* arc_from, const int* arc_to,
              const std::vector<std::vector<int>>& neighbors)
        : n_vertices_(n_vertices), n_arcs_(n_arcs) {
        if (n_vertices > kMaxVertices) {
            throw std::invalid_argument(
                "NgSetData<" + std::to_string(W) + ">: " + std::to_string(n_vertices) +
                " vertices exceed its " + std::to_string(kMaxVertices) + " bits");
        }
        ng_mask_.assign(static_cast<std::size_t>(n_vertices), Bits{});
        self_mask_.assign(static_cast<std::size_t>(n_vertices), Bits{});
        for (int v = 0; v < n_vertices; ++v) {
            set_bit(self_mask_[v], v);
            if (static_cast<std::size_t>(v) < neighbors.size()) {
                for (int w : neighbors[v]) {
                    if (w >= 0 && w < n_vertices) {
                        set_bit(ng_mask_[v], w);
                    }
                }
            }
        }
        arc_info.resize(static_cast<std::size_t>(n_arcs));
        for (int a = 0; a < n_arcs; ++a) {
            arc_info[a].fw = make_move(arc_from[a], arc_to[a]);
            arc_info[a].bw = make_move(arc_to[a], arc_from[a]);
        }
    }

    [[nodiscard]] static bool test_bit(const Bits& b, int v) {
        return ((b[static_cast<std::size_t>(v) / 64] >> (static_cast<unsigned>(v) % 64)) & 1U) != 0;
    }

private:
    static void set_bit(Bits& b, int v) {
        b[static_cast<std::size_t>(v) / 64] |= uint64_t{1} << (static_cast<unsigned>(v) % 64);
    }

    [[nodiscard]] Move make_move(int u, int v) const {
        Move m;
        m.to = v;
        m.check_word = static_cast<uint32_t>(v / 64);
        if (test_bit(ng_mask_[u], v)) {
            m.check_mask = uint64_t{1} << (static_cast<unsigned>(v) % 64);
        }
        return m;
    }
};

/// Borrowing global-set ng resource over caller-owned `NgSetData<W>`. The
/// data must outlive the view. Like `NgPathView`, `compress_state` is what
/// lets BucketGraph find it as the ng resource of a pack.
template <std::size_t W>
class NgSetView {
public:
    using State = std::array<uint64_t, W>;

    NgSetView() = delete;
    explicit NgSetView(const NgSetData<W>& data) noexcept : data_(&data) {}
    NgSetView(const NgSetData<W>&&) = delete;

    [[nodiscard]] bool symmetric() const { return true; }

    [[nodiscard]] State init_state(Direction /*dir*/) const { return State{}; }

    /// Refuses a target in the memory, else keeps the memory's part in the
    /// target's ng set. Does not mark the target (extend_to_vertex does).
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, const State& s,
                                                            int arc_id) const {
        const auto& ai = data_->arc_info[arc_id];
        const auto& m = dir == Direction::Forward ? ai.fw : ai.bw;
        if ((s[m.check_word] & m.check_mask) != 0) {
            return {State{}, INF};
        }
        const auto& n = data_->ng_mask_[m.to];
        State out;
        for (std::size_t w = 0; w < W; ++w) {
            out[w] = s[w] & n[w];
        }
        return {out, 0.0};
    }

    /// Sets the vertex's own bit. When v ∈ N(v) that bit is also its ng
    /// entry, so a self-loop is refused as NgPathView refuses it.
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int vertex) const {
        const auto& self = data_->self_mask_[vertex];
        for (std::size_t w = 0; w < W; ++w) {
            s[w] |= self[w];
        }
        return {s, 0.0};
    }

    /// 0 when s1 ⊆ s2, else INF.
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*vertex*/, const State& s1,
                                         const State& s2) const {
        uint64_t extra = 0;
        for (std::size_t w = 0; w < W; ++w) {
            extra |= s1[w] & ~s2[w];
        }
        return extra != 0 ? INF : 0.0;
    }

    [[nodiscard]] double min_domination_cost() const { return 0.0; }

    /// INF when the two halves share a vertex. As with NgPathView, the fw
    /// state comes from extend_along_arc and has no bit for the join vertex,
    /// which the bw state has.
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*vertex*/, const State& s_fw,
                                            const State& s_bw) const {
        uint64_t common = 0;
        for (std::size_t w = 0; w < W; ++w) {
            common |= s_fw[w] & s_bw[w];
        }
        return common != 0 ? INF : 0.0;
    }

    /// The key BucketGraph's SoA filters compare: the state itself. Every
    /// label at a vertex has that vertex's bit, so it changes no subset test.
    [[nodiscard]] State compress_state(const State& s, int /*vertex*/) const { return s; }

    /// Whether every move vertex → vertex out of a state at vertex is
    /// refused: when vertex ∈ N(vertex), as for NgPathView (#246); never at
    /// a vertex past the data.
    [[nodiscard]] bool refuses_self_loop(int vertex) const {
        return vertex >= 0 && vertex < data_->n_vertices_ &&
               NgSetData<W>::test_bit(data_->ng_mask_[vertex], vertex);
    }

    /// Calls f(w, bit) for each w != vertex in N(vertex), `bit` holding w's
    /// bit alone, as NgPathView does (#338).
    template <typename F>
    void for_each_ng_member(int vertex, F&& f) const {
        if (vertex < 0 || vertex >= data_->n_vertices_) {
            return;
        }
        for (int w = 0; w < data_->n_vertices_; ++w) {
            if (w != vertex && NgSetData<W>::test_bit(data_->ng_mask_[vertex], w)) {
                f(w, data_->self_mask_[w]);
            }
        }
    }

private:
    const NgSetData<W>* data_ = nullptr;  // not owned
};

/// Owning global-set ng resource: `NgSetData<W>` plus the view's methods.
template <std::size_t W>
struct NgSetResource : NgSetData<W> {
    using State = NgSetView<W>::State;
    using NgSetData<W>::NgSetData;

    [[nodiscard]] NgSetView<W> view() const& noexcept { return NgSetView<W>(*this); }
    [[nodiscard]] NgSetView<W> view() const&& = delete;

    [[nodiscard]] bool symmetric() const { return view().symmetric(); }
    [[nodiscard]] State init_state(Direction dir) const { return view().init_state(dir); }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction dir, const State& s,
                                                            int arc_id) const {
        return view().extend_along_arc(dir, s, arc_id);
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction dir, const State& s,
                                                            int vertex) const {
        return view().extend_to_vertex(dir, s, vertex);
    }
    [[nodiscard]] double domination_cost(Direction dir, int vertex, const State& s1,
                                         const State& s2) const {
        return view().domination_cost(dir, vertex, s1, s2);
    }
    [[nodiscard]] double min_domination_cost() const { return view().min_domination_cost(); }
    [[nodiscard]] double concatenation_cost(Symmetry sym, int vertex, const State& s_fw,
                                            const State& s_bw) const {
        return view().concatenation_cost(sym, vertex, s_fw, s_bw);
    }
    [[nodiscard]] State compress_state(const State& s, int vertex) const {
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
