#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <numeric>
#include <optional>
#include <queue>
#include <ranges>
#include <span>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

// No SIMD with Clang for a target with AVX-512 either: the 512-bit comparisons
// of libstdc++'s header fail a static assertion there (simd_x86.h,
// `is_same_v<long long, long>`), so the dominance checks would not compile (#377).
#if !defined(BGSPPRC_DISABLE_SIMD) && !(defined(__clang__) && defined(__AVX512F__)) && \
    __has_include(<experimental/simd>)
#include <experimental/simd>
// libc++ ships the header but declares nothing in it without
// -fexperimental-library, and even then it lacks reductions and operators the
// dominance checks use. Fall back to the scalar path on any libc++.
#ifndef _LIBCPP_VERSION
#define BGSPPRC_HAS_SIMD 1
#endif
#endif

#include "arc.h"
#include "bucket.h"
#include "executor.h"
#include "label.h"
#include "ng_reach.h"
#include "parallel_sort.h"
#include "path_bounds.h"
#include "problem_view.h"
#include "resource.h"
#include "scc.h"
#include "types.h"

namespace bgspprc {

namespace detail {

/// How an ng key, the SoA form of an ng state, splits into machine words:
/// a `uint32_t` of local bits (`NgPathView`), or the 64-bit words of a
/// global vertex set (`NgSetView`, #223).
template <typename Key>
struct NgKeyTraits;

template <>
struct NgKeyTraits<uint32_t> {
    using Word = uint32_t;
    static constexpr std::size_t kWords = 1;
    static Word word(uint32_t k, std::size_t /*w*/) { return k; }
    static void set_word(uint32_t& k, std::size_t /*w*/, Word x) { k = x; }
};

template <std::size_t N>
struct NgKeyTraits<std::array<uint64_t, N>> {
    using Word = uint64_t;
    static constexpr std::size_t kWords = N;
    static Word word(const std::array<uint64_t, N>& k, std::size_t w) { return k[w]; }
    static void set_word(std::array<uint64_t, N>& k, std::size_t w, Word x) { k[w] = x; }
};

template <typename Key>
concept NgKey = requires { NgKeyTraits<Key>::kWords; };

// Detect an ng resource: compress_state(State, int) returns an ng key.
template <typename R>
concept HasCompressState = requires(const R& r, R::State s, int v) {
    requires NgKey<std::remove_cvref_t<decltype(r.compress_state(s, v))>>;
};

// Find the index of the first resource with compress_state in a ResourcePack.
// Returns sizeof...(Rs) if none found.
template <typename Pack>
struct NgResourceIndex;

template <Resource... Rs>
struct NgResourceIndex<ResourcePack<Rs...>> {
    static constexpr std::size_t find() {
        std::size_t idx = 0;
        bool found = false;
        (static_cast<void>(found || (HasCompressState<Rs> ? (found = true, true) : (++idx, false))),
         ...);
        return found ? idx : sizeof...(Rs);
    }
    static constexpr std::size_t value = find();
    static constexpr bool has_ng = value < sizeof...(Rs);

    /// The ng resource's key type, uint32_t when the pack has none.
    template <std::size_t I>
    static auto key_of() {
        if constexpr (I < sizeof...(Rs)) {
            using R = std::tuple_element_t<I, std::tuple<Rs...>>;
            return std::remove_cvref_t<decltype(std::declval<const R&>().compress_state(
                std::declval<const typename R::State&>(), 0))>{};
        } else {
            return uint32_t{};
        }
    }
    using Key = decltype(key_of<value>());
};

// Detect a resource that can say it refuses a vertex's self-loop for every
// state at that vertex (refuses_self_loop, #246): ng, when v ∈ N(v).
template <typename R>
concept HasSelfLoopRefusal = requires(const R& r, int v) {
    { r.refuses_self_loop(v) } -> std::same_as<bool>;
};

template <typename Pack>
struct PackMayRefuseSelfLoops : std::false_type {};

template <Resource... Rs>
struct PackMayRefuseSelfLoops<ResourcePack<Rs...>>
    : std::bool_constant<(HasSelfLoopRefusal<Rs> || ...)> {};

// Detect an R1C resource via the is_r1c_resource tag.
template <typename R>
concept IsR1CResource = requires { requires R::is_r1c_resource; };

// Find the index of the first R1C resource in a ResourcePack.
// Returns sizeof...(Rs) if none found.
template <typename Pack>
struct R1CResourceIndex;

template <Resource... Rs>
struct R1CResourceIndex<ResourcePack<Rs...>> {
    static constexpr std::size_t find() {
        std::size_t idx = 0;
        bool found = false;
        (static_cast<void>(found || (IsR1CResource<Rs> ? (found = true, true) : (++idx, false))),
         ...);
        return found ? idx : sizeof...(Rs);
    }
    static constexpr std::size_t value = find();
    static constexpr bool has_r1c = value < sizeof...(Rs);
};

/// The topology BucketGraph reads: an `AdjacencyView` borrowed from the
/// caller, or a CSR built from the view and owned here (#133). Either way the
/// engine reads `view()`. A move of an owning one points its view at the
/// arrays it took over; copies, which would share them, are deleted.
class EngineAdjacency {
public:
    EngineAdjacency() = default;

    /// Build and own the CSR of `pv`'s arcs.
    explicit EngineAdjacency(const ProblemView& pv) : owns_(true) {
        owned_.build(pv);
        view_ = owned_.view();
    }

    /// Borrow `adj`, which must stay alive and unchanged while this is used.
    /// Throws std::invalid_argument when it does not match `pv`.
    EngineAdjacency(AdjacencyView adj, const ProblemView& pv) : view_(adj) {
        if (adj.n_vertices != pv.n_vertices || adj.n_arcs != pv.n_arcs) {
            throw std::invalid_argument(
                "BucketGraph: the adjacency's vertex and arc counts differ from the view's");
        }
        if (adj.out_begin == nullptr || adj.in_begin == nullptr ||
            (adj.n_arcs > 0 && (adj.out_arcs == nullptr || adj.in_arcs == nullptr))) {
            throw std::invalid_argument("BucketGraph: the adjacency has null arrays");
        }
        assert(matches(pv) && "adjacency does not list the view's arcs");
    }

    EngineAdjacency(const EngineAdjacency&) = delete;
    EngineAdjacency& operator=(const EngineAdjacency&) = delete;
    EngineAdjacency(EngineAdjacency&& o) noexcept
        : owned_(std::move(o.owned_)), owns_(o.owns_), view_(o.owns_ ? owned_.view() : o.view_) {
        o.reset();
    }
    EngineAdjacency& operator=(EngineAdjacency&& o) noexcept {
        if (this != &o) {
            owned_ = std::move(o.owned_);
            owns_ = o.owns_;
            view_ = owns_ ? owned_.view() : o.view_;
            o.reset();
        }
        return *this;
    }
    ~EngineAdjacency() = default;

    [[nodiscard]] const AdjacencyView& view() const noexcept { return view_; }
    [[nodiscard]] bool owns() const noexcept { return owns_; }

private:
    /// A moved-from one is empty: it owns nothing and views nothing.
    void reset() noexcept {
        owned_ = CsrAdjacency();
        owns_ = false;
        view_ = AdjacencyView();
    }

    /// Every arc once in outgoing(arc_from[a]) and once in incoming(arc_to[a]),
    /// the `CsrAdjacency` invariant. Debug builds only: O(n_vertices + n_arcs).
    [[nodiscard]] bool matches(const ProblemView& pv) const {
        if (view_.out_begin[0] != 0 || view_.in_begin[0] != 0 ||
            view_.out_begin[pv.n_vertices] != pv.n_arcs ||
            view_.in_begin[pv.n_vertices] != pv.n_arcs) {
            return false;
        }
        // Offsets non-decreasing everywhere before any arc is read, so no
        // vertex's span runs past the arc arrays.
        for (int v = 0; v < pv.n_vertices; ++v) {
            if (view_.out_begin[v] > view_.out_begin[v + 1] ||
                view_.in_begin[v] > view_.in_begin[v + 1]) {
                return false;
            }
        }
        std::vector<int> seen_out(static_cast<std::size_t>(pv.n_arcs), 0);
        std::vector<int> seen_in(static_cast<std::size_t>(pv.n_arcs), 0);
        for (int v = 0; v < pv.n_vertices; ++v) {
            for (int a : view_.outgoing(v)) {
                if (a < 0 || a >= pv.n_arcs || pv.arc_from[a] != v) {
                    return false;
                }
                ++seen_out[static_cast<std::size_t>(a)];
            }
            for (int a : view_.incoming(v)) {
                if (a < 0 || a >= pv.n_arcs || pv.arc_to[a] != v) {
                    return false;
                }
                ++seen_in[static_cast<std::size_t>(a)];
            }
        }
        return std::ranges::all_of(seen_out, [](int c) { return c == 1; }) &&
               std::ranges::all_of(seen_in, [](int c) { return c == 1; });
    }

    CsrAdjacency owned_;
    bool owns_ = false;
    AdjacencyView view_;
};

/// The most buckets a grid may hold: bucket ids are `int` (#161).
inline constexpr std::int64_t kMaxGridBuckets = std::numeric_limits<int>::max();

/// Buckets along one main resource of a vertex: ⌈range / step⌉, at least one.
/// Counted in double before any conversion to `int`, so a step too fine for its
/// window, a step that is not positive and finite, or a range that is not
/// finite gives nullopt instead of an unrepresentable cast (an infinite step
/// or bound would also make the bucket bounds NaN).
[[nodiscard]] inline std::optional<int> grid_axis_count(double range, double step) noexcept {
    if (!(step > 0.0) || !std::isfinite(step) || !std::isfinite(range)) {
        return std::nullopt;
    }
    const double c = std::ceil(range / step);
    if (!(c <= static_cast<double>(kMaxGridBuckets))) {  // NaN, +inf or too many
        return std::nullopt;
    }
    return c < 1.0 ? 1 : static_cast<int>(c);
}

/// `total` buckets so far plus a vertex's nb[0]·nb[1], in int64: nullopt
/// past kMaxGridBuckets. Each factor is at most INT_MAX, so neither the
/// product nor the sum overflows int64.
[[nodiscard]] inline std::optional<int> grid_add_vertex(int total, std::array<int, 2> nb) noexcept {
    const std::int64_t sum = std::int64_t{total} + (std::int64_t{nb[0]} * std::int64_t{nb[1]});
    if (sum > kMaxGridBuckets) {
        return std::nullopt;
    }
    return static_cast<int>(sum);
}

/// Words of label-based elimination's B̄ sets at one vertex: a set of
/// `n_words` words for each of its `n_arcs` arcs and `n_buckets` buckets.
/// Counted in size_t, each product checked, since it passes INT_MAX on grids
/// well within kMaxGridBuckets (100 arcs at a vertex of 1000 buckets, of 1.4M
/// buckets in all): nullopt when it does not fit size_t (#190).
[[nodiscard]] inline std::optional<std::size_t> b_bar_words(int n_arcs, int n_buckets,
                                                            int n_words) noexcept {
    const auto a = static_cast<std::size_t>(n_arcs);
    const auto b = static_cast<std::size_t>(n_buckets);
    const auto w = static_cast<std::size_t>(n_words);
    constexpr std::size_t kMax = std::numeric_limits<std::size_t>::max();
    if (b != 0 && a > kMax / b) {
        return std::nullopt;
    }
    const std::size_t entries = a * b;
    if (w != 0 && entries > kMax / w) {
        return std::nullopt;
    }
    return entries * w;
}

/// Eager dominance in force (#226): the explicit `setting` when there is one,
/// else `on_in_2d` on a grid of two main resources and off on one of one.
[[nodiscard]] constexpr bool resolve_eager_dominance(std::optional<bool> setting, int n_main,
                                                     bool on_in_2d) noexcept {
    return setting.value_or(n_main == 2 && on_in_2d);
}

/// The options whose default goes by the mode and the number of main resources
/// (#347), each as a caller set it or left it.
struct ModeSettings {
    std::optional<bool> cross_join;
    std::optional<bool> side_join_bound;
    std::optional<bool> drop_below_midpoint;
    std::optional<bool> scc_c_best;
    std::optional<bool> skip_batch_sorts;
};

/// The same options in force.
struct ModeOptions {
    bool cross_join = false;
    bool side_join_bound = false;
    bool drop_below_midpoint = false;
    bool scc_c_best = false;
    bool skip_batch_sorts = false;
};

/// What those defaults go by. `bidirectional` is the mode in force, true in
/// symmetric mode too, and false on a view labelled forward only (#271).
struct ModeFacts {
    bool bidirectional = false;
    bool symmetric = false;
    int n_main = 1;
    /// An option the caller turned on that cross_join refuses or leaves
    /// without effect: a default must do neither, so cross_join is then off.
    bool excludes_cross_join = false;
};

/// The one place that decides these defaults (#347). A setting always wins.
/// Timed per set in #347, so an option joins or leaves one only by a run.
[[nodiscard]] constexpr ModeOptions resolve_mode_options(const ModeSettings& set,
                                                         const ModeFacts& f) noexcept {
    const bool two_ended = f.bidirectional && !f.symmetric;
    return {
        .cross_join = set.cross_join.value_or(f.bidirectional && !f.excludes_cross_join),
        .side_join_bound = set.side_join_bound.value_or(two_ended),
        .drop_below_midpoint = set.drop_below_midpoint.value_or(two_ended && f.n_main == 2),
        .scc_c_best = set.scc_c_best.value_or(true),
        .skip_batch_sorts = set.skip_batch_sorts.value_or(true),
    };
}

/// v with x put before the element at idx (<= v.size()) and the elements at
/// `drops` (ascending, distinct, < v.size()) taken out, the order otherwise
/// kept. With drops it is one pass from the first element it moves, and
/// allocates nothing: what lies before the first drop shifts right into it,
/// what lies after shifts left. A bucket's SoA vectors go through it (#215).
template <typename T>
void splice(std::vector<T>& v, std::size_t idx, T x, std::span<const uint32_t> drops) {
    if (drops.empty()) {
        v.insert(v.begin() + static_cast<std::ptrdiff_t>(idx), x);
        return;
    }
    auto at = [&](std::size_t i) { return v.begin() + static_cast<std::ptrdiff_t>(i); };
    // Moves [a, b) down to w (w <= a, so a forward copy is safe).
    auto shift_left = [&](std::size_t a, std::size_t b, std::size_t w) {
        if (w != a) {
            std::copy(at(a), at(b), at(w));
        }
        return w + (b - a);
    };
    const std::size_t n = v.size();
    const std::size_t d0 = drops[0];
    bool placed = idx <= d0;
    std::size_t w = d0;
    if (placed) {
        std::move_backward(at(idx), at(d0), at(d0 + 1));
        v[idx] = x;
        w = d0 + 1;
    }
    // Each kept run lies between two drops, or after the last one. x goes
    // into the first run that reaches idx (idx > the drop before it).
    for (std::size_t k = 0; k < drops.size(); ++k) {
        const std::size_t a = drops[k] + 1;
        const std::size_t b = (k + 1 < drops.size()) ? drops[k + 1] : n;
        if (!placed && idx <= b) {
            w = shift_left(a, idx, w);
            v[w++] = x;
            placed = true;
            w = shift_left(idx, b, w);
        } else {
            w = shift_left(a, b, w);
        }
    }
    v.resize(w);
}

/// v with the elements at `drops` (ascending, distinct, < v.size()) taken
/// out, the order otherwise kept: one pass from the first drop.
template <typename T>
void erase_at(std::vector<T>& v, std::span<const uint32_t> drops) {
    if (drops.empty()) {
        return;
    }
    std::size_t w = drops[0];
    for (std::size_t k = 0; k < drops.size(); ++k) {
        const std::size_t a = drops[k] + 1;
        const std::size_t b = (k + 1 < drops.size()) ? drops[k + 1] : v.size();
        for (std::size_t i = a; i < b; ++i) {
            v[w++] = v[i];
        }
    }
    v.resize(w);
}

/// Gives back v's spare room when its capacity is at least `floor` entries
/// and more than twice its size (#234). shrink_to_fit leaves v as it was when
/// the reallocation fails.
template <typename T>
void shrink_slack(std::vector<T>& v, std::size_t floor) {
    if (v.capacity() >= floor && v.capacity() > 2 * v.size()) {
        v.shrink_to_fit();
    }
}

/// Heap bytes v holds, by capacity.
template <typename T>
[[nodiscard]] std::size_t capacity_bytes(const std::vector<T>& v) noexcept {
    return v.capacity() * sizeof(T);
}

#ifdef BGSPPRC_HAS_SIMD
/// Bit j set iff lane j of the stdx::simd_mask `m` is set. libstdc++'s own
/// conversion is one move-mask on an SSE or AVX vector and the register itself
/// on an AVX-512 mask. It is an extension of the TS, hence the lane loop where
/// it is missing, which GCC compiles lane by lane: about 28 instructions for 4
/// lanes, on every chunk of a dominance scan (#375).
template <typename Mask>
[[nodiscard, gnu::always_inline]] inline uint32_t lane_bits(const Mask& m) {
    static_assert(Mask::size() <= 32);
    if constexpr (requires { m.__to_bitset().to_ulong(); }) {
        return static_cast<uint32_t>(m.__to_bitset().to_ulong());
    } else {
        uint32_t bits = 0;
        for (std::size_t j = 0; j < Mask::size(); ++j) {
            bits |= static_cast<uint32_t>(m[j]) << j;
        }
        return bits;
    }
}
#endif

/// A bucket's SoA ng column: word w of every entry's key in `words[w]`, so a
/// SIMD filter loads word w of a run of entries as it loads their costs.
/// `NgKeyTraits` says how a key splits into words.
template <typename Key>
class NgColumn {
    using Traits = NgKeyTraits<Key>;
    static constexpr std::size_t kWords = Traits::kWords;

public:
    using Word = Traits::Word;

    void push_back(const Key& k) {
        for (std::size_t w = 0; w < kWords; ++w) {
            words_[w].push_back(Traits::word(k, w));
        }
    }
    void set(std::size_t i, const Key& k) {
        for (std::size_t w = 0; w < kWords; ++w) {
            words_[w][i] = Traits::word(k, w);
        }
    }
    void splice(std::size_t idx, const Key& k, std::span<const uint32_t> drops) {
        for (std::size_t w = 0; w < kWords; ++w) {
            detail::splice(words_[w], idx, Traits::word(k, w), drops);
        }
    }
    void erase_at(std::span<const uint32_t> drops) {
        for (auto& v : words_) {
            detail::erase_at(v, drops);
        }
    }
    void resize(std::size_t n) {
        for (auto& v : words_) {
            v.resize(n);
        }
    }
    void clear() noexcept {
        for (auto& v : words_) {
            v.clear();
        }
    }
    void shrink_slack(std::size_t floor) {
        for (auto& v : words_) {
            detail::shrink_slack(v, floor);
        }
    }
    [[nodiscard]] std::size_t capacity_bytes() const noexcept {
        std::size_t b = 0;
        for (const auto& v : words_) {
            b += detail::capacity_bytes(v);
        }
        return b;
    }

    /// Entry i's key is a subset of k.
    [[nodiscard]] bool subset_of(std::size_t i, const Key& k) const {
        Word extra = 0;
        for (std::size_t w = 0; w < kWords; ++w) {
            extra |= words_[w][i] & ~Traits::word(k, w);
        }
        return extra == 0;
    }
    /// k is a subset of entry i's key.
    [[nodiscard]] bool superset_of(std::size_t i, const Key& k) const {
        Word extra = 0;
        for (std::size_t w = 0; w < kWords; ++w) {
            extra |= Traits::word(k, w) & ~words_[w][i];
        }
        return extra == 0;
    }

    [[nodiscard]] const Word* data(std::size_t w) const { return words_[w].data(); }
    [[nodiscard]] Key key(std::size_t i) const {
        Key k{};
        for (std::size_t w = 0; w < kWords; ++w) {
            Traits::set_word(k, w, words_[w][i]);
        }
        return k;
    }

private:
    std::array<std::vector<Word>, kWords> words_;
};

/// a ⊆ b for two ng keys.
template <typename Key>
[[nodiscard]] bool ng_key_subset(const Key& a, const Key& b) {
    using Traits = NgKeyTraits<Key>;
    typename Traits::Word extra = 0;
    for (std::size_t w = 0; w < Traits::kWords; ++w) {
        extra |= Traits::word(a, w) & ~Traits::word(b, w);
    }
    return extra == 0;
}

}  // namespace detail

/// Phase timing breakdown from a single solve() call.
struct SolveTimings {
    using Duration = std::chrono::duration<double, std::milli>;

    /// Before the first labelling pass (#255): the cost refresh, the label
    /// pools' and columns' resets, c_best's reset, the initial and warm
    /// labels, and the completion bounds, which every solve computes before
    /// labelling (#365); in sequential bidir also the time between the bw and
    /// fw passes, the pass of completion_from_backward (#376) included.
    Duration setup{};
    Duration forward_labeling{};
    Duration backward_labeling{};  // bidir only
    Duration parallel_labeling{};  // wall-clock time of parallel fw+bw section
    /// After labelling, bidir only: the bw labels no fw path can join are
    /// dropped, and what elimination and fixing read is saved. The completion
    /// bounds themselves are in setup.
    Duration completion_bounds{};
    Duration concatenation{};  // bidir only
    Duration path_extraction{};

    /// Sum of all phase durations (parallel fw and bw labelling both count).
    [[nodiscard]] Duration total() const {
        return setup + forward_labeling + backward_labeling + completion_bounds + concatenation +
               path_extraction;
    }

    /// Add another timing's durations to this one.
    SolveTimings& operator+=(const SolveTimings& o) {
        setup += o.setup;
        forward_labeling += o.forward_labeling;
        backward_labeling += o.backward_labeling;
        parallel_labeling += o.parallel_labeling;
        completion_bounds += o.completion_bounds;
        concatenation += o.concatenation;
        path_extraction += o.path_extraction;
        return *this;
    }

    /// Reset all durations to zero.
    void reset() { *this = SolveTimings{}; }
};

/// Phase timing breakdown of the last build() (#255). A build that threw
/// leaves the phases it got through.
struct BuildTimings {
    using Duration = SolveTimings::Duration;

    Duration buckets{};      // sizing the grid and laying out its buckets
    Duration bucket_arcs{};  // fw, and bw in bidir
    Duration sccs{};         // fw, and bw in bidir

    /// Sum of all phase durations.
    [[nodiscard]] Duration total() const { return buckets + bucket_arcs + sccs; }
};

/// Eager dominance's default on a grid with two main resources (#226), for
/// an Options::eager_dominance left unset. On (#294): #293's timing on the
/// 56 rcspp graphs found it 0.78x the time there, with fewer label-capped
/// solves. The CLI's --help says which, and checks it against this.
inline constexpr bool kEagerDominanceOn2d = true;

/// Core bucket graph engine for SPPRC labeling.
///
/// Template parameter Pack is a ResourcePack<Rs...>.
/// Template parameter Exec is an Executor (default: SequentialExecutor).
template <typename Pack, Executor Exec = SequentialExecutor>
class BucketGraph {
public:
    struct Options {
        // A step <= 0 is derived from xi by the BG2021 §6.3 rule (derive_bucket_steps).
        std::array<double, 2> bucket_steps = {0.0, 0.0};
        // BG2021 §6.3: initial maximum number of buckets per vertex; 25 up to
        // v0.2.0 (#224). On a 2D grid, about √ξ per main resource.
        double xi = 100.0;
        int max_paths = 0;  // 0 = unlimited; set_max_paths() changes it between solves (#364)
        // Paths a solve builds, from the candidates sorted by reduced cost
        // (#324): with K > 0 only the K cheapest are realized (their arc
        // lists walked and allocated) and returned, 0 = all of them: the
        // first K paths of the result without it. Unlike max_paths it is
        // ignored in Stage::Enumerate, whose paths are all wanted. Where a
        // path may be among the candidates more than once (symmetric mode, a
        // multi-jump front) it counts distinct paths, as max_paths does; with
        // both set the smaller holds. A negative value throws
        // std::invalid_argument.
        // set_max_built_paths() changes it between solves (#327).
        int max_built_paths = 0;
        // With max_built_paths = K, also prunes the join and the sort to K
        // (#332), as max_paths = K does, but never in Stage::Enumerate: a join
        // chunk keeps its K cheapest joins (2K in symmetric mode) and prunes
        // by the costliest of them, and only the cheapest candidates are
        // sorted, K of them or as many as K distinct paths take. The same
        // labelling and the same paths in the same order as without, at any
        // thread count: ties are settled by the paths' own arcs (#361). With
        // max_paths set too the smaller prunes. On a 2D grid with a
        // multi-jump front the join still keeps every join. path_candidates()
        // counts what was kept, no more than with this off. No effect
        // without max_built_paths. On by default (#361).
        bool prune_to_built_paths = true;
        // Joins a solve gathers before it keeps only the cheapest, 0 = no
        // bound (#383). It bounds the memory of a join that keeps every path
        // below theta: one without max_paths or max_built_paths, with
        // max_built_paths but not prune_to_built_paths, or on a 2D grid with
        // a multi-jump front. A candidate takes 40 bytes, so the default
        // holds 0.67 GB of them. Up to it nothing changes. Past it each of the
        // join's chunks keeps only its M cheapest joins, and the solve builds
        // from the M cheapest of all. With a limit of K paths M is K (2K in
        // symmetric mode), and the paths are those of a solve without the
        // bound. Without a limit M is kPathsPastBound, or this bound if that
        // is smaller, twice that in symmetric mode: a solve of one join more
        // than the bound returns far fewer paths than one of as many.
        // With a multi-jump front, which may join one path many times, M is
        // the larger of the two. paths_cut() says when paths may be missing.
        // The chunks count together, so neither the paths nor paths_cut()
        // depend on the thread count, and they hold at most this many joins,
        // and M and kJoinBatch more a thread. Merging the threads' allocates
        // as much again, and has as much again in use with one thread, less
        // with more: each thread's are freed once copied whole. The paths
        // built come on top, some 250 bytes each: without a limit up to 4 GB
        // at the default.
        // Stage::Enumerate does not read it (max_enum_paths).
        std::size_t max_join_candidates = std::size_t{1} << 24U;
        double theta = -1e-6;
        // Ignored, in symmetric mode too, on a view where an arc a label can
        // take consumes a negative amount of the first main resource: that
        // is labelled forward only (#271). bidirectional() gives the mode in
        // force.
        bool bidirectional = false;
        // Skip backward labeling, use fw labels as bw; source == sink. A join's
        // second half is a fw label's path reversed, each arc replaced by an
        // arc back of its resource use and costs (paired_arc, #268, else
        // mirror_arc, #253), so the pack must price that arc as it priced
        // the one replaced: an R1C arc memory holding an arc holds its arc
        // back, and among parallel arcs alike in the view, the k-th lowest id
        // back for the k-th lowest along. A tour and its reverse are one
        // path, returned once in the orientation whose vertex sequence is
        // lexicographically smaller (#268); that needs each arc's reduced
        // cost to match its arc back's within 1e-9 relative, else the tour
        // may come back in both.
        bool symmetric = false;
        bool no_jump_arcs = false;   // disable jump arcs (for ablation studies)
        bool parallel_bidir = true;  // concurrent fw/bw labeling (requires parallel executor)
        Stage stage = Stage::Exact;
        int max_enum_labels = 5000000;  // safety cap on total labels during enumeration
        // Most paths a Stage::Enumerate solve may find, 0 = no cap (#381); no
        // other stage reads it. For a caller that wants every path below
        // theta or none: with it set an enumeration returns them all, or, once
        // anything has cut it (enumeration_complete() false), none. Past
        // the cap it stops where it is, in labelling or in the join, and where
        // labelling was cut, by this or another cap, there is no join. An
        // enumeration of exactly this many paths is complete. With max_paths
        // set too the smaller is the cap, which then keeps no cheapest paths.
        // It bounds memory: the join's threads together gather at most this
        // many candidates, twice that in symmetric mode, whose tours come once
        // an orientation, and kJoinBatch more a thread, before they are copied
        // together, sorted and built. In symmetric mode the cap is on tours.
        // On a 2D grid with a multi-jump front a path found twice may count
        // twice, so there fewer paths than the cap may cut it. A negative value
        // throws std::invalid_argument. set_max_enum_paths() changes it between
        // solves.
        int max_enum_paths = 0;
        // Labels one SCC may hold outside enumeration. A solve that reaches it
        // stops extending there and is no longer exact (exact_complete()).
        int max_scc_labels = 500000;
        // Bytes the label pools' blocks may hold in one solve, 0 = no cap
        // (#230). A bidirectional solve gives each direction half, so the
        // direction labelled first cannot starve the other; the seeds and
        // warm labels are not charged. Checked before each 32 labels of a
        // bucket (#325), so each direction passes its share by at most the
        // extensions of that many, each of which may open a block of up to 64
        // labels in a bucket (label_pool_bytes(); with grow_label_blocks it
        // counts blocks as they open, not the slabs they come from, so each
        // pool also holds up to one uncounted slab rest, under 256 KB). Once
        // over it every SCC stops at once: the join runs on the labels made
        // so far, and a solve it cuts sets memory_cap_hit() and
        // label_cap_hit(), so it is not exact. It counts no grid, no bucket
        // label vectors and no join.
        std::size_t max_label_bytes = 0;
        // With max_paths set (or max_built_paths and prune_to_built_paths),
        // the join's arc chunks prune by one shared bound, the least of their
        // K-th cheapest joins, rather than each by its own (#210). The same
        // paths in the same order (#361); path_candidates() may differ from
        // run to run. No effect in mono mode, in Stage::Enumerate, with
        // a one-thread executor, or on a 2D grid with a multi-jump front
        // (where the join keeps every join).
        bool shared_join_bound = false;
        // The join skips a bw bucket whole when a pack resource with
        // relax_for_join (RelaxesForJoin: SideResources, StandardResource)
        // refuses the fw label against the least restrictive of the bucket's
        // states (#336), where it otherwise finds that out label by label.
        // Same paths in the same order. Pays when such a resource refuses
        // most joins, as a tight limit left out of the grid does; else it
        // costs a pass over each bucket read, per join chunk, and an earlier
        // extension of the fw label. No effect in mono mode or with a pack
        // without such a resource. Left unset, on in bidirectional mode and
        // off in symmetric mode (#347); mode_options() gives the setting in
        // force.
        std::optional<bool> side_join_bound = std::nullopt;
        // Sequential bidir keeps a fw label past the midpoint only if the
        // cheapest bw label it could join, across some arc, stays under theta.
        // That label is taken over the arc head's whole vertex; with this on,
        // over the buckets that can hold a partner at the load the label
        // arrives with (#351), so fewer such labels are kept. Same paths in
        // Stage::Exact but for pack resources with a negative domination
        // cost, whose suboptimal paths may differ; same best cost. A heuristic
        // stage may return others, and with mid_frac 0 the midpoint, which
        // follows the label counts, may move otherwise. No effect in mono or
        // symmetric mode, or in a solve that labels both directions at once
        // (parallel bidir, balance_midpoint). cross_join makes next to none of
        // the labels this one drops, so an unset cross_join is off with it in
        // sequential bidir, whatever the stage: its only effect in
        // Stage::Enumerate.
        bool arrival_prune = false;
        // In symmetric mode the join tests a label across an arc once against
        // the cheapest label it could join there, before it walks the head's
        // buckets (#349). Without it only the vertex's cheapest label and
        // then each bucket's own bound are tested. Same paths in the same
        // order. No effect in the other modes, whose join starts with such a
        // test already. On by default (#367).
        bool arrival_join_bound = true;
        // The join starts each forward bucket at its first label it may still
        // take, past the extended (and any left marked dominated) ones ahead
        // of it, which each arc out of the vertex otherwise passes over again
        // (#349). Below the midpoint that is whole buckets, unless a cap left
        // labels there unextended: those are joined as ever. Same paths in
        // the same order as without it at the same cross_join. No effect in
        // mono mode, or in a solve that joins extended labels too (cross_join
        // in Stage::Exact and Enumerate): an unset cross_join is off with it,
        // which may change the paths beside the best one.
        bool join_skip_extended = false;
        // Bidir midpoint on q[0] (#209). A value in (0, 1) fixes it at
        // min lb + mid_frac * (max ub - min lb) for every solve; the default
        // 0.5 is the middle (#224). 0, the default up to v0.2.0, starts it in
        // the middle and moves it between exact solves (adjust_midpoint,
        // asymmetric and without balance_midpoint only). Mono ignores it;
        // symmetric mode always takes the middle and refuses any value but
        // 0 and 0.5.
        double mid_frac = 0.5;
        // A bidirectional Stage::Exact solve chooses its own midpoint while
        // it labels (#328): each direction labels its end of q[0]'s range,
        // then they advance towards each other by 1/kMidpointSlabs of it a
        // step, the one whose last step made less work first, until they
        // meet. One direction then no longer takes the whole of a label
        // explosion the other end of the range does not have. Same best
        // cost; the midpoint, and so the labels, depend only on the problem,
        // not on the threads. mid_frac then sets only the other stages'
        // midpoint, and with 0 a balanced solve does not move that one.
        // Neither direction can read the other's labels, so only
        // completion_prune drops forward labels past the midpoint, on one
        // thread too. Warm paths are replayed only up to
        // the forward direction's first end. No effect in mono or symmetric
        // mode. In bidirectional mode it does not go with cross_join, which
        // left unset is off with it, whatever the stage. Off by default.
        bool balance_midpoint = false;
        // Main resource 0's step a hair under the least consumption of an arc
        // with neither end at the source or the sink (#221): every bucket arc
        // then leads to a later bucket, the bucket graph has no cyclic SCC,
        // and labelling is label-setting, each bucket swept once, or once a
        // step of a balance_midpoint solve
        // (acyclic_step()). Needs bucket_steps[0] left at 0 and no symmetric
        // mode, and throws std::invalid_argument where such an arc consumes
        // none, even one on no cycle.
        bool acyclic_steps = false;
        // Node-wide dominance at insertion (#222): a new label is checked
        // against every bucket of its vertex that may hold a dominator, not
        // only its own, and takes out the labels it dominates in the buckets
        // on the far side, so labels past the midpoint, which are never
        // extended, reach the join filtered. Skips the lazy check before
        // extension, which it makes redundant. No effect in Stage::Enumerate
        // or Stage::Heuristic1. Left unset it follows the grid (#226): off
        // with one main resource, and with two kEagerDominanceOn2d, on since
        // #294; a value set here always wins. eager_dominance() gives the
        // setting in force.
        std::optional<bool> eager_dominance = std::nullopt;
        // Without eager dominance, a bidirectional or symmetric solve in
        // Stage::Exact checks, just before the join, each forward label past
        // the midpoint that the join would read against the vertex's other
        // buckets, as labelling checks a label before it extends it, and the
        // join skips those dominated (#208, #321; join_dominated_labels()).
        // Same labelling, same best cost; as with eager_dominance, another of
        // several equal-cost optima may come back, and a solve that returns
        // several paths may return fewer besides the best. No effect in mono mode, nor in
        // Stage::Enumerate or the heuristic stages, whose looser dominance could cost the join a
        // path it finds now. Off by default.
        bool join_dominance = false;
        // Joins across the arc that crosses the midpoint (#333): a symmetric
        // or bidirectional (#357) solve in Stage::Exact or Stage::Enumerate
        // does not make the forward label past it, which only the join would
        // read, and joins the label below it across that arc instead. Fewer
        // labels, same best cost. Only forward labels are left out: a
        // backward one past the midpoint is the partner.
        // With max_paths other than 1 the other paths an exact solve returns
        // may differ. In symmetric mode they are usually worse: without it a
        // tour is split at another arc in each orientation, so it has two
        // chances that both its halves survive dominance. A complete
        // enumeration, which has no dominance, returns the same paths (#356).
        // One that max_paths or a label cap cuts may return fewer; with fewer
        // labels, a label cap may not cut it at all.
        // Elimination and fixing work after such a solve and before one
        // (#355). In symmetric mode fixing then bounds the buckets past the
        // midpoint, which have no label, by their completion, so it may fix
        // fewer of them; in bidirectional mode the backward labels there,
        // which are all made, bound them.
        // Turned on, it is refused with std::invalid_argument in mono mode,
        // with join_dominance, and in bidirectional mode with
        // balance_midpoint. No effect in the
        // heuristic stages, in label_bounds() and label_path_bounds(), or on a
        // view labelled forward only (#271). Left unset, on in bidirectional
        // and symmetric mode (#347), but off with join_dominance or
        // join_skip_extended, in bidirectional mode with balance_midpoint, and
        // in sequential bidir with arrival_prune. That goes by the options
        // alone: with one of them it is off in Stage::Enumerate too, where
        // only join_skip_extended does anything itself. mode_options() gives
        // the setting in force.
        std::optional<bool> cross_join = std::nullopt;
        // A solve drops each label whose cost plus its bucket's completion
        // bound is theta or more (#318), in every mode, at any thread count
        // and in the heuristic stages too (#371). Same best cost in
        // Stage::Exact (with a bucket arc filter a join's other half may leave
        // the forward lists the bounds read, so bidirectional and symmetric
        // solves keep only the filter's promise); fewer labels where theta is
        // close to the optimum and the main resources bind, about as many at
        // a theta far above it.
        // Elimination and fixing at a gap over theta then need label_bounds()
        // first (bounds_cover_gap(); Solver does it). Off, no solve prunes so
        // but Stage::Enumerate and label_path_bounds(), which always do; a
        // solve that labels both directions at once (parallel bidir,
        // balance_midpoint) then has no cost bound on the forward labels past
        // the midpoint, which one direction after the other checks against
        // the backward labels. On by default.
        bool completion_prune = true;
        // Asks completion_prune's question before a label is built too (#374):
        // where the parent's cost, the arc's and the completion bound of the
        // bucket the arc leads to reach theta, the extension is skipped. That
        // bound is at most the one of the bucket the label would land in, and
        // no resource lowers a cost (Resource), so what is skipped is a label
        // the prune drops, or a dead end: one in a bucket nothing leads on
        // from, whose bound is INF, which the prune leaves. No path below
        // theta has either, so an exact solve returns the same paths (with a
        // bucket arc filter a bidirectional or symmetric one keeps the
        // filter's promise, as with the prune; balance_midpoint, or a later
        // solve with mid_frac 0, may take another midpoint, and a Solver
        // refine its grid at another solve, as these go by the labels kept or
        // compared, dead ends too: others may then come back beside the
        // best), but labels_created() and label_slots() fall,
        // non_dominated_labels() may differ by dead ends, as may the costs in
        // label_path_bounds() (a dead end built is a partial path like any
        // other), and max_scc_labels or max_label_bytes may cut it later. It
        // saves time where most labels built are dropped at once, over the
        // bucket arcs a filter leaves as over whole arcs. Acts where
        // completion_prune does and in
        // label_path_bounds(), so not in Stage::Enumerate. In the heuristic
        // stages other paths may come back. On by default.
        bool early_completion_prune = true;
        // A bidirectional solve that labels backward first takes the bound
        // completion_prune holds a forward label against from the backward
        // labels it then has (#376): the least the label still adds before it
        // is at the sink or joined with one of them (take_partner_completion()),
        // where the bound from the arcs alone knows no ng set, cut or
        // dominance. Fewer forward labels, for one more pass over the bucket
        // arcs, timed as setup. An exact solve returns the same paths, with
        // the exceptions early_completion_prune names; one that a label cap
        // cuts on the forward side may return others, as its join
        // also reads labels left unextended below the midpoint, which the
        // bound does not count, and in the heuristic stages others may come
        // back. completion_bounds(), elimination and fixing keep the bounds
        // from the arcs, but the least costs of the forward labels, which the
        // last two read too, may rise: they then remove more. Acts where
        // completion_prune does, but not in mono or symmetric mode, which have
        // no backward labels, nor where the two directions are labelled at once
        // (parallel bidir, balance_midpoint), nor after a cap cut the backward
        // side. On by default.
        bool completion_from_backward = true;
        // Keeps beside a bucket of this many entries or more a second copy of
        // its label columns, ordered by the size of the ng set and then by
        // cost, for the scan that asks whether a new label is dominated
        // (#369); 0 keeps none. A dominator's ng set is a subset of the
        // label's, so the scan starts at the smallest sets and never reads a
        // larger one (sets of 32 and more count as one size). It answers the
        // same, so on one grid and midpoint an exact solve makes the same labels
        // and returns the same paths. Only dominance_checks() may differ, where
        // another resource of the pack refuses a label the ng sets and q let
        // through. By that count go the midpoint of balance_midpoint, or of a
        // later solve with mid_frac 0, and a Solver's grid, and with them the
        // labels, their counts and the paths beside the best. Acts in
        // Stage::Exact, in a pack with ng and while no rank-1 cut is active:
        // with cuts such refusals are many, and it costs time. Below the
        // default the upkeep costs some instances more than the scan saves.
        // The columns of an indexed bucket take about twice the memory, up to
        // about 24% on the peak of the process where it was measured;
        // max_label_bytes does not count it, as it counts no column.
        std::size_t scan_index_from = 64;
        // A bidirectional Stage::Exact solve drops a backward label at birth
        // when its q[0] is below the midpoint by more than EPS
        // (under_window): it is never extended, and the join pairs a forward
        // label past the midpoint only with a backward one at or above it
        // (#350). Same best cost and other backward labels; fewer forward
        // ones past the midpoint, maybe, as has_compatible_opposite() reads
        // the least backward cost whatever the load; fewer dominance checks
        // where a backward extension can land below the midpoint (time
        // windows, say), none saved where every arc into a vertex consumes
        // the same amount of q[0]. A solve a label cap cuts
        // (max_scc_labels, max_label_bytes; exact_complete() false) may
        // return fewer paths or a costlier best one with it: its join also
        // reads forward labels the cap left unextended below the midpoint,
        // whose partners may be the labels dropped. No effect in mono or
        // symmetric mode, in the other stages, with mid_frac 0 (the midpoint
        // then moves by the backward labels counted) or with
        // balance_midpoint (which has no midpoint before the labels are
        // made). Left unset, on in bidirectional mode with two main resources
        // and off with one (#347); mode_options() gives the setting in force.
        std::optional<bool> drop_below_midpoint = std::nullopt;
        // Dominance counts a customer the dominated label can no longer reach
        // within the main resources' windows as visited by it, as no path it
        // may become goes there (#338): fewer labels where the windows bind.
        // The labels keep the customers they visited, which is what extension
        // and the join read. Same best cost; among equal-cost optima another
        // path may come back, and a solve that returns several paths may
        // return fewer besides the best. Stage::Exact only (no other stage
        // compares ng sets), with an ng resource that lists its sets
        // (for_each_ng_member, as the library's do), and nothing by a main
        // resource some arc consumes a negative amount of. Off by default.
        bool ng_reachability = false;
        // Gives a label dominance takes out of its bucket before it was
        // extended back to its pool (#231), for the next label of that bucket
        // to reuse: no label has it as a parent. Same paths, costs and
        // counts; only the pool's footprint (label_slots()) changes. A solve
        // max_label_bytes cuts may get further with it, so there they differ.
        // On by default (#242).
        bool release_dominated = true;
        // Compaction gives back a bucket column's spare room when it holds
        // less than half its capacity of at least kShrinkColumnFloor entries
        // (#234): a bucket that once held many labels keeps no room for them.
        // Same paths, costs and counts; label_column_bytes() usually falls
        // (a trimmed column regrows by doubling, so a later solve may end a
        // little above), at the price of reallocating each vector of a column
        // at every compaction that trims it (a bw column may be trimmed at its
        // SCC and again after the bw post-pass prune), and of its regrowth in
        // the next solve. On by default (#249).
        bool shrink_label_columns = true;
        // With release_dominated, also gives back a label out of its bucket
        // that was extended but has no live child (#240): each label counts
        // the children inserted with it as their parent, and freeing one
        // frees its parent in turn when that is out of its bucket and
        // childless. Same paths, costs and counts as release_dominated
        // alone; fewer label slots. A solve max_label_bytes cuts may get
        // further with it, so there they differ. Nothing in Stage::Enumerate,
        // and nothing without release_dominated. On by default (#248).
        bool release_parents = true;
        // A bucket's first label block holds 8 labels and each next one
        // twice as many, up to 64 (#235), so a bucket that holds few labels
        // takes a small block; the blocks are carved from slabs of 16 KB,
        // doubling up to 256 KB (BucketLabelPool's growing blocks; at 64 B
        // a label). Same paths, costs and counts;
        // label_pool_bytes() usually falls, but a bucket that ends with 57 to
        // 64 labels takes 120 slots' room, not 64. A solve max_label_bytes
        // cuts stops at another point with it, so there they differ. On by
        // default (#250).
        bool grow_label_blocks = true;
        // Computes the forward and backward SCCs in build(), and the two
        // directions' completion bounds in a bidirectional solve, at once
        // under the executor's parallel_invoke rather than one after the
        // other (#257). Same SCCs, bounds and paths. No effect in mono mode
        // or with SequentialExecutor, and in symmetric mode only on
        // label_path_bounds() (#372). On by default (#367).
        bool concurrent_setup = true;
        // Lays the bucket arcs at the current costs (the reduced costs
        // update_arc_costs() last passed, else the base costs) rather than
        // the base costs, so the first solve after a build() does not rewrite
        // every arc's cost (#258). Same costs and paths. The reduced costs
        // passed must then be alive at build() and reset_elimination() too;
        // off, those read only the base costs. A change made to them in place
        // is seen only through update_arc_costs(): with this on, not even by
        // the first solve after a build(), which no longer refreshes. Off by
        // default: it made no measurable difference (#379).
        bool arc_costs_at_build = false;
        // After each SCC, updates c_best and the vertex minimum from the SCC's
        // own buckets rather than from every bucket of its vertices (#339),
        // which on a fine grid, where nearly every bucket is its own SCC,
        // costs the square of the buckets per vertex. Same bounds, labels,
        // checks and paths. Left unset, on in every mode (#347).
        std::optional<bool> scc_c_best = std::nullopt;
        // Labelling sorts the labels one extension step makes by bucket, and
        // those of one bucket by cost, only where that changes something
        // (#352): not a batch in bucket order or with every label at another
        // vertex, nor a group in cost order. Same labels, counts and paths,
        // but for the order of ties. Stage::Exact only, as the batches are.
        // Left unset, on in every mode (#347).
        std::optional<bool> skip_batch_sorts = std::nullopt;
    };

    // Labels one SCC may hold in Stage::Enumerate, which ignores
    // max_scc_labels: without dominance it needs more.
    static constexpr int kEnumSccLabelCap = 2000000;

    // balance_midpoint (#328): the steps q[0]'s range is cut into, and how
    // many of them each direction labels before the first comparison.
    static constexpr int kMidpointSlabs = 20;
    static constexpr int kMidpointFirstSlabs = 4;

    // The least capacity, in entries, that shrink_label_columns trims (#234).
    // At 8, B-n45-k6-54 (ng 8) keeps 53% of its column bytes and M-n200-k16
    // 29%; at 32 they keep all of them, while larger rows differ little.
    static constexpr std::size_t kShrinkColumnFloor = 8;

    // How far under the least arc consumption acyclic_step() puts the step.
    static constexpr double kAcyclicStepMargin = 1e-9;

    // Dominance's cost slack in unit roundoffs of the victim's cost
    // (cost_slack, #247): 32 ulps. The least of 4, 16 and 64 that kept the
    // rcspp ng8 label counts within 0.1% of the old EPS compare's (16 kept
    // up to 0.14% more, 4 up to 2%, exact compare 14%).
    static constexpr double kCostSlackK = 64.0;

    /// Standalone: builds and owns the CSR adjacency of `pv`'s arcs.
    BucketGraph(const ProblemView& pv, Pack pack, Options opts = {}, Exec executor = {})
        : pv_(pv), pack_(std::move(pack)), opts_(opts), executor_(std::move(executor)) {
        check_options_and_view();
        adj_ = detail::EngineAdjacency(pv_);
        init();
    }

    /// Borrows `adj`, the CSR adjacency of `pv`'s arcs, and builds none: it
    /// must outlive this graph, unchanged. Its arc order within a vertex may
    /// differ from arc-index order. Throws std::invalid_argument when its
    /// vertex or arc count differs from the view's.
    ///
    /// An lvalue `CsrAdjacency` converts; a temporary one does not, so cannot dangle.
    BucketGraph(const ProblemView& pv, AdjacencyView adj, Pack pack, Options opts = {},
                Exec executor = {})
        : pv_(pv), pack_(std::move(pack)), opts_(opts), executor_(std::move(executor)) {
        check_options_and_view();
        adj_ = detail::EngineAdjacency(adj, pv_);
        init();
    }

    /// Whether this graph built its own adjacency rather than borrowing one.
    [[nodiscard]] bool owns_adjacency() const noexcept { return adj_.owns(); }

    /// Whether solves label in both directions and join, as asked for by
    /// Options::bidirectional or symmetric. False too when asked for on a view
    /// where an arc consumes a negative amount of the first main resource:
    /// such a view is labelled forward only, which is exact (#271). As the
    /// last build() found the view, or the constructor before the first (#277).
    [[nodiscard]] bool bidirectional() const noexcept { return opts_.bidirectional; }

    /// Whether eager dominance is on (#226): Options::eager_dominance when
    /// set, else the grid's default (kEagerDominanceOn2d with two main
    /// resources, off with one). Enumerate and Heuristic1 still skip it.
    [[nodiscard]] bool eager_dominance() const noexcept {
        return detail::resolve_eager_dominance(opts_.eager_dominance, n_main_, kEagerDominanceOn2d);
    }

    /// The settings in force of the options whose default goes by the mode
    /// and the number of main resources (#347): as set, else the default for
    /// the mode bidirectional() gives. What a setting has no effect on (see
    /// its comment in Options) it still has none on.
    [[nodiscard]] const detail::ModeOptions& mode_options() const noexcept { return mode_opts_; }

private:
    static void check_max_built_paths(int k) {
        if (k < 0) {
            throw std::invalid_argument("BucketGraph: max_built_paths must be 0 (all) or positive");
        }
    }

    static void check_max_enum_paths(int k) {
        if (k < 0) {
            throw std::invalid_argument(
                "BucketGraph: max_enum_paths must be 0 (no cap) or positive");
        }
    }

    void check_options_and_view() {
        // Symmetric mode is the depot convention: single depot tours from a
        // source that is also the sink (#126).
        if (opts_.symmetric && pv_.source != pv_.sink) {
            throw std::invalid_argument("BucketGraph: symmetric mode needs source == sink");
        }
        // Written to refuse NaN too.
        if (!(opts_.mid_frac == 0.0 || (opts_.mid_frac > 0.0 && opts_.mid_frac < 1.0))) {
            throw std::invalid_argument("BucketGraph: mid_frac must be 0 (moving) or in (0, 1)");
        }
        // Symmetric mode joins fw labels with mirrored fw labels, which covers
        // every tour only with the midpoint in the middle of the range: it
        // takes 0 and 0.5 (the default), both the middle, and refuses others.
        if (opts_.symmetric && opts_.mid_frac != 0.0 && opts_.mid_frac != 0.5) {
            throw std::invalid_argument("BucketGraph: symmetric mode needs mid_frac 0 or 0.5");
        }
        check_max_built_paths(opts_.max_built_paths);
        check_max_enum_paths(opts_.max_enum_paths);
        // Only one asked for: a default gives way (resolve_mode_options).
        const bool cross_asked = opts_.cross_join.value_or(false);
        if (cross_asked && !opts_.symmetric && !opts_.bidirectional) {
            throw std::invalid_argument(
                "BucketGraph: cross_join needs bidirectional or symmetric mode");
        }
        // balance_midpoint does nothing in symmetric mode, so there they go
        // together, as the default has them (excludes_cross_join).
        if (cross_asked && (opts_.join_dominance || (opts_.balance_midpoint && !opts_.symmetric))) {
            throw std::invalid_argument(
                "BucketGraph: cross_join does not go with join_dominance or, in bidirectional "
                "mode, balance_midpoint");
        }
        // Symmetric depot tours come back to the depot, so the depot's arcs
        // lie on cycles, and the arc into it usually consumes nothing.
        if (opts_.acyclic_steps && opts_.symmetric) {
            throw std::invalid_argument("BucketGraph: acyclic_steps is not for symmetric mode");
        }
        if (opts_.acyclic_steps && opts_.bucket_steps[0] > 0.0) {
            throw std::invalid_argument(
                "BucketGraph: acyclic_steps sets bucket_steps[0]: leave it at 0");
        }
        if (opts_.symmetric) {
            opts_.bidirectional = true;
            if constexpr (Pack::size > 0) {
                assert(pack_.symmetric() &&
                       "symmetric mode requires all resources to be symmetric");
            }
        }
        check_view(pv_);
    }

    void init() {
        shared_depot_ = pv_.source == pv_.sink ? pv_.source : -1;
        n_main_ = std::min(pv_.n_main_resources, 2);
        assert(opts_.xi > 0.0 && std::isfinite(opts_.xi) && "xi must be positive and finite");
        xi_ = opts_.xi;
        for (int r = 0; r < 2; ++r) {
            derived_step_[r] = !(opts_.bucket_steps[r] > 0.0);
        }
        if (opts_.acyclic_steps) {
            // Kept as if given: ξ doubling and step halving shrink it like an
            // explicit step, and any smaller step stays acyclic.
            if (const auto step = acyclic_step()) {
                opts_.bucket_steps[0] = *step;
                derived_step_[0] = false;
            }
        }
        derive_bucket_steps();
        read_least_domination_cost();
        bidir_asked_ = opts_.bidirectional;
        set_view_setup(read_view_setup());
    }

    /// What labelling derives from the view's arrays beside the grid. Every
    /// build() reads it anew, since the caller may have changed them in place
    /// (#277), and puts it in force with the grid it belongs to. Whatever
    /// else the engine derives from them goes in here, never in init() alone.
    struct ViewSetup {
        bool bidirectional = false;
        std::array<bool, 2> main_nondisposable = {false, false};
        bool whole_loads = false;
        bool tours_end_at_depot = false;
        std::vector<double> bw_mid_offset;
    };
    static_assert(std::is_nothrow_move_assignable_v<std::vector<double>>);  // build_buckets

    [[nodiscard]] ViewSetup read_view_setup() const {
        ViewSetup s;
        // The midpoint argument (least_consumption_in), the symmetric mirror
        // and the bounds read on each side of the midpoint all need q[0] never
        // to fall along a path, so such a view is labelled forward only (#271).
        // In symmetric mode too: read the mode from opts_.bidirectional, never
        // from opts_.symmetric.
        s.bidirectional = bidir_asked_ && !main_consumption_may_fall();
        for (int r = 0; r < n_main_; ++r) {
            s.main_nondisposable[r] = pv_.resource_nondisposable && pv_.resource_nondisposable[r];
        }
        s.whole_loads = main_loads_whole();
        s.tours_end_at_depot = opts_.symmetric && !has_depot_loop();
        s.bw_mid_offset = s.bidirectional && !opts_.symmetric
                              ? least_consumption_in()
                              : std::vector<double>(pv_.n_vertices, 0.0);
        return s;
    }

    /// Whether the graph has a loop at the depot that source and sink share.
    [[nodiscard]] bool has_depot_loop() const {
        for (int a = 0; a < pv_.n_arcs; ++a) {
            if (pv_.arc_from[a] == shared_depot_ && pv_.arc_to[a] == shared_depot_) {
                return true;
            }
        }
        return false;
    }

    /// Whether every main resource consumption and window is a whole number, so
    /// that a path's loads are sums without rounding: under 2^52 in magnitude,
    /// and so is a load, as its window bounds it. Bucket steps are not asked
    /// for: a label that took a jump may still have a fractional load.
    [[nodiscard]] bool main_loads_whole() const {
        const auto whole = [](double x) { return std::abs(x) < 0x1p52 && x == std::floor(x); };
        for (int r = 0; r < n_main_; ++r) {
            if (!std::all_of(pv_.arc_resource[r], pv_.arc_resource[r] + pv_.n_arcs, whole) ||
                !std::all_of(pv_.vertex_lb[r], pv_.vertex_lb[r] + pv_.n_vertices, whole) ||
                !std::all_of(pv_.vertex_ub[r], pv_.vertex_ub[r] + pv_.n_vertices, whole)) {
                return false;
            }
        }
        return true;
    }

    void set_view_setup(ViewSetup&& s) noexcept {
        opts_.bidirectional = s.bidirectional;
        // By the mode in force, which a build() may change (#277).
        mode_opts_ = detail::resolve_mode_options({.cross_join = opts_.cross_join,
                                                   .side_join_bound = opts_.side_join_bound,
                                                   .drop_below_midpoint = opts_.drop_below_midpoint,
                                                   .scc_c_best = opts_.scc_c_best,
                                                   .skip_batch_sorts = opts_.skip_batch_sorts},
                                                  {.bidirectional = opts_.bidirectional,
                                                   .symmetric = opts_.symmetric,
                                                   .n_main = n_main_,
                                                   .excludes_cross_join = excludes_cross_join()});
        main_nondisposable_ = s.main_nondisposable;
        whole_loads_ = s.whole_loads;
        tours_end_at_depot_ = s.tours_end_at_depot;
        bw_mid_offset_ = std::move(s.bw_mid_offset);
    }

    /// Whether an option is on that an unset cross_join gives way to (#347):
    /// one it refuses or leaves without effect, where that option acts at all
    /// in this mode. It goes by the options, not by the stage.
    [[nodiscard]] bool excludes_cross_join() const noexcept {
        return opts_.join_dominance || opts_.join_skip_extended ||
               (!opts_.symmetric &&
                (opts_.balance_midpoint || (opts_.arrival_prune && !labels_in_parallel())));
    }

    /// Whether a bidirectional solve labels its two directions at once: with a
    /// parallel executor and parallel_bidir, and not in symmetric mode, which
    /// labels forward only.
    [[nodiscard]] bool labels_in_parallel() const noexcept {
        return !std::is_same_v<Exec, SequentialExecutor> && opts_.parallel_bidir &&
               !opts_.symmetric;
    }

    /// Outside symmetric mode, an arc out of the sink or into the source,
    /// which no label takes (#124, #125).
    [[nodiscard]] bool never_labelled(int a) const {
        return !opts_.symmetric && (pv_.arc_from[a] == pv_.sink || pv_.arc_to[a] == pv_.source);
    }

    /// Whether an arc a label can take consumes a negative (or NaN) amount of
    /// the first main resource.
    [[nodiscard]] bool main_consumption_may_fall() const {
        for (int a = 0; a < pv_.n_arcs; ++a) {
            if (!never_labelled(a) && !(pv_.arc_resource[0][a] >= 0.0)) {
                return true;
            }
        }
        return false;
    }

    /// bw_mid_offset_ in asymmetric bidir (0 everywhere otherwise): per
    /// vertex v, the least q[0] consumption of an arc into v, 0 without one.
    ///
    /// The symmetric stopping rule at the bidir midpoint (#220; the only one
    /// since #224). A fw label's q[0] at v includes the arc into v, a bw
    /// label's does not, so with one midpoint test bw would extend suffixes
    /// one arc longer than fw extends prefixes. A bw label at v instead
    /// counts as past the midpoint when q[0] minus bw_mid_offset_[v] is below
    /// it.
    ///
    /// Exact, since no arc labelled here consumes a negative q[0]:
    /// read_view_setup() turns bidir off for a view with one (#271), where the
    /// chain below breaks and the join missed paths. It breaks as well on
    /// offsets above the consumptions in force, so each build() takes them
    /// anew (#277). A path's fw labels f and bw labels b satisfy
    /// f_k <= b_k, and f_k >= f_{k-1} + d(k-1,k) >= f_{k-1} + off_k. The join
    /// takes the path at the arc (i, i+1) out of its first fw label past the
    /// midpoint, f_i > mid, and needs the bw label at i+1, made when each
    /// bw label at k > i+1 was extended: b_k - off_k >= f_k - off_k >=
    /// f_{k-1} >= f_i > mid. Likewise a bw label with q[0] >= mid has a
    /// parent at u with q[0] - off_u >= mid, which was extended, so the bw
    /// labels and bw_c_best at or above the midpoint stay complete.
    [[nodiscard]] std::vector<double> least_consumption_in() const {
        std::vector<double> least(pv_.n_vertices, INF);
        for (int a = 0; a < pv_.n_arcs; ++a) {
            if (never_labelled(a)) {
                continue;
            }
            const int v = pv_.arc_to[a];
            least[v] = std::min(least[v], pv_.arc_resource[0][a]);
        }
        std::ranges::replace(least, INF, 0.0);
        return least;
    }

    /// Where labelling dir stops extending now. While labelling, read this,
    /// never midpoint_: a balanced solve moves it from step to step (#328).
    [[nodiscard]] double label_limit(Direction dir) const {
        return label_limit_[dir == Direction::Backward ? 1 : 0];
    }

    /// Whether labeling leaves `label` unextended at the bidir midpoint. A
    /// label up to EPS past it is still extended (#348): a load may pass its
    /// window by EPS (over_window), so a bucket whose ub is the midpoint holds
    /// labels just past it, and elimination and fixing read such a bucket's
    /// c_best as complete. A path's fw and bw loads also round apart, so one
    /// at the midpoint may be past it in both directions, unjoined.
    [[nodiscard]] bool past_mid(const Label<Pack>* label, Direction dir, double mid) const {
        return dir == Direction::Forward
                   ? over_window(label->q[0], mid)
                   : under_window(label->q[0] - bw_mid_offset_[label->vertex], mid);
    }

    /// Whether arc a takes a forward label past the midpoint, in a solve that
    /// joins across it (crossing_). Labelling makes no label for such an arc and the
    /// join takes the label across it, so both must ask here: an answer they
    /// disagree on loses a path or joins it twice. So it reads the plain
    /// landing value, whatever a jump arc would raise it to.
    [[nodiscard]] bool crosses(const Label<Pack>* label, int a) const {
        const int j = pv_.arc_to[a];
        return std::max(label->q[0] + pv_.arc_resource[0][a], pv_.vertex_lb[0][j]) >
               cross_limit_[j];
    }

    /// Sets cross_limit_ for a midpoint of mid. The join needs the crossing
    /// arc's other half at its head j, for a landing value `land`: a backward
    /// label with q[0] of at least `land`, or in symmetric mode a forward one
    /// with a raw q[0] of at most lb + ub - land, both give or take EPS.
    ///
    /// - Past mid + join_pad, that is on the partner's side of the midpoint,
    ///   so labelling made it. Past mid alone it need not have: with loads
    ///   inexact in binary both halves of a path may land a rounding error
    ///   past the middle, and each would wait for the other. A label landing
    ///   within the pad is made and extended up to EPS past mid (past_mid),
    ///   and beyond that joined one arc on.
    /// - In symmetric mode that needs lb + ub <= 2 mid at j, which windows
    ///   alike at every vertex meet. Where it fails, no arc into j crosses.
    ///   Backward labels at or above any midpoint are complete whatever the
    ///   windows (least_consumption_in).
    /// - Nor does an arc into the sink: its label is the finished path.
    void set_cross_limits(double mid) {
        cross_limit_.assign(pv_.n_vertices, INF);
        for (int j = 0; j < pv_.n_vertices; ++j) {
            if (j != pv_.sink &&
                (!opts_.symmetric || pv_.vertex_lb[0][j] + pv_.vertex_ub[0][j] <= 2.0 * mid)) {
                cross_limit_[j] = mid + join_pad(j, 0, mid);
            }
        }
    }

    /// A lower bound, for the join, on q[0] of the labels at a's tail that a
    /// solve that joins across the midpoint joins across a when no cap cut it:
    /// those it left unextended, past the midpoint, and those a takes past it.
    /// The latter are all of them where the head's window opens past the limit.
    [[nodiscard]] double least_cross_joined(int a) const {
        const int j = pv_.arc_to[a];
        if (pv_.vertex_lb[0][j] > cross_limit_[j]) {
            return pv_.vertex_lb[0][pv_.arc_from[a]];
        }
        const double at = std::min(labelled_mid_, cross_limit_[j] - pv_.arc_resource[0][a]);
        return at - join_pad(pv_.arc_from[a], 0, at);
    }

public:
    /// Build the bucket graph structure. Throws std::invalid_argument, before
    /// touching the current grid, when a main resource's step is not positive
    /// and finite, its window is not finite, or the grid would exceed INT_MAX
    /// buckets along an axis, at a vertex or in total (#161). That refusal
    /// keeps the grid, and puts the steps and ξ back to those it was built
    /// from (bucket_steps(), xi()), so it still solves and a later rebuild or
    /// refinement starts from them. Any other throw (std::bad_alloc) before
    /// the grid is cleared puts them back too (#192), but keeps no other
    /// promise: the grid then proves nothing, and one left half built is
    /// built again by the next solve() first (#183), as is a first one that
    /// threw anywhere (#190).
    ///
    /// Call it again after changing the view's numbers (#277): the
    /// consumptions (arc_resource), the windows (vertex_lb, vertex_ub),
    /// arc_base_cost and resource_nondisposable, in place or by pointing the
    /// borrowed ProblemView at other arrays (the old ones may then go; a
    /// pack resource that copied a pointer keeps reading the old one, see
    /// docs/cpp.md). It reads them all anew, also
    /// whether a negative consumption keeps the search forward only
    /// (bidirectional()), drops elimination and fixing, and keeps saved warm
    /// labels, which the next solve extends over the new data. Steps and ξ
    /// stay as they are, also those derived at construction (from ξ, or by
    /// acyclic_steps, whose grid may then have cycles): a solve stays exact
    /// but may be slower than a new graph's. A build() that throws has not
    /// taken the change in, so let one return before the next solve, or put
    /// the old numbers back. Anything else needs a new graph: the vertex,
    /// arc and resource counts, the arcs' ends, the source and the sink.
    /// With arc_costs_at_build it also reads the costs last passed to
    /// update_arc_costs().
    void build() {
        ng_reach_.invalidate();  // its limits come from the view's numbers
        build_timings_ = {};
        auto t = Clock_::now();
        // The time since t, added to `phase`; t moves to now.
        const auto lap = [&t](BuildTimings::Duration& phase) {
            const auto now = Clock_::now();
            phase += now - t;
            t = now;
        };
        build_buckets();
        lap(build_timings_.buckets);
        // build_buckets released the old grid's arc tables, and each
        // build_bucket_arcs below sizes its direction's for the new one.
        clear_multi_jump_fronts();  // the new buckets have no jump arcs
        drop_backward_tables();
        build_bucket_arcs(Direction::Forward);
        lap(build_timings_.bucket_arcs);
        const bool lay_backward = opts_.bidirectional && !backward_on_demand();
        if (lay_backward && !opts_.symmetric && concurrent_setup_active()) {
            // Each direction's SCCs read only the bucket arc tables and
            // write only that direction's SCC vectors (#257).
            build_bucket_arcs(Direction::Backward);
            lap(build_timings_.bucket_arcs);
            executor_.parallel_invoke([this] { compute_sccs(Direction::Forward); },
                                      [this] { compute_sccs(Direction::Backward); });
            lap(build_timings_.sccs);
        } else {
            compute_sccs(Direction::Forward);
            lap(build_timings_.sccs);
            if (lay_backward) {
                build_bucket_arcs(Direction::Backward);
                lap(build_timings_.bucket_arcs);
                compute_sccs(Direction::Backward);
                lap(build_timings_.sccs);
            }
        }
        backward_laid_ = lay_backward;
        // build_buckets released all four arc tables and each direction built
        // here laid its bucket arcs, with no jump arcs: with the option on,
        // at the current costs, so nothing is left at stale ones (#258).
        if (opts_.arc_costs_at_build) {
            keep_costs_for_backward();
            arc_costs_dirty_ = false;
        }
        midpoint_initialized_ = false;
        initial_bucket_arc_count_ = laid_bucket_arc_count();
        label_cap_hit_ = false;
        memory_cap_hit_ = false;
        interrupted_ = false;
        paths_cut_ = false;
        grid_whole_ = true;
        arcs_whole_ = true;
    }

    /// Update reduced costs (fast, O(1) — just stores the pointer, which
    /// every solve, elimination and fixing reads, and with arc_costs_at_build
    /// build() and reset_elimination() too: keep the costs alive). Call it
    /// again after changing the costs in place, too. The last solve's bounds
    /// and labels were for the old costs, so this drops them as proof (#160):
    /// exact_complete() and bounds_cover_gap() are false, and elimination and
    /// fixing do nothing, until the next solve(). Arcs already eliminated and
    /// buckets already fixed stay; they were proven at the costs of their own
    /// call (reset_elimination() drops them).
    void update_arc_costs(const double* reduced_costs) {
        reduced_costs_ = reduced_costs;
        arc_costs_dirty_ = true;
        invalidate_proof();
    }

    /// Keep only the bucket arcs a caller allows (#288), such as VRPSolver's
    /// after its own fixing; std::nullopt (the default) keeps them all. A
    /// bucket b keeps arc a in a direction when one of a's intervals there
    /// meets b's range of the first main resource, [lb, ub), closed at a
    /// vertex's last bucket: a bucket met in part keeps it, so the search
    /// stays a relaxation of "every arc taken at a load its list allows" at
    /// any step. The dropped arcs go through the same repair as the engine's
    /// own elimination (jump arcs, or with no_jump_arcs the arcs a later
    /// bucket keeps, #274), so dominance loses no route of that relaxation.
    /// The join and warm labels are not filtered. The backward intervals are
    /// read only in a bidirectional or symmetric build. There elimination away
    /// from the labelled half, and fixing everywhere, then use weaker bounds
    /// (#317).
    ///
    /// In symmetric mode (#317) a label's path stands for its reverse too,
    /// which takes each arc's arcs back (head to tail) at the mirrored load,
    /// lb + ub - q at the vertex. So there an arc keeps the buckets that meet
    /// one of its own intervals or a mirrored one of the other direction's
    /// over an arc back: each table holds every allowed route and its
    /// reverse. The mirrored ends are not widened for rounding.
    ///
    /// The spans are borrowed: keep them alive and unchanged while the filter
    /// is set, through every build() and reset_elimination(). Takes effect at
    /// the next build(), which the next solve() makes first; until then the
    /// last solve proves nothing. Throws std::invalid_argument for intervals
    /// that do not fit the view's arcs (begin not of n_arcs + 1 entries from 0
    /// and never decreasing, lo or hi not of begin[n_arcs] entries, an
    /// interval with lo > hi or a NaN), keeping the filter it had.
    void set_bucket_arc_filter(std::optional<BucketArcFilter> filter) {
        if (filter) {
            check_arc_intervals(filter->forward, "forward");
            check_arc_intervals(filter->backward, "backward");
        }
        bucket_arc_filter_ = filter;
        grid_whole_ = false;
        invalidate_proof();
    }

    [[nodiscard]] const std::optional<BucketArcFilter>& bucket_arc_filter() const {
        return bucket_arc_filter_;
    }

    /// Refresh inlined cost fields on all bucket arcs and jump arcs.
    /// Called automatically at the start of each solve(). Skips if neither
    /// the costs nor the bucket arcs were replaced since the last refresh.
    void refresh_arc_costs() {
        if (!arc_costs_dirty_) {
            return;
        }
        keep_costs_for_backward();
        arc_costs_dirty_ = false;
        const auto refresh = [&](auto& arc) { arc.cost = current_costs()[arc.arc_id]; };
        std::ranges::for_each(fw_bucket_arcs_.all_arcs(), refresh);
        std::ranges::for_each(bw_bucket_arcs_.all_arcs(), refresh);
        std::ranges::for_each(fw_jump_arcs_.slots(), refresh);
        std::ranges::for_each(bw_jump_arcs_.slots(), refresh);
    }

    /// Access a resource in the pack (for runtime reconfiguration). A
    /// reconfigured resource (new cuts or duals, or a view's borrowed data
    /// changed) prices paths anew, but nothing here sees it: call
    /// update_arc_costs() after it, which drops the last solve as proof (#160),
    /// or resources_changed(), which does only that.
    template <typename R>
    R& resource() {
        return std::get<R>(pack_.resources);
    }

    /// A resource was reconfigured through resource() at the same arc costs
    /// (#310): the last solve's bounds and labels no longer price paths as
    /// the next solve will, so this drops them as proof, as update_arc_costs()
    /// does, and keeps the costs. What the engine reads from the pack outside
    /// a label (the self-loop refusals, #246) is read afresh each time the
    /// completion bounds are computed. Fixed buckets and eliminated arcs stay,
    /// which is sound only when the change removes paths and admits none;
    /// otherwise call reset_elimination() as well.
    void resources_changed() { invalidate_proof(); }

    struct Path {
        std::vector<int> vertices;
        std::vector<int> arcs;
        double reduced_cost;
        double original_cost;
    };

    struct WalkCost {
        double reduced_cost;
        double original_cost;
    };

    /// Reduced and original cost of a source-to-sink walk, given as its arc
    /// ids in order: the forward extension of extend_label from the start
    /// label of create_initial_label, without the grid. Main-resource windows,
    /// then each resource's extend_along_arc and extend_to_vertex, under the
    /// current reduced costs and resource states. Nullopt when the walk is
    /// infeasible, does not run from source to sink, leaves the sink or comes
    /// back to the source outside symmetric mode (a path ends at the sink and
    /// leaves the source once, and a depot that is both is only the empty
    /// path), comes back to a symmetric depot before its last
    /// arc (a depot tour is single), or uses an arc id out of
    /// range or with an INF reduced cost. Arc elimination and bucket fixing
    /// are pricing state, not feasibility, and are not consulted.
    [[nodiscard]] std::optional<WalkCost> cost_of(std::span<const int> arcs) const {
        if (arcs.empty() ? pv_.source != pv_.sink : depot_is_empty_path()) {
            return std::nullopt;
        }
        int v = pv_.source;
        std::array<double, 2> q{};
        for (int r = 0; r < n_main_; ++r) {
            q[r] = pv_.vertex_lb[r][v];
        }
        auto states = pack_.init_states(Direction::Forward);
        double cost = 0.0;
        if constexpr (Pack::size > 0) {
            auto [vtx_states, vtx_cost] = pack_.extend_to_vertex(Direction::Forward, states, v);
            if (vtx_cost >= INF) {
                return std::nullopt;
            }
            states = vtx_states;
            cost = vtx_cost;
        }
        double real_cost = 0.0;
        bool left = false;  // the walk has been off the source, as in never_left
        for (int a : arcs) {
            // A path ends where it first reaches the sink (#124) and never
            // comes back to the source (#125), a symmetric depot tour ends
            // where it first comes back (#123).
            if (a < 0 || a >= pv_.n_arcs || pv_.arc_from[a] != v ||
                (v == pv_.sink && (!opts_.symmetric || left)) ||
                (!opts_.symmetric && pv_.arc_to[a] == pv_.source)) {
                return std::nullopt;
            }
            const double arc_cost = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
            if (arc_cost >= INF) {
                return std::nullopt;
            }
            v = pv_.arc_to[a];
            left = left || v != pv_.source;
            for (int r = 0; r < n_main_; ++r) {
                q[r] = std::max(q[r] + pv_.arc_resource[r][a], pv_.vertex_lb[r][v]);
                if (over_window(q[r], pv_.vertex_ub[r][v])) {
                    return std::nullopt;
                }
            }
            // In extend_label's order, so a forward label's cost is matched exactly.
            cost += arc_cost;
            real_cost += pv_.arc_base_cost[a];
            if constexpr (Pack::size > 0) {
                auto [arc_states, along_cost] =
                    pack_.extend_along_arc(Direction::Forward, states, a);
                if (along_cost >= INF) {
                    return std::nullopt;
                }
                auto [vtx_states, vtx_cost] =
                    pack_.extend_to_vertex(Direction::Forward, arc_states, v);
                if (vtx_cost >= INF) {
                    return std::nullopt;
                }
                states = vtx_states;
                cost += along_cost + vtx_cost;
            }
        }
        if (v != pv_.sink) {
            return std::nullopt;
        }
        return WalkCost{.reduced_cost = cost, .original_cost = real_cost};
    }

    /// Solve: returns paths of reduced cost below Options::theta. When a
    /// resource, the executor or an allocation throws, the exception is passed
    /// on and the graph proves nothing until a solve completes (#183):
    /// exact_complete() and bounds_cover_gap() are false, and so is
    /// enumeration_complete() after Stage::Enumerate. It can be solved again.
    /// Without a whole grid (no build() through yet, #190, or one that threw
    /// while replacing the grid, #183) it builds first, and after a throw in
    /// elimination or its reset it first brings back the arcs and buckets (#186).
    std::vector<Path> solve() {
        try {
            make_whole();
            const double mid = midpoint();
            const bool mid_known = midpoint_initialized_;
            auto paths = opts_.bidirectional ? solve_bidirectional() : solve_mono();
            if (interrupted()) {
                forget_stopped_solve();
                // The midpoint may have moved by its label counts.
                midpoint_.store(mid, std::memory_order_relaxed);
                midpoint_initialized_ = mid_known;
            }
            if (enumeration_void()) {
                paths = {};
            }
            return paths;
        } catch (...) {
            abandon_solve();
            throw;
        }
    }

    // Accessors
    int n_buckets() const { return static_cast<int>(buckets_.size()); }
    const Bucket& bucket(int i) const { return buckets_[i]; }
    const std::vector<Bucket>& buckets() const { return buckets_; }
    /// Bucket i's live bucket arcs in `dir`, in adjacency order: empty for a
    /// direction not built (backward outside bidir). Symmetric mode labels
    /// forward only, so there the backward side (arcs, SCCs and completion
    /// bounds) is empty until elimination, fixing, path_bounds() or
    /// label_path_bounds() first needs it after a build or
    /// reset_elimination() (#372); a caller's filter with no_jump_arcs has
    /// the arcs and SCCs laid at once. Made anew for each call: the graph
    /// holds a vertex's arcs once for all its buckets (#368).
    std::vector<BucketArc> bucket_arcs(int i, Direction dir) const {
        std::vector<BucketArc> arcs;
        if (i >= 0 && i < bucket_arc_table(dir).n_buckets()) {
            collect_bucket_arcs(i, dir, arcs);
        }
        return arcs;
    }
    /// Bucket i's jump arcs in `dir`; none while dir's bucket arcs are not
    /// laid. Valid until the next call that lays or eliminates arcs, build
    /// or reset_elimination().
    std::span<const JumpArc> jump_arcs(int i, Direction dir) const {
        const auto& t = jump_arc_table(dir);
        return i >= 0 && i < t.n_buckets() ? t.arcs(i) : std::span<const JumpArc>{};
    }
    /// The last solve's least fw (bw) label cost in bucket i or a bucket
    /// below (above) it at its vertex; INF before a solve. bw_c_best is, in
    /// symmetric mode, the mirror bucket's c_best, and in bidir it counts
    /// only the bw labels left after the post-pass prune, so there it is no
    /// lower bound on paths through the bucket. Was `Bucket::c_best`
    /// (`bw_c_best`) up to #218.
    double c_best(int i) const { return c_best_[i]; }
    double bw_c_best(int i) const { return bw_c_best_[i]; }

    void set_stage(Stage s) { opts_.stage = s; }
    void set_theta(double t) { opts_.theta = t; }
    /// Options::max_built_paths of the next solve(), 0 = all (#327). It only
    /// decides how many of the paths found are built (and, with
    /// prune_to_built_paths, how many the join keeps), so the grid, the labels
    /// and what the last solve proved all stay. A negative value throws
    /// std::invalid_argument and leaves the count as it was.
    void set_max_built_paths(int k) {
        check_max_built_paths(k);
        opts_.max_built_paths = k;
    }
    /// Options::max_paths of the next solve(), 0 = unlimited (#364). Only the
    /// join and the selection of paths read it, and Stage::Enumerate's
    /// labelling, so the grid, the labels and what the last solve proved all stay.
    void set_max_paths(int k) { opts_.max_paths = k; }
    /// Options::max_enum_paths of the next solve() in Stage::Enumerate, 0 = no
    /// cap (#381). No other stage reads it, and the grid and what the last
    /// solve proved stay. A negative value throws std::invalid_argument and
    /// leaves the cap as it was.
    void set_max_enum_paths(int k) {
        check_max_enum_paths(k);
        opts_.max_enum_paths = k;
    }

    /// The stop request solve(), label_bounds() and label_path_bounds() poll
    /// from now on (#325), e.g. for a time limit; none unless set, and none
    /// again after set_interrupt({}). Kept through every solve and build().
    /// Interrupt (executor.h) has the contract: what `context` points to must
    /// live as long as a solve may poll it, and `poll` may be called from
    /// several of the executor's threads at once.
    ///
    /// The first true stops the whole solve, on every thread. It then returns
    /// paths it has, each as valid as any, but a better one may be missing
    /// and an empty result proves nothing: interrupted() is true, and
    /// exact_complete(), bounds_cover_gap() and, after Stage::Enumerate,
    /// enumeration_complete() are false. The next solve is as if this one had
    /// not run: its bounds, its labels (save_warm_labels() finds none) and
    /// its move of the midpoint are dropped, while what the caller did
    /// before, elimination and fixing among it, stays. An exception from
    /// `poll` leaves solve() as one from a resource does.
    ///
    /// Polled at the start of a solve, and then on each thread once
    /// `poll_every` has passed since its last poll. The solve looks whether it
    /// has before each 32 labels of a bucket, after each warm label, at each
    /// pass of the completion bounds over an SCC, at each arc the join does not
    /// skip at once (with join_dominance, each vertex before it), at each path
    /// it builds after the first 4096, before the joins are merged and before
    /// the candidate paths are sorted, and between these phases. It reads the
    /// clock at some of these looks only, aiming at 5 ms apart. So `poll_every`
    /// is a target and not a guarantee: in solves of minutes with ng sets of
    /// 24, up to 0.36 s was measured between two polls at 0.1 s. Zero polls at
    /// every look, for tests.
    ///
    /// What lies between two looks is not cut, nor is build(), the work before
    /// the first label (refreshing arc costs, ng reachability), the completion
    /// bounds' lap bound of a negative cycle, the compaction after each SCC,
    /// the prune of backward labels before the join, elimination and fixing.
    /// Nor are two steps after the join, once begun: merging the joins of the
    /// threads, and sorting the candidate paths. Both grow with their number,
    /// which max_join_candidates bounds: 34 million took 0.24 s to merge and
    /// 4.3 s to sort on 4 threads (#383). A solve stopped before them passes
    /// once over what it has and merges and sorts only the cheapest, at most
    /// 4096 or max_built_paths (twice that in symmetric mode), a thread's in
    /// the merge and in all in the sort.
    void set_interrupt(Interrupt interrupt,
                       std::chrono::steady_clock::duration poll_every = kPollInterval) {
        interrupt_ = interrupt;
        poll_every_ = poll_every;
    }
    static constexpr std::chrono::steady_clock::duration kPollInterval =
        std::chrono::milliseconds(100);

    /// Whether the interrupt (set_interrupt) stopped the last solve(),
    /// label_bounds() or label_path_bounds(). False after build() until a
    /// solve, and after one that threw.
    [[nodiscard]] bool interrupted() const { return interrupted_.load(std::memory_order_relaxed); }

    /// False when the last solve() ran Stage::Enumerate and threw, was stopped
    /// by its interrupt (interrupted()) or stopped at
    /// one of its caps (max_enum_labels, max_paths, max_enum_paths,
    /// kEnumSccLabelCap); true otherwise, which says something only after Enumerate. That stage has
    /// no dominance: it keeps every label that can still reach a path below
    /// theta, so an uncut one is exhaustive. Its result is every path the
    /// pack's resources admit that costs below theta and uses no arc or
    /// bucket eliminated or fixed before it, each once: on a 2D grid one
    /// path can have two labels (a bucket's jump arcs for one arc, #164), and
    /// every stage's result drops such repeats. When they were eliminated and
    /// fixed at a gap of at least theta under the current arc costs, that
    /// is every such path, up to the dominance drift of the solve that
    /// eliminated or fixed them. Stage::Exact furnishes no such list
    /// (exact_complete()).
    bool enumeration_complete() const { return enum_complete_; }

    /// True when the last solve() stopped labelling an SCC at its label cap
    /// (Options::max_scc_labels; kEnumSccLabelCap in Stage::Enumerate) with
    /// labels there still to extend, in any stage, so its result may miss
    /// paths. A cap reached only by labels inserted into later SCCs cuts
    /// nothing and leaves it false. False after build() until a solve, and
    /// after a solve that threw (exact_complete() is false then); the
    /// enumeration caps (max_enum_labels, max_paths, max_enum_paths) are
    /// enumeration_complete() alone. Options::max_label_bytes cuts a solve
    /// the same way and sets it too (memory_cap_hit()).
    bool label_cap_hit() const { return label_cap_hit_.load(std::memory_order_relaxed); }

    /// True when Options::max_label_bytes cut the last solve (#230): the
    /// label pools reached it with labels still to extend. label_cap_hit()
    /// is then true as well, and every reset of it clears this one too.
    bool memory_cap_hit() const { return memory_cap_hit_.load(std::memory_order_relaxed); }

    /// Bytes of the blocks the label pools hold (BucketLabelPool::bytes()),
    /// from the last solve until the next (#230). Not safe to call while a
    /// solve runs.
    std::size_t label_pool_bytes() const { return pool_.bytes() + bw_pool_.bytes(); }

    /// True when the last solve() ran Stage::Exact or Stage::Enumerate and
    /// hit no label cap. What that proves differs by stage, and in both only
    /// over the arcs and buckets not eliminated or fixed (see
    /// enumeration_complete() for when that is all of them):
    /// - Exact drops dominated labels, so it returns the paths costing below
    ///   theta whose labels survived dominance (the max_paths cheapest of
    ///   them when max_paths is set), not every such path. Its prunes
    ///   against theta (completion, bw partner) drop only labels that
    ///   cannot reach a path below theta. Dominance drops a label only for
    ///   one at most 32 ulps of the dropped label's cost costlier
    ///   (cost_slack, #247), so a dropped path is covered by a kept one
    ///   costlier by at most the sum of those steps along its chain of
    ///   dominances. That chain is not bounded by the path's length (several
    ///   arrivals in one bucket, laps of a cycle), and a cycle gaining under
    ///   that slack a lap can still be cut, but no arc cost elsewhere widens
    ///   it. So a non-empty result holds a path that close to the cheapest,
    ///   and an empty one proves that no path costs below theta less that
    ///   drift. The completion bounds likewise take a cycle gaining under
    ///   the rounding of a lap (#245) for none, so the completion prunes
    ///   (completion_prune, Enumerate, label_path_bounds()), fix_buckets() and
    ///   bound-based eliminate_arcs() can cut paths lapping one.
    /// - Enumerate has no dominance, so its result is every path costing
    ///   below theta (enumeration_complete()), and an empty one proves there
    ///   is none.
    /// False after a heuristic stage, when an SCC's label cap cut the solve
    /// (label_cap_hit()) or enumeration stopped short
    /// (enumeration_complete()), after a solve that threw or was interrupted(), and before the
    /// first solve after build() or update_arc_costs(). Arc elimination and bucket fixing do
    /// nothing unless labelling was exact_complete(); an Enumerate whose result alone was cut to
    /// max_paths made every label and still allows them, though exact_complete() itself is then
    /// false.
    bool exact_complete() const {
        return solved_ && (solved_stage_ == Stage::Exact || solved_stage_ == Stage::Enumerate) &&
               !label_cap_hit_.load(std::memory_order_relaxed) && enum_complete_ && !interrupted();
    }

    /// True when the last solve()'s bounds and labels cover every path
    /// costing below `gap`, so arc elimination (label_based for
    /// eliminate_arcs_label_based) and bucket fixing at `gap` drop nothing
    /// such a path uses. False unless the solve was exact_complete() (so also
    /// after update_arc_costs(), #160, until the next solve), and when
    /// it pruned labels against an Options::theta below `gap` (#116): the
    /// completion prunes (Options::completion_prune, Enumerate) drop labels from
    /// c_best, and the bw post-pass prune drops the partners label-based elimination reads.
    /// Elimination and fixing at such a gap do nothing; run the solve with theta at the gap first
    /// (label_bounds; Solver does).
    bool bounds_cover_gap(double gap, bool label_based = false) const {
        return completion_ready_ &&
               gap <= (label_based ? std::min(bounds_theta_, partners_theta_) : bounds_theta_);
    }

    /// Label in Stage::Exact with theta = gap for elimination and fixing at
    /// that gap, then stop: no concatenation, no paths, and the midpoint is
    /// left where pricing put it. Stage and theta are restored; the solve
    /// statistics and exact_complete() describe this labelling afterwards.
    /// Options::cross_join, which spares labels only the join reads, does
    /// not apply to it.
    void label_bounds(double gap) {
        // Restores even when solve() throws, or every later solve would stop
        // before its paths.
        struct Restore {
            BucketGraph& bg;
            Stage stage;
            double theta;
            ~Restore() {
                bg.bounds_only_ = false;
                bg.opts_.theta = theta;
                bg.opts_.stage = stage;
            }
        } restore{*this, opts_.stage, opts_.theta};
        opts_.stage = Stage::Exact;
        opts_.theta = gap;
        bounds_only_ = true;
        solve();
    }

    /// The bounds elimination and fixing work with, as the last solve() or
    /// labelling left them (#302): nothing is labelled. std::nullopt when
    /// elimination would do nothing at any gap: after a heuristic or capped
    /// solve or one that threw, and after build(), reset_elimination() or
    /// update_arc_costs(), until the next exact solve.
    ///
    /// They are bounds, not least costs: where the solve has no labels (past
    /// the midpoint, or towards the sink outside bidir) they are completion
    /// bounds, which ignore every resource but the main ones and take loads
    /// by bucket. label_path_bounds() gives the least costs. through[a] is
    /// over theta + EPS exactly when eliminate_arcs(theta) leaves arc a no
    /// bucket arc in some direction.
    ///
    /// Throws std::invalid_argument for a pack whose min_domination_cost() is
    /// negative: a label may then be dominated by a costlier one, so the
    /// labels left bound no part of a path.
    ///
    /// Not const: symmetric mode may first have to lay its backward side
    /// (bucket_arcs()). A throw there is passed on and changes nothing.
    [[nodiscard]] std::optional<PathBounds> path_bounds() {
        check_labels_bound_paths();
        if (!completion_ready_) {
            return std::nullopt;
        }
        need_backward_bounds();
        PathBounds out;
        out.n_main = n_main_;
        out.valid_below = bounds_theta_;
        std::vector<PathBounds::Step> prefixes;
        std::vector<PathBounds::Step> suffixes;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            prefixes.clear();
            suffixes.clear();
            const auto [start, end] = vertex_bucket_range(v);
            for (int bi = start; bi < end; ++bi) {
                auto& prefix = prefixes.emplace_back();
                auto& suffix = suffixes.emplace_back();
                prefix.cost = fw_prefix_bound(bi);
                suffix.cost = opts_.bidirectional ? bw_suffix_bound(bi) : fw_completion_[bi];
                for (int r = 0; r < n_main_; ++r) {
                    prefix.load[r] = buckets_[bi].lb[r];
                    suffix.load[r] = bucket_top(bi, r);
                }
            }
            detail::append_steps(prefixes, 1.0, out.prefixes);
            detail::append_steps(suffixes, -1.0, out.suffixes);
        }
        out.through = least_arc_bounds(Direction::Forward);
        if (opts_.bidirectional) {
            // Each direction alone bounds every path, so the larger one does.
            std::ranges::transform(out.through, least_arc_bounds(Direction::Backward),
                                   out.through.begin(),
                                   [](double fw, double bw) { return std::max(fw, bw); });
        }
        return out;
    }

    /// Labels both directions over the whole window, in Stage::Exact with
    /// theta = gap, and returns the least costs themselves (#302): per vertex
    /// steps at the labels' own loads, and per arc the cheapest forward and
    /// backward label that join across it, or `gap` when none does for less.
    /// They hold for paths below `gap` (PathBounds::valid_below); INF prunes
    /// nothing and gives every least cost. std::nullopt when a label cap
    /// (max_scc_labels, max_label_bytes) cut the labelling or the interrupt
    /// stopped it (interrupted()).
    ///
    /// It takes the time and memory of a forward and a backward solve without
    /// a midpoint, and forward only also lays the backward arc tables, which
    /// it drops again. A caller's bucket arc filter is not read for those.
    /// Symmetric mode labels backward too, and ng_reachability is off here.
    ///
    /// Leaves behind what label_bounds(gap) does: no paths, stage, theta and
    /// midpoint as they were, elimination and fixing covered up to `gap`, and
    /// the statistics and exact_complete() of this labelling; stopped, only
    /// what a stopped solve() leaves (set_interrupt). Throws as
    /// path_bounds() does, before labelling, and passes on what a solve()
    /// would, with the same effect.
    [[nodiscard]] std::optional<PathBounds> label_path_bounds(double gap) {
        check_labels_bound_paths();
        struct Restore {
            BucketGraph& bg;
            Stage stage;
            double theta;
            ~Restore() {
                bg.opts_.theta = theta;
                bg.opts_.stage = stage;
                if (!bg.opts_.bidirectional) {
                    bg.drop_backward();
                }
            }
        } restore{*this, opts_.stage, opts_.theta};
        opts_.stage = Stage::Exact;
        opts_.theta = gap;
        try {
            make_whole();
            auto bounds = label_whole_window();
            if (interrupted()) {
                forget_stopped_solve();
                return std::nullopt;
            }
            return bounds;
        } catch (...) {
            abandon_solve();
            throw;
        }
    }

    /// Whether a solve() of the stage in force joins across the midpoint
    /// (Options::cross_join): Stage::Exact or Stage::Enumerate, unless the
    /// view is labelled forward only.
    [[nodiscard]] bool cross_join_active() const noexcept {
        return mode_opts_.cross_join && opts_.bidirectional &&
               (opts_.stage == Stage::Exact || opts_.stage == Stage::Enumerate) && !bounds_only_;
    }

    void reset_midpoint() { midpoint_initialized_ = false; }
    double midpoint() const { return midpoint_.load(std::memory_order_relaxed); }
    /// The midpoint the last bidirectional solve labelled with: midpoint()
    /// as it was then, or the one balance_midpoint chose.
    [[nodiscard]] double labelled_midpoint() const noexcept { return labelled_mid_; }

    /// Phase timing breakdown from the last solve() call.
    const SolveTimings& solve_timings() const { return timings_; }
    /// Phase timing breakdown from the last build(), a solve()'s own included.
    const BuildTimings& build_timings() const { return build_timings_; }

    /// Save best labels for warm starting the next solve.
    /// Keeps the top `fraction` of non-dominated labels by cost, from the
    /// last labelling: after label_bounds(), that one's. A build() since
    /// drops the labels (#236), and then none are saved: save before a
    /// rebuild to warm-start the solve after it. Nor has a labelling the
    /// interrupt stopped any to save.
    void save_warm_labels(double fraction = 0.7) {
        warm_labels_.clear();
        collect_warm_labels(fw_labels_, fraction);
    }

    /// Adaptive bucket step size: halve steps for vertices where the ratio
    /// (resource range / step) exceeds `threshold`. Returns true if any
    /// step was changed (requiring rebuild).
    bool adapt_bucket_steps(double threshold = 20.0) {
        bool changed = false;
        if (per_vertex_steps_) {
            // Per-vertex mode: halve steps for vertices exceeding threshold
            for (int v = 0; v < pv_.n_vertices; ++v) {
                for (int r = 0; r < n_main_; ++r) {
                    double range = pv_.vertex_ub[r][v] - pv_.vertex_lb[r][v];
                    if (range > 0 && range / vertex_bucket_steps_[v][r] > threshold) {
                        vertex_bucket_steps_[v][r] *= 0.5;
                        changed = true;
                    }
                }
            }
        } else {
            // Uniform mode
            for (int r = 0; r < n_main_; ++r) {
                double max_ratio = 0.0;
                for (int v = 0; v < pv_.n_vertices; ++v) {
                    double range = pv_.vertex_ub[r][v] - pv_.vertex_lb[r][v];
                    if (range > 0) {
                        max_ratio = std::max(max_ratio, range / opts_.bucket_steps[r]);
                    }
                }
                if (max_ratio > threshold) {
                    opts_.bucket_steps[r] *= 0.5;
                    derived_step_[r] = false;
                    changed = true;
                }
            }
        }
        return changed;
    }

    /// Get current bucket steps (for inspection).
    const std::array<double, 2>& bucket_steps() const { return opts_.bucket_steps; }

    /// BG2021 §6.3 A+: dominance check counters for ξ-doubling criterion.
    int64_t dominance_checks() const { return dominance_checks_; }
    int64_t non_dominated_labels() const { return non_dominated_labels_; }

    /// Per-direction counter accessors (for profiling fw/bw skew).
    /// Note: in Exact stage these are equivalent to per-direction
    /// non_dominated_labels (incremented at the same insert sites).
    int64_t dominance_checks(Direction d) const { return counters_for(d).dominance_checks; }
    int64_t non_dominated_labels(Direction d) const { return counters_for(d).non_dominated_labels; }

    /// Passes the last solve's labelling made over d's SCCs (#221): one per
    /// SCC, fixed or empty ones too, plus one each time a pass put a label
    /// back into its own SCC.
    int64_t scc_passes(Direction d) const { return counters_for(d).scc_passes; }

    /// Labels of d that the last solve's labelling had marked extended and
    /// dominance took out afterwards (#221): 0 on an acyclic grid
    /// (acyclic_steps). A label a completion prune or Enumerate's prune
    /// skipped is marked extended too, so it counts as well.
    int64_t dominated_after_extension(Direction d) const {
        return counters_for(d).dominated_after_extension;
    }

    /// SCCs of d's bucket graph holding more than one bucket, as last
    /// built: 0 on an acyclic grid (acyclic_steps). A lone bucket with an
    /// edge to itself (a self-loop arc consuming under the step) is not
    /// counted, though its completion bound is relaxed as a cycle (#244).
    /// Backward ones exist only in bidirectional mode, and in symmetric mode
    /// only once laid (bucket_arcs()).
    int n_cyclic_sccs(Direction d) const {
        const auto& sccs = (d == Direction::Forward) ? fw_scc_buckets_ : bw_scc_buckets_;
        return static_cast<int>(
            std::ranges::count_if(sccs, [](const auto& s) { return s.size() > 1; }));
    }

    /// Each bucket's SCC id in d's bucket graph, as last built, and the SCCs
    /// in the order labelling visits them (#257). Backward ones exist only
    /// in bidirectional mode, and in symmetric mode only once laid
    /// (bucket_arcs()).
    [[nodiscard]] std::span<const int> bucket_scc_ids(Direction d) const {
        return (d == Direction::Forward) ? fw_bucket_scc_id_ : bw_bucket_scc_id_;
    }
    [[nodiscard]] std::span<const int> scc_order(Direction d) const {
        return (d == Direction::Forward) ? fw_scc_topo_order_ : bw_scc_topo_order_;
    }

    /// Each bucket's completion bound in d, as the last solve computed it
    /// (#257): a lower bound on the cost from it to the sink (fw) or the
    /// source (bw); empty until a solve computes it. Symmetric mode computes
    /// the backward ones only when something reads them (bucket_arcs()).
    [[nodiscard]] std::span<const double> completion_bounds(Direction d) const {
        return (d == Direction::Forward) ? fw_completion_ : bw_completion_;
    }

    /// Total labels allocated by the pool(s) during the last solve: every
    /// label built, those dropped at once by completion bound included. An
    /// extension early_completion_prune skips (#374) builds none, and is not
    /// counted.
    int64_t labels_created() const {
        return static_cast<int64_t>(pool_.count()) + static_cast<int64_t>(bw_pool_.count());
    }

    /// Label slots the pool(s) carved during the last solve: the sum over
    /// buckets of the most labels each bucket's arena held at once, an upper
    /// bound on the labels held at once (BucketLabelPool::slots()). A slot
    /// given back (a label never inserted, #197, with release_dominated one
    /// dominated before it was extended, #231, and with release_parents one
    /// out of its bucket with no child left, #240) is reused by its bucket's
    /// next label, not carved again.
    int64_t label_slots() const {
        return static_cast<int64_t>(pool_.slots()) + static_cast<int64_t>(bw_pool_.slots());
    }

    /// Heap bytes the buckets' label columns hold now, by capacity, both
    /// directions (#234): what compaction leaves of them after a solve, and
    /// what the next solve starts from. Not the columns' table itself.
    int64_t label_column_bytes() const {
        std::size_t b = 0;
        for (const BucketLabels* bl : {&fw_labels_, &bw_labels_}) {
            for (int s = 0; s < bl->n_columns(); ++s) {
                b += bl->column(s).capacity_bytes();
            }
        }
        return static_cast<int64_t>(b);
    }

    /// Labels the pool(s) were given back during the last solve
    /// (BucketLabelPool::released()): fresh labels never inserted (#197),
    /// and with release_dominated or release_parents those freed after
    /// they left their bucket (#231, #240).
    int64_t labels_released() const {
        return static_cast<int64_t>(pool_.released()) + static_cast<int64_t>(bw_pool_.released());
    }

    /// Number of bucket arcs eliminated since last build: the engine's own,
    /// as build() counts the arcs only after the caller's filter (#288).
    int64_t eliminated_bucket_arcs() const {
        return initial_bucket_arc_count_ - laid_bucket_arc_count();
    }

    /// Bucket arcs left, jump arcs not counted, of both directions in bidir
    /// (the forward ones in mono): those of the last build less
    /// eliminated_bucket_arcs().
    /// While symmetric mode has no backward arcs laid (see bucket_arcs()) it
    /// counts those it would lay, which takes a pass over the grid's arcs.
    int64_t n_bucket_arcs() const { return laid_bucket_arc_count() + unlaid_bucket_arc_count(); }

    /// Jump arcs in place, of the same directions. Only elimination and a
    /// caller's filter make them, elimination anew each time: fix_buckets()
    /// adds none, and Options::no_jump_arcs leaves none. Symmetric mode has
    /// backward ones only once that side is laid (bucket_arcs()).
    int64_t n_jump_arcs() const {
        int64_t count = 0;
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            count += fw_jump_arcs_.size(bi);
            if (opts_.bidirectional) {
                count += bw_jump_arcs_.size(bi);
            }
        }
        return count;
    }

    /// Count of bucket arcs (including jump arcs) of the buckets labels may
    /// still enter, both directions, with those symmetric mode has not laid
    /// as n_bucket_arcs() counts them: no bucket is closed before they are.
    /// The backward jump arcs a caller's filter makes there count once laid:
    /// after a solve, lay_filtered_backward() sees to that.
    int64_t non_fixed_arc_count() const {
        int64_t count = unlaid_bucket_arc_count();
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            if (!closed_to(Direction::Forward).test(bi)) {
                count += static_cast<int64_t>(bucket_arc_count(bi, Direction::Forward)) +
                         fw_jump_arcs_.size(bi);
            }
            if (opts_.bidirectional && !closed_to(Direction::Backward).test(bi)) {
                count += static_cast<int64_t>(bucket_arc_count(bi, Direction::Backward)) +
                         bw_jump_arcs_.size(bi);
            }
        }
        return count;
    }

    /// In symmetric mode with a caller's filter, lays the backward side if it
    /// is still to be laid (bucket_arcs()), so that n_jump_arcs() and
    /// non_fixed_arc_count() are whole. Only after a solve that is
    /// exact_complete(), whose costs it takes; else, and in any other mode or
    /// without a filter, where they are whole already, it does nothing.
    void lay_filtered_backward() {
        if (bucket_arc_filter_ && exact_complete()) {
            lay_backward_if_missing();
        }
    }

    /// Current ξ (BG2021 §6.3): the initial value times 2 per A+ doubling. It
    /// is the nominal bucket count per vertex of derived steps; rounding and
    /// the shrink in double_xi() can make the actual count differ.
    double xi() const { return xi_; }

    /// BG2021 §6.3 A+: multiply ξ by 2. Derived steps are recomputed from ξ;
    /// explicit and per-vertex steps shrink by the same factor, 2^(1/n_main)
    /// per main resource, so one main resource halves and two divide by √2.
    /// Every step strictly shrinks, so the rebuild that follows refines.
    void double_xi() {
        xi_ *= 2.0;
        const double f = xi_step_factor();
        const std::array<double, 2> before = opts_.bucket_steps;
        for (int r = 0; r < n_main_; ++r) {
            if (!derived_step_[r]) {
                opts_.bucket_steps[r] /= f;
            }
        }
        if (per_vertex_steps_) {
            for (auto& vs : vertex_bucket_steps_) {
                for (int r = 0; r < n_main_; ++r) {
                    vs[r] /= f;
                }
            }
        }
        derive_bucket_steps();
        // Rounding to one decimal maps a band of ξ to the same step (0.12 and
        // 0.06 both give 0.1); shrink by the doubling's factor instead.
        for (int r = 0; r < n_main_; ++r) {
            if (derived_step_[r] && opts_.bucket_steps[r] >= before[r]) {
                opts_.bucket_steps[r] = before[r] / f;
            }
        }
    }

    /// Set per-vertex bucket step sizes. Overrides uniform opts_.bucket_steps
    /// during build. Size must equal n_vertices (std::invalid_argument
    /// otherwise, since build() indexes it per vertex); an empty vector goes
    /// back to the uniform steps.
    void set_vertex_bucket_steps(std::vector<std::array<double, 2>> steps) {
        if (!steps.empty() && std::cmp_not_equal(steps.size(), pv_.n_vertices)) {
            throw std::invalid_argument(
                "BucketGraph: set_vertex_bucket_steps needs one step pair per vertex, or none");
        }
        per_vertex_steps_ = !steps.empty();
        if (per_vertex_steps_) {  // else keeps the pairs a refused build restores into
            vertex_bucket_steps_ = std::move(steps);
        }
    }

    /// The step Options::acyclic_steps gives main resource 0 (#221): a hair
    /// under the least consumption d of an arc with neither end at the source
    /// or the sink, or nullopt when there is no such arc (then no bucket
    /// cycle can form, and the ξ rule stays). Throws std::invalid_argument
    /// when such an arc's consumption is not positive.
    ///
    /// Why it is acyclic: a bucket arc from bucket b along (v, w) targets the
    /// bucket of w holding lb(b) + d forward and top(b) − d backward (a window
    /// only moves it further), top(b) ≤ ub(b) being the most a label of b has
    /// (bucket_top). With a step under d, that bucket's lb is above lb(b)
    /// forward and its ub below ub(b) backward; the edges within a vertex go
    /// to its next bucket, the same way. So (lb0, lb1) rises lexicographically
    /// along every forward edge of the SCC graph and (ub0, ub1) falls along
    /// every backward one (lb1 alone may fall where two vertices' grids are
    /// offset). An arc at the source or the sink is on no cycle: outside
    /// symmetric mode, which acyclic_steps refuses, no bucket arc enters the
    /// source or leaves the sink (#124, #125). A step of d itself is not
    /// enough: a vertex's last bucket is closed, so over a window of a
    /// multiple of d an arc of d into its upper bound forward, or out of it
    /// backward, stays in the last layer.
    [[nodiscard]] std::optional<double> acyclic_step() const {
        double d_min = INF;
        bool any = false;
        for (int a = 0; a < pv_.n_arcs; ++a) {
            const int from = pv_.arc_from[a];
            const int to = pv_.arc_to[a];
            if (from == pv_.source || from == pv_.sink || to == pv_.source || to == pv_.sink) {
                continue;
            }
            any = true;
            // Written to take NaN as not positive.
            if (!(pv_.arc_resource[0][a] > 0.0)) {
                throw std::invalid_argument(
                    "BucketGraph: acyclic_steps needs every arc off the source and sink to "
                    "consume main resource 0");
            }
            d_min = std::min(d_min, pv_.arc_resource[0][a]);
        }
        if (!any) {
            return std::nullopt;
        }
        // On integer data the buckets are those of a step of d, plus one: q
        // lands in bucket ⌊(q − l) / d⌋ while q − l + d < 1 / kAcyclicStepMargin.
        // The bucket bounds round in proportion to the windows, so the margin
        // is kept well above that rounding where windows are large against d.
        double bound = d_min;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            for (const double x : {pv_.vertex_lb[0][v], pv_.vertex_ub[0][v]}) {
                if (std::isfinite(x)) {
                    bound = std::max(bound, std::abs(x));
                }
            }
        }
        const double rounding = 64.0 * std::numeric_limits<double>::epsilon() * bound;
        const double step = d_min - std::max(d_min * kAcyclicStepMargin, rounding);
        if (!(step > 0.0) || !std::isfinite(step)) {
            throw std::invalid_argument(
                "BucketGraph: acyclic_steps finds no positive finite step under the least "
                "consumption of main resource 0");
        }
        return step;
    }

    /// Compute per-vertex bucket steps from minimum positive inbound arc resource.
    /// Vertices get finer steps where arcs have small resource consumption,
    /// capped at max_buckets_per_vertex buckets per resource dimension.
    std::vector<std::array<double, 2>> compute_min_inbound_arc_resource(
        int max_buckets_per_vertex = 200) const {
        std::vector<std::array<double, 2>> steps(pv_.n_vertices, {INF, INF});
        for (int a = 0; a < pv_.n_arcs; ++a) {
            int to = pv_.arc_to[a];
            for (int r = 0; r < n_main_; ++r) {
                double d = pv_.arc_resource[r][a];
                if (d > EPS) {
                    steps[to][r] = std::min(steps[to][r], d);
                }
            }
        }
        for (int v = 0; v < pv_.n_vertices; ++v) {
            for (int r = 0; r < n_main_; ++r) {
                double range = pv_.vertex_ub[r][v] - pv_.vertex_lb[r][v];
                if (range < EPS) {
                    steps[v][r] = 1.0;  // single bucket
                    continue;
                }
                double min_step = range / max_buckets_per_vertex;
                steps[v][r] = std::max(steps[v][r], min_step);
                if (steps[v][r] >= INF) {
                    steps[v][r] = range;  // fallback: 1 bucket
                }
            }
        }
        return steps;
    }

    /// Arc elimination: remove bucket arcs incompatible with gap theta.
    /// Uses a bound on the cost to b (fw_prefix_bound / bw_suffix_bound) +
    /// completion (cost-to-go to the terminal).
    /// Then generates jump arcs to maintain reachability.
    /// With Options::no_jump_arcs it keeps an arc while a later bucket of the
    /// vertex does instead (restore_needed_arcs, #274).
    /// Does nothing unless the last solve() covers theta (bounds_cover_gap).
    /// When the executor or an allocation throws, arcs may be gone without
    /// the jump arcs that stand in for them. The exception is passed on, the
    /// last solve proves nothing any more (exact_complete() and
    /// bounds_cover_gap() are false), and the next solve() first drops all
    /// elimination and fixing, as reset_elimination() does (#186).
    void eliminate_arcs(double theta) {
        if (!bounds_cover_gap(theta)) {
            return;
        }
        change_arcs([&] {
            need_backward_bounds();  // before the forward arcs change
            int nb = static_cast<int>(buckets_.size());
            eliminate_and_repair(Direction::Forward, [&] {
                executor_.parallel_for(0, nb, [&](int bi) {
                    erase_bucket_arcs_if(bi, Direction::Forward, [&](const BucketArc& ba) {
                        return arc_bound_exceeds(bi, ba, Direction::Forward, theta);
                    });
                });
            });

            if (opts_.bidirectional) {
                eliminate_and_repair(Direction::Backward, [&] {
                    executor_.parallel_for(0, nb, [&](int bi) {
                        erase_bucket_arcs_if(bi, Direction::Backward, [&](const BucketArc& ba) {
                            return arc_bound_exceeds(bi, ba, Direction::Backward, theta);
                        });
                    });
                });
            }
        });
    }

    /// Label-based arc elimination per Sadykov et al. 2021, Section 4.2.
    /// Requires labels from a prior solve(). Tighter than bound-based
    /// eliminate_arcs because it checks actual θ-compatible (L, L̃) pairs.
    /// Falls back to bound-based for mono-directional (no opposite labels).
    /// Does nothing unless the last solve() covers theta (bounds_cover_gap).
    /// A throw leaves what one in eliminate_arcs does (#186). Its B̄ sets need
    /// arcs × buckets × ⌈n_buckets()/64⌉ words at a vertex; more than size_t
    /// counts throws std::length_error, as more than a vector holds does (#190).
    void eliminate_arcs_label_based(double theta) {
        if (!bounds_cover_gap(theta, true)) {
            return;
        }
        if (!opts_.bidirectional || opts_.symmetric) {
            // Mono or symmetric: no backward labels → fall back to bound-based
            eliminate_arcs(theta);
            return;
        }

        change_arcs([&] {
            // Phase 1: compute jump arcs (needed by BucketArcElimination)
            obtain_jump_arcs(Direction::Forward, current_costs());
            obtain_jump_arcs(Direction::Backward, current_costs());

            // Phase 2: forward elimination, then its jump arcs again
            eliminate_and_repair(Direction::Forward,
                                 [&] { bucket_arc_elimination(theta, Direction::Forward); });

            // Phase 3: backward elimination, likewise
            eliminate_and_repair(Direction::Backward,
                                 [&] { bucket_arc_elimination(theta, Direction::Backward); });
        });
    }

    /// Bucket fixing: mark buckets as fixed using completion bounds.
    ///
    /// Fix bucket b if c_best(b) + completion(b) > theta, meaning no
    /// source-to-sink path through b can have cost within the gap.
    /// Fixes nothing unless the last solve() covers theta (bounds_cover_gap).
    ///
    /// In bidir, c_best covers only paths through b at or below the
    /// midpoint of the last solve, and bw_c_best only those at or above it
    /// (#111), so a bucket is fixed only when both bounds rule it out.
    ///
    /// A fixed bucket still takes labels of a direction until it is closed to
    /// it: forward once every later bucket of its vertex is fixed too,
    /// backward once every earlier one is (close_buckets, #273). Only then is
    /// a later solve at other arc costs sure to find the paths within theta.
    ///
    /// Returns number of newly fixed buckets. When the executor throws, the
    /// buckets fixed before it stay fixed, each proven at theta, and are
    /// counted in n_fixed_buckets(), but close none until the next call; the
    /// exception is passed on (#190). One while symmetric mode lays its
    /// backward side (bucket_arcs()) fixes none.
    int fix_buckets(double theta) {
        if (!bounds_cover_gap(theta)) {
            return 0;
        }
        need_backward_bounds();
        fixing_theta_ = theta;
        const int newly_fixed = mark_fixed_buckets(theta);
        close_buckets();
        return newly_fixed;
    }

    /// Query whether a bucket is fixed: no path within the gap, at the costs
    /// of the solve before fix_buckets(), has its load from the source in it.
    /// A backward label of such a path may still lie there: labelling goes by
    /// is_bucket_closed().
    bool is_bucket_fixed(int bi) const { return fixed_.test(bi); }

    /// Number of fixed buckets.
    int n_fixed_buckets() const { return fixed_.n_fixed(); }

    /// Query whether labelling in direction dir keeps out of a bucket
    /// (fix_buckets). Outside bidir nothing is labelled backward.
    bool is_bucket_closed(int bi, Direction dir) const { return closed_to(dir).test(bi); }

    /// Number of buckets labelling in direction dir keeps out of, at most
    /// n_fixed_buckets().
    int n_closed_buckets(Direction dir) const { return closed_to(dir).n_fixed(); }

    /// Number of bw labels pruned by post-pass exact completion bounds.
    int n_bw_labels_pruned() const { return bw_labels_pruned_; }

    /// Forward labels Options::join_dominance kept out of the last solve's
    /// join (#321); 0 where it has no effect. Its dominance checks are not in
    /// dominance_checks(), which steers the A+ refinement.
    int64_t join_dominated_labels() const { return join_dominated_labels_; }

    /// Candidate paths under theta the last solve gathered to sort and build
    /// from: the joins it kept, which max_paths and prune_to_built_paths cut
    /// down (#332), and the forward labels at the sink. A path may be among
    /// them more than once (symmetric mode, a multi-jump front).
    int64_t path_candidates() const { return path_candidates_; }

    /// True when the last solve() found more joins than
    /// Options::max_join_candidates, kept the cheapest, and returned fewer
    /// paths than max_paths and max_built_paths ask for, or neither is set:
    /// dearer paths below theta may be missing (#383). It stays false where
    /// every join was kept all the same, as in symmetric mode just past a bound
    /// of 65,536 or less, which keeps twice as many. The paths returned are
    /// still the cheapest, so exact_complete() does not go by it. It says
    /// nothing of a solve that was interrupted(). False after build() until a
    /// solve, and after one that threw.
    bool paths_cut() const { return paths_cut_; }

    /// Bring back all eliminated arcs and fixed buckets. Elimination and
    /// fixing do nothing until the next solve(); exact_complete() stays as it
    /// was. When the executor or an allocation throws, the exception is
    /// passed on, exact_complete() is false too, and the next solve() resets
    /// again first (#186). Does nothing on a grid a build() left half done,
    /// which the next solve() builds anew. With arc_costs_at_build it reads
    /// the costs last passed to update_arc_costs().
    void reset_elimination() {
        if (!grid_whole_) {
            return;
        }
        change_arcs([&] {
            fixed_.clear();
            for (auto& closed : closed_) {
                closed.clear();
            }
            fixing_theta_ = INF;
            fw_completion_.clear();
            bw_completion_.clear();
            drop_partner_completion();
            completion_ready_ = false;
            clear_jump_arcs(Direction::Forward);
            clear_jump_arcs(Direction::Backward);
            clear_multi_jump_fronts();
            build_bucket_arcs(Direction::Forward);
            if (backward_on_demand()) {
                drop_backward_tables();
                initial_bucket_arc_count_ = laid_bucket_arc_count();
            } else if (opts_.bidirectional) {
                build_bucket_arcs(Direction::Backward);
            }
        });
    }

private:
    /// fix_buckets' pass: fix each bucket its bounds rule out at theta.
    /// Returns how many it fixed; a throw leaves those counted.
    int mark_fixed_buckets(double theta) {
        int nb = static_cast<int>(buckets_.size());

        // Use parallel path for large bucket counts to amortize overhead.
        if (nb > 1024) {
            std::atomic<int> newly_fixed{0};
            const auto fix = [&](int bi) {
                if (fixed_.atomic_test(bi)) {
                    return;
                }

                if (bucket_bound_exceeds(bi, theta)) {
                    if (fixed_.atomic_set(bi)) {
                        newly_fixed.fetch_add(1, std::memory_order_relaxed);
                    }
                }
            };
            try {
                executor_.parallel_for(0, nb, fix);
            } catch (...) {
                // The tasks are through (the executor's contract), and the bits
                // they set must not go uncounted (#190).
                fixed_.add_fixed(newly_fixed.load(std::memory_order_relaxed));
                throw;
            }

            int count = newly_fixed.load(std::memory_order_relaxed);
            fixed_.add_fixed(count);
            return count;
        }

        int newly_fixed = 0;

        for (int bi = 0; bi < nb; ++bi) {
            if (fixed_.test(bi)) {
                continue;
            }

            if (bucket_bound_exceeds(bi, theta)) {
                fixed_.set(bi);
                ++newly_fixed;
            }
        }

        return newly_fixed;
    }

    /// True when no path of cost within theta passes bucket bi: in bidir only
    /// if every kind of path through it (fw, bw, joined) is ruled out.
    bool bucket_bound_exceeds(int bi, double theta) const {
        if (!opts_.bidirectional) {
            return bound_exceeds(c_best_[bi], fw_completion_[bi], theta);
        }
        // A symmetric solve makes no label more than an arc past the midpoint,
        // or none at all past it with cross_join, and the mirror bucket's
        // c_best misses the partner when the load lies on a bucket edge. So
        // there the prefix is bounded past the midpoint as elimination bounds
        // it, and the first test alone covers every path through the bucket
        // (#355, #358).
        double prefix = c_best_bound_[bi];
        if (opts_.symmetric) {
            prefix = std::min(prefix, fw_prefix_bound(bi));
        }
        return bound_exceeds(prefix, suffix_completion(bi), theta) &&
               bound_exceeds(bw_c_best_bound_[bi], prefix_completion(bi), theta) &&
               bound_exceeds(prefix, bw_c_best_bound_[bi], theta);
    }

    /// The buckets labelling in direction dir keeps out of.
    const BucketFixBitmap& closed_to(Direction dir) const {
        return closed_[dir == Direction::Forward ? 0 : 1];
    }

    /// Close to each direction the fixed buckets whose dominators it cannot
    /// miss (#273). A bucket b is fixed on bounds at the costs of the solve,
    /// but stays so at later costs. There a label in b may dominate one of a
    /// path within the gap, whose own bucket, component-wise later (forward)
    /// or earlier (backward), is not fixed: dropping the label in b would
    /// lose that path. So b is closed to forward labels only when every
    /// component-wise later bucket of its vertex is fixed too, and to
    /// backward labels only when every earlier one is.
    ///
    /// Computed anew from fixed_, the buckets fixed at every gap so far.
    /// Allocates nothing.
    void close_buckets() {
        for (const Direction dir : {Direction::Forward, Direction::Backward}) {
            auto& closed = closed_[dir == Direction::Forward ? 0 : 1];
            closed.clear();
            for (int v = 0; v < pv_.n_vertices; ++v) {
                for_each_bucket_from_far_end(v, dir, [&](int bi, std::array<int, 2> beyond) {
                    const bool rest_closed = std::ranges::all_of(
                        beyond, [&](int next) { return next < 0 || closed.test(next); });
                    if (rest_closed && fixed_.test(bi)) {
                        closed.set(bi);
                    }
                });
            }
        }
    }

    /// Calls f(bi, beyond) for each bucket of v, every bucket a label of
    /// direction dir that one in bi dominates may lie in before bi itself:
    /// the component-wise later ones forward, the earlier ones backward.
    /// beyond holds the next such bucket along each main resource, -1 past
    /// the grid's end.
    template <typename F>
    void for_each_bucket_from_far_end(int v, Direction dir, F f) const {
        const auto [vstart, vend] = vertex_bucket_range(v);
        const std::array<int, 2> nb = vertex_n_buckets_[v];
        const bool fw = dir == Direction::Forward;
        const int step = fw ? 1 : -1;
        const std::array<int, 2> last = {fw ? nb[0] - 1 : 0, fw ? nb[1] - 1 : 0};
        for (int i = 0; i < vend - vstart; ++i) {
            const int bi = fw ? vend - 1 - i : vstart + i;
            const int k0 = (bi - vstart) / nb[1];
            const int k1 = (bi - vstart) % nb[1];
            f(bi, std::array<int, 2>{k0 == last[0] ? -1 : bi + (step * nb[1]),
                                     k1 == last[1] ? -1 : bi + step});
        }
    }

    /// Runs `change`, which changes the bucket or jump arcs or the fixed
    /// buckets. They are consistent only once it is through, so one that
    /// throws takes the proof with it and has the next solve reset them (#186).
    /// Whatever adds or drops bucket or jump arcs after build() runs in here.
    template <typename F>
    void change_arcs(F change) {
        arcs_whole_ = false;
        try {
            change();
        } catch (...) {
            invalidate_proof();
            throw;
        }
        arcs_whole_ = true;
    }

    /// Before labelling: builds a grid that is not whole (#183, #190), or
    /// brings back the arcs a throw left half changed (#186).
    void make_whole() {
        if (!grid_whole_) {
            build();
        } else if (!arcs_whole_) {
            reset_elimination();
        }
    }

    /// The last solve's c_best, completions and labels no longer price paths
    /// as the next solve will: they prove nothing for elimination or fixing.
    void invalidate_proof() {
        completion_ready_ = false;
        solved_ = false;
    }

    /// A solve() threw (#183). Whatever it left half done proves nothing, and
    /// nor does an earlier solve's state it had not reset yet. The labels are
    /// dropped because the pools they point into may be freed already
    /// (save_warm_labels would read them). State a solve sets up is reset
    /// here or at the next solve's start.
    void abandon_solve() noexcept {
        invalidate_proof();
        label_cap_hit_ = false;
        memory_cap_hit_ = false;
        interrupted_ = false;
        paths_cut_ = false;
        if (opts_.stage == Stage::Enumerate) {
            enum_complete_ = false;
        }
        parallel_ = false;
        fw_labels_.clear();
        bw_labels_.clear();
    }

    /// The interrupt stopped a solve or labelling (#325), which must leave
    /// nothing of its own for the next one: no bounds or proof, and no labels
    /// (save_warm_labels would keep them).
    void forget_stopped_solve() noexcept {
        invalidate_proof();
        if (opts_.stage == Stage::Enumerate) {
            enum_complete_ = false;
        }
        fw_labels_.clear();
        bw_labels_.clear();
    }

    using PollClock = std::chrono::steady_clock;

    /// When one thread last read the clock and polled the interrupt, and at
    /// how many looks (stop_asked) it reads the clock again. Each thread has
    /// its own, and so has each phase (new_pace).
    struct alignas(64) PollPace {
        PollClock::time_point read;    // the last clock read
        PollClock::time_point polled;  // the last poll
        int stride = 1;                // looks from one clock read to the next
        int left = 1;                  // looks to the next one
        int max_stride = kMaxStride;
        // The work at which the clock is read whatever `left` says: the
        // direction's dominance checks in labelling (passes_must_end) and in
        // the dominance before the join, the edges relaxed in the completion
        // bounds.
        int64_t work_due = kWorkPerRead;
    };
    static constexpr int64_t kWorkPerRead = int64_t{1} << 19;
    /// For short solves of cheap looks: a clock read may take over a
    /// microsecond, and 256 looks were over in 0.12 ms there (#325).
    static constexpr int kMaxStride = 1024;
    /// Where one look is a whole arc or vertex of the join, which may take
    /// milliseconds after many that took none.
    static constexpr int kMaxJoinStride = 256;

    /// A pace for a phase whose looks are other work than those before it. It
    /// learns its stride anew: one grown over the last labels of a solve would
    /// let a join of fewer arcs read no clock at all.
    [[nodiscard]] PollPace new_pace(Direction dir, int max_stride = kMaxStride) const {
        const PollPace& last = pace_[dir == Direction::Backward ? 1 : 0];
        return {.read = last.read, .polled = last.polled, .max_stride = max_stride};
    }

    /// A solve's first look, which polls whenever the last solve did: the
    /// deadline may have passed since. The threads' paces start from it.
    [[nodiscard]] bool stop_asked_at_start() {
        if (interrupt_.poll == nullptr) {
            return false;
        }
        const auto now = PollClock::now();
        pace_.fill({.read = now, .polled = now});
        return poll_interrupt();
    }

    /// Whether this solve is to stop. Without an interrupt it is one branch,
    /// and with one a call. It belongs in outer loops only (#325).
    [[nodiscard]] bool stop_asked(PollPace& pace) const {
        return interrupt_.poll != nullptr && look(pace);
    }

    /// stop_asked() between two phases, which reads the clock whatever the
    /// looks before it were.
    [[nodiscard]] bool stop_asked_between() {
        pace_[0].left = 1;
        return stop_asked(pace_[0]);
    }

    /// stop_asked() with an interrupt set. It reads the clock once in
    /// `stride` looks and polls when poll_every_ has passed. What lies between
    /// two looks takes from nanoseconds (labels already extended) to
    /// milliseconds (labels extended into crowded buckets), so no fixed stride
    /// is both cheap and prompt: it follows the time the last ones took,
    /// towards kReadEvery between two reads.
    [[gnu::noinline]] bool look(PollPace& pace) const {
        constexpr PollClock::duration kReadEvery = std::chrono::milliseconds(5);
        constexpr PollClock::duration kTick{1};
        if (interrupted()) {
            return true;  // whatever a later poll would say, on every thread
        }
        if (poll_every_ > PollClock::duration::zero()) {
            if (--pace.left > 0) {
                return false;
            }
            const auto now = PollClock::now();
            const auto took = now - pace.read;
            if (took > kReadEvery) {
                pace.stride = std::max(1, static_cast<int>(pace.stride * kReadEvery / took));
            } else if (4 * took < kReadEvery) {
                const auto grow = std::min<PollClock::rep>(16, kReadEvery / std::max(took, kTick));
                pace.stride = std::min(pace.max_stride, pace.stride * static_cast<int>(grow));
            }
            pace.left = pace.stride;
            pace.read = now;
            if (now - pace.polled < poll_every_) {
                return false;
            }
            pace.polled = now;
        }
        return poll_interrupt();
    }

    /// Asks the interrupt, and keeps its first true for the rest of the solve.
    [[nodiscard]] bool poll_interrupt() const {
        if (!interrupt_.requested()) {
            return false;
        }
        interrupted_.store(true, std::memory_order_relaxed);
        return true;
    }

    PollPace& pace_for(Direction dir) { return pace_[dir == Direction::Backward ? 1 : 0]; }

    /// The labels of a bucket process_scc walks between two checks of
    /// passes_must_end(). It bounds how late a stop comes and how far one
    /// crowded bucket runs past a cap.
    static constexpr int kLabelChunk = 32;

    /// How many labels one SCC may insert. Enumeration needs more, since
    /// dominance is disabled.
    [[nodiscard]] int scc_label_cap() const {
        return opts_.stage == Stage::Enumerate ? kEnumSccLabelCap : opts_.max_scc_labels;
    }

    /// Whether dir's passes over an SCC that has inserted label_count labels
    /// are to end: at a label cap, or as the interrupt asks. Once true it
    /// stays so for the SCC. The enumeration caps mark enumeration incomplete
    /// here; the SCC's own cap and the memory cap mark the solve cut (and
    /// enumeration incomplete) after the passes, only when they left labels
    /// unextended. In parallel mode per-direction counters avoid data races,
    /// and label_cap_hit_ and enum_complete_ are atomic to allow safe
    /// concurrent writes.
    ///
    /// Out of line and asked once a kLabelChunk, never per label: code in the
    /// label loop slowed every solve by 1-2%, with no interrupt set, through
    /// how GCC then compiled the loop (#325).
    [[gnu::noinline]] bool passes_must_end(Direction dir, int label_count) {
        if ((opts_.max_label_bytes > 0 && over_label_memory(dir)) ||
            label_count >= scc_label_cap()) {
            return true;
        }
        const auto& dc = counters_for(dir);
        if (opts_.stage == Stage::Enumerate) {
            const std::size_t cap = enum_candidate_cap();
            // Under max_enum_paths the direction's work is for nothing once
            // either one was cut, and exactly the cap's paths are no cut.
            const bool too_many =
                cap > 0 ? std::cmp_greater(dc.enum_sink_paths, cap) ||
                              !enum_complete_.load(std::memory_order_relaxed)
                        : opts_.max_paths > 0 &&
                              std::cmp_greater_equal(
                                  dc.enum_sink_labels,
                                  max_path_copies() * static_cast<std::size_t>(opts_.max_paths));
            if (dc.total_enum_labels >= opts_.max_enum_labels || too_many) {
                enum_complete_.store(false, std::memory_order_relaxed);
                return true;
            }
        }
        // A stride grown over cheap looks would be too long for the crowded
        // buckets that may follow, where dominance takes the time.
        PollPace& pace = pace_for(dir);
        if (dc.dominance_checks >= pace.work_due) {
            pace.work_due = dc.dominance_checks + kWorkPerRead;
            pace.left = 1;
        }
        return stop_asked(pace);
    }

    // Per-direction counters for parallel mode. Separate structs with
    // cache-line padding to avoid false sharing between fw/bw threads.
    struct alignas(64) DirCounters {
        mutable int64_t dominance_checks = 0;
        int64_t non_dominated_labels = 0;
        int total_enum_labels = 0;
        int enum_sink_labels = 0;
        int enum_sink_paths = 0;  // fw: those collect_sink_candidates will take (#381)
        int label_count = 0;      // labels inserted (for midpoint balancing)
        int64_t scc_passes = 0;   // passes process_scc made over its SCCs (#221)
        // Labels an insertion found dominated after they were marked extended
        // (#221): extended for nothing, or pruned (a prune marks them too).
        int64_t dominated_after_extension = 0;
        // Scratch, not a counter: the entries an insertion takes out of its
        // bucket (place_label), kept here to reuse its capacity per direction,
        // and their places in the bucket's scan index.
        std::vector<uint32_t> drops;
        std::vector<uint32_t> index_drops;
        // Scratch too, for skip_batch_sorts (#352): by vertex, the last batch
        // that had a label there, and the number of batches looked at. The
        // number never goes back, so the marks need no clearing.
        std::vector<uint64_t> batch_at_vertex;
        uint64_t batch_id = 0;
        void reset() {
            dominance_checks = 0;
            non_dominated_labels = 0;
            total_enum_labels = 0;
            enum_sink_labels = 0;
            enum_sink_paths = 0;
            label_count = 0;
            scc_passes = 0;
            dominated_after_extension = 0;
        }
    };

    /// Select the label pool for a direction. In parallel mode, backward
    /// labels use a separate pool to avoid contention.
    BucketLabelPool<Pack>& pool_for(Direction dir) {
        if (parallel_ && dir == Direction::Backward) {
            return bw_pool_;
        }
        return pool_;
    }

    /// Give a freshly extended label that was not inserted back to its pool
    /// (BucketLabelPool::release): nothing points to it yet (#197).
    void release_label(Label<Pack>* label, Direction dir) {
        pool_for(dir).release(label->bucket, label);
    }

    /// Before dir's labelling passes: what its pool holds already (seeds,
    /// warm labels, the other direction's labels in sequential bidir) is
    /// not charged to dir's share of Options::max_label_bytes (#230).
    void start_label_memory(Direction dir) {
        dir_pool_base_[dir == Direction::Backward ? 1 : 0] = pool_for(dir).bytes();
    }

    /// Whether dir's passes have made its share of Options::max_label_bytes
    /// in pool blocks (#230): half each when both directions are labelled, so
    /// that a direction run first cannot starve the other, all of it
    /// otherwise. label_path_bounds() labels both in every mode, with
    /// parallel_ set. Only dir's own thread reads its pool and its base.
    bool over_label_memory(Direction dir) {
        const bool halves = parallel_ || (opts_.bidirectional && !opts_.symmetric);
        const std::size_t share = halves ? opts_.max_label_bytes / 2 : opts_.max_label_bytes;
        const std::size_t base = dir_pool_base_[dir == Direction::Backward ? 1 : 0];
        return pool_for(dir).bytes() - base >= share;
    }

    /// With release_dominated (#231), gives `label`, just taken out of its
    /// bucket, back to its pool when nothing can point to it: it was never
    /// extended, so it has no child, and warm injection did not extend it
    /// either (warm_parents_). The caller takes it out of no bucket that
    /// process_scc is walking (live_bi): the label being extended is there,
    /// not yet marked extended. Its pool is the one it came from
    /// (dropped_pool). The caller reads nothing from `label` afterwards: its
    /// slot may go to the bucket's next label.
    ///
    /// With release_parents (#240) it marks `label` dropped instead and
    /// frees it, and then its parents, while each is childless
    /// (free_childless).
    void release_dropped(Label<Pack>* label) {
        if (counting_children()) {
            label->dropped = true;
            free_childless(label);
            return;
        }
        if (!opts_.release_dominated || holding_releases_ || label->extended ||
            is_warm_parent(label)) {
            return;
        }
        dropped_pool(label).release(label->bucket, label);
    }

    /// The pool a label out of its bucket came from: parallel_ no longer
    /// tells once labelling is over (bw_own_pool_).
    BucketLabelPool<Pack>& dropped_pool(const Label<Pack>* label) {
        return (label->dir == Direction::Backward && bw_own_pool_) ? bw_pool_ : pool_;
    }

    /// release_parents (#240) in force: every insertion counts its parent's
    /// children, and a label out of its bucket is freed once childless.
    /// Built on release_dominated; never in Enumerate, which has no
    /// dominance and keeps every label.
    bool counting_children() const {
        return opts_.release_parents && opts_.release_dominated && opts_.stage != Stage::Enumerate;
    }

    /// One more child of L's parent, at L's insertion into a bucket. The
    /// count sticks at Label::kChildrenSaturated, which pins the parent.
    void count_child(const Label<Pack>* L) const {
        if (!counting_children() || L->parent == nullptr) {
            return;
        }
        auto& c = L->parent->children;
        if (c != Label<Pack>::kChildrenSaturated) {
            ++c;
        }
    }

    /// Whether a dropped, childless label must stay: during warm injection
    /// (holding_releases_), a warm parent, or a saturated count.
    bool pinned(const Label<Pack>* label) const {
        return holding_releases_ || label->children == Label<Pack>::kChildrenSaturated ||
               is_warm_parent(label);
    }

    /// Frees `label`, out of every bucket vector, when it has no live child
    /// and is not pinned, and then each parent up the chain that is now
    /// dropped and childless too (#232). Iterative; each label is freed at
    /// most once. Only the thread of the label's direction calls it, never
    /// a parallel compaction task (#239): the chain reaches other buckets'
    /// arenas. A parent's count is decremented even when it stays.
    void free_childless(Label<Pack>* label) {
        while (label != nullptr && label->dropped && label->children == 0 && !pinned(label)) {
            Label<Pack>* parent = label->parent;  // read before the slot is reused
            dropped_pool(label).release(label->bucket, label);
            if (parent == nullptr) {
                return;
            }
            if (parent->children != Label<Pack>::kChildrenSaturated) {
                assert(parent->children > 0 && "a freed label's parent counted it");
                --parent->children;
            }
            label = parent;
        }
    }

    /// At a solve's start: no warm parents yet, and bw labels from bw_pool_
    /// exactly when the solve labels in parallel.
    void reset_release_state(bool bw_own_pool) {
        warm_parents_.clear();
        holding_releases_ = false;
        bw_own_pool_ = bw_own_pool;
    }

    bool is_warm_parent(const Label<Pack>* label) const {
        if (warm_parents_.empty()) {
            return false;
        }
        const auto it =
            std::ranges::lower_bound(warm_parents_, label, std::less<const Label<Pack>*>{},
                                     &std::pair<const Label<Pack>*, int>::first);
        return it != warm_parents_.end() && it->first == label;
    }

    /// Whether warm injection extended `label` along arc `a`. Labelling
    /// marks a label extended only when it extends it, so a warm parent a
    /// label cap left unextended would otherwise be joined across `a` too,
    /// and return its warm child's paths twice (#266). Labels are told apart
    /// by address, which is enough because a warm walk has one label: the
    /// injection makes one, and labelling does not extend a warm parent along
    /// its warm arc again (#275). One that is refused, dominated say, is not
    /// inserted, but the injection extends it along its saved arcs all the
    /// same; only its other paths are left to the label that kept it out.
    bool warm_extended(const Label<Pack>* label, int a) const {
        return !warm_parents_.empty() &&
               std::ranges::binary_search(warm_parents_, std::pair{label, a});
    }

    /// Per-direction counter struct for the given direction.
    DirCounters& counters_for(Direction dir) {
        return dir == Direction::Forward ? fw_counters_ : bw_counters_;
    }
    const DirCounters& counters_for(Direction dir) const {
        return dir == Direction::Forward ? fw_counters_ : bw_counters_;
    }

    detail::BucketArcTable& bucket_arc_table(Direction dir) {
        return dir == Direction::Forward ? fw_bucket_arcs_ : bw_bucket_arcs_;
    }
    const detail::BucketArcTable& bucket_arc_table(Direction dir) const {
        return dir == Direction::Forward ? fw_bucket_arcs_ : bw_bucket_arcs_;
    }

    /// Which of its vertex's arcs bucket bi has in dir, bit i for the i-th in
    /// adjacency order. dir's arcs must be laid.
    [[nodiscard]] std::span<const std::uint64_t> live_mask(int bi, Direction dir) const {
        const int v = buckets_[bi].vertex;
        return bucket_arc_table(dir).live(v, bi - vertex_bucket_start_[v]);
    }
    [[nodiscard]] std::span<std::uint64_t> live_mask(int bi, Direction dir) {
        const int v = buckets_[bi].vertex;
        return bucket_arc_table(dir).live(v, bi - vertex_bucket_start_[v]);
    }

    /// How many bucket arcs bi has in dir, 0 where none are laid.
    [[nodiscard]] int bucket_arc_count(int bi, Direction dir) const {
        if (bi >= bucket_arc_table(dir).n_buckets()) {
            return 0;
        }
        int count = 0;
        for (const std::uint64_t word : live_mask(bi, dir)) {
            count += std::popcount(word);
        }
        return count;
    }

    /// The loads bi's arcs start from in dir: its lb forward, backward the
    /// largest a label of it has.
    [[nodiscard]] std::array<double, 2> bucket_corner(int bi, Direction dir) const {
        if (dir == Direction::Forward) {
            return buckets_[bi].lb;
        }
        std::array<double, 2> top{};
        for (int r = 0; r < n_main_; ++r) {
            top[r] = bucket_top(bi, r);
        }
        return top;
    }

    /// BucketArc::to_bucket of an arc of a bucket with this bucket_corner():
    /// the extension of any other label of the bucket lands there or in a
    /// bucket its jumps reach. The bucket must have the arc.
    [[nodiscard]] int arc_target(const std::array<double, 2>& corner, const detail::VertexArc& va,
                                 Direction dir) const {
        std::array<double, 2> q{};
        for (int r = 0; r < n_main_; ++r) {
            const double lb = pv_.vertex_lb[r][va.to_vertex];
            q[r] =
                dir == Direction::Forward
                    ? std::max(corner[r] + va.d[r], lb)
                    : std::max(std::min(corner[r] - va.d[r], pv_.vertex_ub[r][va.to_vertex]), lb);
        }
        return vertex_bucket_index(va.to_vertex, q);
    }

    /// Where the bucket arcs of one bucket lead: the table's targets, or the
    /// corner to compute them from where it holds none.
    struct BucketTargets {
        std::span<const std::uint16_t> offsets;
        std::array<double, 2> corner{};
    };

    [[nodiscard]] BucketTargets bucket_targets(int bi, Direction dir) const {
        const int v = buckets_[bi].vertex;
        BucketTargets t{.offsets = bucket_arc_table(dir).targets(v, bi - vertex_bucket_start_[v])};
        if (t.offsets.empty()) {
            t.corner = bucket_corner(bi, dir);
        }
        return t;
    }

    /// BucketArc::to_bucket of va, the i-th arc of the vertex of the bucket t
    /// is of. The bucket must have been laid with it.
    [[nodiscard]] int target_of(const BucketTargets& t, int i, const detail::VertexArc& va,
                                Direction dir) const {
        return t.offsets.empty() ? arc_target(t.corner, va, dir)
                                 : vertex_bucket_start_[va.to_vertex] + t.offsets[i];
    }

    /// Calls f(ba, va) for each bucket arc of bi in dir, in adjacency order:
    /// the arc with its target bucket, and what the vertex holds of it.
    template <typename F>
    void for_each_live_arc(int bi, Direction dir, F&& f) const {
        const auto arcs = bucket_arc_table(dir).arcs(buckets_[bi].vertex);
        const BucketTargets targets = bucket_targets(bi, dir);
        detail::for_each_bit(live_mask(bi, dir), [&](int i) {
            const detail::VertexArc& va = arcs[i];
            f(BucketArc{.to_bucket = target_of(targets, i, va, dir),
                        .arc_id = va.arc_id,
                        .cost = va.cost},
              va);
        });
    }

    /// Makes `out` bi's bucket arcs in dir, in adjacency order.
    void collect_bucket_arcs(int bi, Direction dir, std::vector<BucketArc>& out) const {
        out.clear();
        for_each_live_arc(
            bi, dir, [&](const BucketArc& ba, const detail::VertexArc&) { out.push_back(ba); });
    }

    /// Drops bi's bucket arcs in dir that match pred, asked in adjacency order.
    template <typename Pred>
    void erase_bucket_arcs_if(int bi, Direction dir, Pred pred) {
        const auto arcs = std::as_const(bucket_arc_table(dir)).arcs(buckets_[bi].vertex);
        const BucketTargets targets = bucket_targets(bi, dir);
        for (int first = 0; std::uint64_t& word : live_mask(bi, dir)) {
            std::uint64_t kept = word;
            for (std::uint64_t rest = word; rest != 0; rest &= rest - 1) {
                const int i = first + std::countr_zero(rest);
                const detail::VertexArc& va = arcs[i];
                if (pred(BucketArc{.to_bucket = target_of(targets, i, va, dir),
                                   .arc_id = va.arc_id,
                                   .cost = va.cost})) {
                    kept &= ~(rest & -rest);
                }
            }
            word = kept;
            first += 64;
        }
    }
    detail::ArcTable<JumpArc>& jump_arc_table(Direction dir) {
        return dir == Direction::Forward ? fw_jump_arcs_ : bw_jump_arcs_;
    }
    const detail::ArcTable<JumpArc>& jump_arc_table(Direction dir) const {
        return dir == Direction::Forward ? fw_jump_arcs_ : bw_jump_arcs_;
    }

    /// No jump arcs in dir, for as many buckets as dir's bucket arcs have.
    void clear_jump_arcs(Direction dir) {
        jump_arc_table(dir).reset(bucket_arc_table(dir).n_buckets());
    }

    /// Bucket arcs in the tables (excluding jump arcs), both directions.
    int64_t laid_bucket_arc_count() const {
        int64_t count = 0;
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            count += bucket_arc_count(bi, Direction::Forward);
            if (opts_.bidirectional) {
                count += bucket_arc_count(bi, Direction::Backward);
            }
        }
        return count;
    }

    /// The bucket arcs lay_backward_if_missing() would lay now, 0 once laid.
    int64_t unlaid_bucket_arc_count() const {
        // Between set_bucket_arc_filter() and the build that reads it, the
        // grid is not whole and its tables are all there is to count.
        if (backward_laid_ || !grid_whole_ || !backward_on_demand()) {
            return 0;
        }
        const FilterIntervals filter = filter_intervals(Direction::Backward);
        int64_t count = 0;
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            for_each_fitting_arc(bi, Direction::Backward, filter, [&](int) { ++count; });
        }
        return count;
    }

    // ── The backward side in symmetric mode (#372) ──
    //
    // Such a solve labels forward only, and its join reads forward labels, so
    // the backward arcs, SCCs and completion bounds serve elimination, fixing
    // and path bounds alone. They are laid when one of those first asks.

    /// Whether build() leaves the backward side to need_backward_bounds() and
    /// label_path_bounds(). Not with a filter and no_jump_arcs, whose repair
    /// puts arcs back that only laying them all tells, for the counts too.
    [[nodiscard]] bool backward_on_demand() const {
        return opts_.bidirectional && opts_.symmetric &&
               !(bucket_arc_filter_ && opts_.no_jump_arcs);
    }

    /// The arc costs in force: the reduced ones, or without them the base ones.
    [[nodiscard]] const double* current_costs() const {
        return reduced_costs_ != nullptr ? reduced_costs_ : pv_.arc_base_cost;
    }

    /// Wherever the forward arcs take the current costs, before
    /// arc_costs_dirty_ is cleared: copies them for the backward side, if it is
    /// still to be laid. The caller may overwrite its array after a solve and
    /// still eliminate or fix before update_arc_costs().
    void keep_costs_for_backward() {
        if (backward_on_demand() && !backward_laid_) {
            backward_costs_.assign(current_costs(), current_costs() + pv_.n_arcs);
        }
    }

    /// Lays the backward arcs and SCCs build() left out, at the costs the
    /// forward ones have (keep_costs_for_backward()): call it once those are
    /// refreshed. A throw leaves none.
    void lay_backward_if_missing() {
        if (backward_laid_ || !opts_.bidirectional) {
            return;
        }
        try {
            lay_bucket_arcs(Direction::Backward, backward_costs_.data());
            compute_sccs(Direction::Backward);
        } catch (...) {
            drop_backward_tables();
            throw;
        }
        backward_laid_ = true;
        for (int bi = 0; bi < n_buckets(); ++bi) {
            initial_bucket_arc_count_ += bucket_arc_count(bi, Direction::Backward);
        }
    }

    /// Before anything reads bw_completion_ after a solve whose proof stands:
    /// in symmetric mode, computes what the solve left out, over the arcs it
    /// ran on, so call it before those change. The solve's refusals
    /// (self_loop_refused_) and costs still hold, or its proof would not. An
    /// interrupt does not stop it: bounds left half done would prove nothing.
    void need_backward_bounds() {
        if (!opts_.bidirectional || !bw_completion_.empty()) {
            return;
        }
        lay_backward_if_missing();
        try {
            completion_bounds_pass(Direction::Backward, false);
        } catch (...) {
            bw_completion_.clear();
            throw;
        }
    }

    /// No backward arcs, SCCs or completion bounds, and their arrays freed or
    /// empty.
    void drop_backward_tables() noexcept {
        backward_laid_ = false;
        bw_completion_.clear();
        bw_bucket_arcs_.release();
        bw_jump_arcs_.release();
        multi_jump_front_[1].store(false, std::memory_order_relaxed);
        bw_scc_buckets_.clear();
        bw_scc_topo_order_.clear();
        bw_bucket_scc_id_.clear();
        bw_scc_vertices_.clear();
    }

    // ── SoA label storage ──

    /// source == sink outside symmetric mode: the only path is the empty one,
    /// with no arcs (#110). A depot tour is modelled by splitting the depot
    /// into a source and a sink copy. Symmetric mode keeps single depot tours (#123).
    bool depot_is_empty_path() const { return pv_.source == pv_.sink && !opts_.symmetric; }

    static constexpr bool has_ng_ = detail::NgResourceIndex<Pack>::has_ng;
    static constexpr bool may_refuse_self_loops_ = detail::PackMayRefuseSelfLoops<Pack>::value;
    static constexpr std::size_t ng_idx_ = detail::NgResourceIndex<Pack>::value;
    /// The ng key the SoA column holds: the ng resource's compressed state.
    using NgKey = detail::NgResourceIndex<Pack>::Key;
    using NgWord = detail::NgKeyTraits<NgKey>::Word;
    static constexpr std::size_t kNgWords = detail::NgKeyTraits<NgKey>::kWords;

    /// Whether the pack's ng resource lists its sets, as ng_reachability needs.
    static constexpr bool lists_ng_members() {
        if constexpr (has_ng_) {
            return detail::ListsNgMembers<
                std::tuple_element_t<ng_idx_, decltype(std::declval<Pack>().resources)>, NgKey>;
        } else {
            return false;
        }
    }

    /// Sets ng_reach_on_ for this solve and, with it on, brings ng_reach_ up
    /// to the view and the ng sets, which may have changed since the last
    /// solve (solve_dynamic_ng grows them without a build()). Before any
    /// label is made: their column keys read both.
    void prepare_ng_reachability() {
        ng_reach_on_ = false;
        if constexpr (lists_ng_members()) {
            if (!opts_.ng_reachability || opts_.stage != Stage::Exact) {
                return;
            }
            ng_reach_.prepare(std::get<ng_idx_>(pack_.resources),
                              {.pv = pv_,
                               .adj = adj_.view(),
                               .n_main = n_main_,
                               .symmetric = opts_.symmetric,
                               .backward = opts_.bidirectional && !opts_.symmetric},
                              [this](int a) { return never_labelled(a); });
            ng_reach_on_ = true;
        }
    }

    /// Whether r is a rank-1 cut resource with a cut.
    template <typename R>
    static bool has_active_cuts(const R& r) {
        if constexpr (detail::IsR1CResource<R>) {
            return r.n_active() > 0;
        } else {
            return false;
        }
    }

    /// Whether a rank-1 cut resource of the pack has a cut.
    [[nodiscard]] bool has_active_cuts() const {
        return std::apply([](const auto&... rs) { return (has_active_cuts(rs) || ...); },
                          pack_.resources);
    }

    /// Sets scan_index_from_ for this labelling. Every labelling calls it
    /// before it empties the buckets (reset_label_storage): the stage and the
    /// cuts may have changed since the last one, and the scan of an index is
    /// right only where dominance compares the ng sets.
    void prepare_scan_index() {
        const bool acts = has_ng_ && opts_.stage == Stage::Exact && !has_active_cuts();
        scan_index_from_ = acts ? opts_.scan_index_from : 0;
    }

    /// Stands in for the ng column in a pack without ng: takes no space.
    struct NoNgColumn {
        void clear() noexcept {}
        void shrink_slack(std::size_t /*floor*/) noexcept {}
        [[nodiscard]] std::size_t capacity_bytes() const noexcept { return 0; }
    };

    /// Labels as SoA: entry i of every column is the same label.
    struct EntryColumns {
        std::vector<Label<Pack>*> labels;
        std::vector<double> costs;
        std::vector<double> q0;
        // Stays empty with one main resource: read and write it only when
        // n_main_ == 2 (#215).
        std::vector<double> q1;
        // Compressed ng states.
        [[no_unique_address]] std::conditional_t<has_ng_, detail::NgColumn<NgKey>, NoNgColumn>
            ng_bits;

        void clear_entries() noexcept {
            labels.clear();
            costs.clear();
            q0.clear();
            q1.clear();
            ng_bits.clear();
        }

        /// Gives back each column's spare room past `floor` entries when it
        /// holds less than half its capacity (shrink_label_columns, #234).
        /// That reallocates its vectors, so no pointer into a column's data
        /// is held across a compaction.
        void shrink_entries(std::size_t floor) {
            detail::shrink_slack(labels, floor);
            detail::shrink_slack(costs, floor);
            detail::shrink_slack(q0, floor);
            detail::shrink_slack(q1, floor);
            ng_bits.shrink_slack(floor);
        }

        [[nodiscard]] std::size_t entry_bytes() const noexcept {
            return detail::capacity_bytes(labels) + detail::capacity_bytes(costs) +
                   detail::capacity_bytes(q0) + detail::capacity_bytes(q1) +
                   ng_bits.capacity_bytes();
        }
    };

    /// Groups of a scan index, by the size of an entry's ng key; the last one
    /// takes every larger size too. Groups of 4 or 8 sizes lose most of the
    /// gain (#369).
    static constexpr std::size_t kSizeGroups = 33;

    static std::size_t size_group(const NgKey& k) {
        int size = 0;
        for (std::size_t w = 0; w < kNgWords; ++w) {
            size += std::popcount(detail::NgKeyTraits<NgKey>::word(k, w));
        }
        return std::min(static_cast<std::size_t>(size), kSizeGroups - 1);
    }

    /// A bucket's entries once more, by the size of their ng key and then by
    /// cost (Options::scan_index_from, #369). Group g is [start[g], start[g + 1]).
    /// Only dominated_in_bucket reads it: every other reader goes by the
    /// bucket's own cost order.
    struct ScanIndex : EntryColumns {
        std::array<uint32_t, kSizeGroups + 1> start{};
    };

    /// One bucket's labels in cost order, and its scan index if it has one.
    struct BucketColumn : EntryColumns {
        std::unique_ptr<ScanIndex> index;
        bool indexed = false;  // index is in step with the entries

        void drop_index() noexcept {
            indexed = false;
            if (index) {
                index->clear_entries();
            }
        }
        void clear() noexcept {
            this->clear_entries();
            drop_index();
        }
        void shrink_slack(std::size_t floor) {
            this->shrink_entries(floor);
            if (index) {
                index->shrink_entries(floor);
            }
        }
        [[nodiscard]] std::size_t capacity_bytes() const noexcept {
            return this->entry_bytes() + (index ? sizeof(ScanIndex) + index->entry_bytes() : 0);
        }
    };

    /// The label columns of every bucket in one direction. A bucket gets its
    /// column on its first insert (`col`); until then it reads as empty
    /// (`at`), and holds only its slot: most buckets of a large grid never
    /// get a label (#230, #236). Columns live in fixed chunks, so a reference
    /// to one stays valid while another bucket gets its first column.
    /// Columns are made only by the thread labelling the direction; the
    /// parallel sites only read, clear or compact existing ones.
    class BucketLabels {
    public:
        /// n buckets, none with a column: drops every column.
        void resize(std::size_t n) {
            slot_.assign(n, kNoColumn);
            chunks_.clear();
            n_columns_ = 0;
        }

        void clear() noexcept {
            slot_.clear();
            chunks_.clear();
            n_columns_ = 0;
        }

        [[nodiscard]] std::size_t size() const { return slot_.size(); }

        /// Bucket bi's column, an empty one if it has none yet. That one is
        /// shared and stays empty: after anything that may insert into bi,
        /// take the reference again.
        [[nodiscard]] const BucketColumn& at(int bi) const {
            const int32_t s = slot_[static_cast<std::size_t>(bi)];
            return s == kNoColumn ? empty_ : column(s);
        }

        /// Bucket bi's column, or nullptr if it has none yet.
        [[nodiscard]] BucketColumn* find(int bi) {
            const int32_t s = slot_[static_cast<std::size_t>(bi)];
            return s == kNoColumn ? nullptr : &column(s);
        }

        /// Bucket bi's column, made on the first call. Throws
        /// std::bad_alloc, with bi still without one, when a chunk cannot
        /// be allocated.
        BucketColumn& col(int bi) {
            int32_t& s = slot_[static_cast<std::size_t>(bi)];
            if (s == kNoColumn) [[unlikely]] {
                if (static_cast<std::size_t>(n_columns_) == chunks_.size() * kChunkColumns) {
                    chunks_.emplace_back(kChunkColumns);  // never resized: stays put
                }
                s = n_columns_++;
            }
            return column(s);
        }

        /// Columns made since the last resize() or clear(), by slot.
        [[nodiscard]] int n_columns() const { return n_columns_; }
        [[nodiscard]] BucketColumn& column(int32_t s) {
            const auto u = static_cast<std::size_t>(s);
            return chunks_[u / kChunkColumns][u % kChunkColumns];
        }
        [[nodiscard]] const BucketColumn& column(int32_t s) const {
            const auto u = static_cast<std::size_t>(s);
            return chunks_[u / kChunkColumns][u % kChunkColumns];
        }

    private:
        static constexpr int32_t kNoColumn = -1;
        static constexpr std::size_t kChunkColumns = 512;

        std::vector<int32_t> slot_;                      // per bucket: its column, or kNoColumn
        std::vector<std::vector<BucketColumn>> chunks_;  // kChunkColumns each
        int32_t n_columns_ = 0;
        BucketColumn empty_;  // what at() gives a bucket without a column
    };

    // ── Bucket construction ──

    /// BG2021 §6.3: with ξ the maximum number of buckets per vertex, one main
    /// resource gets d̃ = (u0 − l0)/ξ and two get W/√ξ and (u0 − l0)/√ξ, i.e.
    /// range_r/ξ^(1/n_main) each, rounded off to one decimal place. The depot's
    /// window [l0, u0] and [0, W] contain every vertex's, so the widest vertex
    /// range stands in for them. Only steps the caller left <= 0 are derived,
    /// from the ProblemView's bounds at construction and at each double_xi().
    void derive_bucket_steps() {
        const double per_dim = (n_main_ == 2) ? std::sqrt(xi_) : xi_;
        for (int r = 0; r < 2; ++r) {
            if (!derived_step_[r]) {
                continue;
            }
            double range = 0.0;
            if (r < n_main_) {
                for (int v = 0; v < pv_.n_vertices; ++v) {
                    range = std::max(range, pv_.vertex_ub[r][v] - pv_.vertex_lb[r][v]);
                }
            }
            const double d = range / per_dim;
            const double rounded = std::round(d * 10.0) / 10.0;
            // The rounding would make a step under 0.05 zero, which the paper's
            // integer data never meets: keep it unrounded. A resource without
            // range (or no main resource r) needs one bucket of any width.
            if (rounded > 0.0) {
                opts_.bucket_steps[r] = rounded;
            } else {
                opts_.bucket_steps[r] = (d > 0.0) ? d : 1.0;
            }
        }
    }

    /// Each step shrinks by this factor when ξ doubles: ξ^(1/n_main).
    double xi_step_factor() const { return (n_main_ == 2) ? std::numbers::sqrt2 : 2.0; }

    /// The step requested for v, which the next build() sizes the grid with.
    /// The built grid reads grid_steps_ instead: a refused build (#161)
    /// leaves the request changed but the grid as it was.
    const std::array<double, 2>& step_for_vertex(int v) const {
        if (per_vertex_steps_) {
            return vertex_bucket_steps_[v];
        }
        return opts_.bucket_steps;
    }

    /// Arcs by vertex in labeling direction `dir`: `f(v)` spans the arcs
    /// leaving v (Forward) or entering it (Backward).
    [[nodiscard]] auto adjacency(Direction dir) const noexcept {
        const AdjacencyView& av = adj_.view();
        const bool fw = dir == Direction::Forward;
        const int* begin = fw ? av.out_begin : av.in_begin;
        const int* arcs = fw ? av.out_arcs : av.in_arcs;
        return [begin, arcs, n = av.n_vertices](int v) {
            assert(v >= 0 && v < n);
            (void)n;
            const auto b = static_cast<std::size_t>(begin[v]);
            const auto e = static_cast<std::size_t>(begin[v + 1]);
            return std::span<const int>(arcs + b, e - b);
        };
    }

    /// The grid reads its main resources from the view unconditionally;
    /// resources past them are the pack's (SideResources), never read here.
    static void check_view(const ProblemView& pv) {
        const int n_main = std::min(pv.n_main_resources, 2);
        if (n_main < 1 || pv.n_resources < n_main) {
            throw std::invalid_argument(
                "BucketGraph: the view needs at least one main resource, and n_resources "
                "covering its main ones");
        }
        if (pv.arc_resource == nullptr || pv.vertex_lb == nullptr || pv.vertex_ub == nullptr) {
            throw std::invalid_argument(
                "BucketGraph: the view's main resources need arc consumptions and vertex windows");
        }
    }

    /// Buckets per vertex and axis, checked to fit `int` per axis, per vertex
    /// and in total before anything is converted or allocated (#161).
    std::vector<std::array<int, 2>> size_grid() const {
        std::vector<std::array<int, 2>> n_buckets(static_cast<std::size_t>(pv_.n_vertices), {1, 1});
        int total = 0;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto& vstep = step_for_vertex(v);
            auto& nb = n_buckets[static_cast<std::size_t>(v)];
            for (int r = 0; r < n_main_; ++r) {
                const double range = pv_.vertex_ub[r][v] - pv_.vertex_lb[r][v];
                const std::optional<int> c = detail::grid_axis_count(range, vstep[r]);
                if (!c) {
                    throw std::invalid_argument(
                        "BucketGraph: vertex " + std::to_string(v) + " main resource " +
                        std::to_string(r) + " needs a positive finite bucket step and a finite " +
                        "window of at most INT_MAX buckets");
                }
                nb[r] = *c;
            }
            const std::optional<int> t = detail::grid_add_vertex(total, nb);
            if (!t) {
                throw std::invalid_argument(
                    "BucketGraph: the bucket grid exceeds INT_MAX buckets "
                    "at vertex " +
                    std::to_string(v));
            }
            total = *t;
        }
        return n_buckets;
    }

    /// The request (steps, ξ and which steps follow ξ) the current grid was
    /// built from, restored when a rebuild throws before it clears the grid,
    /// so the request and the grid agree again (#161, #192).
    struct BuiltRequest {
        std::array<double, 2> bucket_steps;
        std::vector<std::array<double, 2>> vertex_bucket_steps;  // empty: the uniform steps
        double xi;
        std::array<bool, 2> derived_step;
    };
    static_assert(std::is_nothrow_move_assignable_v<BuiltRequest> &&
                  std::is_nothrow_move_constructible_v<BuiltRequest>);  // build_buckets moves it

    /// Puts the request back to the grid's: the kept one, or the one a build
    /// that threw past clearing the grid was building. Allocates nothing, and
    /// copies in place so that nothing can throw: once set, vertex_bucket_steps_
    /// keeps all n_vertices pairs (set_vertex_bucket_steps only clears
    /// per_vertex_steps_ to go back to the uniform steps).
    void restore_built_request() noexcept {
        if (!built_request_) {
            return;  // no grid kept: the first build
        }
        const std::vector<std::array<double, 2>>& vertex_steps =
            built_request_->vertex_bucket_steps;
        assert((vertex_steps.empty() || vertex_bucket_steps_.size() == vertex_steps.size()) &&
               "the grid's pairs must fit the kept ones");
        opts_.bucket_steps = built_request_->bucket_steps;
        per_vertex_steps_ = !vertex_steps.empty();
        std::ranges::copy(vertex_steps, vertex_bucket_steps_.begin());
        xi_ = built_request_->xi;
        derived_step_ = built_request_->derived_step;
    }

    void build_buckets() {
        // Sized, and all the new grid's request copied, before the current
        // grid is cleared: a throw up to there (a grid that cannot be
        // indexed, or std::bad_alloc) keeps the grid, and the request goes
        // back to the one it was built from (#192). Otherwise the next solve
        // runs the kept grid while bucket_steps() reports the new request, and
        // each later rebuild, or ξ doubling or step halving, starts from it.
        std::vector<std::array<int, 2>> n_buckets;
        std::vector<std::array<double, 2>> steps;
        BuiltRequest request{};
        ViewSetup setup;
        try {
            n_buckets = size_grid();
            steps.resize(static_cast<std::size_t>(pv_.n_vertices));
            for (int v = 0; v < pv_.n_vertices; ++v) {
                steps[static_cast<std::size_t>(v)] = step_for_vertex(v);
            }
            request = {opts_.bucket_steps, {}, xi_, derived_step_};
            if (per_vertex_steps_) {
                request.vertex_bucket_steps = vertex_bucket_steps_;
            }
            setup = read_view_setup();
        } catch (const std::invalid_argument&) {
            restore_built_request();
            throw;
        } catch (...) {
            restore_built_request();
            invalidate_proof();
            label_cap_hit_ = false;  // as Solver::rebuild drops it on any throw but a refusal
            memory_cap_hit_ = false;
            interrupted_ = false;
            paths_cut_ = false;
            throw;
        }
        invalidate_proof();      // not a refusal, so a throw from here keeps no claim (#183)
        label_cap_hit_ = false;  // it reported the old grid's last solve (#190)
        memory_cap_hit_ = false;
        interrupted_ = false;
        paths_cut_ = false;

        int n_total = 0;  // size_grid checked it fits
        for (const auto& nb : n_buckets) {
            n_total += nb[0] * nb[1];
        }

        grid_whole_ = false;  // from here a throw leaves no whole grid (#183)
        // Moves, which cannot throw: from here the request is the one the
        // grid is being built from, which the next solve builds again after a
        // throw, and which a rebuild that throws before clearing it restores.
        vertex_n_buckets_ = std::move(n_buckets);
        grid_steps_ = std::move(steps);
        built_request_ = std::move(request);
        set_view_setup(std::move(setup));
        buckets_.clear();
        // The old grid's arcs go with its buckets, so no table describes it
        // if what follows throws, and its memory is free for the new one.
        fw_bucket_arcs_.release();
        bw_bucket_arcs_.release();
        fw_jump_arcs_.release();
        bw_jump_arcs_.release();
        // Sized for the whole grid before any bucket is added, so the buckets
        // a throw leaves are in it, and is_bucket_fixed() and
        // non_fixed_arc_count() read within it (#190). It throws only before
        // the first bucket, so over no buckets, where nothing reads it;
        // cleared first, which allocates nothing, so it then counts none fixed.
        // The closed sets, read on the same terms, likewise.
        fixed_.clear();
        for (auto& closed : closed_) {
            closed.clear();
        }
        fixed_.resize(n_total);
        for (auto& closed : closed_) {
            closed.resize(n_total);
        }
        // c_best likewise, which fixing and elimination read by bucket.
        c_best_.assign(n_total, INF);
        bw_c_best_.assign(n_total, INF);
        vertex_bucket_start_.assign(pv_.n_vertices, -1);

        // Exact: growing by push_back left up to as much again unused (#236).
        buckets_.shrink_to_fit();
        buckets_.reserve(static_cast<std::size_t>(n_total));
        int total = 0;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            vertex_bucket_start_[v] = total;

            const std::array<double, 2>& vstep = grid_steps_[v];
            const std::array<int, 2> nb = vertex_n_buckets_[v];

            for (int k1 = 0; k1 < nb[0]; ++k1) {
                for (int k2 = 0; k2 < nb[1]; ++k2) {
                    Bucket b;
                    b.vertex = v;

                    for (int r = 0; r < n_main_; ++r) {
                        int k = (r == 0) ? k1 : k2;
                        const double lb_v = pv_.vertex_lb[r][v];
                        const double ub_v = pv_.vertex_ub[r][v];
                        b.lb[r] = lb_v + k * vstep[r];
                        // The next bucket's lb as computed there, and the
                        // last bucket's the window's: lb + step can round
                        // below either (9 * 0.3 + 0.3 < 3), and the backward
                        // arc tests start from ub, so a label at the edge
                        // lost its arc (#269).
                        b.ub[r] = k + 1 == nb[r] ? ub_v : std::min(lb_v + (k + 1) * vstep[r], ub_v);
                    }
                    for (int r = n_main_; r < 2; ++r) {
                        b.lb[r] = 0.0;
                        b.ub[r] = INF;
                    }

                    buckets_.push_back(b);
                }
            }
            total = static_cast<int>(buckets_.size());
        }

        fw_labels_.resize(buckets_.size());
        bw_labels_.resize(buckets_.size());

        // Size scratch_visited_ to max buckets per vertex
        int max_bv = 0;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            auto [vs, ve] = vertex_bucket_range(v);
            max_bv = std::max(max_bv, ve - vs);
        }
        scratch_visited_.resize(max_bv);
    }

    int vertex_bucket_index(int vertex, const std::array<double, 2>& q) const {
        const auto& nb = vertex_n_buckets_[vertex];
        std::array<int, 2> k = {0, 0};
        for (int r = 0; r < n_main_; ++r) {
            k[r] = bucket_axis_offset(vertex, r, q[r]);
        }
        return vertex_bucket_start_[vertex] + k[0] * nb[1] + k[1];
    }

    /// The offset along main resource r of the bucket of vertex that holds
    /// q[r]. Nondecreasing in q (the join's bucket range relies on it): every
    /// label is placed by it, so a label with q[r] >= x is in a bucket at an
    /// offset >= bucket_axis_offset(vertex, r, x).
    int bucket_axis_offset(int vertex, int r, double q) const {
        const double lb = pv_.vertex_lb[r][vertex];
        const double step = grid_steps_[vertex][r];  // the grid's, not the request
        // Clamped to [0, nb − 1] in double, before the cast: a q far
        // outside the window (or NaN) has no int offset (#161).
        const double t = (q - lb) / step;
        const int last = vertex_n_buckets_[vertex][r] - 1;
        int k = 0;
        if (!(t < static_cast<double>(last))) {
            k = last;
        } else if (t > 0.0) {
            k = static_cast<int>(t);
        }
        // offset / step can round up across a bucket edge (187 / 1.1 gives
        // 170, yet 170 · 1.1 > 187): keep q at or above the lb that
        // build_buckets computes, which the bucket arc tests start from.
        // It can round down across one too: keep q below the next bucket's
        // lb, this one's ub, which the backward arc tests start from (#269).
        if (k > 0 && lb + k * step > q) {
            --k;
        } else if (k < last && lb + (k + 1) * step <= q) {
            ++k;
        }
        return k;
    }

    /// How far main resource r of a label at vertex may be from q and still
    /// pass a join's test against it (EPS), with room for that test's own
    /// rounding. A range of buckets to look for partners in is widened by it.
    double join_pad(int vertex, int r, double q) const {
        return 2.0 * EPS + 1e-12 * (std::abs(pv_.vertex_lb[r][vertex]) +
                                    std::abs(pv_.vertex_ub[r][vertex]) + std::abs(q));
    }

    std::pair<int, int> vertex_bucket_range(int vertex) const {
        int start = vertex_bucket_start_[vertex];
        int count = vertex_n_buckets_[vertex][0] * vertex_n_buckets_[vertex][1];
        return {start, start + count};
    }

    /// The largest main resource r a label in bucket bi can have: what the
    /// backward direction takes a bucket by, as the forward one takes it by
    /// lb. A bucket is [lb, ub), so that is the double below ub, except where
    /// the vertex's own upper bound lands (its last bucket, closed). Taken
    /// from ub itself, an arc consuming nothing led one bucket up, and with
    /// the jumps down the whole backward graph was one SCC (#344).
    double bucket_top(int bi, int r) const {
        const Bucket& b = buckets_[bi];
        const double ub_v = pv_.vertex_ub[r][b.vertex];
        if (b.ub[r] >= ub_v) {
            // Closed, unless rounding left one more bucket starting at ub_v.
            const int nb1 = vertex_n_buckets_[b.vertex][1];
            const int offset = bi - vertex_bucket_start_[b.vertex];
            const int k = r == 0 ? offset / nb1 : offset % nb1;
            if (bucket_axis_offset(b.vertex, r, ub_v) <= k) {
                return ub_v;
            }
        }
        // Not under lb, where the step is lost against the window's bounds
        // and a bucket holds no more than its lb.
        return std::max(b.lb[r], std::nextafter(b.ub[r], NEG_INF));
    }

    // ── Bucket arc generation ──

    /// Lays direction dir's bucket arcs, without those the caller's filter
    /// refuses (#288), and makes up for the refused ones as the engine's own
    /// elimination does.
    void build_bucket_arcs(Direction dir) {
        // The arcs below start at the current costs, or without
        // arc_costs_at_build at the base ones: either way the next solve
        // refreshes them, or it labels at the base costs instead of the
        // reduced ones (#175), unless build() clears this once every table is
        // laid (#258).
        arc_costs_dirty_ = true;
        lay_bucket_arcs(dir, opts_.arc_costs_at_build ? current_costs() : pv_.arc_base_cost);
    }

    /// build_bucket_arcs() at `costs`, one per arc.
    void lay_bucket_arcs(Direction dir, const double* costs) {
        const FilterIntervals filter = filter_intervals(dir);
        if (filter.on && opts_.no_jump_arcs) {
            // The repair puts refused arcs back, so they are laid first.
            fill_bucket_arcs(dir, costs, {});
            eliminate_and_repair(dir, [&] {
                executor_.parallel_for(0, n_buckets(), [&](int bi) {
                    const double top = bucket_top(bi, 0);
                    erase_bucket_arcs_if(bi, dir, [&](const BucketArc& ba) {
                        return !filter.allows(ba.arc_id, buckets_[bi].lb[0], top);
                    });
                });
            });
            return;
        }
        fill_bucket_arcs(dir, costs, filter);
        if (filter.on) {
            obtain_jump_arcs(dir, costs);
        }
    }

    /// ArcIntervals with its own arrays.
    struct MirroredIntervals {
        std::vector<int> begin;
        std::vector<double> lo;
        std::vector<double> hi;
    };

    /// The caller's filter as one direction reads it (filter_intervals()).
    struct FilterIntervals {
        bool on = false;
        ArcIntervals intervals;  // the caller's arrays, or those of `mirrored`
        MirroredIntervals mirrored;

        /// Whether a bucket with loads [lb, top] of the first main resource
        /// keeps arc a: one of the arc's intervals meets them.
        [[nodiscard]] bool allows(int a, double lb, double top) const {
            for (int k = intervals.begin[a]; k < intervals.begin[a + 1]; ++k) {
                if (intervals.lo[k] <= top && intervals.hi[k] >= lb) {
                    return true;
                }
            }
            return false;
        }
    };

    /// Direction dir's filter, off without one. Move it, never copy it: its
    /// spans may point into its own arrays, which a move keeps in place.
    FilterIntervals filter_intervals(Direction dir) const {
        FilterIntervals out;
        if (!bucket_arc_filter_) {
            return out;
        }
        const bool fw = dir == Direction::Forward;
        const ArcIntervals& own = fw ? bucket_arc_filter_->forward : bucket_arc_filter_->backward;
        const ArcIntervals& other = fw ? bucket_arc_filter_->backward : bucket_arc_filter_->forward;
        out.on = true;
        out.intervals = own;
        if (opts_.symmetric) {
            out.mirrored = with_mirrored_intervals(dir, own, other);
            out.intervals = {
                .begin = out.mirrored.begin, .lo = out.mirrored.lo, .hi = out.mirrored.hi};
        }
        return out;
    }

    /// Calls f(i) for each arc bucket bi is to have in direction dir, the i-th
    /// of its vertex's, in adjacency order: those that fit the windows and
    /// that `filter`, if on, allows. One rule for counting the arcs and for
    /// laying them.
    template <typename F>
    void for_each_fitting_arc(int bi, Direction dir, const FilterIntervals& filter, F&& f) const {
        const Bucket& b = buckets_[bi];
        const int v = b.vertex;
        // No label leaves a depot that is only the empty path, in either
        // direction; with no bucket arc it gets no jump arc either.
        if (depot_is_empty_path() && v == pv_.source) {
            return;
        }
        const double filter_top = filter.on ? bucket_top(bi, 0) : 0.0;
        for (int i = -1; const int a : adjacency(dir)(v)) {
            ++i;
            // An s-t path ends where it first reaches the sink (#124) and
            // leaves the source once (#125): outside symmetric mode no label,
            // forward or backward, takes an arc out of the sink or into the
            // source. Symmetric mode keeps its depot tours (#123).
            if (never_labelled(a) || (filter.on && !filter.allows(a, b.lb[0], filter_top))) {
                continue;
            }
            int other_v = (dir == Direction::Forward) ? pv_.arc_to[a] : pv_.arc_from[a];
            bool feasible = true;
            for (int r = 0; r < n_main_; ++r) {
                double d = pv_.arc_resource[r][a];
                if (dir == Direction::Forward) {
                    if (over_window(std::max(b.lb[r] + d, pv_.vertex_lb[r][other_v]),
                                    pv_.vertex_ub[r][other_v])) {
                        feasible = false;
                        break;
                    }
                } else {
                    // Whether the arc fits is read from ub, not the top: a
                    // backward load a rounding error under the forward one
                    // still joins it (is_theta_compatible's EPS), and its
                    // path keeps its arcs here though the label is cut, so
                    // the completion bounds cover it.
                    const double lb_o = pv_.vertex_lb[r][other_v];
                    const double ub_o = pv_.vertex_ub[r][other_v];
                    if (under_window(std::min(b.ub[r] - d, ub_o), lb_o)) {
                        feasible = false;
                        break;
                    }
                }
            }
            if (feasible) {
                f(i);
            }
        }
    }

    /// Makes direction dir's table of the bucket arcs `filter` allows, with no
    /// jump arcs. A throw leaves every bucket without arcs.
    void fill_bucket_arcs(Direction dir, const double* costs, const FilterIntervals& filter) {
        const int nb = n_buckets();
        // This clears dir's jump arcs, so their front flag goes too.
        multi_jump_front_[dir == Direction::Forward ? 0 : 1].store(false,
                                                                   std::memory_order_relaxed);
        auto& table = bucket_arc_table(dir);
        const auto arcs_by_vertex = adjacency(dir);
        table.reset(
            pv_.n_vertices,
            [&](int v) { return vertex_n_buckets_[v][0] * vertex_n_buckets_[v][1]; },
            [&](int v) { return arcs_by_vertex(v).size(); });
        assert(table.n_buckets() == nb);
        clear_jump_arcs(dir);

        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto arcs = table.arcs(v);
            for (std::size_t i = 0; const int a : arcs_by_vertex(v)) {
                arcs[i++] = {
                    .arc_id = a,
                    .to_vertex = dir == Direction::Forward ? pv_.arc_to[a] : pv_.arc_from[a],
                    // refreshed before each solve while arc_costs_dirty_
                    .cost = costs[a],
                    .d = {pv_.arc_resource[0][a], n_main_ >= 2 ? pv_.arc_resource[1][a] : 0.0}};
            }
        }
        // Each bucket writes its own words and targets, so the loop is free of
        // data races.
        try {
            executor_.parallel_for(0, nb, [&](int bi) {
                const int v = buckets_[bi].vertex;
                const std::span<const detail::VertexArc> arcs = table.arcs(v);
                const std::span<std::uint64_t> live = live_mask(bi, dir);
                const auto targets = table.targets(v, bi - vertex_bucket_start_[v]);
                const std::array<double, 2> corner = bucket_corner(bi, dir);
                for_each_fitting_arc(bi, dir, filter, [&](int i) {
                    live[static_cast<std::size_t>(i) / 64] |= std::uint64_t{1}
                                                              << (static_cast<unsigned>(i) % 64);
                    if (!targets.empty()) {
                        const detail::VertexArc& va = arcs[i];
                        targets[i] = static_cast<std::uint16_t>(arc_target(corner, va, dir) -
                                                                vertex_bucket_start_[va.to_vertex]);
                    }
                });
            });
        } catch (...) {
            table.clear_live();
            throw;
        }
    }

    // ── SCC computation (Tarjan's) ──

    void compute_sccs(Direction dir) {
        int n = static_cast<int>(buckets_.size());

        auto& scc_buckets = (dir == Direction::Forward) ? fw_scc_buckets_ : bw_scc_buckets_;
        auto& scc_topo = (dir == Direction::Forward) ? fw_scc_topo_order_ : bw_scc_topo_order_;
        auto& bucket_scc_id = (dir == Direction::Forward) ? fw_bucket_scc_id_ : bw_bucket_scc_id_;

        scc_topo.clear();

        // The SCC graph is the completion edges: bucket arcs, then the jumps
        // to the next bucket of the same vertex (fw: resource up, bw: down).
        // Read in place, one bucket's at a time (the last one is cached:
        // tarjan_scc asks a node's successors in a row until it descends).
        int cached_bi = -1;
        CompletionTargets cached;
        const int n_scc = detail::tarjan_scc(
            n,
            [&](int bi, int k) {
                if (bi != cached_bi) {
                    cached = completion_targets(bi, dir, k);
                    cached_bi = bi;
                }
                return next_completion_target(cached, dir);
            },
            bucket_scc_id);

        scc_buckets.assign(n_scc, {});
        for (int i = 0; i < n; ++i) {
            scc_buckets[bucket_scc_id[i]].push_back(i);
        }

        // Tarjan's produces SCCs in reverse topological order
        scc_topo.resize(n_scc);
        std::ranges::iota(scc_topo, 0);
        std::ranges::reverse(scc_topo);

        // Build SCC-to-vertex mapping (deduplicated)
        auto& scc_vertices = (dir == Direction::Forward) ? fw_scc_vertices_ : bw_scc_vertices_;
        scc_vertices.assign(n_scc, {});
        for (int i = 0; i < n; ++i) {
            int s = bucket_scc_id[i];
            int v = buckets_[i].vertex;
            if (scc_vertices[s].empty() || scc_vertices[s].back() != v) {
                scc_vertices[s].push_back(v);
            }
        }
        for (auto& verts : scc_vertices) {
            std::ranges::sort(verts);
            verts.erase(std::ranges::unique(verts).begin(), verts.end());
        }
    }

    // ── Jump arc generation (Section 4.1, ObtainJumpBucketArcs) ──

    /// Drop both directions' multi_jump_front_: for buckets with no jump arcs.
    void clear_multi_jump_fronts() {
        for (auto& f : multi_jump_front_) {
            f.store(false, std::memory_order_relaxed);
        }
    }

    /// The arcs of v, one bit each, that get a jump arc in direction dir: an
    /// open bucket lacks the arc and one past it (no less in both main
    /// resources fw, no more bw) holds it. Calls lacking(bucket, n) with how
    /// many such arcs each bucket of v lacks. v has two buckets or more. Reads
    /// the masks a word at a time, so it costs little beside a walk over the
    /// arcs one by one.
    template <typename F>
    std::vector<std::uint64_t> arcs_with_jumps(int v, Direction dir, F&& lacking) const {
        const auto& table = bucket_arc_table(dir);
        const auto& closed = closed_to(dir);
        const bool fw = dir == Direction::Forward;
        const auto [vstart, vend] = vertex_bucket_range(v);
        const int n_bv = vend - vstart;
        const int n1 = vertex_n_buckets_[v][1];
        const std::size_t words = table.live(v, 0).size();
        std::vector<std::uint64_t> found(words, 0);
        // held[k1]: the arcs some bucket holds that is at column k1 or past it,
        // in the rows so far. The far end comes first, so each column takes in
        // the one past it after that one has this row.
        std::vector<std::uint64_t> held(words * static_cast<std::size_t>(n1), 0);
        for (int i = 0; i < n_bv; ++i) {
            const int k = fw ? n_bv - 1 - i : i;
            const int k1 = k % n1;
            const int past = fw ? k1 + 1 : k1 - 1;
            const bool has_past = past >= 0 && past < n1;
            const bool open = !closed.test(vstart + k);
            const std::span<const std::uint64_t> live = table.live(v, k);
            const auto at = std::span(held).subspan(static_cast<std::size_t>(k1) * words, words);
            int n = 0;
            for (std::size_t w = 0; w < words; ++w) {
                at[w] |= live[w];
                if (has_past) {
                    at[w] |= held[(static_cast<std::size_t>(past) * words) + w];
                }
                if (open) {
                    const std::uint64_t jumps = at[w] & ~live[w];
                    found[w] |= jumps;
                    n += std::popcount(jumps);
                }
            }
            lacking(vstart + k, n);
        }
        return found;
    }

    /// Generate jump arcs after arc elimination per Sadykov et al. 2021 §4.1.
    /// Jump arcs are SAME-VERTEX arcs: when a bucket arc for arc a is eliminated
    /// from bucket b, create a jump arc from b to a higher (fw) / lower (bw)
    /// same-vertex bucket b' that still has the bucket arc for a.
    /// During extension, the label's resource is boosted to b'.lb (fw) / the
    /// largest a label of b' has (bw, bucket_top).
    /// `costs` has one per arc: those the bucket arcs have, where a solve does
    /// not refresh both first (lay_backward_if_missing()).
    void obtain_jump_arcs(Direction dir, const double* costs) {
        auto& multi_front = multi_jump_front_[dir == Direction::Forward ? 0 : 1];
        multi_front.store(false, std::memory_order_relaxed);
        clear_jump_arcs(dir);

        // When jump arcs are disabled, only clear existing ones (done above).
        if (opts_.no_jump_arcs) {
            return;
        }

        const auto& table = std::as_const(*this).bucket_arc_table(dir);
        auto& jump_table = jump_arc_table(dir);

        // jump_bucket must hold va.
        auto make_jump_arc = [&](const detail::VertexArc& va, int jump_bucket) {
            JumpArc ja;
            ja.jump_bucket = jump_bucket;
            ja.arc_id = va.arc_id;
            ja.to_vertex = va.to_vertex;
            ja.to_bucket = arc_target(bucket_corner(jump_bucket, dir), va, dir);
            ja.real_cost = pv_.arc_base_cost[va.arc_id];
            ja.cost = costs[va.arc_id];
            ja.resource[0] = va.d[0];
            ja.resource[1] = va.d[1];
            return ja;
        };

        // walk(v, emit) calls emit(bucket, arc, jump bucket) for each jump arc
        // of v's buckets, reading only the arcs that have one (jumping[v]).
        // The arcs are counted first and, once the table is laid out, written
        // in place: a buffer between the two would hold every jump arc a second
        // time, which was the peak of some solves (#382). Both passes read the
        // same masks, so they agree. A vertex writes only its own entry of
        // jumping and its own buckets' counts and slots — no synchronization
        // needed. A bucket's jump arcs come arc by arc, interleaved with its
        // vertex's other buckets', and each bucket fills in that order (#237).
        //
        // For a bucket b = (k0, k1) lacking arc a, the jump targets are the
        // component-wise minimal (fw) / maximal (bw) buckets b' ≻ b of the
        // same vertex that hold a. Per row r only the holder with the smallest
        // k1' >= k1 (fw) / largest k1' <= k1 (bw) can be on that front; call
        // its column m(r, k1). Walking rows away from b, a row is on the front
        // exactly when m(r, k1) improves on every row before it, so the front
        // is the chain of "next improving row" links from b's own row, and it
        // stops at m == k1, which no row can improve on. Per arc, m and the
        // links take one pass over the vertex's buckets (a monotonic stack per
        // column); each bucket then follows its chain, one step per jump arc
        // built. This builds the same arcs in the same order (arcs in adjacency
        // order, rows ascending fw / descending bw) as testing every holder
        // against every bucket, which was quadratic in the buckets per vertex
        // (#128).
        std::vector<std::vector<std::uint64_t>> jumping(pv_.n_vertices);
        auto walk = [&](int v, auto&& emit) {
            const std::span<const detail::VertexArc> arcs = table.arcs(v);
            const auto [vstart, vend] = vertex_bucket_range(v);
            const int n_bv = vend - vstart;
            const int n0 = vertex_n_buckets_[v][0];
            const int n1 = vertex_n_buckets_[v][1];
            const bool fw = dir == Direction::Forward;
            // No holder in the row: a column no real one can beat or tie.
            const int none = fw ? n1 : -1;

            // m[r * n1 + k1] = m(r, k1); next[r * n1 + k1] = the nearest row
            // after r (fw: above, bw: below) with a better m(·, k1), or -1.
            std::vector<int> m(n_bv);
            std::vector<int> next(n_bv);
            std::vector<int> stack;
            stack.reserve(n0);

            detail::for_each_bit(jumping[v], [&, vstart, vend](int i_arc) {
                const detail::VertexArc& va = arcs[i_arc];
                // m(r, ·): fw sweeps each row right to left, carrying the
                // nearest holder at or right of k1; bw sweeps left to right.
                for (int k = 0; k < n_bv; ++k) {
                    m[k] = detail::test_bit(table.live(v, k), i_arc) ? k % n1 : none;
                }
                for (int r = 0; r < n0; ++r) {
                    int* row = m.data() + (static_cast<std::ptrdiff_t>(r) * n1);
                    if (fw) {
                        for (int k1 = n1 - 2; k1 >= 0; --k1) {
                            if (row[k1] == none) {
                                row[k1] = row[k1 + 1];
                            }
                        }
                    } else {
                        for (int k1 = 1; k1 < n1; ++k1) {
                            if (row[k1] == none) {
                                row[k1] = row[k1 - 1];
                            }
                        }
                    }
                }

                // next(r, k1): per column, rows from the far end with a stack of
                // rows whose m strictly improves toward the far end.
                auto better = [fw](int x, int y) { return fw ? x < y : x > y; };
                for (int k1 = 0; k1 < n1; ++k1) {
                    stack.clear();
                    for (int i = 0; i < n0; ++i) {
                        const int r = fw ? n0 - 1 - i : i;
                        const int mr = m[(r * n1) + k1];
                        while (!stack.empty() && !better(m[(stack.back() * n1) + k1], mr)) {
                            stack.pop_back();
                        }
                        next[(r * n1) + k1] = stack.empty() ? -1 : stack.back();
                        stack.push_back(r);
                    }
                }

                for (int bi = vstart; bi < vend; ++bi) {
                    if (closed_to(dir).test(bi)) {
                        continue;
                    }
                    const int k0 = (bi - vstart) / n1;
                    const int k1 = (bi - vstart) % n1;
                    int r = k0;
                    int mr = m[bi - vstart];
                    if (mr == k1) {
                        continue;  // b keeps the arc
                    }
                    if (mr == none) {
                        r = next[bi - vstart];  // b's row has no candidate
                    }
                    int front = 0;
                    while (r >= 0) {
                        mr = m[(r * n1) + k1];
                        emit(bi, va, vstart + (r * n1) + mr);
                        ++front;
                        if (mr == k1) {
                            break;
                        }
                        r = next[(r * n1) + k1];
                    }
                    if (front > 1) {
                        multi_front.store(true, std::memory_order_relaxed);
                    }
                }
            });
        };

        // From the first count to the last arc placed, a throw leaves no
        // bucket with jump arcs.
        const typename detail::ArcTable<JumpArc>::ClearCountsOnThrow no_partial_table(jump_table);
        executor_.parallel_for(0, pv_.n_vertices, [&](int v) {
            const auto [vstart, vend] = vertex_bucket_range(v);
            if (table.arcs(v).empty() || vend - vstart <= 1) {
                return;
            }
            // Buckets along one main resource only: a front is one bucket, so
            // each arc counted for a bucket is one jump arc. Along two, the
            // walk counts, from the 0 clear_jump_arcs() above left.
            const bool one_axis = vertex_n_buckets_[v][0] == 1 || vertex_n_buckets_[v][1] == 1;
            jumping[v] = arcs_with_jumps(v, dir, [&](int bi, int n) {
                if (one_axis) {
                    jump_table.set_count(bi, n);
                }
            });
            if (!one_axis) {
                walk(v, [&](int bi, const detail::VertexArc&, int) {
                    jump_table.set_count(bi, jump_table.size(bi) + 1);
                });
            }
        });
        jump_table.lay_out();
        executor_.parallel_for(0, pv_.n_vertices, [&](int v) {
            if (std::ranges::all_of(jumping[v], [](std::uint64_t w) { return w == 0; })) {
                return;
            }
            const auto [vstart, vend] = vertex_bucket_range(v);
            std::vector<int> placed(static_cast<std::size_t>(vend - vstart), 0);
            walk(v, [&, vstart](int bi, const detail::VertexArc& va, int jump_bucket) {
                // span::operator[] is unchecked: the count bounds it here.
                assert(placed[bi - vstart] < jump_table.size(bi));
                jump_table.arcs(bi)[placed[bi - vstart]++] = make_jump_arc(va, jump_bucket);
            });
        });
    }

    /// Runs `eliminate`, which erases bucket arcs of direction dir, then makes
    /// up for those arcs where a label there may dominate one in a bucket that
    /// kept them: by jump arcs, or with no_jump_arcs by keeping them. Every
    /// pass that erases bucket arcs runs in here (#274).
    template <typename F>
    void eliminate_and_repair(Direction dir, F eliminate) {
        if (opts_.no_jump_arcs) {
            const std::vector<std::uint64_t> before = bucket_arc_table(dir).masks();
            eliminate();
            restore_needed_arcs(before, dir);
        } else {
            eliminate();
        }
        obtain_jump_arcs(dir, current_costs());
    }

    /// The filter's intervals of direction dir for symmetric mode (#317): an
    /// arc's own, then the other direction's (`other`) over every arc back,
    /// mirrored at the vertex dir reads the load at. That vertex is the arc's
    /// tail forward and its head backward, so the other list reads an arc
    /// back there too. Every arc back, not paired_arc, whose choice follows
    /// the reduced costs and so can change without a build; with parallel
    /// arcs this only keeps more.
    MirroredIntervals with_mirrored_intervals(Direction dir, const ArcIntervals& own,
                                              const ArcIntervals& other) const {
        const bool fw = dir == Direction::Forward;
        const auto ends = [this](int a) { return std::pair{pv_.arc_from[a], pv_.arc_to[a]}; };
        std::vector<int> by_ends(static_cast<std::size_t>(pv_.n_arcs));
        std::ranges::iota(by_ends, 0);
        std::ranges::sort(by_ends, {}, ends);

        MirroredIntervals out;
        const std::size_t most = own.lo.size() + other.lo.size();
        out.begin.reserve(own.begin.size());
        out.lo.reserve(most);
        out.hi.reserve(most);
        out.begin.push_back(0);
        for (int a = 0; a < pv_.n_arcs; ++a) {
            for (int k = own.begin[a]; k < own.begin[a + 1]; ++k) {
                out.lo.push_back(own.lo[k]);
                out.hi.push_back(own.hi[k]);
            }
            const int v = fw ? pv_.arc_from[a] : pv_.arc_to[a];
            const double sum = pv_.vertex_lb[0][v] + pv_.vertex_ub[0][v];
            const std::pair back{pv_.arc_to[a], pv_.arc_from[a]};
            for (const int b : std::ranges::equal_range(by_ends, back, {}, ends)) {
                for (int k = other.begin[b]; k < other.begin[b + 1]; ++k) {
                    out.lo.push_back(sum - other.hi[k]);
                    out.hi.push_back(sum - other.lo[k]);
                }
            }
            out.begin.push_back(static_cast<int>(out.lo.size()));
        }
        return out;
    }

    /// Refuses intervals that do not fit the view's arcs
    /// (set_bucket_arc_filter).
    void check_arc_intervals(const ArcIntervals& iv, const char* which) const {
        const auto fail = [&](const char* what) {
            throw std::invalid_argument(std::string("BucketGraph: bucket arc filter, ") + which +
                                        ": " + what);
        };
        const auto n_arcs = static_cast<std::size_t>(pv_.n_arcs);
        if (iv.begin.size() != n_arcs + 1 || iv.begin[0] != 0) {
            fail("begin needs n_arcs + 1 entries from 0");
        }
        for (std::size_t a = 0; a < n_arcs; ++a) {
            if (iv.begin[a + 1] < iv.begin[a]) {
                fail("begin decreases");
            }
        }
        const auto n = static_cast<std::size_t>(iv.begin[n_arcs]);
        if (iv.lo.size() != n || iv.hi.size() != n) {
            fail("lo and hi need begin[n_arcs] entries each");
        }
        for (std::size_t k = 0; k < n; ++k) {
            // Also false for a NaN.
            if (!(iv.lo[k] <= iv.hi[k])) {
                fail("an interval has lo > hi or a NaN");
            }
        }
    }

    /// no_jump_arcs' stand-in for jump arcs (#274): put back each arc an
    /// elimination took from a bucket while a component-wise later (forward)
    /// or earlier (backward) bucket of the vertex keeps it. A label there may
    /// dominate one in that bucket at later costs, and must then make its
    /// moves. A bucket closed to dir holds no labels, so what it keeps counts
    /// for nothing. `before` holds the table's masks() before the elimination.
    void restore_needed_arcs(const std::vector<std::uint64_t>& before, Direction dir) {
        auto& table = bucket_arc_table(dir);
        for (int v = 0; v < pv_.n_vertices; ++v) {
            const int vstart = vertex_bucket_start_[v];
            for_each_bucket_from_far_end(v, dir, [&](int bi, std::array<int, 2> beyond) {
                if (closed_to(dir).test(bi)) {
                    return;
                }
                const std::span<std::uint64_t> live = table.live(v, bi - vstart);
                const auto had = table.live_in(before, v, bi - vstart);
                for (const int next : beyond) {
                    if (next < 0 || closed_to(dir).test(next)) {
                        continue;
                    }
                    const auto kept = std::as_const(table).live(v, next - vstart);
                    for (std::size_t w = 0; w < live.size(); ++w) {
                        live[w] |= had[w] & kept[w];
                    }
                }
            });
        }
    }

    // ── Bucket arc fields ──
    // A BucketArc, as made from its vertex's arc (#368), has no head, base
    // cost or main resource consumption: these read them from the view by
    // arc_id.

    /// The vertex a label reaches along ba in direction dir.
    int arc_to_vertex(const BucketArc& ba, Direction dir) const {
        return (dir == Direction::Forward) ? pv_.arc_to[ba.arc_id] : pv_.arc_from[ba.arc_id];
    }

    /// ba's base cost.
    double arc_real_cost(const BucketArc& ba) const { return pv_.arc_base_cost[ba.arc_id]; }

    /// ba's consumption of main resource r < n_main_.
    double arc_resource(const BucketArc& ba, int r) const { return pv_.arc_resource[r][ba.arc_id]; }

    /// ba's main resource consumption, 0 past n_main_.
    std::array<double, 2> arc_resources(const BucketArc& ba) const {
        return {pv_.arc_resource[0][ba.arc_id],
                (n_main_ >= 2) ? pv_.arc_resource[1][ba.arc_id] : 0.0};
    }

    // ── Label extension (direction-aware) ──

    /// Extend a label along a BucketArc: its reduced cost inline, the rest
    /// from the view by arc_id (#259).
    Label<Pack>* extend_label(const Label<Pack>* parent, const BucketArc& arc, Direction dir) {
        int new_v = arc_to_vertex(arc, dir);

        double new_cost = parent->cost + arc.cost;
        double new_real_cost = parent->real_cost + arc_real_cost(arc);

        // Main resource update
        std::array<double, 2> new_q{};
        for (int r = 0; r < n_main_; ++r) {
            double d = arc_resource(arc, r);
            if (dir == Direction::Forward) {
                new_q[r] = std::max(parent->q[r] + d, pv_.vertex_lb[r][new_v]);
                if (over_window(new_q[r], pv_.vertex_ub[r][new_v])) {
                    return nullptr;
                }
            } else {
                new_q[r] = std::min(parent->q[r] - d, pv_.vertex_ub[r][new_v]);
                if (under_window(new_q[r], pv_.vertex_lb[r][new_v])) {
                    return nullptr;
                }
            }
        }

        // Meta-Solver resource extension: extendAlongArc + extendToVertex
        typename Pack::StatesTuple new_resource_states{};
        if constexpr (Pack::size > 0) {
            auto [arc_states, arc_cost] =
                pack_.extend_along_arc(dir, parent->resource_states, arc.arc_id);
            if (arc_cost >= INF) {
                return nullptr;
            }
            auto [vtx_states, vtx_cost] = pack_.extend_to_vertex(dir, arc_states, new_v);
            if (vtx_cost >= INF) {
                return nullptr;
            }
            new_resource_states = vtx_states;
            new_cost += arc_cost + vtx_cost;
        }

        // All checks passed — compute bucket before allocation for locality
        // From the label's own q, never arc.to_bucket: that is where the
        // source bucket's lower (backward: upper) corner lands, and a label
        // further into its bucket may land in a later (earlier) one.
        int bi = vertex_bucket_index(new_v, new_q);
        auto* L = pool_for(dir).allocate(bi);
        L->vertex = new_v;
        L->dir = dir;
        L->parent = const_cast<Label<Pack>*>(parent);
        L->parent_arc = arc.arc_id;
        L->cost = new_cost;
        L->real_cost = new_real_cost;
        L->q = new_q;
        L->extended = false;
        L->dominated = false;
        L->at_start = parent->at_start && new_v == parent->vertex;
        if constexpr (Pack::size > 0) {
            L->resource_states = new_resource_states;
        }
        L->bucket = bi;
        return L;
    }

    /// Extend a label along a JumpArc with resource boost (paper section 4.1).
    Label<Pack>* extend_label(const Label<Pack>* parent, const JumpArc& arc, Direction dir) {
        int new_v = arc.to_vertex;

        // Cost — from inlined fields, no pointer chasing
        double new_cost = parent->cost + arc.cost;
        double new_real_cost = parent->real_cost + arc.real_cost;

        // Main resource update — with jump boost
        std::array<double, 2> new_q{};
        for (int r = 0; r < n_main_; ++r) {
            double d = arc.resource[r];
            double q_base = parent->q[r];
            if (dir == Direction::Forward) {
                q_base = std::max(q_base, buckets_[arc.jump_bucket].lb[r]);
                new_q[r] = std::max(q_base + d, pv_.vertex_lb[r][new_v]);
                if (over_window(new_q[r], pv_.vertex_ub[r][new_v])) {
                    return nullptr;
                }
            } else {
                q_base = std::min(q_base, bucket_top(arc.jump_bucket, r));
                new_q[r] = std::min(q_base - d, pv_.vertex_ub[r][new_v]);
                if (under_window(new_q[r], pv_.vertex_lb[r][new_v])) {
                    return nullptr;
                }
            }
        }

        // Meta-Solver resource extension: extendAlongArc + extendToVertex
        typename Pack::StatesTuple new_resource_states{};
        if constexpr (Pack::size > 0) {
            auto [arc_states, arc_cost] =
                pack_.extend_along_arc(dir, parent->resource_states, arc.arc_id);
            if (arc_cost >= INF) {
                return nullptr;
            }
            auto [vtx_states, vtx_cost] = pack_.extend_to_vertex(dir, arc_states, new_v);
            if (vtx_cost >= INF) {
                return nullptr;
            }
            new_resource_states = vtx_states;
            new_cost += arc_cost + vtx_cost;
        }

        // All checks passed — compute bucket before allocation for locality
        int bi = vertex_bucket_index(new_v, new_q);
        auto* L = pool_for(dir).allocate(bi);
        L->vertex = new_v;
        L->dir = dir;
        L->parent = const_cast<Label<Pack>*>(parent);
        L->parent_arc = arc.arc_id;
        L->cost = new_cost;
        L->real_cost = new_real_cost;
        L->q = new_q;
        L->extended = false;
        L->dominated = false;
        L->at_start = parent->at_start && new_v == parent->vertex;
        if constexpr (Pack::size > 0) {
            L->resource_states = new_resource_states;
        }
        L->bucket = bi;
        return L;
    }

    // ── Dominance (direction-aware) ──

    /// The most a dominator's cost (or domination cost) may be for a label
    /// of cost c to fall to it (#247): c + kCostSlackK u |c|, u the unit
    /// roundoff, so 32 ulps of the victim's own cost. A fixed EPS
    /// chained: on a cycle gaining under it a lap, each lap's label fell to
    /// the one before it, and a path lapping it many times was never built.
    /// A global tolerance from the largest arc cost let one unused big-M arc
    /// bring that back. Exact compare kept up to 14% more labels that
    /// differed by rounding alone. Each step now drops a label only for one
    /// at most 32 ulps costlier; the drift adds up along a chain of
    /// dominances, which |P| does not bound (arrivals in one bucket, laps),
    /// and a cycle gaining under the slack a lap can still be cut, within 32
    /// ulps of what the cost sum itself represents. Increasing in c, so a
    /// sorted cost column can be searched by it.
    static constexpr double cost_slack(double c) {
        constexpr double kRel = kCostSlackK * (std::numeric_limits<double>::epsilon() / 2);
        return c + (kRel * (c < 0 ? -c : c));
    }

    /// The first entry of an ascending cost column that a dominator of
    /// (domination) cost at least least_dom_cost may dominate: the first c
    /// with cost_slack(c) >= least_dom_cost, all before it being too cheap.
    template <typename Costs>
    static std::size_t first_victim(const Costs& costs, double least_dom_cost) {
        return static_cast<std::size_t>(
            std::ranges::partition_point(costs,
                                         [&](double c) { return cost_slack(c) < least_dom_cost; }) -
            std::ranges::begin(costs));
    }

    /// L is at the depot of a graph whose source is its sink (symmetric
    /// mode, #110). There the start label and a tour back at the depot never
    /// dominate each other (#123): the start label is the join's bw partner
    /// for every arc into the depot, and a tour is a finished path.
    bool at_shared_depot(const Label<Pack>* L) const { return L->vertex == shared_depot_; }

    // The depot exception reads the labels' at_start flags, not never_left():
    // its parent-chain walks kept clang from inlining dominates() into the
    // dominance scans, which made mono pricing ~10% slower (#130).
    bool dominates(const Label<Pack>* L1, const Label<Pack>* L2, Direction dir) const {
        if (L1->vertex != L2->vertex) {
            return false;
        }
        if (at_shared_depot(L1) && L1->at_start != L2->at_start) {
            return false;
        }

        // Main resources compare exactly: a window cuts at one load (its bound
        // and EPS, over_window), so a dominator an EPS past L2 can be cut at a
        // window L2 meets (#114).
        // Cost compares within cost_slack() of L2's cost, a few ulps, not a
        // fixed EPS, which chained (#247).
        for (int r = 0; r < n_main_; ++r) {
            if (main_nondisposable_[r]) {
                // Non-disposable: require equality
                if (L1->q[r] != L2->q[r]) {
                    return false;
                }
            } else if (dir == Direction::Forward) {
                if (L1->q[r] > L2->q[r]) {
                    return false;
                }
            } else {
                if (L1->q[r] < L2->q[r]) {
                    return false;
                }
            }
        }

        // Heuristic stages: cost-only dominance (ignore ng/R1C states)
        const double victim_slack = cost_slack(L2->cost);
        if (opts_.stage == Stage::Heuristic1 || opts_.stage == Stage::Heuristic2) {
            return L1->cost <= victim_slack;
        }

        if constexpr (Pack::size == 0) {
            return L1->cost <= victim_slack;
        }

        // Cost pre-check: if L1->cost already exceeds L2->cost by more than the
        // maximum possible domination_cost reduction, L1 can never dominate.
        // Avoids expensive pack domination_cost() (ng bit ops, R1C state ops).
        if (L1->cost + min_dom_cost_ > victim_slack) {
            return false;
        }

        double dom_cost = L1->cost;
        // The pack may stop adding up over the limit (#373); the compare below
        // then fails as it would on the whole sum.
        const double limit = Pack::limits_domination && dom_costs_only_add_ ? victim_slack : INF;

        if constexpr (lists_ng_members()) {
            if (ng_reach_on_) {
                return ng_subset_or_unreachable(L1, L2) &&
                       dom_cost + pack_.template domination_cost_without<ng_idx_>(
                                      dir, L1->vertex, L1->resource_states, L2->resource_states,
                                      L1->cost, limit) <=
                           victim_slack;
            }
        }

        if constexpr (Pack::size > 0) {
            dom_cost += pack_.domination_cost(dir, L1->vertex, L1->resource_states,
                                              L2->resource_states, L1->cost, limit);
        }

        return dom_cost <= victim_slack;
    }

    /// The customers L visited, as an ng key (the compressed state, e.g. self
    /// bit stripped).
    NgKey visited_ng_bits(const Label<Pack>* L) const {
        if constexpr (has_ng_) {
            auto& ng_res = std::get<ng_idx_>(pack_.resources);
            const auto& state = std::get<ng_idx_>(L->resource_states);
            return ng_res.compress_state(state, L->vertex);
        } else {
            return NgKey{};
        }
    }

    /// The ng key dominance compares L by, as a dominator or as a victim, and
    /// the SoA column holds: the customers it visited, and with
    /// ng_reachability those it can no longer reach. Only for dominance:
    /// extension and the join read the label's state.
    NgKey label_ng_bits(const Label<Pack>* L) const {
        const NgKey visited = visited_ng_bits(L);
        if constexpr (lists_ng_members()) {
            if (ng_reach_on_) {
                return ng_reach_.with_unreachable(visited, L->vertex, L->dir, L->q);
            }
        }
        return visited;
    }

    /// Whether L2 visited, or can no longer reach, each customer of its ng
    /// set that L1 visited (#338).
    bool ng_subset_or_unreachable(const Label<Pack>* L1, const Label<Pack>* L2) const {
        const NgKey k1 = visited_ng_bits(L1);
        return detail::ng_key_subset(k1, visited_ng_bits(L2)) ||
               detail::ng_key_subset(k1, label_ng_bits(L2));
    }

    /// Appends L's entry to bucket bi, unsorted. Like every insertion, it
    /// counts L as its parent's child (count_child). The scans and the join
    /// break on a bucket's cost order: a caller that may leave it unsorted
    /// sorts it at the SCC boundary, as process_scc does for Enumerate (#117).
    void push_entry(BucketLabels& bl, int bi, Label<Pack>* L) const {
        BucketColumn& col = bl.col(bi);
        col.drop_index();
        count_child(L);
        col.labels.push_back(L);
        col.costs.push_back(L->cost);
        col.q0.push_back(L->q[0]);
        if (n_main_ >= 2) {
            col.q1.push_back(L->q[1]);
        }
        if constexpr (has_ng_) {
            col.ng_bits.push_back(label_ng_bits(L));
        }
    }

    /// Sets entry i of bucket bi to L's, an insertion (count_child).
    void set_entry(BucketLabels& bl, int bi, std::size_t i, Label<Pack>* L) const {
        BucketColumn& col = bl.col(bi);
        col.drop_index();
        count_child(L);
        col.labels[i] = L;
        col.costs[i] = L->cost;
        col.q0[i] = L->q[0];
        if (n_main_ >= 2) {
            col.q1[i] = L->q[1];
        }
        if constexpr (has_ng_) {
            col.ng_bits.set(i, label_ng_bits(L));
        }
    }

    /// Makes col's scan index from its entries, which are in cost order.
    void build_index(BucketColumn& col) const {
        if constexpr (has_ng_) {
            if (!col.index) {
                col.index = std::make_unique<ScanIndex>();
            }
            ScanIndex& ix = *col.index;
            const std::size_t n = col.costs.size();
            ix.labels.resize(n);
            ix.costs.resize(n);
            ix.q0.resize(n);
            ix.q1.resize(col.q1.size());
            ix.ng_bits.resize(n);
            ix.start.fill(0);
            for (std::size_t i = 0; i < n; ++i) {
                ++ix.start[size_group(col.ng_bits.key(i)) + 1];
            }
            for (std::size_t g = 0; g < kSizeGroups; ++g) {
                ix.start[g + 1] += ix.start[g];
            }
            auto at = ix.start;
            for (std::size_t i = 0; i < n; ++i) {
                const NgKey k = col.ng_bits.key(i);
                const std::size_t p = at[size_group(k)]++;
                ix.labels[p] = col.labels[i];
                ix.costs[p] = col.costs[i];
                ix.q0[p] = col.q0[i];
                if (n_main_ >= 2) {
                    ix.q1[p] = col.q1[i];
                }
                ix.ng_bits.set(p, k);
            }
            col.indexed = true;
        }
    }

    /// The places in col's index of its entries at `drops`, ascending. Reads
    /// no label.
    std::span<const uint32_t> index_drops(BucketColumn& col, std::span<const uint32_t> drops,
                                          std::vector<uint32_t>& out) const {
        out.clear();
        if constexpr (has_ng_) {
            ScanIndex& ix = *col.index;
            for (const uint32_t d : drops) {
                const std::size_t g = size_group(col.ng_bits.key(d));
                const auto first = ix.costs.begin() + ix.start[g];
                const auto last = ix.costs.begin() + ix.start[g + 1];
                auto p = static_cast<std::size_t>(std::lower_bound(first, last, col.costs[d]) -
                                                  ix.costs.begin());
                while (ix.labels[p] != col.labels[d]) {
                    ++p;
                    assert(p < ix.start[g + 1]);
                }
                out.push_back(static_cast<uint32_t>(p));
            }
            std::ranges::sort(out);
        }
        return out;
    }

    /// Takes the index entries at `gone` (ascending) off the group starts.
    static void shift_starts(ScanIndex& ix, std::span<const uint32_t> gone) {
        if (gone.empty()) {
            return;
        }
        std::size_t k = 0;
        for (std::size_t g = 1; g <= kSizeGroups; ++g) {
            while (k < gone.size() && gone[k] < ix.start[g]) {
                ++k;
            }
            ix.start[g] -= static_cast<uint32_t>(k);
        }
    }

    /// place_label for the index, before the bucket's own columns change.
    void place_in_index(BucketColumn& col, Label<Pack>* L, const NgKey& key,
                        std::span<const uint32_t> drops) {
        if constexpr (has_ng_) {
            ScanIndex& ix = *col.index;
            const auto gone = index_drops(col, drops, counters_for(L->dir).index_drops);
            const std::size_t g = size_group(key);
            const auto idx = static_cast<std::size_t>(
                std::lower_bound(ix.costs.begin() + ix.start[g], ix.costs.begin() + ix.start[g + 1],
                                 L->cost) -
                ix.costs.begin());
            detail::splice(ix.labels, idx, L, gone);
            detail::splice(ix.costs, idx, L->cost, gone);
            detail::splice(ix.q0, idx, L->q[0], gone);
            if (n_main_ >= 2) {
                detail::splice(ix.q1, idx, L->q[1], gone);
            }
            ix.ng_bits.splice(idx, key, gone);
            shift_starts(ix, gone);
            for (std::size_t k = g + 1; k <= kSizeGroups; ++k) {
                ++ix.start[k];
            }
        }
    }

    /// Puts L into bucket bi at its sorted place, before the entries of equal
    /// cost, and takes out the entries at `drops` (ascending) in the same
    /// pass, which keeps the bucket sorted. A dropped label is released only
    /// when it was never extended (release_dropped): an extended one may be
    /// a parent, and is freed only once childless, with release_parents
    /// (#240). bi is never the bucket process_scc walks (drops is empty
    /// there).
    void place_label(BucketLabels& bl, int bi, Label<Pack>* L, std::span<const uint32_t> drops) {
        BucketColumn& col = bl.col(bi);
        [[maybe_unused]] NgKey key{};
        if constexpr (has_ng_) {
            key = label_ng_bits(L);
        }
        if (col.indexed) {
            place_in_index(col, L, key, drops);
        }
        // Count L first: a dropped entry may be L's parent (#240).
        count_child(L);
        for (const uint32_t d : drops) {
            release_dropped(col.labels[d]);
        }
        auto& bucket_costs = col.costs;
        const auto idx = static_cast<std::size_t>(
            std::lower_bound(bucket_costs.begin(), bucket_costs.end(), L->cost) -
            bucket_costs.begin());
        detail::splice(col.labels, idx, L, drops);
        detail::splice(bucket_costs, idx, L->cost, drops);
        detail::splice(col.q0, idx, L->q[0], drops);
        if (n_main_ >= 2) {
            detail::splice(col.q1, idx, L->q[1], drops);
        }
        if constexpr (has_ng_) {
            col.ng_bits.splice(idx, key, drops);
        }
        if (scan_index_from_ != 0 && !col.indexed && col.labels.size() >= scan_index_from_) {
            build_index(col);
        }
    }

#ifdef BGSPPRC_HAS_SIMD
    /// Lane bits of the entries i..i+W of `col` (W the lane count of
    /// SimdD) whose keys are subsets of k: word by word, each word of W
    /// entries in one load, as the cost and q filters load theirs. Always
    /// inlined, as is ng_superset_lanes: left to itself, GCC calls it for each
    /// chunk and saves and loads about 20 registers around the call (#375).
    template <typename SimdD>
    [[gnu::always_inline]]
    static uint32_t ng_subset_lanes(const detail::NgColumn<NgKey>& col, std::size_t i,
                                    const NgKey& k) {
        namespace stdx = std::experimental;
        using simd_w = stdx::rebind_simd_t<NgWord, SimdD>;
        simd_w extra(NgWord{0});
        for (std::size_t w = 0; w < kNgWords; ++w) {
            simd_w v(col.data(w) + i, stdx::element_aligned);
            extra |= v & simd_w(static_cast<NgWord>(~detail::NgKeyTraits<NgKey>::word(k, w)));
        }
        return detail::lane_bits(extra == simd_w(NgWord{0}));
    }

    /// Lane bits of the entries i..i+W of `col` whose keys are supersets of k.
    template <typename SimdD>
    [[gnu::always_inline]]
    static uint32_t ng_superset_lanes(const detail::NgColumn<NgKey>& col, std::size_t i,
                                      const NgKey& k) {
        namespace stdx = std::experimental;
        using simd_w = stdx::rebind_simd_t<NgWord, SimdD>;
        simd_w extra(NgWord{0});
        for (std::size_t w = 0; w < kNgWords; ++w) {
            simd_w v(col.data(w) + i, stdx::element_aligned);
            extra |= simd_w(detail::NgKeyTraits<NgKey>::word(k, w)) & ~v;
        }
        return detail::lane_bits(extra == simd_w(NgWord{0}));
    }

    /// Whether one of the entries [i, end) of col, a run in cost order,
    /// dominates L. A chunk may read past `end`, into the next group of a scan
    /// index, but visits no lane there: n_dominance_checks would else depend
    /// on how a run splits into chunks (#215).
    [[gnu::always_inline]]
    bool dominated_in_run(const Label<Pack>* L, Direction dir, const EntryColumns& col,
                          std::size_t i, const std::size_t end, const double threshold,
                          [[maybe_unused]] const NgKey& new_ng) const {
        namespace stdx = std::experimental;
        using simd_d = stdx::native_simd<double>;
        constexpr std::size_t W = simd_d::size();

        const auto& bucket = col.labels;
        const auto& bucket_costs = col.costs;
        const auto& bucket_q0 = col.q0;
        const auto& bucket_q1 = col.q1;
        const std::size_t n = bucket.size();

        [[maybe_unused]] const detail::NgColumn<NgKey>* ng_col = nullptr;
        if constexpr (has_ng_) {
            ng_col = &col.ng_bits;
        }

        // In heuristic stages, ng checks are skipped (cost-only dominance)
        [[maybe_unused]] const bool check_ng =
            has_ng_ && opts_.stage != Stage::Heuristic1 && opts_.stage != Stage::Heuristic2;

        for (; i < end && i + W <= n; i += W) {
            // Without the ng test nearly every lane the cost and q filters
            // pass is read: prefetch the chunk now, so those filters hide the
            // latency. With it, only the lanes it keeps are (below).
            if (!check_ng) {
                for (std::size_t pf = 0; pf < W; ++pf) {
                    BGSPPRC_PREFETCH_R(bucket[i + pf]);
                }
            }

            // Direct SIMD load from contiguous cost array — no gather needed
            simd_d cost_vec(bucket_costs.data() + i, stdx::element_aligned);
            auto mask = (cost_vec + min_dom_cost_) <= threshold;
            if (!stdx::any_of(mask)) {
                return false;  // sorted: all remaining fail too
            }

            // SIMD resource pre-filter on q[0]
            if (n_main_ >= 1) {
                simd_d q0_vec(bucket_q0.data() + i, stdx::element_aligned);
                if (dir == Direction::Forward) {
                    mask = mask & (q0_vec <= simd_d(L->q[0]));
                } else {
                    mask = mask & (q0_vec >= simd_d(L->q[0]));
                }
                if (!stdx::any_of(mask)) {
                    continue;
                }
            }

            // SIMD resource pre-filter on q[1]
            if (n_main_ >= 2) {
                simd_d q1_vec(bucket_q1.data() + i, stdx::element_aligned);
                if (dir == Direction::Forward) {
                    mask = mask & (q1_vec <= simd_d(L->q[1]));
                } else {
                    mask = mask & (q1_vec >= simd_d(L->q[1]));
                }
                if (!stdx::any_of(mask)) {
                    continue;
                }
            }

            uint32_t lanes = detail::lane_bits(mask);
            if (i + W > end) {
                lanes &= (uint32_t{1} << (end - i)) - 1;
            }

            // ng subset test from SoA, W lanes at once: an existing label can
            // dominate only if its ng set is a subset of the new label's. It
            // rejects nearly every lane the cost and q filters pass (#212),
            // so only the lanes it keeps are prefetched, not the chunk.
            if constexpr (has_ng_) {
                if (check_ng) {
                    lanes &= ng_subset_lanes<simd_d>(*ng_col, i, new_ng);
                    for (uint32_t pf = lanes; pf != 0; pf &= pf - 1) {
                        BGSPPRC_PREFETCH_R(bucket[i + std::countr_zero(pf)]);
                    }
                }
            }

            // Visit the lanes past every SoA filter, in lane order.
            for (; lanes != 0; lanes &= lanes - 1) {
                auto* existing = bucket[i + std::countr_zero(lanes)];
                if (existing->dominated) {
                    continue;
                }
                ++counters_for(dir).dominance_checks;
                if (dominates(existing, L, dir)) {
                    return true;
                }
            }
        }

        // Tail of fewer than W labels. Prefetch ahead only without the ng
        // test: with it, nearly every label prefetched would never be read.
        for (; i < end; ++i) {
            if (bucket_costs[i] + min_dom_cost_ > threshold) {
                break;
            }
            if (!check_ng && i + 1 < n) {
                BGSPPRC_PREFETCH_R(bucket[i + 1]);
            }
            if (!q_may_dominate(col, i, L, dir) || (check_ng && !ng_col->subset_of(i, new_ng))) {
                continue;
            }
            auto* existing = bucket[i];
            if (existing->dominated) {
                continue;
            }
            ++counters_for(dir).dominance_checks;
            if (dominates(existing, L, dir)) {
                return true;
            }
        }
        return false;
    }
#else
    /// Whether one of the entries [i, end) of col, a run in cost order,
    /// dominates L: the SIMD form's answer and its count of checks.
    bool dominated_in_run(const Label<Pack>* L, Direction dir, const EntryColumns& col,
                          std::size_t i, const std::size_t end, const double threshold,
                          [[maybe_unused]] const NgKey& new_ng) const {
        const auto& bucket_costs = col.costs;
        const auto& bucket = col.labels;

        [[maybe_unused]] const detail::NgColumn<NgKey>* ng_col = nullptr;
        if constexpr (has_ng_) {
            ng_col = &col.ng_bits;
        }
        [[maybe_unused]] const bool check_ng =
            has_ng_ && opts_.stage != Stage::Heuristic1 && opts_.stage != Stage::Heuristic2;

        for (; i < end; ++i) {
            if (bucket_costs[i] + min_dom_cost_ > threshold) {
                break;  // sorted
            }
            // Prefetch next label while processing current SoA filters
            if (i + 1 < end) {
                BGSPPRC_PREFETCH_R(bucket[i + 1]);
            }
            if (!q_may_dominate(col, i, L, dir) || (check_ng && !ng_col->subset_of(i, new_ng))) {
                continue;
            }
            auto* existing = bucket[i];
            if (existing->dominated) {
                continue;
            }
            ++counters_for(dir).dominance_checks;
            if (dominates(existing, L, dir)) {
                return true;
            }
        }
        return false;
    }
#endif

    /// The scalar form of the scan's q filter: false when entry i of a
    /// bucket's column cannot dominate L on its main resources. dominates()
    /// compares them exactly, so it rejects no dominator. The scalar tail and
    /// the non-SIMD scan apply it as the SIMD chunks do, so n_dominance_checks
    /// does not depend on how a bucket splits into chunks (#215).
    bool q_may_dominate(const EntryColumns& col, std::size_t i, const Label<Pack>* L,
                        Direction dir) const {
        const bool fw = dir == Direction::Forward;
        if (fw ? col.q0[i] > L->q[0] : col.q0[i] < L->q[0]) {
            return false;
        }
        return n_main_ < 2 || (fw ? col.q1[i] <= L->q[1] : col.q1[i] >= L->q[1]);
    }

    /// Whether a label of bucket bi dominates L, whose compressed ng bits
    /// (label_ng_bits) are new_ng.
    bool dominated_in_bucket(const Label<Pack>* L, int bi, Direction dir, const BucketLabels& bl,
                             const NgKey& new_ng) const {
        const BucketColumn& col = bl.at(bi);
        const double threshold = cost_slack(L->cost);
        if (!col.indexed) {
            return dominated_in_run(L, dir, col, 0, col.labels.size(), threshold, new_ng);
        }
        // A dominator's set is a subset of L's: no larger group holds one.
        const ScanIndex& ix = *col.index;
        const std::size_t last = size_group(new_ng);
        for (std::size_t g = 0; g <= last; ++g) {
            if (ix.start[g] != ix.start[g + 1] &&
                dominated_in_run(L, dir, ix, ix.start[g], ix.start[g + 1], threshold, new_ng)) {
                return true;
            }
        }
        return false;
    }

    /// Whether a label in another bucket of L's vertex, one whose labels may
    /// dominate L's, dominates L (the lazy check before L is extended). Each
    /// bucket is skipped on its c_best, as before #218, and else scanned as
    /// L's own bucket is (dominated_in_bucket: SIMD where there is SIMD).
    /// That scan's q filter rejects only labels dominates() refuses, so the
    /// result is the same; with one main resource a bucket's index grows
    /// with q[0] and the filter rejects none, but in 2D it can, and then
    /// n_dominance_checks counts fewer calls than before #218.
    bool dominated_in_adjacent_buckets(const Label<Pack>* L, int bi, Direction dir,
                                       const BucketLabels& bl) const {
        [[maybe_unused]] NgKey new_ng{};
        if constexpr (has_ng_) {
            new_ng = label_ng_bits(L);
        }
        const double threshold = cost_slack(L->cost);
        const std::vector<double>& best = dir == Direction::Forward ? c_best_ : bw_c_best_;
        return any_side_bucket(L->vertex, bi, dir, true, [&](int other) {
            if (best[other] + min_dom_cost_ > threshold) {
                return false;
            }
            return dominated_in_bucket(L, other, dir, bl, new_ng);
        });
    }

    /// Marks the labels of bucket bi that new_label dominates. Only an entry
    /// past the SoA filters is read: its main resources on new_label's far
    /// side (dominates() compares them exactly, so this rejects no victim)
    /// and its ng set a superset of new_label's. With `drops`, it lists the
    /// victims, and the already dominated entries it read, for place_label to
    /// take out. The q filter is new in #215: n_dominance_checks no longer
    /// counts the calls it saves, which dominates() would have refused.
    /// new_ng is new_label's label_ng_bits.
    void mark_dominated_by(const Label<Pack>* new_label, int bi, Direction dir,
                           const BucketLabels& bl, std::vector<uint32_t>* drops,
                           [[maybe_unused]] const NgKey& new_ng) {
        const BucketColumn& col = bl.at(bi);
        const auto& bucket_costs = col.costs;
        const auto& bucket = col.labels;
        const std::size_t n = bucket.size();
        // Costs are sorted ascending.  dominates(new, existing) requires
        // new->cost + dom_cost <= cost_slack(existing->cost) for some
        // dom_cost >= min_dom_cost_, so only labels from first_victim on can
        // possibly be dominated.
        const std::size_t start = first_victim(bucket_costs, new_label->cost + min_dom_cost_);

        // SoA pre-filter data (direction reversed vs dominated_in_bucket).
        const double* q0 = col.q0.data();
        const double* q1 = col.q1.data();
        const double new_q0 = new_label->q[0];
        const double new_q1 = new_label->q[1];
        const bool fw = dir == Direction::Forward;
        const bool two_main = n_main_ >= 2;
        [[maybe_unused]] const detail::NgColumn<NgKey>* ng_col = nullptr;
        if constexpr (has_ng_) {
            ng_col = &col.ng_bits;
        }
        [[maybe_unused]] const bool check_ng =
            has_ng_ && opts_.stage != Stage::Heuristic1 && opts_.stage != Stage::Heuristic2;

        auto visit = [&](std::size_t i) {
            auto* existing = bucket[i];
            if (!existing->dominated) {
                ++counters_for(dir).dominance_checks;
                if (!dominates(new_label, existing, dir)) {
                    return;
                }
                existing->dominated = true;
                if (existing->extended) {
                    ++counters_for(dir).dominated_after_extension;
                }
            }
            if (drops) {
                drops->push_back(static_cast<uint32_t>(i));
            }
        };
        // The scalar form of the SoA filters, for the tail and the non-SIMD build.
        auto soa_pass = [&](std::size_t i) {
            if (fw ? q0[i] < new_q0 : q0[i] > new_q0) {
                return false;
            }
            if (two_main && (fw ? q1[i] < new_q1 : q1[i] > new_q1)) {
                return false;
            }
            if constexpr (has_ng_) {
                if (check_ng && !ng_col->superset_of(i, new_ng)) {
                    return false;
                }
            }
            return true;
        };

        std::size_t i = start;
#ifdef BGSPPRC_HAS_SIMD
        namespace stdx = std::experimental;
        using simd_d = stdx::native_simd<double>;
        constexpr std::size_t W = simd_d::size();
        const simd_d nq0(new_q0);
        const simd_d nq1(new_q1);
        for (; i + W <= n; i += W) {
            simd_d q0_vec(q0 + i, stdx::element_aligned);
            auto mask = fw ? (q0_vec >= nq0) : (q0_vec <= nq0);
            if (two_main) {
                simd_d q1_vec(q1 + i, stdx::element_aligned);
                mask = mask & (fw ? (q1_vec >= nq1) : (q1_vec <= nq1));
            }
            if (!stdx::any_of(mask)) {
                continue;
            }
            uint32_t lanes = detail::lane_bits(mask);
            if constexpr (has_ng_) {
                if (check_ng) {
                    lanes &= ng_superset_lanes<simd_d>(*ng_col, i, new_ng);
                }
            }
            for (uint32_t pf = lanes; pf != 0; pf &= pf - 1) {
                BGSPPRC_PREFETCH_R(bucket[i + std::countr_zero(pf)]);
            }
            for (; lanes != 0; lanes &= lanes - 1) {
                visit(i + std::countr_zero(lanes));
            }
        }
#endif
        for (; i < n; ++i) {
            if (soa_pass(i)) {
                visit(i);
            }
        }
    }

    /// Whether build() and a bidirectional solve run the two directions'
    /// SCCs and completion bounds under one parallel_invoke (#257).
    [[nodiscard]] bool concurrent_setup_active() const {
        return !std::is_same_v<Exec, SequentialExecutor> && opts_.concurrent_setup &&
               opts_.bidirectional;
    }

    // ── Node-wide dominance at insertion (eager_dominance, #222) ──

    /// Whether this solve's insertions check the vertex's other buckets and
    /// process_scc skips the lazy check. Not in Heuristic1, whose one label
    /// per bucket (or a shared depot's buckets, which take the dominance
    /// path) keeps the lazy check, nor in Enumerate, which keeps no
    /// dominance: there the option has no effect. A site is gated on this,
    /// never on opts_.eager_dominance: as a bool, that optional says only
    /// whether it was set (#226).
    [[nodiscard]] bool eager_dominance_active() const {
        return eager_dominance() && opts_.stage != Stage::Heuristic1 &&
               opts_.stage != Stage::Enumerate;
    }

    /// Calls f(other) for each bucket of vertex v but bi on one side of bi,
    /// until f returns true, and returns whether one did. With `dominators`
    /// the side is the buckets whose labels may dominate one in bi (forward:
    /// no higher index on either main resource; backward: no lower), else
    /// the buckets whose labels one in bi may dominate. dominates() compares
    /// main resources exactly and a bucket's index grows with them, so no
    /// other bucket of v holds either.
    template <typename F>
    bool any_side_bucket(int v, int bi, Direction dir, bool dominators, F&& f) const {
        const int start = vertex_bucket_range(v).first;
        const auto& nb = vertex_n_buckets_[v];
        const int k0 = (bi - start) / nb[1];
        const int k1 = (bi - start) % nb[1];
        const bool low = (dir == Direction::Forward) == dominators;
        const int lo0 = low ? 0 : k0;
        const int hi0 = low ? k0 : nb[0] - 1;
        const int lo1 = low ? 0 : k1;
        const int hi1 = low ? k1 : nb[1] - 1;
        for (int i0 = lo0; i0 <= hi0; ++i0) {
            for (int i1 = lo1; i1 <= hi1; ++i1) {
                const int other = start + i0 * nb[1] + i1;
                if (other != bi && f(other)) {
                    return true;
                }
            }
        }
        return false;
    }

    /// Whether a label in another bucket of L's vertex dominates L, L being
    /// headed for bucket bi with compressed ng bits new_ng.
    bool dominated_at_vertex(const Label<Pack>* L, int bi, Direction dir, const BucketLabels& bl,
                             const NgKey& new_ng) const {
        const double threshold = cost_slack(L->cost);
        return any_side_bucket(L->vertex, bi, dir, true, [&](int other) {
            // Costs are sorted: the first is the bucket's cheapest.
            const auto& costs = bl.at(other).costs;
            if (costs.empty() || costs.front() + min_dom_cost_ > threshold) {
                return false;
            }
            return dominated_in_bucket(L, other, dir, bl, new_ng);
        });
    }

    /// Marks the labels that L, just placed in bucket bi, dominates in the
    /// other buckets of its vertex, and takes them out of their buckets but
    /// live_bi (see try_insert_label). Only those never extended are
    /// released (release_dropped): a cyclic SCC is not label-setting, so an
    /// extended one may be a parent already, freed only once childless with
    /// release_parents (#240).
    void drop_dominated_at_vertex(const Label<Pack>* L, int bi, Direction dir, BucketLabels& bl,
                                  int live_bi, const NgKey& new_ng) {
        auto& drops = counters_for(dir).drops;
        const double least_dom_cost = L->cost + min_dom_cost_;
        any_side_bucket(L->vertex, bi, dir, false, [&](int other) {
            const auto& costs = bl.at(other).costs;
            if (costs.empty() || cost_slack(costs.back()) < least_dom_cost) {
                return false;
            }
            drops.clear();
            mark_dominated_by(L, other, dir, bl, other == live_bi ? nullptr : &drops, new_ng);
            erase_entries(bl, other, drops);
            return false;
        });
        drops.clear();
    }

    /// Takes the entries at `drops` (ascending) out of bucket bi, which is
    /// not the bucket process_scc walks, releasing those release_dropped may:
    /// the never extended, and with release_parents the childless (#240).
    void erase_entries(BucketLabels& bl, int bi, std::span<const uint32_t> drops) {
        if (drops.empty()) {
            return;
        }
        BucketColumn& col = bl.col(bi);  // there are entries to drop: it has one
        if constexpr (has_ng_) {
            if (col.indexed) {
                ScanIndex& ix = *col.index;
                const auto gone =
                    index_drops(col, drops, counters_for(col.labels[drops[0]]->dir).index_drops);
                detail::erase_at(ix.labels, gone);
                detail::erase_at(ix.costs, gone);
                detail::erase_at(ix.q0, gone);
                if (n_main_ >= 2) {
                    detail::erase_at(ix.q1, gone);
                }
                ix.ng_bits.erase_at(gone);
                shift_starts(ix, gone);
            }
        }
        for (const uint32_t d : drops) {
            release_dropped(col.labels[d]);
        }
        detail::erase_at(col.labels, drops);
        detail::erase_at(col.costs, drops);
        detail::erase_at(col.q0, drops);
        if (n_main_ >= 2) {
            detail::erase_at(col.q1, drops);
        }
        if constexpr (has_ng_) {
            col.ng_bits.erase_at(drops);
        }
    }

    // ── SCC processing (unified for both directions) ──

    /// Try to insert a label into its bucket. In Enumerate stage, uses
    /// completion-bound pruning instead of dominance. live_bi is the bucket
    /// process_scc is walking by index (-1 for none): its entries must not
    /// move but by an insertion's shift, which the walk tolerates.
    bool try_insert_label(Label<Pack>* new_label, int actual_bi, Direction dir, BucketLabels& bl,
                          int& label_count, int live_bi) {
        // actual_bi is the label's own bucket, never the bucket arc's
        // to_bucket: a label may land past that one, in a bucket that is
        // closed while to_bucket is not.
        if (closed_to(dir).test(actual_bi)) {
            return false;
        }

        if (opts_.stage == Stage::Enumerate) {
            auto& completion = (dir == Direction::Forward) ? fw_completion_ : bw_completion_;
            if (!completion.empty() && completion[actual_bi] < INF &&
                new_label->cost + completion[actual_bi] >= opts_.theta) {
                return false;
            }
            push_entry(bl, actual_bi, new_label);
            ++label_count;
            auto& dc = counters_for(dir);
            ++dc.total_enum_labels;
            if (buckets_[actual_bi].vertex == pv_.sink) {
                ++dc.enum_sink_labels;
                if (dir == Direction::Forward && new_label->cost < opts_.theta) {
                    ++dc.enum_sink_paths;
                }
            }
            return true;
        }

        // BG2021 §5 Stage 1: keep only the cheapest label per bucket. A
        // shared depot's buckets take the dominance path instead, which
        // keeps a tour from replacing the start label (#123).
        if (opts_.stage == Stage::Heuristic1 && !at_shared_depot(new_label)) {
            // Read only before place_label, which may make the column.
            const auto& bucket = bl.at(actual_bi).labels;
            if (bucket.empty()) {
                place_label(bl, actual_bi, new_label, {});
                ++label_count;
                if (dir == Direction::Forward) {
                    ++fw_counters_.label_count;
                } else {
                    ++bw_counters_.label_count;
                }
                return true;
            }
            // Bucket has exactly 1 label. Replace if new is cheaper.
            auto* existing = bucket[0];
            if (new_label->cost < existing->cost - EPS) {
                existing->dominated = true;
                if (existing->extended) {
                    ++counters_for(dir).dominated_after_extension;
                }
                set_entry(bl, actual_bi, 0, new_label);
                // In live_bi, existing may be the label being extended.
                if (actual_bi != live_bi) {
                    release_dropped(existing);
                }
                return true;
            }
            return false;
        }

        // Normal: dominance check. The victims leave the bucket as the new
        // label enters it, except from the bucket process_scc walks by index
        // (live_bi), where they wait for compact_labels. eager_dominance
        // extends both to the other buckets of the vertex (#222).
        const NgKey new_ng = label_ng_bits(new_label);
        if (!dominated_in_bucket(new_label, actual_bi, dir, bl, new_ng) &&
            !(eager_dominance_active() &&
              dominated_at_vertex(new_label, actual_bi, dir, bl, new_ng))) {
            auto& drops = counters_for(dir).drops;
            drops.clear();
            mark_dominated_by(new_label, actual_bi, dir, bl,
                              actual_bi == live_bi ? nullptr : &drops, new_ng);
            place_label(bl, actual_bi, new_label, drops);
            if (eager_dominance_active()) {
                drop_dominated_at_vertex(new_label, actual_bi, dir, bl, live_bi, new_ng);
            }
            ++label_count;
            ++counters_for(dir).non_dominated_labels;
            if (dir == Direction::Forward) {
                ++fw_counters_.label_count;
            } else {
                ++bw_counters_.label_count;
            }
            return true;
        }
        return false;
    }

    /// Fused dominance pass for a group of labels targeting the same bucket.
    /// Performs intra-batch dominance, then a single pass through existing
    /// labels checking all batch survivors at once (better cache behavior).
    /// The batch is fresh labels: those it does not insert go back to the
    /// pool (release_label), so the caller must not read them afterwards.
    /// Unless target_bi is live_bi (try_insert_label), the existing labels it
    /// finds dominated leave the bucket as the first survivor enters it.
    /// Sets `inserted` when it inserts any.
    void batch_try_insert(Label<Pack>** batch, int batch_size, int target_bi, Direction dir,
                          BucketLabels& bl, int& label_count, bool& inserted, int live_bi) {
        assert(opts_.stage == Stage::Exact);
        if (batch_size <= 0) {
            return;
        }
        if (closed_to(dir).test(target_bi)) {
            for (int i = 0; i < batch_size; ++i) {
                release_label(batch[i], dir);
            }
            return;
        }

        // Sort batch by cost ascending for intra-batch dominance.
        const auto cheaper = [](const Label<Pack>* a, const Label<Pack>* b) {
            return a->cost < b->cost;
        };
        if (!mode_opts_.skip_batch_sorts || !std::is_sorted(batch, batch + batch_size, cheaper)) {
            std::sort(batch, batch + batch_size, cheaper);
        }

        // 1. Intra-batch dominance. Sorted by cost, so i < j is enough, unless
        //    a negative domination cost lets a costlier label dominate.
        const bool costlier_may = min_dom_cost_ < 0.0;
        for (int i = 0; i < batch_size; ++i) {
            if (batch[i]->dominated) {
                continue;
            }
            for (int j = i + 1; j < batch_size; ++j) {
                if (batch[j]->dominated) {
                    continue;
                }
                ++counters_for(dir).dominance_checks;
                if (dominates(batch[i], batch[j], dir)) {
                    batch[j]->dominated = true;
                } else if (costlier_may) {
                    ++counters_for(dir).dominance_checks;
                    if (dominates(batch[j], batch[i], dir)) {
                        batch[i]->dominated = true;
                        break;
                    }
                }
            }
        }

        // 2. Precompute batch bounds for early-exit.
        double max_survivor_cost = -INF;
        double min_survivor_cost = INF;
        int n_survivors = 0;
        for (int i = 0; i < batch_size; ++i) {
            if (batch[i]->dominated) {
                continue;
            }
            max_survivor_cost = std::max(max_survivor_cost, batch[i]->cost);
            min_survivor_cost = std::min(min_survivor_cost, batch[i]->cost);
            ++n_survivors;
        }
        if (n_survivors == 0) {
            for (int i = 0; i < batch_size; ++i) {
                release_label(batch[i], dir);
            }
            return;
        }

        // Precompute SoA filter data for survivors.
        [[maybe_unused]] const bool check_ng =
            has_ng_ && opts_.stage != Stage::Heuristic1 && opts_.stage != Stage::Heuristic2;

        // Precompute q0/q1 for batch survivors.
        double batch_q0[128];
        double batch_q1[128];
        for (int i = 0; i < batch_size; ++i) {
            batch_q0[i] = batch[i]->q[0];
            batch_q1[i] = batch[i]->q[1];
        }

        // Precompute ng bits for batch survivors.
        // Word-major, so the SIMD filter below loads word w of W survivors.
        [[maybe_unused]] NgWord batch_ng[kNgWords][128];
        if constexpr (has_ng_) {
            for (int i = 0; i < batch_size; ++i) {
                const NgKey k = batch[i]->dominated ? NgKey{} : label_ng_bits(batch[i]);
                for (std::size_t w = 0; w < kNgWords; ++w) {
                    batch_ng[w][i] = detail::NgKeyTraits<NgKey>::word(k, w);
                }
            }
        }

        // 3. Fused single pass: each existing label loaded once, checked vs
        //    all batch survivors in both directions.
        // Read only up to step 4, whose place_label may make the column.
        const BucketColumn& col = bl.at(target_bi);
        const auto& bucket = col.labels;
        const auto& bucket_costs = col.costs;
        auto& drops = counters_for(dir).drops;
        drops.clear();
        const bool may_drop = target_bi != live_bi;

        for (std::size_t ei = 0; ei < bucket.size(); ++ei) {
            auto* existing = bucket[ei];
            double ec = bucket_costs[ei];

            // Precompute existing label's ng bits once per iteration.
            [[maybe_unused]] NgWord existing_ng[kNgWords] = {};
            if constexpr (has_ng_) {
                for (std::size_t w = 0; w < kNgWords; ++w) {
                    existing_ng[w] = col.ng_bits.data(w)[ei];
                }
            }
            // (a) existing's key ⊆ survivor j's; (b) survivor j's ⊆ existing's.
            [[maybe_unused]] auto ng_a = [&](int j) {
                NgWord extra = 0;
                for (std::size_t w = 0; w < kNgWords; ++w) {
                    extra |= existing_ng[w] & ~batch_ng[w][j];
                }
                return extra == 0;
            };
            [[maybe_unused]] auto ng_b = [&](int j) {
                NgWord extra = 0;
                for (std::size_t w = 0; w < kNgWords; ++w) {
                    extra |= batch_ng[w][j] & ~existing_ng[w];
                }
                return extra == 0;
            };

            // Skip the SoA pre-filter entirely when both dispatch loops below
            // would no-op anyway. (a) needs ec to be in range and existing not
            // already dominated; (b) needs the survivor floor not to dominate
            // existing on cost. existing->dominated may flip mid-(a), but if it
            // was already set on entry, both branches skip — covered by may_a.
            const bool may_a =
                (ec + min_dom_cost_ <= cost_slack(max_survivor_cost)) && !existing->dominated;
            const bool may_b = (min_survivor_cost + min_dom_cost_ <= cost_slack(ec));
            if (!may_a && !may_b) {
                continue;
            }

            // Precompute SoA pre-filter pass masks for both directions:
            //   pass_a[j] = 1 if SoA fields allow existing to dominate batch[j]
            //   pass_b[j] = 1 if SoA fields allow batch[j] to dominate existing
            // Per-entry checks (cost, batch[j]->dominated) stay in
            // the scalar dispatch below. Both writers cover [0, batch_size)
            // exhaustively, so no zero-init is needed.
            uint8_t pass_a[128];
            uint8_t pass_b[128];
            const double existing_q0 = (n_main_ >= 1) ? col.q0[ei] : 0.0;
            const double existing_q1 = (n_main_ >= 2) ? col.q1[ei] : 0.0;

            // Scalar form of the per-j filter (q0, q1, ng). Used by the #else
            // fallback and by the SIMD path's scalar tails so the semantics
            // live in exactly one place.
            auto scalar_pass = [&](int j) -> std::pair<bool, bool> {
                bool a_ok = true;
                bool b_ok = true;
                if (n_main_ >= 1) {
                    if (dir == Direction::Forward) {
                        a_ok = a_ok && (batch_q0[j] >= existing_q0);
                        b_ok = b_ok && (batch_q0[j] <= existing_q0);
                    } else {
                        a_ok = a_ok && (batch_q0[j] <= existing_q0);
                        b_ok = b_ok && (batch_q0[j] >= existing_q0);
                    }
                }
                if (n_main_ >= 2) {
                    if (dir == Direction::Forward) {
                        a_ok = a_ok && (batch_q1[j] >= existing_q1);
                        b_ok = b_ok && (batch_q1[j] <= existing_q1);
                    } else {
                        a_ok = a_ok && (batch_q1[j] <= existing_q1);
                        b_ok = b_ok && (batch_q1[j] >= existing_q1);
                    }
                }
                if constexpr (has_ng_) {
                    if (check_ng) {
                        a_ok = a_ok && ng_a(j);
                        b_ok = b_ok && ng_b(j);
                    }
                }
                return {a_ok, b_ok};
            };

#ifdef BGSPPRC_HAS_SIMD
            {
                namespace stdx = std::experimental;
                using simd_d = stdx::native_simd<double>;
                constexpr std::size_t W = simd_d::size();

                const simd_d eq0(existing_q0);
                const simd_d eq1(existing_q1);

                int j = 0;
                for (; j + static_cast<int>(W) <= batch_size; j += static_cast<int>(W)) {
                    auto mask_a = stdx::native_simd_mask<double>(true);
                    auto mask_b = stdx::native_simd_mask<double>(true);
                    if (n_main_ >= 1) {
                        simd_d q0_vec(batch_q0 + j, stdx::element_aligned);
                        if (dir == Direction::Forward) {
                            // (a) existing dominates batch: existing_q0 <= batch_q0
                            mask_a = mask_a & (q0_vec >= eq0);
                            // (b) batch dominates existing: batch_q0 <= existing_q0
                            mask_b = mask_b & (q0_vec <= eq0);
                        } else {
                            mask_a = mask_a & (q0_vec <= eq0);
                            mask_b = mask_b & (q0_vec >= eq0);
                        }
                    }
                    if (n_main_ >= 2) {
                        simd_d q1_vec(batch_q1 + j, stdx::element_aligned);
                        if (dir == Direction::Forward) {
                            mask_a = mask_a & (q1_vec >= eq1);
                            mask_b = mask_b & (q1_vec <= eq1);
                        } else {
                            mask_a = mask_a & (q1_vec <= eq1);
                            mask_b = mask_b & (q1_vec >= eq1);
                        }
                    }
                    for (std::size_t k = 0; k < W; ++k) {
                        pass_a[j + k] = mask_a[k] ? 1u : 0u;
                        pass_b[j + k] = mask_b[k] ? 1u : 0u;
                    }
                }
                // Scalar tail covers any j that didn't fit in a full SIMD
                // chunk. Applying ng here is idempotent with the ng SIMD
                // pass below, so we get to reuse scalar_pass unchanged.
                for (; j < batch_size; ++j) {
                    auto [a_ok, b_ok] = scalar_pass(j);
                    pass_a[j] = a_ok ? 1u : 0u;
                    pass_b[j] = b_ok ? 1u : 0u;
                }

                // ng-key subset filter, (a) existing ⊆ batch[j] and (b)
                // batch[j] ⊆ existing, a word at a time over native_simd lanes.
                if constexpr (has_ng_) {
                    if (check_ng) {
                        using simd_w = stdx::native_simd<NgWord>;
                        constexpr std::size_t WU = simd_w::size();
                        int k = 0;
                        for (; k + static_cast<int>(WU) <= batch_size; k += static_cast<int>(WU)) {
                            simd_w extra_a(NgWord{0});
                            simd_w extra_b(NgWord{0});
                            for (std::size_t w = 0; w < kNgWords; ++w) {
                                const simd_w eng_vec(existing_ng[w]);
                                simd_w bng_vec(&batch_ng[w][k], stdx::element_aligned);
                                extra_a |= eng_vec & ~bng_vec;
                                extra_b |= bng_vec & ~eng_vec;
                            }
                            auto a_zero = extra_a == simd_w(NgWord{0});
                            auto b_zero = extra_b == simd_w(NgWord{0});
                            for (std::size_t kk = 0; kk < WU; ++kk) {
                                if (!a_zero[kk]) {
                                    pass_a[k + kk] = 0;
                                }
                                if (!b_zero[kk]) {
                                    pass_b[k + kk] = 0;
                                }
                            }
                        }
                        for (; k < batch_size; ++k) {
                            if (!ng_a(k)) {
                                pass_a[k] = 0;
                            }
                            if (!ng_b(k)) {
                                pass_b[k] = 0;
                            }
                        }
                    }
                }
            }
#else
            for (int j = 0; j < batch_size; ++j) {
                auto [a_ok, b_ok] = scalar_pass(j);
                pass_a[j] = a_ok ? 1u : 0u;
                pass_b[j] = b_ok ? 1u : 0u;
            }
#endif

            // (a) Can existing dominate any survivor?
            //     Early-exit: ec + min_dom_cost > cost_slack(max_survivor_cost)
            if (may_a && !existing->dominated) {
                for (int j = 0; j < batch_size; ++j) {
                    if (!pass_a[j]) {
                        continue;
                    }
                    if (batch[j]->dominated) {
                        continue;
                    }
                    if (ec + min_dom_cost_ > cost_slack(batch[j]->cost)) {
                        continue;
                    }
                    ++counters_for(dir).dominance_checks;
                    if (dominates(existing, batch[j], dir)) {
                        batch[j]->dominated = true;
                    }
                }
            }

            // (b) Can any survivor dominate existing? (a) marks only batch
            // labels, so one dominated here was so already.
            if (existing->dominated) {
                if (may_drop) {
                    drops.push_back(static_cast<uint32_t>(ei));
                }
                continue;
            }
            if (!may_b) {
                continue;
            }
            const double ec_slack = cost_slack(ec);

            for (int j = 0; j < batch_size; ++j) {
                if (!pass_b[j]) {
                    continue;
                }
                if (batch[j]->dominated) {
                    continue;
                }
                if (batch[j]->cost + min_dom_cost_ > ec_slack) {
                    continue;
                }
                ++counters_for(dir).dominance_checks;
                if (dominates(batch[j], existing, dir)) {
                    existing->dominated = true;
                    if (existing->extended) {
                        ++counters_for(dir).dominated_after_extension;
                    }
                    if (may_drop) {
                        drops.push_back(static_cast<uint32_t>(ei));
                    }
                    break;  // existing is dominated, move on
                }
            }
        }

        // 4. Insert survivors, the first taking the dropped entries out. If
        //    (a) dominated every survivor, those wait for compact_labels.
        //    eager_dominance checks a survivor against the other buckets of
        //    its vertex first (#222). One it rejects may have dominated
        //    entries in (b): its dominator dominates them too.
        for (int i = 0; i < batch_size; ++i) {
            [[maybe_unused]] NgKey new_ng{};
            if constexpr (has_ng_) {
                // set for every label (a) left undominated
                for (std::size_t w = 0; w < kNgWords; ++w) {
                    detail::NgKeyTraits<NgKey>::set_word(new_ng, w, batch_ng[w][i]);
                }
            }
            if (batch[i]->dominated ||
                (eager_dominance_active() &&
                 dominated_at_vertex(batch[i], target_bi, dir, bl, new_ng))) {
                release_label(batch[i], dir);
                continue;
            }
            place_label(bl, target_bi, batch[i], drops);
            drops.clear();
            if (eager_dominance_active()) {
                drop_dominated_at_vertex(batch[i], target_bi, dir, bl, live_bi, new_ng);
            }
            ++label_count;
            ++counters_for(dir).non_dominated_labels;
            if (dir == Direction::Forward) {
                ++fw_counters_.label_count;
            } else {
                ++bw_counters_.label_count;
            }
            inserted = true;
        }
    }

    /// Whether bucket bi is in SCC scc_id of dir's SCC graph.
    bool in_scc(int bi, Direction dir, int scc_id) const {
        const auto& bucket_scc =
            (dir == Direction::Forward) ? fw_bucket_scc_id_ : bw_bucket_scc_id_;
        return bucket_scc[bi] == scc_id;
    }

    /// Whether process_batch must sort buf, with skip_batch_sorts (#352): not
    /// when it is in bucket order, nor when every label is at another vertex.
    /// Each is then a group of its own, and the groups' order does not matter,
    /// as an insertion reads and changes only its own vertex's buckets.
    bool batch_needs_sort(const Label<Pack>* const* buf, int n, Direction dir) {
        if (std::is_sorted(buf, buf + n, [](const Label<Pack>* a, const Label<Pack>* b) {
                return a->bucket < b->bucket;
            })) {
            return false;
        }
        auto& dc = counters_for(dir);
        if (std::cmp_less(dc.batch_at_vertex.size(), pv_.n_vertices)) {
            dc.batch_at_vertex.resize(pv_.n_vertices, 0);
        }
        const uint64_t id = ++dc.batch_id;
        return std::any_of(buf, buf + n, [&](const Label<Pack>* L) {
            return std::exchange(dc.batch_at_vertex[L->vertex], id) == id;
        });
    }

    /// Groups a flat buffer of labels by target bucket, dispatches
    /// single-label groups to try_insert_label, multi-label groups
    /// to batch_try_insert. Sets `changed` when it inserts a label into a
    /// bucket of SCC scc_id, which process_scc must then pass over again.
    void process_batch(Label<Pack>** buf, int n, Direction dir, BucketLabels& bl, int& label_count,
                       bool& changed, int live_bi, int scc_id) {
        if (n <= 0) {
            return;
        }

        // Sort by target bucket index.
        if (!mode_opts_.skip_batch_sorts || batch_needs_sort(buf, n, dir)) {
            std::sort(buf, buf + n, [](const Label<Pack>* a, const Label<Pack>* b) {
                return a->bucket < b->bucket;
            });
        }

        // Scan for groups with the same target bucket.
        int group_start = 0;
        while (group_start < n) {
            int target_bi = buf[group_start]->bucket;
            int group_end = group_start + 1;
            while (group_end < n && buf[group_end]->bucket == target_bi) {
                ++group_end;
            }

            int group_size = group_end - group_start;
            bool inserted = false;
            if (group_size == 1) {
                // Single label — use existing path.
                if (try_insert_label(buf[group_start], target_bi, dir, bl, label_count, live_bi)) {
                    inserted = true;
                } else {
                    release_label(buf[group_start], dir);
                }
            } else {
                // Multi-label group — fused dominance.
                batch_try_insert(buf + group_start, group_size, target_bi, dir, bl, label_count,
                                 inserted, live_bi);
            }
            if (inserted && in_scc(target_bi, dir, scc_id)) {
                changed = true;
            }

            group_start = group_end;
        }
    }

    /// True when a bucket of scc_bs holds a label process_scc would still
    /// extend: not extended, not dominated, on its side of the midpoint.
    bool has_unextended_label(const std::vector<int>& scc_bs, Direction dir,
                              const BucketLabels& bl) const {
        const double mid = label_limit(dir);
        for (int bi : scc_bs) {
            if (closed_to(dir).test(bi)) {
                continue;
            }
            for (const auto* label : bl.at(bi).labels) {
                if (!label->extended && !label->dominated && !past_mid(label, dir, mid)) {
                    return true;
                }
            }
        }
        return false;
    }

    void process_scc(int scc_id, Direction dir, const std::vector<std::vector<int>>& scc_buckets,
                     BucketLabels& bl) {
        const auto& scc_bs = scc_buckets[scc_id];
        if (scc_bs.empty()) {
            return;
        }

        const bool enumerating = (opts_.stage == Stage::Enumerate);
        // Labels of this SCC's earlier passes in a balanced solve, so that
        // scc_label_cap() holds over all of them.
        auto& earlier = scc_labels_[dir == Direction::Backward ? 1 : 0];
        int label_count = earlier.empty() ? 0 : earlier[scc_id];
        auto& dc = counters_for(dir);
        // The bidir cutoff: labels past it are left unextended.
        const double mid = label_limit(dir);
        // Only forward labels are left out: a backward one is the partner.
        const bool cross = crossing_ && dir == Direction::Forward;

        // Completion-bound pruning (completion_prune, #318); Enumerate has
        // its own below. Forward after backward, by what the backward labels
        // leave possible (completion_from_backward, #376).
        const auto& completion = prune_completion(dir);
        const bool use_completion_prune = prune_by_completion_ && !completion.empty();
        // The same before the label is built (early_completion_prune, #374).
        const bool prune_early = use_completion_prune && opts_.early_completion_prune;

        // Backward labels that nothing reads (drop_below_midpoint, #350).
        const bool drop_below = dir == Direction::Backward && drop_below_midpoint_active();

        // The arcs of the bucket at hand, made once for all its labels.
        std::vector<BucketArc>& arcs = scratch_bucket_arcs_[dir == Direction::Backward ? 1 : 0];

        // Another pass only when one put a label into a bucket of this SCC: a
        // pass extends only this SCC's labels, so a label inserted elsewhere
        // would give it nothing to do. An acyclic grid's SCCs (acyclic_steps)
        // thus take one pass each.
        bool changed = true;
        while (changed) {
            changed = false;
            ++dc.scc_passes;
            for (int bi : scc_bs) {
                if (closed_to(dir).test(bi)) {
                    continue;
                }

                // Without a column the walk reads none; with one it stays put.
                const auto& bucket_labels = bl.at(bi).labels;
                int n_labels = static_cast<int>(bucket_labels.size());
                bool have_arcs = false;
                // Every check that may end the passes runs here, before a
                // chunk of labels, and none in the loop over them. Ended, the
                // later buckets' first checks end their walks too.
                for (int chunk = 0; chunk < n_labels; chunk += kLabelChunk) {
                    if (passes_must_end(dir, label_count)) {
                        break;
                    }
                    const int chunk_end = std::min(chunk + kLabelChunk, n_labels);
                    for (int li = chunk; li < chunk_end; ++li) {
                        auto* label = bucket_labels[li];
                        if (label->extended || label->dominated) {
                            continue;
                        }

                        if (past_mid(label, dir, mid)) {
                            continue;
                        }

                        if (enumerating) {
                            // Completion-bound pruning on label before extending
                            auto& comp =
                                (dir == Direction::Forward) ? fw_completion_ : bw_completion_;
                            if (!comp.empty() && comp[bi] < INF &&
                                label->cost + comp[bi] >= opts_.theta) {
                                label->extended = true;
                                continue;
                            }
                        } else {
                            // eager_dominance compared L with every label at its
                            // vertex when the later of the two was inserted (#222).
                            if (!eager_dominance_active() &&
                                dominated_in_adjacent_buckets(label, bi, dir, bl)) {
                                label->dominated = true;
                                continue;
                            }
                            // Completion-bound pruning: pre_filter dropped most
                            // such labels at birth, but not warm ones nor the
                            // start label.
                            if (use_completion_prune && completion[bi] < INF &&
                                label->cost + completion[bi] >= opts_.theta) {
                                label->extended = true;
                                continue;
                            }
                        }

                        // A depot tour is single (#123): a label back at the depot
                        // is a finished path, not a start for another trip. Only
                        // symmetric mode has bucket arcs out of a depot.
                        if (pv_.source == pv_.sink && label->vertex == pv_.source &&
                            !never_left(label, pv_.source)) {
                            label->extended = true;
                            continue;
                        }

                        // Exact completion bound pruning (§5): discard fw labels
                        // past q* that have no θ-compatible bw label.
                        // Skipped in parallel mode since bw labels aren't available yet.
                        const bool prune_past_mid = opts_.bidirectional && !opts_.symmetric &&
                                                    !enumerating && !parallel_ &&
                                                    dir == Direction::Forward;

                        // Extend along bucket arcs
                        if (!have_arcs) {
                            collect_bucket_arcs(bi, dir, arcs);
                            have_arcs = true;
                        }

                        // Jump arcs (paper §4.1): extend with resource boost
                        // Boost: fw → max(q, lb of jump bucket)
                        //        bw → min(q, bucket_top of jump bucket)
                        const auto jarcs = std::as_const(jump_arc_table(dir)).arcs(bi);

                        // Gate: use batch path when enough arcs to amortize overhead
                        // and in Exact stage (Heuristic/Enumerate have trivial or no
                        // dominance).
                        const bool use_batch =
                            (arcs.size() + jarcs.size()) >= 4 && opts_.stage == Stage::Exact;

                        // The arcs warm injection extended this label along: its
                        // child there stands for the one made here, which would
                        // be a second label of the same walk (#275). On a Pareto
                        // front of jump arcs the injection took one of several,
                        // so labelling takes them all, and select_distinct drops
                        // the repeats.
                        const bool warm = dir == Direction::Forward && is_warm_parent(label);
                        const bool warm_jumps =
                            warm && !multi_jump_front_[0].load(std::memory_order_relaxed);
                        // Arcs that get no label here: those, and with cross_join
                        // the ones the join takes this label across.
                        auto left_out = [&](int arc_id, bool warm_arcs) {
                            return (warm_arcs && warm_extended(label, arc_id)) ||
                                   (cross && crosses(label, arc_id));
                        };

                        // Whether pre_filter would drop the label this bucket or jump
                        // arc makes by completion bound, asked before it is built
                        // (#374). The label lands in to_bucket or past it, where the
                        // bound is no lower (completion_bounds_pass ends with a sweep
                        // over each vertex), and costs no less than this sum, added up
                        // in extend_label's order: rounding too leaves true here true
                        // there, but where the bound from the arcs is INF. Such a label
                        // is a dead end by the arcs, which pre_filter may keep and
                        // nothing needs. (take_partner_completion()'s bound can be
                        // lower there than in to_bucket, whose own holds all the same:
                        // it is the larger of two that each cover the later buckets.)
                        // A jump bucket's own bound would not do for the sum: it has
                        // the arc in it.
                        auto over_bound = [&](const auto& arc) {
                            const double rest = rest_after(completion, arc.to_bucket);
                            return rest < INF && label->cost + arc.cost + rest >= opts_.theta;
                        };

                        // Pre-filter lambda shared by both paths: applies midpoint and
                        // completion-bound pruning on a freshly extended label, and
                        // gives one it prunes back to the pool. Forced inline: it
                        // runs on every extension, and in the loop over chunks
                        // GCC leaves it out of line, at 5% more instructions a
                        // solve (#325).
                        auto pre_filter = [&](Label<Pack>* new_label)
                                              __attribute__((always_inline)) -> bool {
                            if (!new_label) {
                                return false;
                            }
                            bool keep = true;
                            if ((drop_below && under_window(new_label->q[0], mid)) ||
                                (prune_past_mid && past_mid(new_label, dir, mid) &&
                                 !has_compatible_opposite(new_label, opts_.theta))) {
                                keep = false;
                            } else if (use_completion_prune) {
                                const double rest = rest_after(completion, new_label->bucket);
                                if (rest < INF && new_label->cost + rest >= opts_.theta) {
                                    keep = false;
                                }
                            }
                            if (!keep) {
                                release_label(new_label, dir);
                            }
                            return keep;
                        };

                        if (use_batch) {
                            // Batch path: collect all extended labels, then do fused
                            // dominance per target bucket.
                            Label<Pack>* batch_buf[128];
                            int batch_n = 0;

                            for (const auto& ba : arcs) {
                                if ((prune_early && over_bound(ba)) || left_out(ba.arc_id, warm)) {
                                    continue;
                                }
                                auto* L = extend_label(label, ba, dir);
                                if (!pre_filter(L)) {
                                    continue;
                                }
                                batch_buf[batch_n++] = L;
                                if (batch_n == 128) {
                                    process_batch(batch_buf, batch_n, dir, bl, label_count, changed,
                                                  bi, scc_id);
                                    batch_n = 0;
                                }
                            }

                            for (const auto& ja : jarcs) {
                                if ((prune_early && over_bound(ja)) ||
                                    left_out(ja.arc_id, warm_jumps)) {
                                    continue;
                                }
                                auto* L = extend_label(label, ja, dir);
                                if (!pre_filter(L)) {
                                    continue;
                                }
                                batch_buf[batch_n++] = L;
                                if (batch_n == 128) {
                                    process_batch(batch_buf, batch_n, dir, bl, label_count, changed,
                                                  bi, scc_id);
                                    batch_n = 0;
                                }
                            }

                            // Flush remaining
                            if (batch_n > 0) {
                                process_batch(batch_buf, batch_n, dir, bl, label_count, changed, bi,
                                              scc_id);
                            }
                        } else {
                            // Original sequential path (unchanged).
                            auto try_insert = [&](Label<Pack>* new_label) {
                                if (!pre_filter(new_label)) {
                                    return;
                                }
                                if (try_insert_label(new_label, new_label->bucket, dir, bl,
                                                     label_count, bi)) {
                                    if (in_scc(new_label->bucket, dir, scc_id)) {
                                        changed = true;
                                    }
                                } else {
                                    release_label(new_label, dir);
                                }
                            };

                            for (const auto& ba : arcs) {
                                if (!(prune_early && over_bound(ba)) &&
                                    !left_out(ba.arc_id, warm)) {
                                    try_insert(extend_label(label, ba, dir));
                                }
                            }

                            for (const auto& ja : jarcs) {
                                if (!(prune_early && over_bound(ja)) &&
                                    !left_out(ja.arc_id, warm_jumps)) {
                                    try_insert(extend_label(label, ja, dir));
                                }
                            }
                        }

                        label->extended = true;
                    }
                }
            }
            if (passes_must_end(dir, label_count)) {
                break;
            }
        }
        // Asked to stop (#325), it leaves this SCC neither sorted nor
        // compacted nor in c_best: the solve then only reads the labels at the
        // sink, and drops them all.
        if (interrupted()) {
            return;
        }
        if (!earlier.empty()) {
            earlier[scc_id] = label_count;
        }
        // The cap counts labels inserted downstream too, so it truncated the
        // solve only if it left a label here that the passes would extend.
        // Only scc_label_cap() and max_label_bytes set label_cap_hit_
        // (label_cap_hit()): the enumeration caps already clear enum_complete_.
        // Memory is asked for by itself, so a solve both caps stop reports the
        // memory one: a pool never shrinks while a solve labels, so where the
        // cap ended the passes it still holds.
        const bool over_memory = opts_.max_label_bytes > 0 && over_label_memory(dir);
        if ((label_count >= scc_label_cap() || over_memory) &&
            has_unextended_label(scc_bs, dir, bl)) {
            label_cap_hit_.store(true, std::memory_order_relaxed);
            if (over_memory) {
                memory_cap_hit_.store(true, std::memory_order_relaxed);
            }
            if (enumerating) {
                enum_complete_.store(false, std::memory_order_relaxed);
            }
        }

        // Enumerate appends labels unsorted (try_insert_label), but the
        // concatenation stops a bucket at its first label over theta: sort
        // them by cost here, and the compaction rebuilds the SoA to match.
        if (enumerating) {
            for (int bi : scc_bs) {
                if (BucketColumn* col = bl.find(bi)) {
                    std::ranges::stable_sort(col->labels, {}, &Label<Pack>::cost);
                }
            }
        }

        // Batch compaction: physically remove dominated labels at SCC boundary
        compact_labels(bl, scc_bs);

        update_c_best(scc_id, dir, scc_buckets, bl);
    }

    // ── c_best update ──

    void update_c_best(int scc_id, Direction dir, const std::vector<std::vector<int>>& scc_buckets,
                       const BucketLabels& bl) {
        const auto& scc_bs = scc_buckets[scc_id];

        // First pass: c_best from labels in bucket. compact_labels() runs
        // immediately before update_c_best at the SCC boundary, so every
        // entry in a bucket's labels is guaranteed non-dominated and the
        // parallel cost SoA, its costs, is the authoritative view.
        for (int bi : scc_bs) {
            const auto& bucket_costs = bl.at(bi).costs;
            const std::size_t n = bucket_costs.size();
            double best = INF;
            std::size_t i = 0;
#ifdef BGSPPRC_HAS_SIMD
            namespace stdx = std::experimental;
            using simd_d = stdx::native_simd<double>;
            constexpr std::size_t W = simd_d::size();
            if (n >= W) {
                simd_d best_vec(INF);
                for (; i + W <= n; i += W) {
                    simd_d v(bucket_costs.data() + i, stdx::element_aligned);
                    best_vec = stdx::min(best_vec, v);
                }
                best = stdx::hmin(best_vec);
            }
#endif
            for (; i < n; ++i) {
                if (bucket_costs[i] < best) {
                    best = bucket_costs[i];
                }
            }
            if (dir == Direction::Forward) {
                c_best_[bi] = best;
            } else {
                bw_c_best_[bi] = best;
            }
        }

        if (mode_opts_.scc_c_best) {
            propagate_scc_c_best(scc_bs, dir);
            return;
        }

        // Second pass: propagate — only vertices in this SCC
        auto& scc_verts = (dir == Direction::Forward) ? fw_scc_vertices_ : bw_scc_vertices_;
        auto& bucket_scc = (dir == Direction::Forward) ? fw_bucket_scc_id_ : bw_bucket_scc_id_;

        for (int v : scc_verts[scc_id]) {
            auto [start, end] = vertex_bucket_range(v);
            auto& nb = vertex_n_buckets_[v];

            if (dir == Direction::Forward) {
                for (int k0 = 0; k0 < nb[0]; ++k0) {
                    for (int k1 = 0; k1 < nb[1]; ++k1) {
                        int bi = start + k0 * nb[1] + k1;
                        if (bucket_scc[bi] != scc_id) {
                            continue;
                        }
                        if (k0 > 0) {
                            int prev = start + (k0 - 1) * nb[1] + k1;
                            c_best_[bi] = std::min(c_best_[bi], c_best_[prev]);
                        }
                        if (k1 > 0) {
                            int prev = start + k0 * nb[1] + (k1 - 1);
                            c_best_[bi] = std::min(c_best_[bi], c_best_[prev]);
                        }
                    }
                }
                double vmin = INF;
                for (int bi = start; bi < end; ++bi) {
                    vmin = std::min(vmin, c_best_[bi]);
                }
                vertex_min_c_best_[v] = vmin;
            } else {
                for (int k0 = nb[0] - 1; k0 >= 0; --k0) {
                    for (int k1 = nb[1] - 1; k1 >= 0; --k1) {
                        int bi = start + k0 * nb[1] + k1;
                        if (bucket_scc[bi] != scc_id) {
                            continue;
                        }
                        if (k0 + 1 < nb[0]) {
                            int next = start + (k0 + 1) * nb[1] + k1;
                            bw_c_best_[bi] = std::min(bw_c_best_[bi], bw_c_best_[next]);
                        }
                        if (k1 + 1 < nb[1]) {
                            int next = start + k0 * nb[1] + (k1 + 1);
                            bw_c_best_[bi] = std::min(bw_c_best_[bi], bw_c_best_[next]);
                        }
                    }
                }
                double vmin = INF;
                for (int bi = start; bi < end; ++bi) {
                    vmin = std::min(vmin, bw_c_best_[bi]);
                }
                vertex_min_bw_c_best_[v] = vmin;
            }
        }
    }

    /// update_c_best's second pass with Options::scc_c_best (#339): reads the
    /// SCC's own buckets and their neighbours, not every bucket of its
    /// vertices. An SCC lists its buckets in index order, which within a
    /// vertex is the order of the full walk. A bucket's c_best is INF from
    /// reset_c_best() until its own SCC sets it for good, so the running
    /// vertex minimum equals the minimum over all the vertex's buckets.
    /// Except in a balanced solve (Options::balance_midpoint), which passes
    /// over an SCC again at each step and sets its c_best anew: that may rise
    /// where a label left for a dominator that costs more, and the running
    /// minimum then stays below the full walk's. It is read only as a lower
    /// bound, so that may cost work, never a path.
    void propagate_scc_c_best(const std::vector<int>& scc_bs, Direction dir) {
        const bool fw = dir == Direction::Forward;
        std::vector<double>& best = fw ? c_best_ : bw_c_best_;
        std::vector<double>& vertex_min = fw ? vertex_min_c_best_ : vertex_min_bw_c_best_;
        const int step = fw ? -1 : 1;  // to the neighbour labelled no later
        const auto update = [&](int bi) {
            const int v = buckets_[bi].vertex;
            const auto& nb = vertex_n_buckets_[v];
            const int offset = bi - vertex_bucket_start_[v];
            const int k0 = offset / nb[1];
            const int k1 = offset % nb[1];
            double c = best[bi];
            if (k0 + step >= 0 && k0 + step < nb[0]) {
                c = std::min(c, best[bi + step * nb[1]]);
            }
            if (k1 + step >= 0 && k1 + step < nb[1]) {
                c = std::min(c, best[bi + step]);
            }
            best[bi] = c;
            vertex_min[v] = std::min(vertex_min[v], c);
        };
        if (fw) {
            std::ranges::for_each(scc_bs, update);
        } else {
            std::ranges::for_each(scc_bs | std::views::reverse, update);
        }
    }

    double completion_bound(int bi) const { return c_best_[bi]; }

    // ── Bounds for arc elimination (#111) ──
    //
    // In bidir, the last solve extended fw labels only up to its midpoint and
    // bw labels only down from it. c_best(b) bounds the cost to b of a path
    // only when every label of that path before b was extended: when all of
    // b lies at or below the midpoint. bw_c_best is the mirror image. Past
    // that, fall back on the completion bound of the opposite direction,
    // which covers every path.
    //
    // With a caller's filter it covers a path only from the path's own bucket
    // in that direction (#317). A path of load T under the capacity Q has a
    // backward load Q - T above its forward one at every vertex, and the
    // filtered backward table may keep its arcs there alone: not at its
    // forward bucket, nor at one between. So from a forward bucket the bound
    // on the prefix is the least over the vertex's later buckets, and from a
    // backward one that on the suffix the least over the earlier ones. Both
    // are the vertex's least, at its last or first bucket, as the completion
    // bounds cover the jumps between its buckets.

    /// bw_completion_ for a path through bucket bi in either direction. In
    /// bidir only.
    double prefix_completion(int bi) const {
        return bw_completion_[bucket_arc_filter_
                                  ? vertex_bucket_range(buckets_[bi].vertex).second - 1
                                  : bi];
    }

    /// fw_completion_ for a path through bucket bi in either direction.
    double suffix_completion(int bi) const {
        return fw_completion_[bucket_arc_filter_ ? vertex_bucket_range(buckets_[bi].vertex).first
                                                 : bi];
    }

    /// Lower bound on the cost source → b of any path through bucket b.
    double fw_prefix_bound(int bi) const {
        if (!opts_.bidirectional || buckets_[bi].ub[0] <= labelled_mid_) {
            return c_best_[bi];
        }
        return std::min(c_best_[bi], prefix_completion(bi));
    }

    /// Lower bound on the cost b → sink of any path through bucket b. Reads
    /// bw_c_best from before the bw post-pass prune, which drops bw labels by
    /// fw c_best and so only by the prefixes labelled up to the midpoint.
    double bw_suffix_bound(int bi) const {
        const auto& b = buckets_[bi];
        if (!opts_.symmetric && b.lb[0] >= labelled_mid_) {
            return bw_c_best_bound_[bi];
        }
        return std::min(bw_c_best_bound_[bi], suffix_completion(bi));
    }

    /// True when bounds a + b on the two parts of a path exceed theta. An
    /// INF part means no such path; it exceeds even against a NEG_INF one,
    /// whose sum is NaN (#115).
    static bool bound_exceeds(double a, double b, double theta) {
        return a >= INF || b >= INF || a + b > theta + EPS;
    }

    /// The least a path pays past an arc that leads to bucket `to`: that
    /// bucket's completion bound, or nothing where the arc ends the path
    /// (kPathEnd). The depot's own bound is over the tours a label yet to
    /// leave can make, so it may be far below 0 (#390).
    [[nodiscard]] double rest_after(const std::vector<double>& completion, int to) const {
        const bool ends = tours_end_at_depot_ && buckets_[to].vertex == shared_depot_;
        return ends ? 0.0 : completion[to];
    }

    /// True when no path of cost within theta uses bucket arc ba out of bi.
    bool arc_bound_exceeds(int bi, const BucketArc& ba, Direction dir, double theta) const {
        if (dir == Direction::Forward) {
            return bound_exceeds(fw_prefix_bound(bi),
                                 ba.cost + rest_after(fw_completion_, ba.to_bucket), theta);
        }
        return bound_exceeds(bw_suffix_bound(bi),
                             ba.cost + rest_after(bw_completion_, ba.to_bucket), theta);
    }

    /// Per arc, the least value arc_bound_exceeds compares with theta over the
    /// arc's bucket arcs in `dir`; INF where each exceeds any theta, or none
    /// is left.
    [[nodiscard]] std::vector<double> least_arc_bounds(Direction dir) const {
        const bool fw = dir == Direction::Forward;
        const auto& completion = fw ? fw_completion_ : bw_completion_;
        std::vector<double> least(static_cast<std::size_t>(pv_.n_arcs), INF);
        for (int bi = 0; bi < n_buckets(); ++bi) {
            const double here = fw ? fw_prefix_bound(bi) : bw_suffix_bound(bi);
            if (here >= INF) {
                continue;
            }
            for_each_live_arc(bi, dir, [&](const BucketArc& ba, const detail::VertexArc&) {
                const double rest = ba.cost + rest_after(completion, ba.to_bucket);
                if (rest < INF) {
                    least[ba.arc_id] = std::min(least[ba.arc_id], here + rest);
                }
            });
        }
        return least;
    }

    /// Throws for a pack whose labels bound no part of a path (path_bounds()).
    void check_labels_bound_paths() const {
        if constexpr (Pack::size > 0) {
            if (pack_.min_domination_cost() < 0.0) {
                throw std::invalid_argument(
                    "BucketGraph: path bounds need a pack with min_domination_cost() >= 0");
            }
        }
    }

    /// True when the last solve left a label at both ends of every path using
    /// an arc from bi into arr_bi in direction dir: the arc crosses the
    /// midpoint. Only then can label-based elimination rule the arc out.
    bool labels_cover_arc(int bi, int arr_bi, Direction dir) const {
        if (dir == Direction::Forward) {
            return buckets_[bi].ub[0] <= labelled_mid_ && buckets_[arr_bi].lb[0] >= labelled_mid_;
        }
        return buckets_[bi].lb[0] >= labelled_mid_ && buckets_[arr_bi].ub[0] <= labelled_mid_;
    }

    // ── Completion bound computation (cost-to-go) ──

    /// The target of a completion edge that ends the path, which leads to no
    /// bucket: what is left after it costs 0 (for_each_completion_edge).
    /// Equal to CompletionScratch::parent's "none", so no cycle goes over it.
    static constexpr int kPathEnd = -1;

    /// Calls f(to, cost, resource) for each move of a label out of bucket bi
    /// that the completion bounds cover: its bucket arcs, with the arc's main
    /// resource consumption, and the jumps to the next bucket of its vertex,
    /// with cost 0 and resource nullptr. Use the resource pointer only
    /// during the call. Bound by the jumps here and not only in the
    /// within-vertex pass after the SCCs: once elimination took arc a out of
    /// bi, bi reaches a only by a jump arc (#115). The SCC graph has these
    /// edges, so that bucket is final or in bi's SCC.
    ///
    /// A self-loop arc (to bi's own vertex) the pack refuses at that vertex
    /// is left out (self_loop_refused_, #246): no label takes it, and as a
    /// negative edge it would only weaken the bounds, to NEG_INF where it
    /// consumes no main resource. compute_sccs keeps it, which at most
    /// makes an SCC coarser (any partition the SCC order respects gives
    /// valid bounds): with a non-negative consumption it changes none, as
    /// its target is a bucket of the same vertex at or past bi in the
    /// direction, which bi's jumps reach anyway.
    ///
    /// In symmetric mode an arc into the depot has kPathEnd for `to` (#388):
    /// the tour is finished there and nothing is left to pay, where the depot
    /// bucket's own bound is that of a label yet to leave, over whole tours.
    /// Not in a graph with a loop at the depot (tours_end_at_depot_): a label
    /// that took only such loops has not left yet (never_left) and goes on, and
    /// as the join's partner, mirrored, it adds them after the arc into the
    /// depot. There that arc leads to the depot's bucket, whose bound covers
    /// both. compute_sccs keeps the arcs that end the path, as the labelling's
    /// order needs them; that again only makes an SCC coarser, and
    /// completion_bounds_pass splits one that would get the lap bound
    /// (split_at_path_ends). It goes by opts_.symmetric, not by the mode in
    /// force: a symmetric graph labelled forward only (#277) has the depot's
    /// arcs and single tours all the same.
    template <typename F>
    void for_each_completion_edge(int bi, Direction dir, F&& f) const {
        [[maybe_unused]] int refused_vertex = -1;
        if constexpr (may_refuse_self_loops_) {
            const int v = buckets_[bi].vertex;
            if (self_loop_refused_[v] != 0) {
                refused_vertex = v;
            }
        }
        for_each_live_arc(bi, dir, [&](const BucketArc& ba, const detail::VertexArc& va) {
            if constexpr (may_refuse_self_loops_) {
                if (va.to_vertex == refused_vertex) {
                    return;
                }
            }
            const bool ends = tours_end_at_depot_ && va.to_vertex == shared_depot_;
            f(ends ? kPathEnd : ba.to_bucket, ba.cost, va.d.data());
        });
        const CompletionJumps next = completion_jumps(bi, dir);
        for (int j = 0; j < next.n_jumps; ++j) {
            f(next.jumps[j], 0.0, nullptr);
        }
    }

    /// The targets of the edges for_each_completion_edge walks, one at a time
    /// (next_completion_target()): the SCC graph is these same edges
    /// (compute_sccs).
    struct CompletionTargets {
        std::span<const std::uint64_t> live;      // the bucket's mask
        std::span<const detail::VertexArc> arcs;  // its vertex's
        BucketTargets targets;
        std::size_t word = 0;    // rest is what is left of live[word]
        std::uint64_t rest = 0;  // the arcs not asked for yet
        std::array<int, 2> jumps{};
        int n_jumps = 0;
        int jump = 0;  // the next of jumps, once the arcs are through
    };

    /// Bucket bi's targets in dir from the k-th on.
    [[nodiscard]] CompletionTargets completion_targets(int bi, Direction dir, int k) const {
        const CompletionJumps next = completion_jumps(bi, dir);
        CompletionTargets t{.live = live_mask(bi, dir),
                            .arcs = bucket_arc_table(dir).arcs(buckets_[bi].vertex),
                            .targets = bucket_targets(bi, dir),
                            .jumps = next.jumps,
                            .n_jumps = next.n_jumps};
        for (; t.word < t.live.size(); ++t.word) {
            const int n = std::popcount(t.live[t.word]);
            if (k < n) {
                t.rest = t.live[t.word];
                for (; k > 0; --k) {
                    t.rest &= t.rest - 1;
                }
                return t;
            }
            k -= n;
        }
        t.jump = k;
        return t;
    }

    /// The next target of t, or -1 past the last.
    [[nodiscard]] int next_completion_target(CompletionTargets& t, Direction dir) const {
        while (t.rest == 0 && t.word < t.live.size()) {
            if (++t.word < t.live.size()) {
                t.rest = t.live[t.word];
            }
        }
        if (t.rest != 0) {
            const int i = static_cast<int>(t.word * 64) + std::countr_zero(t.rest);
            t.rest &= t.rest - 1;
            return target_of(t.targets, i, t.arcs[i], dir);
        }
        return t.jump < t.n_jumps ? t.jumps[t.jump++] : -1;
    }

    /// The jumps to the next bucket of bi's vertex in dir.
    struct CompletionJumps {
        std::array<int, 2> jumps{};  // next bucket in q[0], then in q[1]
        int n_jumps = 0;
    };

    [[nodiscard]] CompletionJumps completion_jumps(int bi, Direction dir) const {
        CompletionJumps edges;
        const int v = buckets_[bi].vertex;
        const int start = vertex_bucket_start_[v];
        const auto& vnb = vertex_n_buckets_[v];
        const int k0 = (bi - start) / vnb[1];
        const int k1 = (bi - start) % vnb[1];
        if (dir == Direction::Forward) {
            if (k0 + 1 < vnb[0]) {
                edges.jumps[edges.n_jumps++] = bi + vnb[1];
            }
            if (k1 + 1 < vnb[1]) {
                edges.jumps[edges.n_jumps++] = bi + 1;
            }
        } else {
            if (k0 > 0) {
                edges.jumps[edges.n_jumps++] = bi - vnb[1];
            }
            if (k1 > 0) {
                edges.jumps[edges.n_jumps++] = bi - 1;
            }
        }
        return edges;
    }

    /// What completion_bounds_pass relaxes for the bounds from the arcs alone:
    /// 0 at the terminal, and every move for_each_completion_edge has.
    struct ArcCompletion {
        const BucketGraph& g;
        Direction dir;

        [[nodiscard]] double seed(int bi) const {
            const int terminal = (dir == Direction::Forward) ? g.pv_.sink : g.pv_.source;
            return g.buckets_[bi].vertex == terminal ? 0.0 : INF;
        }
        template <typename F>
        void for_each_edge(int bi, F&& f) const {
            g.for_each_completion_edge(bi, dir, std::forward<F>(f));
        }
    };

    /// The same for take_partner_completion(), forward: a bucket starts from
    /// the best join of a label in it, and an edge is a move that makes a label.
    struct PartnerCompletion {
        const BucketGraph& g;
        // Whether no bucket past the crossing holds a label but the source's:
        // every arc there is left to the join. A jump arc may land past it, as
        // crosses() goes by the plain landing value. The source's own bound
        // there is never read, as a label past the midpoint skips the prunes,
        // but it is kept a bound.
        bool none_past_crossing;

        [[nodiscard]] double seed(int bi) const {
            const Bucket& b = g.buckets_[bi];
            if (none_past_crossing && b.vertex != g.pv_.source &&
                b.lb[0] > g.cross_limit_[b.vertex]) {
                return INF;
            }
            return g.least_partner_join(bi);
        }
        template <typename F>
        void for_each_edge(int bi, F&& f) const {
            g.for_each_labelled_edge(bi, std::forward<F>(f));
        }
    };

    /// A lower bound on what the join adds to a forward label in bucket bi,
    /// over the arcs it may take one across; 0 at the sink, whose labels are
    /// finished paths. Needs the backward labelling done.
    ///
    /// The join takes a label left unextended across every arc, and with
    /// crossing_ any label across an arc that crosses(). The first is past the
    /// midpoint and no arc here consumes a negative q[0] (least_consumption_in),
    /// so either way the label lands at the midpoint or later, and the backward
    /// labels are read from there on: for the least load in bi that does, by
    /// arrival_bw_c_best(), whose pad is the join's own. It walks the view's
    /// arcs, not bi's bucket arcs, as the join reads no elimination or filter.
    [[nodiscard]] double least_partner_join(int bi) const {
        const Bucket& b = buckets_[bi];
        const int v = b.vertex;
        if (v == pv_.sink) {
            return 0.0;
        }
        const double mid = labelled_mid_;
        const double q_hi = b.ub[0] + join_pad(v, 0, b.ub[0]);
        const bool holds_unextended = q_hi > mid;
        double least = INF;
        for (const int a : adj_.view().outgoing(v)) {
            const int j = pv_.arc_to[a];
            const double d = pv_.arc_resource[0][a];
            const bool joined =
                holds_unextended ||
                (crossing_ && std::max(q_hi + d, pv_.vertex_lb[0][j]) > cross_limit_[j]);
            if (!joined || never_labelled(a) || (j == v && self_loop_refused(v))) {
                continue;
            }
            const double cost =
                (reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a]) + min_dom_cost_;
            if (cost + vertex_min_bw_c_best_[j] >= least) {
                continue;
            }
            std::array<double, 2> q = {b.lb[0], b.lb[1]};
            q[0] = std::max(q[0], mid - d);
            least = std::min(least, cost + arrival_bw_c_best(q, a));
        }
        return least;
    }

    /// Calls f as for_each_completion_edge does, for the moves that make a
    /// forward label out of one in bucket bi: its bucket and jump arcs, unless
    /// no label of bi is extended or each one would cross the midpoint, and the
    /// jumps to the next bucket of its vertex, as a label may land past an
    /// arc's to_bucket. A jump arc leads where a bucket arc of a later bucket
    /// of the vertex does, which bi's jumps reach, so the SCC order holds for
    /// it too. bi's least load decides: its labels have no less
    /// (bucket_axis_offset).
    template <typename F>
    void for_each_labelled_edge(int bi, F&& f) const {
        const Bucket& b = buckets_[bi];
        if (!over_window(b.lb[0], labelled_mid_)) {
            const bool no_loop = self_loop_refused(b.vertex);
            const auto take = [&](const auto& arc, const double* res) {
                const int j = pv_.arc_to[arc.arc_id];
                if ((no_loop && j == b.vertex) ||
                    (crossing_ &&
                     std::max(b.lb[0] + res[0], pv_.vertex_lb[0][j]) > cross_limit_[j])) {
                    return;
                }
                f(arc.to_bucket, arc.cost, res);
            };
            for_each_live_arc(
                bi, Direction::Forward,
                [&](const BucketArc& ba, const detail::VertexArc& va) { take(ba, va.d.data()); });
            for (const auto& ja : fw_jump_arcs_.arcs(bi)) {
                take(ja, ja.resource);
            }
        }
        const CompletionJumps next = completion_jumps(bi, Direction::Forward);
        for (int j = 0; j < next.n_jumps; ++j) {
            f(next.jumps[j], 0.0, nullptr);
        }
    }

    /// Whether the pack refuses the self-loop at v (self_loop_refused_, #246).
    [[nodiscard]] bool self_loop_refused(int v) const {
        if constexpr (may_refuse_self_loops_) {
            return self_loop_refused_[v] != 0;
        } else {
            return false;
        }
    }

    /// Finite completion bounds for an SCC holding a negative cycle (#121);
    /// false, leaving them to NEG_INF, when no main resource bounds the laps.
    ///
    /// Take main resource r. Every arc inside the SCC (into one of its
    /// buckets) must consume d ≥ 0 of it, so λ = min(0, min c/d over those
    /// arcs with d > 0) is finite, and those with d = 0 must cost c ≥ 0. Then
    /// c' = c − λd ≥ 0 inside the SCC: no negative cycle, and Dijkstra
    /// (lap_shortest_paths) gives dist'(b), the cost-to-go with inside arcs
    /// priced c' (arcs out of the SCC keep c, and the completion of their
    /// target).
    ///
    /// A real path from a label at b moves q[r] by at least d along each arc
    /// (forward q' ≥ q + d, backward q' ≤ q − d; window clamps and jumps only
    /// add to that), and its labels stay inside the SCC's buckets until it
    /// leaves. So its inside arcs but the last consume at most
    /// span(b) = max ub − lb(b) forward (ub(b) − min lb backward), EPS more
    /// where a load passes its window by that (over_window), and the last at
    /// most d_max: the last inside arc's target bucket may lie in
    /// the SCC while its label jumps out. Its cost is at least
    /// Σc' + λΣd ≥ dist'(b) + λ (span(b) + d_max), the bound kept. An arc that
    /// ends the path (kPathEnd) starts at a label inside the SCC, whose inside
    /// arcs, the last one too, consume at most span(b): dist' prices it
    /// c − λ d_max, which takes d_max back out (#388). With two main
    /// resources each one gives a valid bound; take the one whose worst
    /// lap term λ (max span + d_max) is smallest in magnitude.
    template <typename Edges>
    bool lap_bounded_completion(int scc, const std::vector<int>& scc_bs,
                                const std::vector<int>& bucket_scc, Direction dir,
                                const Edges& edges, std::vector<double>& completion) {
        const bool fw = (dir == Direction::Forward);

        int best_r = -1;
        double best_lambda = 0.0;
        double best_dmax = 0.0;
        double best_term = NEG_INF;
        double best_lo = INF;
        double best_hi = NEG_INF;
        for (int r = 0; r < n_main_; ++r) {
            bool ok = true;
            double lambda = 0.0;
            double dmax = 0.0;
            double lo = INF;
            double hi = NEG_INF;
            for (int bi : scc_bs) {
                if (!ok) {
                    break;
                }
                lo = std::min(lo, buckets_[bi].lb[r]);
                hi = std::max(hi, buckets_[bi].ub[r]);
                edges.for_each_edge(bi, [&](int to, double cost, const double* res) {
                    if (res == nullptr || to == kPathEnd || bucket_scc[to] != scc) {
                        return;
                    }
                    const double d = res[r];
                    if (d > 0.0) {
                        lambda = std::min(lambda, cost / d);
                        dmax = std::max(dmax, d);
                    } else if (d < 0.0 || cost < 0.0) {
                        ok = false;
                    }
                });
            }
            if (!ok) {
                continue;
            }
            const double term = lambda * (hi - lo + dmax);
            if (term > best_term) {
                best_r = r;
                best_lambda = lambda;
                best_dmax = dmax;
                best_term = term;
                best_lo = lo;
                best_hi = hi;
            }
        }
        if (best_r < 0) {
            return false;
        }

        lap_shortest_paths(scc, scc_bs, bucket_scc, dir, edges, best_r, best_lambda, best_dmax,
                           completion);
        for (int bi : scc_bs) {
            if (completion[bi] < INF) {
                const double span =
                    fw ? best_hi - buckets_[bi].lb[best_r] : buckets_[bi].ub[best_r] - best_lo;
                completion[bi] += best_lambda * (span + EPS + best_dmax);
            }
        }
        return true;
    }

    /// compute_completion_bounds' scratch for one direction (#257).
    struct CompletionScratch {
        // lap_shortest_paths'. lap_local maps a bucket to its index in the
        // SCC, -1 outside a call.
        std::vector<int> lap_local;
        std::vector<int> lap_rev_start;
        std::vector<int> lap_rev_fill;
        std::vector<std::pair<int, double>> lap_rev;
        std::vector<double> lap_dist;
        std::vector<char> lap_settled;
        // The predecessor graph (each bucket's parent and the cost of the
        // edge to it) and parent_cycle's walk marks (a walk id per bucket;
        // walk only grows, so no reset).
        std::vector<int> parent;
        std::vector<double> parent_cost;
        std::vector<std::int64_t> mark;
        std::int64_t walk = 0;
    };

    /// dist'(b) for lap_bounded_completion: the cost-to-go from b with arcs
    /// inside the SCC priced c' = c − λ·d[r] ≥ 0 and arcs out of it at c plus
    /// their target's completion, which is settled (a later SCC in the
    /// topological order), and those that end the path at c − λ·dmax. Each
    /// bucket is seeded with its best exit or its edges' own seed (0 at the
    /// terminal), then Dijkstra runs over the reversed inside arcs: c' ≥ 0
    /// makes that exact in O(E log V), where Bellman-Ford took |SCC| passes
    /// over every arc and was most of compute_completion_bounds (#121). c' is
    /// clamped at 0, so a rounding-level negative c' cannot reopen a settled
    /// bucket; the bound moves by that rounding only.
    template <typename Edges>
    void lap_shortest_paths(int scc, const std::vector<int>& scc_bs,
                            const std::vector<int>& bucket_scc, Direction dir, const Edges& edges,
                            int r, double lambda, double dmax, std::vector<double>& completion) {
        const int n = static_cast<int>(scc_bs.size());
        auto& s = completion_scratch(dir);
        if (s.lap_local.size() != buckets_.size()) {
            s.lap_local.assign(buckets_.size(), -1);
        }
        for (int i = 0; i < n; ++i) {
            s.lap_local[scc_bs[i]] = i;
        }

        // Reversed inside arcs as CSR: for inside target t, the (source,
        // c') pairs of the arcs into it. Exits seed the source's distance.
        s.lap_rev_start.assign(n + 1, 0);
        s.lap_rev.clear();
        s.lap_dist.resize(n);
        for (int i = 0; i < n; ++i) {
            const int bi = scc_bs[i];
            s.lap_dist[i] = edges.seed(bi);
            edges.for_each_edge(bi, [&](int to, double cost, const double*) {
                if (to == kPathEnd) {
                    s.lap_dist[i] = std::min(s.lap_dist[i], cost - (lambda * dmax));
                } else if (bucket_scc[to] == scc) {
                    ++s.lap_rev_start[s.lap_local[to] + 1];
                } else if (completion[to] < INF) {
                    s.lap_dist[i] = std::min(s.lap_dist[i], cost + completion[to]);
                }
            });
        }
        for (int i = 0; i < n; ++i) {
            s.lap_rev_start[i + 1] += s.lap_rev_start[i];
        }
        s.lap_rev.resize(s.lap_rev_start[n]);
        s.lap_rev_fill.assign(s.lap_rev_start.begin(), s.lap_rev_start.end() - 1);
        for (int i = 0; i < n; ++i) {
            edges.for_each_edge(scc_bs[i], [&](int to, double cost, const double* res) {
                if (to == kPathEnd || bucket_scc[to] != scc) {
                    return;
                }
                const double c = (res != nullptr) ? cost - lambda * res[r] : cost;
                s.lap_rev[s.lap_rev_fill[s.lap_local[to]]++] = {i, std::max(0.0, c)};
            });
        }

        using Entry = std::pair<double, int>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<>> heap;
        s.lap_settled.assign(n, 0);
        for (int i = 0; i < n; ++i) {
            if (s.lap_dist[i] < INF) {
                heap.emplace(s.lap_dist[i], i);
            }
        }
        while (!heap.empty()) {
            const auto [d, t] = heap.top();
            heap.pop();
            if (s.lap_settled[t] != 0 || d > s.lap_dist[t]) {
                continue;
            }
            s.lap_settled[t] = 1;
            for (int k = s.lap_rev_start[t]; k < s.lap_rev_start[t + 1]; ++k) {
                const auto [from, c] = s.lap_rev[k];
                if (s.lap_settled[from] == 0 && d + c < s.lap_dist[from]) {
                    s.lap_dist[from] = d + c;
                    heap.emplace(s.lap_dist[from], from);
                }
            }
        }

        for (int i = 0; i < n; ++i) {
            completion[scc_bs[i]] = s.lap_dist[i];
            s.lap_local[scc_bs[i]] = -1;
        }
    }

    /// Whether the predecessor graph compute_completion_bounds keeps over
    /// scc_bs in s (parent: the arc each bucket's value came over, -1 for
    /// none, and parent_cost its cost) has a negative cycle. In exact
    /// arithmetic every cycle there is negative: on each of its arcs b → p,
    /// completion(b) ≥ c + completion(p), since p only improved after b took
    /// the arc, and strictly on the arc into the bucket whose arc closed it
    /// (Cherkassky & Goldberg 1999, "Negative-cycle detection algorithms",
    /// the walk-to-root test). In floating point a rounding gain could
    /// close one around a zero-cost cycle, now that gains under EPS count
    /// (#245); the relaxation's tolerance keeps those out, and as a
    /// backstop a cycle counts only when its arc costs, summed compensated,
    /// are not at or above 0, and the relaxation goes on past one that is. A NEG_INF bucket never
    /// takes a new arc, so it closes none. O(|scc|): each bucket is walked once, a walk stopping at
    /// a bucket seen before or outside the SCC (whose pointer is another SCC's, stale), and each
    /// cycle summed once.
    static bool parent_cycle(CompletionScratch& s, int scc, const std::vector<int>& scc_bs,
                             const std::vector<int>& bucket_scc) {
        const std::int64_t base = s.walk + 1;
        for (int b0 : scc_bs) {
            if (s.mark[b0] >= base) {
                continue;
            }
            const std::int64_t walk = ++s.walk;
            for (int b = b0; b >= 0 && bucket_scc[b] == scc; b = s.parent[b]) {
                if (s.mark[b] == walk) {
                    // NaN (a sum past DBL_MAX) counts as negative: the lap
                    // bound is safe where a missed cycle is not.
                    if (!(parent_cycle_cost(s, b) >= 0.0)) {
                        return true;
                    }
                    break;  // closed by rounding alone
                }
                if (s.mark[b] >= base) {
                    break;  // walked from an earlier start: no cycle there
                }
                s.mark[b] = walk;
            }
        }
        return false;
    }

    /// The cost of the predecessor cycle through b, Neumaier-summed so a
    /// short cycle whose arc costs cancel sums to 0, not to a rounding
    /// below it.
    [[nodiscard]] static double parent_cycle_cost(const CompletionScratch& s, int b) {
        double sum = 0.0;
        double comp = 0.0;
        int x = b;
        do {
            const double c = s.parent_cost[x];
            const double t = sum + c;
            comp += (std::abs(sum) >= std::abs(c)) ? (sum - t) + c : (c - t) + sum;
            sum = t;
            x = s.parent[x];
        } while (x != b);
        return sum + comp;
    }

    /// Reads self_loop_refused_ from the pack's resources as they are now
    /// (#246), so a resource reconfigured since build() is seen: a vertex
    /// is refused when one resource refuses its self-loop. Compiled out for
    /// a pack none of whose resources has refuses_self_loop.
    void refresh_self_loop_refusals() {
        if constexpr (may_refuse_self_loops_) {
            self_loop_refused_.assign(static_cast<std::size_t>(pv_.n_vertices), 0);
            const auto refuses = []<typename R>(const R& r, int v) {
                if constexpr (detail::HasSelfLoopRefusal<R>) {
                    return r.refuses_self_loop(v);
                } else {
                    return false;
                }
            };
            for (int v = 0; v < pv_.n_vertices; ++v) {
                self_loop_refused_[v] = static_cast<char>(std::apply(
                    [&](const auto&... r) { return (refuses(r, v) || ...); }, pack_.resources));
            }
        }
    }

    /// Compute backward completion bounds for arc elimination / bucket fixing.
    /// completion(b) = lower bound on cost from bucket b to the terminal
    ///   (sink for forward, source for backward).
    /// Uses reverse topological order on the DAG of SCCs.
    void compute_completion_bounds(Direction dir) {
        refresh_self_loop_refusals();
        completion_bounds_pass(dir);
    }

    /// Both directions' completion bounds, fw then bw; with concurrent_setup
    /// under one parallel_invoke (#257). Each direction writes only its own
    /// completion vector and scratch, and reads the self-loop refusals,
    /// refreshed once before, and the bucket arc tables, which nothing
    /// changes meanwhile; so the bounds are the same either way.
    void compute_completion_bounds_both() {
        refresh_self_loop_refusals();
        if (concurrent_setup_active()) {
            executor_.parallel_invoke([this] { completion_bounds_pass(Direction::Forward); },
                                      [this] { completion_bounds_pass(Direction::Backward); });
        } else {
            completion_bounds_pass(Direction::Forward);
            completion_bounds_pass(Direction::Backward);
        }
    }

    /// Whether one of an SCC's buckets is the depot's and an arc into it ends
    /// the path.
    [[nodiscard]] bool holds_path_end(const std::vector<int>& scc_bs) const {
        return tours_end_at_depot_ && std::ranges::any_of(scc_bs, [this](int bi) {
                   return buckets_[bi].vertex == shared_depot_;
               });
    }

    /// The parts of an SCC, sinks first, each with its buckets, and the part
    /// of every bucket, -1 outside the SCC.
    struct SccParts {
        std::vector<std::vector<int>> buckets;
        std::vector<int> part_of;
    };

    /// The SCCs of scc_bs over `inside`, its edges that end no path, those of
    /// one bucket together and the buckets in scc_bs' order.
    template <typename Edge>
    [[nodiscard]] SccParts split_at_path_ends(const std::vector<int>& scc_bs,
                                              const std::vector<Edge>& inside) const {
        const int n = static_cast<int>(scc_bs.size());
        SccParts parts;
        parts.part_of.assign(buckets_.size(), -1);
        for (int i = 0; i < n; ++i) {
            parts.part_of[scc_bs[i]] = i;  // its place, until the parts are known
        }
        std::vector<int> first(static_cast<std::size_t>(n) + 1, 0);
        for (const Edge& e : inside) {
            ++first[parts.part_of[e.bucket] + 1];
        }
        std::partial_sum(first.begin(), first.end(), first.begin());
        std::vector<int> part;
        const int n_parts = detail::tarjan_scc(
            n,
            [&](int i, int k) {
                const int at = first[i] + k;
                return at < first[i + 1] ? parts.part_of[inside[at].to] : -1;
            },
            part);
        parts.buckets.resize(n_parts);
        for (int i = 0; i < n; ++i) {
            parts.buckets[part[i]].push_back(scc_bs[i]);
            parts.part_of[scc_bs[i]] = part[i];
        }
        return parts;
    }

    /// compute_completion_bounds without the refresh of the self-loop
    /// refusals, which it reads as they are. Outside a solve nothing drops
    /// what a stop leaves half done: pass may_stop false.
    void completion_bounds_pass(Direction dir, bool may_stop = true) {
        completion_bounds_pass(dir, ArcCompletion{*this, dir},
                               (dir == Direction::Forward) ? fw_completion_ : bw_completion_,
                               may_stop);
    }

    /// The pass itself, into `completion`: a bucket's bound is the least of
    /// its seed and, over its edges, the edge's cost plus the bound of the
    /// bucket it leads to, 0 for kPathEnd (ArcCompletion, PartnerCompletion).
    template <typename Edges>
    void completion_bounds_pass(Direction dir, const Edges& edges, std::vector<double>& completion,
                                bool may_stop = true) {
        completion.assign(buckets_.size(), INF);
        auto& s = completion_scratch(dir);

        auto& scc_topo = (dir == Direction::Forward) ? fw_scc_topo_order_ : bw_scc_topo_order_;
        auto& scc_buckets = (dir == Direction::Forward) ? fw_scc_buckets_ : bw_scc_buckets_;
        const auto& bucket_scc =
            (dir == Direction::Forward) ? fw_bucket_scc_id_ : bw_bucket_scc_id_;
        // Each by its own size: the second may have thrown in an earlier solve.
        if (s.parent.size() != completion.size()) {
            s.parent.assign(completion.size(), -1);
        }
        if (s.parent_cost.size() != completion.size()) {
            s.parent_cost.assign(completion.size(), 0.0);
        }
        if (s.mark.size() != completion.size()) {
            s.mark.assign(completion.size(), 0);
        }
        // A cyclic SCC's inside edges, flattened for its later passes (#243):
        // grown to the largest one's and reused across SCCs, and local, so
        // every exit frees it (a throw too) and no memory outlives the phase,
        // which the labelling's memory cap does not count.
        struct FlatCompletionEdge {
            int bucket;
            int to;
            double cost;
        };
        std::vector<FlatCompletionEdge> flat;
        // Asked to stop, the pass returns with bounds that prove nothing: the
        // solve then returns before anything reads them but labels it drops.
        // Its work says when to read the clock, so its stride has no other limit.
        PollPace pace = new_pace(dir, static_cast<int>(kWorkPerRead));
        int64_t relaxed = 0;  // edges so far, in a first pass by the mean degree
        const int64_t degree = 1 + pv_.n_arcs / std::max(1, pv_.n_vertices);

        // Process SCCs in reverse topological order (from sink toward source).
        // An SCC without inside edges (a lone bucket, no edge to itself)
        // settles in one pass. One with them is cyclic: several buckets, or
        // a lone bucket whose edges include itself (a self-loop arc consuming
        // under the step, #244). Relax it Bellman-Ford style: without a negative
        // cycle, |scc| passes settle every bucket, so a change (a gain over
        // the rounding tolerance, #245) in pass |scc| + 1 means one (#115). Every bucket of the SCC
        // reaches that cycle, so its cost-to-go over the bucket graph is unbounded below, but a
        // real path laps it only as often as its main resource allows: lap_bounded_completion
        // bounds that (#121). Where it cannot, the SCC gets NEG_INF, which the SCCs before it
        // inherit and which prunes, eliminates and fixes nothing.
        // settle() does so for one SCC, `scc` in scc_of. One that holds the
        // depot in symmetric mode is an SCC over arcs that end the path too,
        // which no lap uses: before it takes the lap bound, whose λ is the
        // worst over all inside arcs, it is split along the others, and each
        // part is settled as an SCC of its own (#390).
        enum class Settled : std::uint8_t { Done, Stopped, SplitFirst };
        auto settle = [&](int scc, const std::vector<int>& scc_bs, const std::vector<int>& scc_of,
                          bool may_split) -> Settled {
            // Cyclic only when inside edges remain, which the first pass
            // finds: SCCs are built in build(), and elimination may since
            // have cut every edge inside one of several buckets. A lone
            // bucket's only inside edge is one to itself.
            const bool multi = (scc_bs.size() > 1);
            bool has_cycle = false;
            const int max_iters = static_cast<int>(scc_bs.size()) + 1;
            for (int bi : scc_bs) {
                completion[bi] = edges.seed(bi);
                s.parent[bi] = -1;
            }

            // Relax edge (bi, to): the one rule every pass applies. A gain
            // counts once it is over the rounding a lap can make, not only
            // over EPS: a negative cycle gaining under EPS a lap showed no
            // change after a pass and kept a bound a path lapping it often
            // undercuts by far more (#245). Nor any gain: rounding alone
            // drifts a value down an ulp a lap around a cycle whose costs
            // cancel, and every pass then changed up to the pass limit,
            // which took a zero-cost cycle for a negative one. A lap of at
            // most |scc| arcs rounds by under |scc| ulps of the values on
            // it, so the tolerance is 2 |scc| DBL_EPSILON of this edge's
            // magnitudes, capped at EPS. The relaxation stops when no edge
            // gains more, so the bound is a lower bound up to that
            // tolerance per arc of a path, a cycle gaining less a lap taken
            // for none; or it finds a negative cycle, by the predecessor
            // graph or the pass limit, and takes the lap bound.
            const double round_tol =
                2.0 * static_cast<double>(scc_bs.size()) * std::numeric_limits<double>::epsilon();
            bool changed = false;
            auto relax = [&](int bi, int to, double cost) {
                const double rest = to == kPathEnd ? 0.0 : completion[to];
                if (rest >= INF) {
                    return;
                }
                double candidate = cost + rest;
                const double tol = std::min(EPS, round_tol * (std::abs(cost) + std::abs(rest)));
                if (candidate < completion[bi] - tol) {
                    completion[bi] = candidate;
                    s.parent[bi] = to;
                    s.parent_cost[bi] = cost;
                    changed = true;
                }
            };
            // The first pass walks the buckets' edges in place; in a cyclic
            // SCC it also flattens those inside it, in that order, into one
            // contiguous array the later passes walk: rereading each bucket's
            // vertex, grid shape and arc range every pass was most of the
            // phase on large grids (#243). An edge out of the SCC is not kept:
            // its target is settled, so after the first pass completion(bi)
            // stays at or below its candidate and it never fires again.
            // Same order for every edge that can fire, so the same bounds.
            flat.clear();
            for (int iter = 0; iter < max_iters; ++iter) {
                // Per pass, not per SCC (#325): one SCC may hold the whole grid
                // and take many, after thousands of a bucket each.
                if (relaxed >= pace.work_due) {
                    pace.work_due = relaxed + kWorkPerRead;
                    pace.left = 1;
                }
                if (may_stop && stop_asked(pace)) {
                    return Settled::Stopped;
                }
                relaxed += iter == 0 ? degree * static_cast<int64_t>(scc_bs.size())
                                     : static_cast<int64_t>(flat.size());
                changed = false;
                if (iter == 0) {
                    for (int bi : scc_bs) {
                        edges.for_each_edge(bi, [&](int to, double cost, const double*) {
                            if (multi ? to != kPathEnd && scc_of[to] == scc : to == bi) {
                                flat.push_back({bi, to, cost});
                            }
                            relax(bi, to, cost);
                        });
                    }
                    has_cycle = !flat.empty();
                } else {
                    for (const auto& e : flat) {
                        relax(e.bucket, e.to, e.cost);
                    }
                }
                if (!changed || !has_cycle) {
                    break;
                }
                // A negative cycle is certain once the last pass changed and
                // the predecessor graph has a cycle of negative cost; without
                // the check, every SCC holding one ran all |scc| + 1 passes
                // to show it (#121).
                if (iter == max_iters - 1 || parent_cycle(s, scc, scc_bs, scc_of)) {
                    if (may_split && holds_path_end(scc_bs)) {
                        return Settled::SplitFirst;
                    }
                    if (!lap_bounded_completion(scc, scc_bs, scc_of, dir, edges, completion)) {
                        for (int bi : scc_bs) {
                            completion[bi] = NEG_INF;
                        }
                    }
                    break;
                }
            }
            return Settled::Done;
        };
        for (int i = static_cast<int>(scc_topo.size()) - 1; i >= 0; --i) {
            const int scc = scc_topo[i];
            const Settled whole = settle(scc, scc_buckets[scc], bucket_scc, true);
            if (whole == Settled::Stopped) {
                return;
            }
            if (whole == Settled::SplitFirst) {
                const SccParts parts = split_at_path_ends(scc_buckets[scc], flat);
                for (int part = 0; part < static_cast<int>(parts.buckets.size()); ++part) {
                    if (settle(part, parts.buckets[part], parts.part_of, false) ==
                        Settled::Stopped) {
                        return;
                    }
                }
            }
        }

        // Within-vertex propagation: lower resource bucket has more slack,
        // so its cost-to-go is at least as good as higher resource buckets.
        // The relaxation above already bounds it so where it settled; this
        // covers the SCCs given the lap bound or NEG_INF instead.
        // Each vertex writes only its own bucket range, so vertices are independent.
        executor_.parallel_for(0, pv_.n_vertices, [&](int v) {
            auto [start, end] = vertex_bucket_range(v);
            auto& vnb = vertex_n_buckets_[v];
            // k0-axis propagation: each pair of adjacent rows is vnb[1]
            // contiguous doubles with no within-row dependency, so a SIMD
            // element-wise min sweep is straightforward. The k1 sweep below
            // carries a serial dependency across elements of the same row.
            auto row_min_into = [&](int dst_row_start, int src_row_start) {
                double* dst = completion.data() + dst_row_start;
                const double* src = completion.data() + src_row_start;
                int k1 = 0;
#ifdef BGSPPRC_HAS_SIMD
                namespace stdx = std::experimental;
                using simd_d = stdx::native_simd<double>;
                constexpr int W = static_cast<int>(simd_d::size());
                for (; k1 + W <= vnb[1]; k1 += W) {
                    simd_d a(dst + k1, stdx::element_aligned);
                    simd_d b(src + k1, stdx::element_aligned);
                    simd_d m = stdx::min(a, b);
                    m.copy_to(dst + k1, stdx::element_aligned);
                }
#endif
                for (; k1 < vnb[1]; ++k1) {
                    dst[k1] = std::min(dst[k1], src[k1]);
                }
            };

            if (dir == Direction::Forward) {
                // Forward: lower k = more slack → propagate higher→lower
                for (int k0 = vnb[0] - 2; k0 >= 0; --k0) {
                    row_min_into(start + k0 * vnb[1], start + (k0 + 1) * vnb[1]);
                }
                // k1 axis is a serial scan within a row — no SIMD.
                for (int k0 = vnb[0] - 1; k0 >= 0; --k0) {
                    for (int k1 = vnb[1] - 2; k1 >= 0; --k1) {
                        int bi = start + k0 * vnb[1] + k1;
                        int next = start + k0 * vnb[1] + (k1 + 1);
                        completion[bi] = std::min(completion[bi], completion[next]);
                    }
                }
            } else {
                // Backward: higher k = more slack → propagate lower→higher
                for (int k0 = 1; k0 < vnb[0]; ++k0) {
                    row_min_into(start + k0 * vnb[1], start + (k0 - 1) * vnb[1]);
                }
                for (int k0 = 0; k0 < vnb[0]; ++k0) {
                    for (int k1 = 1; k1 < vnb[1]; ++k1) {
                        int bi = start + k0 * vnb[1] + k1;
                        int prev = start + k0 * vnb[1] + (k1 - 1);
                        completion[bi] = std::min(completion[bi], completion[prev]);
                    }
                }
            }
        });
    }

    /// Between the backward and the forward labelling of a solve that does one
    /// after the other: fw_partner_completion_, what process_scc holds a forward
    /// label against (completion_from_backward, #376). T(b) is a lower bound on
    /// what a label in bucket b still adds to its cost before it is part of a
    /// candidate, which is a forward label at the sink, or a join with a
    /// backward label that exists.
    ///
    /// Take a candidate made from a label L in b. Either L is at the sink (0),
    /// or the join takes L itself (least_partner_join: bw_c_best_ covers the
    /// buckets the join's scan reads, and min_dom_cost_ bounds what the pack
    /// adds across the arc and at the join), or the candidate is made from a
    /// label that L was extended to. That one is in the to_bucket of one of b's
    /// bucket or jump arcs or later at its vertex, where T is no lower, and
    /// costs at least the arc more, as no resource lowers a cost on extension
    /// (Resource, #374). So by induction cost(L) + T(b) is at most the cost of
    /// every candidate L is part of, and at theta or above L is in no path the
    /// solve returns. Nothing here goes over all paths, so neither the slack of
    /// dominance nor a backward label dropped at theta or below the midpoint
    /// needs an allowance: what does not exist is in no candidate.
    ///
    /// c_best stays what elimination and fixing need: for a path P under theta,
    /// the forward label at b is P's own or one that dominates it, and the rest
    /// of P has an existing backward label at the crossing, or one that
    /// dominates it, so that label's candidate is under theta as well, but for
    /// the drift exact_complete() names. They read the bounds from the arcs,
    /// fw_completion_, which are left as they are: these hold for this theta's
    /// backward labels alone.
    ///
    /// A cap that cut the backward side also cuts the forward one as a rule,
    /// and the join then reads labels left unextended below the midpoint, which
    /// least_partner_join does not count: such a solve keeps the bounds from
    /// the arcs. One cut on the forward side alone may lose paths by it, and
    /// exact_complete() is false.
    void take_partner_completion() {
        if (!opts_.completion_from_backward || !prune_by_completion_ ||
            label_cap_hit_.load(std::memory_order_relaxed) || interrupted()) {
            return;
        }
        const int nb = n_buckets();
        assert(fw_completion_.size() == buckets_.size());  // take_completion_bounds()
        bool jumps = false;
        for (int bi = 0; bi < nb && !jumps; ++bi) {
            jumps = fw_jump_arcs_.size(bi) > 0;
        }
        completion_bounds_pass(
            Direction::Forward,
            PartnerCompletion{.g = *this, .none_past_crossing = crossing_ && !jumps},
            fw_partner_completion_);
        if (interrupted()) {
            return;
        }
        for (int bi = 0; bi < nb; ++bi) {
            // Both are bounds, so the larger is. INF from the arcs says only
            // that no bucket arc leads on, which the join does not go by.
            double& t = fw_partner_completion_[bi];
            if (fw_completion_[bi] < INF) {
                t = std::max(t, fw_completion_[bi]);
            }
            // Nothing comes of a label here, yet the prunes let INF be.
            t = std::min(t, kNoCandidate);
        }
        partner_completion_ready_ = true;
    }

    /// The bounds process_scc's completion prunes hold a label of `dir` against.
    [[nodiscard]] const std::vector<double>& prune_completion(Direction dir) const {
        if (dir == Direction::Backward) {
            return bw_completion_;
        }
        return partner_completion_ready_ ? fw_partner_completion_ : fw_completion_;
    }

    /// Gives up take_partner_completion()'s bounds.
    void drop_partner_completion() {
        fw_partner_completion_.clear();
        partner_completion_ready_ = false;
    }

    // ── Label-based arc elimination (Section 4.2) ──

    /// Check if a forward label L and backward label L_tilde form a
    /// θ-compatible pair when joined through arc a.
    bool is_theta_compatible(const Label<Pack>* fw, const Label<Pack>* bw, int arc_id,
                             double theta) const {
        // Cheapest check first: pure cost bound (no resource/pack ops).
        // min_dom_cost_ stands for the least the pack may still add across the
        // arc and at the join. It is 0 for every resource shipped (R1C adds
        // β ≥ 0), but a resource may give a negative one.
        double arc_cost = reduced_costs_ ? reduced_costs_[arc_id] : pv_.arc_base_cost[arc_id];
        double total_cost = fw->cost + bw->cost + arc_cost;
        if (total_cost + min_dom_cost_ >= theta) {
            return false;
        }

        // Resource feasibility
        int j = pv_.arc_to[arc_id];
        for (int r = 0; r < n_main_; ++r) {
            double fw_after = fw->q[r] + pv_.arc_resource[r][arc_id];
            fw_after = std::max(fw_after, pv_.vertex_lb[r][j]);
            if (fw_after > bw->q[r] + EPS) {
                return false;
            }
        }

        if constexpr (Pack::size > 0) {
            auto [ext_states, ext_cost] =
                pack_.extend_along_arc(Direction::Forward, fw->resource_states, arc_id);
            if (ext_cost >= INF) {
                return false;
            }
            total_cost += ext_cost;

            double cc =
                pack_.concatenation_cost(Symmetry::Asymmetric, j, ext_states, bw->resource_states);
            if (cc >= INF) {
                return false;
            }
            total_cost += cc;
        }

        return total_cost < theta;
    }

    /// Post-pass: mark bw labels as dominated if no fw path can form a
    /// sub-θ concatenation at their vertex.  Uses precomputed
    /// vertex_min_fw_arrival_[v] = min over incoming arcs (i,v) of
    /// (vertex_min_c_best_[i] + arc_cost(i,v)).  O(1) per label.
    void prune_bw_incompatible(double theta) {
        bw_labels_pruned_ = 0;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            if (v == pv_.source || v == pv_.sink) {
                continue;
            }
            double arrival = vertex_min_fw_arrival_[v];
            auto [start, end] = vertex_bucket_range(v);
            for (int bi = start; bi < end; ++bi) {
                for (auto* bw : bw_labels_.at(bi).labels) {
                    if (bw->dominated) {
                        continue;
                    }
                    if (arrival + bw->cost + min_dom_cost_ >= theta) {
                        bw->dominated = true;
                        ++bw_labels_pruned_;
                    }
                }
            }
        }
    }

    /// Check if a forward label past q* has any θ-compatible backward label
    /// via across-arc concatenation (BucketGraph 2021 §5 exact completion
    /// bounds).  Uses O(1) bucket-level bw_c_best bound per bucket — if even
    /// the cheapest bw label in a bucket can form a sub-θ path, return true.
    /// This is a relaxation (may keep labels the full scan would prune) but
    /// never incorrectly prunes — matches the paper's Algorithm 2 bound.
    /// With arrival_prune (#351) the bound at an arc's head is taken over the
    /// buckets that can hold a partner, not over the whole vertex.
    bool has_compatible_opposite(const Label<Pack>* L, double theta) const {
        int v = L->vertex;
        if (v == pv_.source || v == pv_.sink) {
            return true;
        }

        return std::ranges::any_of(adj_.view().outgoing(v), [&](int arc_id) {
            double arc_cost = reduced_costs_ ? reduced_costs_[arc_id] : pv_.arc_base_cost[arc_id];
            double base = L->cost + arc_cost;
            int j = pv_.arc_to[arc_id];
            if (base + vertex_min_bw_c_best_[j] + min_dom_cost_ >= theta) {
                return false;
            }
            return !opts_.arrival_prune ||
                   base + arrival_bw_c_best(L->q, arc_id) + min_dom_cost_ < theta;
        });
    }

    /// The least cost of a bw label the join would test against a fw label of
    /// load q or more across arc_id, or less; INF when it arrives past the
    /// head's window. One read:
    /// bw_c_best_ covers the buckets above its own on both axes, so its value
    /// where the join's scan starts (k_lo in collect_concat_candidates, with
    /// the same pad) bounds every bucket of that scan. Needs the bw labelling
    /// done, and bw_c_best_ as it left it.
    double arrival_bw_c_best(const std::array<double, 2>& load, int arc_id) const {
        const int j = pv_.arc_to[arc_id];
        std::array<int, 2> k = {0, 0};
        for (int r = 0; r < n_main_; ++r) {
            const double q = std::max(load[r] + pv_.arc_resource[r][arc_id], pv_.vertex_lb[r][j]);
            const double least = q - join_pad(j, r, q);
            if (least > pv_.vertex_ub[r][j]) {
                return INF;
            }
            k[r] = bucket_axis_offset(j, r, least);
        }
        return bw_c_best_[vertex_bucket_start_[j] + k[0] * vertex_n_buckets_[j][1] + k[1]];
    }

    /// Compute the arrival bucket index for a bucket arc or jump arc.
    /// For forward: q_arr = max(src_lb + arc_resource, vertex_lb of head)
    ///   then find which backward bucket at head contains q_arr.
    /// Backward it mirrors that from ub. Either way q_arr is moved by join_pad
    /// towards the opposite labels first: one that fits may be a rounding
    /// error past the bucket edge q_arr lies on (0.1 + 0.2 against 0.7 − 0.4),
    /// and an arc was eliminated though its best path joined there (#344).
    /// Returns -1 if infeasible.
    /// Takes the arc's head and main resource consumption (consumption[r]).
    int compute_arrival_bucket(int src_bi, int to_vertex, std::span<const double, 2> consumption,
                               Direction dir, bool is_jump, int jump_bi = -1) const {
        int head_v = to_vertex;

        std::array<double, 2> q_arr = {};
        for (int r = 0; r < n_main_; ++r) {
            double d = consumption[r];
            double base_q;
            if (dir == Direction::Forward) {
                base_q = is_jump ? buckets_[jump_bi].lb[r] : buckets_[src_bi].lb[r];
                q_arr[r] = std::max(base_q + d, pv_.vertex_lb[r][head_v]);
                if (over_window(q_arr[r], pv_.vertex_ub[r][head_v])) {
                    return -1;
                }
            } else {
                base_q = is_jump ? buckets_[jump_bi].ub[r] : buckets_[src_bi].ub[r];
                q_arr[r] = std::min(base_q - d, pv_.vertex_ub[r][head_v]);
                if (under_window(q_arr[r], pv_.vertex_lb[r][head_v])) {
                    return -1;
                }
            }
            const double pad = join_pad(head_v, r, q_arr[r]);
            q_arr[r] += dir == Direction::Forward ? -pad : pad;
        }
        return vertex_bucket_index(head_v, q_arr);
    }

    /// Whether a label of bucket b_tilde, on the side opposite to dir, makes a
    /// θ-compatible pair with L over the arc. `base` is L's cost plus the arc's.
    bool has_compatible_label(double theta, const Label<Pack>* L, int arc_id, double base,
                              int b_tilde, Direction dir) const {
        const bool fw = dir == Direction::Forward;
        const BucketColumn& opp = fw ? bw_labels_.at(b_tilde) : fw_labels_.at(b_tilde);
        const auto& opp_labels = opp.labels;
        const auto& opp_costs = opp.costs;
        for (std::size_t idx = 0; idx < opp_labels.size(); ++idx) {
            if (base + opp_costs[idx] + min_dom_cost_ >= theta) {
                return false;  // sorted
            }
            if (opp_labels[idx]->dominated) {
                continue;
            }
            if (fw ? is_theta_compatible(L, opp_labels[idx], arc_id, theta)
                   : is_theta_compatible(opp_labels[idx], L, arc_id, theta)) {
                return true;
            }
        }
        return false;
    }

    /// Paper's UpdateBucketsSet procedure (Section 4.2, page 19).
    /// Checks for θ-compatible pairs from bucket b_tilde on in the opposite
    /// direction's label set. `visited` is indexed by vertex-local offset
    /// (bi - vstart), not global bucket index.
    ///
    /// The paper calls itself on each bucket of Φ_{b̃}, the next one along each
    /// main resource: as many calls deep as the vertex has buckets along them,
    /// too many for the thread's stack on a fine grid (#380). This visits the same
    /// buckets in the same order in a loop: the inner one goes on along
    /// resource 0, and `walk` (scratch) holds the neighbours along resource 1
    /// still to visit, the last one first. One main resource has none.
    void update_buckets_set(
        double theta, const Label<Pack>* L, int arc_id,
        std::span<uint64_t> b_bar,  // per opposite-bucket bitset: found compatible?
        int b_tilde,                // first opposite-sense bucket to check
        Direction dir,              // direction of L (fw → checking bw buckets)
        int vstart, uint8_t* visited, std::vector<int>& walk) const {
        const bool fw = dir == Direction::Forward;
        const std::vector<double>& opp_c_best = fw ? bw_c_best_ : c_best_;
        const double arc_cost = reduced_costs_ ? reduced_costs_[arc_id] : pv_.arc_base_cost[arc_id];
        const double base = L->cost + arc_cost;
        // Before the set-up, which a walk that ends at its first bucket's bound
        // does not need. The hot path: without this the loop cost more than it saved.
        if (base + opp_c_best[b_tilde] + min_dom_cost_ >= theta) {
            return;
        }
        const auto [nb0, nb1] = vertex_n_buckets_[buckets_[b_tilde].vertex];

        // Φ for opposite-sense buckets:
        // Eliminating forward arcs → b̃ is backward bucket → Φ goes to higher k
        // Eliminating backward arcs → b̃ is forward bucket → Φ goes to lower k
        const int step = fw ? 1 : -1;
        walk.clear();
        int local = b_tilde - vstart;
        while (true) {
            const int k1 = local % nb1;
            const bool has_next1 = fw ? k1 + 1 < nb1 : k1 > 0;
            for (int k0 = local / nb1; k0 >= 0 && k0 < nb0; k0 += step, local += step * nb1) {
                if (visited[local]) {
                    break;
                }
                visited[local] = 1;

                // Cost bound prune: c̄^L + c̄_{arc} + c̃^best_{b̃} ≥ θ
                const int b = vstart + local;
                if (base + opp_c_best[b] + min_dom_cost_ >= theta) {
                    break;
                }
                const uint64_t bit = 1ULL << (b % 64);
                if (!(b_bar[b / 64] & bit) &&
                    has_compatible_label(theta, L, arc_id, base, b, dir)) {
                    b_bar[b / 64] |= bit;
                }
                if (has_next1) {
                    walk.push_back(local + step);
                }
            }
            if (walk.empty()) {
                return;
            }
            local = walk.back();
            walk.pop_back();
        }
    }

    /// Check if a bucket arc should be eliminated (no θ-compatible pair found).
    bool should_eliminate_arc(int arr_bi, std::span<const uint64_t> b_bar, Direction dir) const {
        int arr_v = buckets_[arr_bi].vertex;
        auto [arr_vstart, arr_vend] = vertex_bucket_range(arr_v);
        const auto& arr_nb = vertex_n_buckets_[arr_v];
        int arr_k0 = (arr_bi - arr_vstart) / arr_nb[1];
        int arr_k1 = (arr_bi - arr_vstart) % arr_nb[1];

        for (int bi2 = arr_vstart; bi2 < arr_vend; ++bi2) {
            if (!((b_bar[bi2 / 64] >> (bi2 % 64)) & 1)) {
                continue;
            }
            int k0_2 = (bi2 - arr_vstart) / arr_nb[1];
            int k1_2 = (bi2 - arr_vstart) % arr_nb[1];

            if (dir == Direction::Forward) {
                if (k0_2 >= arr_k0 && k1_2 >= arr_k1) {
                    return false;
                }
            } else {
                if (k0_2 <= arr_k0 && k1_2 <= arr_k1) {
                    return false;
                }
            }
        }
        return true;
    }

    /// Process a single bucket during label-based elimination.
    /// GetBBar: callable(int arc_id) → std::span<uint64_t>
    template <typename GetBBar>
    void process_bucket_elimination(int bi, Direction dir, double theta, GetBBar&& get_bbar) {
        if (closed_to(dir).test(bi)) {
            return;
        }

        // Get labels at bucket b
        const auto& labels_b =
            (dir == Direction::Forward) ? fw_labels_.at(bi).labels : bw_labels_.at(bi).labels;

        // Helper: call update_buckets_set with vertex-local visited
        auto do_update = [&](const Label<Pack>* L, int arc_id, int arr_bi) {
            int arr_v = buckets_[arr_bi].vertex;
            auto [vs, ve] = vertex_bucket_range(arr_v);
            int nbv = ve - vs;
            std::fill_n(scratch_visited_.data(), nbv, static_cast<uint8_t>(0));
            update_buckets_set(theta, L, arc_id, get_bbar(arc_id), arr_bi, dir, vs,
                               scratch_visited_.data(), scratch_walk_);
        };

        // Process jump arcs: UpdateBucketsSet for each (L, ψ)
        for (const auto& ja : std::as_const(jump_arc_table(dir)).arcs(bi)) {
            int arr_bi =
                compute_arrival_bucket(bi, ja.to_vertex, ja.resource, dir, true, ja.jump_bucket);
            if (arr_bi < 0) {
                continue;
            }

            for (const auto* L : labels_b) {
                if (L->dominated) {
                    continue;
                }
                do_update(L, ja.arc_id, arr_bi);
            }
        }

        // Process bucket arcs: UpdateBucketsSet, then check elimination
        erase_bucket_arcs_if(bi, dir, [&](const BucketArc& ba) {
            int arr_bi =
                compute_arrival_bucket(bi, arc_to_vertex(ba, dir), arc_resources(ba), dir, false);

            bool eliminate = (arr_bi < 0);
            if (!eliminate) {
                for (const auto* L : labels_b) {
                    if (L->dominated) {
                        continue;
                    }
                    do_update(L, ba.arc_id, arr_bi);
                }
                // The labels decide only an arc they cover; B̄ is still
                // updated above, since it carries over to larger buckets.
                eliminate = labels_cover_arc(bi, arr_bi, dir)
                                ? should_eliminate_arc(arr_bi, get_bbar(ba.arc_id), dir)
                                : arc_bound_exceeds(bi, ba, dir, theta);
            }
            return eliminate;
        });
    }

    /// Paper's BucketArcElimination procedure (Section 4.2, page 20).
    /// B̄ sets are per-(arc, source bucket), scoped per vertex and propagated
    /// through Φ_b predecessors within the same vertex.
    void bucket_arc_elimination(double theta, Direction dir) {
        // In int64: nb + 63 overflows int for a grid near INT_MAX (#190).
        const int n_words =
            static_cast<int>((static_cast<std::int64_t>(buckets_.size()) + 63) / 64);

        // Use adjacency lists and compute arc_id → local index mapping
        const auto arcs_by_vertex = adjacency(dir);
        scratch_arc_local_.resize(pv_.n_arcs);
        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto arcs = arcs_by_vertex(v);
            for (int i = 0; i < static_cast<int>(arcs.size()); ++i) {
                scratch_arc_local_[arcs[i]] = i;
            }
        }

        // Reusable flat buffer for B̄ bitsets — sized to max across all vertices,
        // in size_t (#190): the vector refuses (std::length_error) or fails to
        // allocate what it cannot hold, rather than being sized short.
        std::size_t max_flat_size = 0;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto arcs_v = arcs_by_vertex(v);
            if (arcs_v.empty()) {
                continue;
            }
            auto [vs, ve] = vertex_bucket_range(v);
            const std::optional<std::size_t> words =
                detail::b_bar_words(static_cast<int>(arcs_v.size()), ve - vs, n_words);
            if (!words) {
                throw std::length_error(
                    "BucketGraph: the B-bar sets of label-based elimination at vertex " +
                    std::to_string(v) + " exceed size_t words");
            }
            max_flat_size = std::max(max_flat_size, *words);
        }
        if (scratch_b_bar_.size() < max_flat_size) {
            scratch_b_bar_.resize(max_flat_size);
        }

        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto arcs_from_v = arcs_by_vertex(v);
            if (arcs_from_v.empty()) {
                continue;
            }

            auto [vstart, vend] = vertex_bucket_range(v);
            auto& nb_v = vertex_n_buckets_[v];
            int n_bv = vend - vstart;

            // Per-(local_arc, local_bucket) B̄ bitsets — flat, reused. Offsets
            // in ptrdiff_t: they fit the buffer, but not always int (#190).
            int n_arcs_v = static_cast<int>(arcs_from_v.size());
            const auto flat_size =
                static_cast<std::ptrdiff_t>(n_arcs_v) * n_bv * static_cast<std::ptrdiff_t>(n_words);
            std::fill_n(scratch_b_bar_.data(), flat_size, static_cast<uint64_t>(0));
            auto b_bar = [&](int lai, int local_bi) -> std::span<uint64_t> {
                const std::ptrdiff_t idx = (static_cast<std::ptrdiff_t>(lai) * n_bv) + local_bi;
                return {scratch_b_bar_.data() + (idx * n_words), static_cast<size_t>(n_words)};
            };

            // Process a single bucket: propagate Φ, then run elimination
            auto process = [&](int k0, int k1) {
                int bi = vstart + k0 * nb_v[1] + k1;
                int local_bi = bi - vstart;
                // Every bucket B̄ would carry on to is closed as well.
                if (closed_to(dir).test(bi)) {
                    return;
                }

                // Propagate B̄ from Φ_b predecessors (source-sense)
                for (int lai = 0; lai < n_arcs_v; ++lai) {
                    auto cur = b_bar(lai, local_bi);
                    if (dir == Direction::Forward) {
                        if (k0 > 0) {
                            auto pred = b_bar(lai, ((k0 - 1) * nb_v[1]) + k1);
                            for (int w = 0; w < n_words; ++w) {
                                cur[w] |= pred[w];
                            }
                        }
                        if (k1 > 0) {
                            auto pred = b_bar(lai, (k0 * nb_v[1]) + (k1 - 1));
                            for (int w = 0; w < n_words; ++w) {
                                cur[w] |= pred[w];
                            }
                        }
                    } else {
                        if (k0 + 1 < nb_v[0]) {
                            auto pred = b_bar(lai, ((k0 + 1) * nb_v[1]) + k1);
                            for (int w = 0; w < n_words; ++w) {
                                cur[w] |= pred[w];
                            }
                        }
                        if (k1 + 1 < nb_v[1]) {
                            auto pred = b_bar(lai, (k0 * nb_v[1]) + (k1 + 1));
                            for (int w = 0; w < n_words; ++w) {
                                cur[w] |= pred[w];
                            }
                        }
                    }
                }

                // Process arcs at this bucket using per-bucket B̄
                auto get_bbar = [&](int arc_id) -> std::span<uint64_t> {
                    return b_bar(scratch_arc_local_[arc_id], local_bi);
                };
                process_bucket_elimination(bi, dir, theta, get_bbar);
            };

            if (dir == Direction::Forward) {
                for (int k0 = 0; k0 < nb_v[0]; ++k0) {
                    for (int k1 = 0; k1 < nb_v[1]; ++k1) {
                        process(k0, k1);
                    }
                }
            } else {
                for (int k0 = nb_v[0] - 1; k0 >= 0; --k0) {
                    for (int k1 = nb_v[1] - 1; k1 >= 0; --k1) {
                        process(k0, k1);
                    }
                }
            }
        }
    }

    // ── Label storage management ──

    /// Empties every bucket. The columns stay, with their capacity, for the
    /// next solve, unless the grid changed size (a rebuild drops them anyway,
    /// abandon_solve too); with shrink_label_columns (#234) compaction may
    /// already have given some of it back. A scan index goes where this
    /// labelling keeps none.
    void reset_label_storage(BucketLabels& bl) {
        if (bl.size() != buckets_.size()) {
            bl.resize(buckets_.size());
        }
        const int n = bl.n_columns();
        auto clear = [&](int s) {
            BucketColumn& col = bl.column(s);
            col.clear();
            if (scan_index_from_ == 0) {
                col.index.reset();
            }
        };
        if (n >= 1024) {
            executor_.parallel_for(0, n, clear);
        } else {
            for (int i = 0; i < n; ++i) {
                clear(i);
            }
        }
    }

    /// Compact a single bucket: remove dominated labels and rebuild SoA.
    /// Releases those release_dropped may: no walk is under way, and each
    /// label of bucket bi comes from bi's arena, so the buckets compact_labels
    /// runs in parallel release into distinct arenas.
    ///
    /// With release_parents (#240) a free may reach a parent in another
    /// bucket and arena, so this only moves the dominated labels behind the
    /// survivors (partition_dominated) and frees nothing; compact_labels
    /// then frees those tails on its own thread (free_compacted_tails).
    void compact_bucket(BucketLabels& bl, int bi) {
        BucketColumn* col = bl.find(bi);
        if (col == nullptr) {
            return;  // never had a label
        }
        std::size_t live = 0;
        if (counting_children()) {
            live = partition_dominated(col->labels);
        } else {
            std::erase_if(col->labels, [&](Label<Pack>* L) {
                if (!L->dominated) {
                    return false;
                }
                release_dropped(L);
                return true;
            });
            live = col->labels.size();
        }
        rebuild_columns(*col, live);
        // With a tail left for free_compacted_tails, that trims the column
        // once the tail is gone (#234).
        if (opts_.shrink_label_columns && !counting_children()) {
            col->shrink_slack(kShrinkColumnFloor);
        }
    }

    /// Moves the dominated labels behind the survivors, which keep their
    /// order and so stay cost-sorted, and returns the survivors' count.
    /// Allocates nothing and writes no label.
    static std::size_t partition_dominated(std::vector<Label<Pack>*>& labels) {
        std::size_t w = 0;
        for (std::size_t i = 0; i < labels.size(); ++i) {
            if (!labels[i]->dominated) {
                std::swap(labels[w++], labels[i]);
            }
        }
        return w;
    }

    /// Rebuilds col's SoA from its first n labels, the bucket's survivors.
    void rebuild_columns(BucketColumn& col, std::size_t n) const {
        const std::span<Label<Pack>* const> surviving(col.labels.data(), n);
        auto& c = col.costs;
        auto& q0 = col.q0;
        c.resize(n);
        q0.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            c[i] = surviving[i]->cost;
            q0[i] = surviving[i]->q[0];
        }
        if (n_main_ >= 2) {
            auto& q1 = col.q1;
            q1.resize(n);
            for (std::size_t i = 0; i < n; ++i) {
                q1[i] = surviving[i]->q[1];
            }
        }
        if constexpr (has_ng_) {
            auto& ng = col.ng_bits;
            ng.resize(n);
            for (std::size_t i = 0; i < n; ++i) {
                ng.set(i, label_ng_bits(surviving[i]));
            }
        }
        col.drop_index();
        if (scan_index_from_ != 0 && n >= scan_index_from_) {
            build_index(col);
        }
    }

    /// With release_parents, after compact_bucket ran over bucket_ids:
    /// takes each column's tail (the entries past its rebuilt SoA) out of
    /// the bucket and frees what free_childless may. Runs on the thread
    /// labelling the direction, never in a parallel task (#239). Each
    /// label is marked dropped only as its own entry is reached, so a
    /// cascade from an earlier entry frees no label whose entry is still
    /// to come.
    template <typename Ids>
    void free_compacted_tails(BucketLabels& bl, const Ids& bucket_ids) {
        if (!counting_children()) {
            return;
        }
        for (const int bi : bucket_ids) {
            BucketColumn* col = bl.find(bi);
            if (col == nullptr) {
                continue;
            }
            auto& labels = col->labels;
            const std::size_t live = col->costs.size();
            for (std::size_t i = live; i < labels.size(); ++i) {
                release_dropped(labels[i]);
            }
            labels.resize(live);
            if (opts_.shrink_label_columns) {
                col->shrink_slack(kShrinkColumnFloor);
            }
        }
    }

    /// Compact a list of buckets.
    void compact_labels(BucketLabels& bl, std::span<const int> bucket_ids) {
        const int n = static_cast<int>(bucket_ids.size());
        if (n >= 1024) {
            executor_.parallel_for(0, n, [&](int i) { compact_bucket(bl, bucket_ids[i]); });
        } else {
            for (int i = 0; i < n; ++i) {
                compact_bucket(bl, bucket_ids[i]);
            }
        }
        free_compacted_tails(bl, bucket_ids);
    }

    /// Compact all buckets in a BucketLabels structure.
    void compact_labels(BucketLabels& bl, int n_buckets) {
        if (n_buckets >= 1024) {
            executor_.parallel_for(0, n_buckets, [&](int bi) { compact_bucket(bl, bi); });
        } else {
            for (int bi = 0; bi < n_buckets; ++bi) {
                compact_bucket(bl, bi);
            }
        }
        free_compacted_tails(bl, std::views::iota(0, n_buckets));
    }

    void reset_c_best() {
        const auto nb = buckets_.size();
        c_best_.assign(nb, INF);
        bw_c_best_.assign(nb, INF);
        vertex_min_c_best_.assign(pv_.n_vertices, INF);
        vertex_min_bw_c_best_.assign(pv_.n_vertices, INF);
        // A solve can return before saving it (infeasible source or sink),
        // and fixing still reads it.
        c_best_bound_.assign(nb, INF);
        bw_c_best_bound_.assign(nb, INF);
        // Set again once the solve has labelled and computed completions,
        // which it skips when it returns early.
        completion_ready_ = false;
        bounds_theta_ = INF;
        partners_theta_ = INF;
    }

    /// Caches what the pack says of its least domination cost, which a caller
    /// may change through resource<R>() between solves.
    void read_least_domination_cost() {
        if constexpr (Pack::size > 0) {
            min_dom_cost_ = pack_.min_domination_cost();
            dom_costs_only_add_ = pack_.domination_costs_only_add();
        }
    }

    /// At a solve's start, whatever the mode: no forward labels, c_best or
    /// proof from the last one, counters at 0 and no cap hit.
    void reset_solve_state() {
        dominance_checks_ = 0;
        non_dominated_labels_ = 0;
        join_dominated_labels_ = 0;
        path_candidates_ = 0;
        past_join_bound_ = false;
        paths_cut_ = false;
        total_enum_labels_ = 0;
        enum_sink_labels_ = 0;
        fw_counters_.reset();
        bw_counters_.reset();
        reset_label_storage(fw_labels_);
        reset_c_best();
        read_least_domination_cost();
        enum_complete_ = true;
        label_cap_hit_ = false;
        memory_cap_hit_ = false;
        interrupted_ = false;
        solved_stage_ = opts_.stage;
        solved_ = true;
        crossing_ = false;
        partner_completion_ready_ = false;
        prune_by_completion_ = opts_.completion_prune && opts_.stage != Stage::Enumerate;
    }

    /// Before labelling, the completion bounds of the directions the solve
    /// labels, for the prunes, elimination (BG2021 §4) and bucket fixing
    /// (which in symmetric mode ask need_backward_bounds() for the others):
    /// they read the arcs and the costs, nothing labelling makes, so one pass
    /// serves all three (#365).
    void take_completion_bounds() {
        if (opts_.bidirectional && !opts_.symmetric) {
            compute_completion_bounds_both();
        } else {
            compute_completion_bounds(Direction::Forward);
            bw_completion_.clear();  // need_backward_bounds() computes this solve's
        }
        if (prune_by_completion_ || opts_.stage == Stage::Enumerate) {
            bounds_theta_ = opts_.theta;  // c_best misses the labels pruned (#116)
        }
    }

    /// After labelling: the solve's counters from the directions'. Forward
    /// only leaves the backward ones at 0.
    void sum_dir_counters() {
        dominance_checks_ = fw_counters_.dominance_checks + bw_counters_.dominance_checks;
        non_dominated_labels_ =
            fw_counters_.non_dominated_labels + bw_counters_.non_dominated_labels;
        total_enum_labels_ = fw_counters_.total_enum_labels + bw_counters_.total_enum_labels;
        enum_sink_labels_ = fw_counters_.enum_sink_labels + bw_counters_.enum_sink_labels;
    }

    Label<Pack>* create_initial_label(Direction dir) {
        // Compute vertex and q values on stack first for bucket-local allocation
        int vertex;
        std::array<double, 2> q{};
        if (dir == Direction::Forward) {
            vertex = pv_.source;
            for (int r = 0; r < n_main_; ++r) {
                q[r] = pv_.vertex_lb[r][pv_.source];
            }
        } else {
            vertex = pv_.sink;
            for (int r = 0; r < n_main_; ++r) {
                q[r] = pv_.vertex_ub[r][pv_.sink];
            }
        }

        // Compute resource states on stack before allocation
        auto resource_states = pack_.init_states(dir);
        double extra_cost = 0.0;
        if constexpr (Pack::size > 0) {
            auto [vtx_states, vtx_cost] = pack_.extend_to_vertex(dir, resource_states, vertex);
            if (vtx_cost >= INF) {
                return nullptr;
            }
            resource_states = vtx_states;
            extra_cost = vtx_cost;
        }

        int bi = vertex_bucket_index(vertex, q);
        auto* L = pool_for(dir).allocate(bi);
        L->vertex = vertex;
        L->dir = dir;
        L->cost = extra_cost;
        L->real_cost = 0.0;
        L->q = q;
        L->parent = nullptr;
        L->parent_arc = -1;
        L->extended = false;
        L->dominated = false;
        L->at_start = true;
        L->resource_states = resource_states;
        L->bucket = bi;
        return L;
    }

    // ── Mono-directional solve ──

    std::vector<Path> solve_mono() {
        timings_.reset();
        const auto t_setup_start = Clock_::now();
        refresh_arc_costs();
        prepare_ng_reachability();
        prepare_scan_index();

        int nb = static_cast<int>(buckets_.size());
        pool_.resize(nb, opts_.grow_label_blocks);
        // What a bidirectional solve before a build() over changed
        // consumptions left (#277): no backward labels or bounds here.
        bw_pool_.resize(0);
        bw_completion_.clear();
        drop_partner_completion();
        bw_labels_pruned_ = 0;
        reset_release_state(false);
        reset_solve_state();
        if (stop_asked_at_start()) {
            return {};
        }
        take_completion_bounds();
        if (opts_.stage == Stage::Enumerate) {
            if (fixed_.n_fixed() > 0 && std::abs(opts_.theta - fixing_theta_) > EPS) {
                fprintf(stderr,
                        "bgspprc: warning: enumerating with gap=%.6g but "
                        "buckets were fixed with theta=%.6g; consider "
                        "reset_elimination()\n",
                        opts_.theta, fixing_theta_);
            }
        }

        auto* src = create_initial_label(Direction::Forward);
        if (!src) {
            return {};  // infeasible source state
        }
        int src_bi = src->bucket;
        push_entry(fw_labels_, src_bi, src);
        if (opts_.stage == Stage::Enumerate) {
            ++fw_counters_.total_enum_labels;
        }

        // Mono solve: set midpoint to INF so forward labels are never skipped.
        midpoint_.store(INF, std::memory_order_relaxed);
        label_limit_ = {INF, -INF};
        scc_labels_ = {};

        // Inject warm labels from previous solve
        if (!warm_labels_.empty()) {
            inject_warm_labels(src, fw_labels_);
        }

        // Forward labeling
        auto t_fw_start = Clock_::now();
        timings_.setup = t_fw_start - t_setup_start;
        start_label_memory(Direction::Forward);
        for (int scc : fw_scc_topo_order_) {
            process_scc(scc, Direction::Forward, fw_scc_buckets_, fw_labels_);
        }
        timings_.forward_labeling = Clock_::now() - t_fw_start;

        sum_dir_counters();
        if (stop_asked_between()) {
            return stopped_paths();
        }

        // c_best of a heuristic or capped solve misses labels it dropped.
        completion_ready_ = exact_complete();
        if (bounds_only_) {
            return {};
        }

        if (enumeration_void()) {
            return {};
        }

        // Path extraction
        auto t_path_start = Clock_::now();
        std::vector<PathCandidate> candidates;
        collect_sink_candidates(candidates, fw_labels_);
        auto result = select_and_realize(candidates);
        timings_.path_extraction = Clock_::now() - t_path_start;

        return result;
    }

    /// What a solve stopped before its join returns: paths of forward labels
    /// at the sink, of many the cheapest (kUnpolledPaths).
    std::vector<Path> stopped_paths() {
        if (bounds_only_ || enumeration_void()) {
            return {};
        }
        std::vector<PathCandidate> candidates;
        collect_sink_candidates(candidates, fw_labels_);
        return select_and_realize(candidates);
    }

    // ── Bi-directional solve ──

    double get_midpoint() {
        if (!midpoint_initialized_) {
            resource_min_lb_ = INF;
            resource_max_ub_ = -INF;
            for (int v = 0; v < pv_.n_vertices; ++v) {
                resource_min_lb_ = std::min(resource_min_lb_, pv_.vertex_lb[0][v]);
                resource_max_ub_ = std::max(resource_max_ub_, pv_.vertex_ub[0][v]);
            }
            // Symmetric mode's middle is exactly the 0 one, whatever rounding
            // min lb + 0.5 * (max ub - min lb) would do.
            const double mid =
                opts_.mid_frac > 0.0 && !opts_.symmetric
                    ? resource_min_lb_ + opts_.mid_frac * (resource_max_ub_ - resource_min_lb_)
                    : (resource_min_lb_ + resource_max_ub_) / 2.0;
            midpoint_.store(mid, std::memory_order_relaxed);
            midpoint_initialized_ = true;
        }
        return midpoint_.load(std::memory_order_relaxed);
    }

    void adjust_midpoint() {
        if (opts_.mid_frac > 0.0) {
            return;  // fixed by the caller (#209)
        }
        int fw_lc = fw_counters_.label_count;
        int bw_lc = bw_counters_.label_count;
        if (fw_lc == 0 && bw_lc == 0) {
            return;
        }
        double mu = midpoint_.load(std::memory_order_relaxed);
        // Post-solve corrective step (fixed magnitude, applied between solves).
        // Shift proportional to remaining range on the overloaded side.
        constexpr double kPostSolveStep = 0.05;
        if (fw_lc > 1.2 * bw_lc) {
            midpoint_.store(mu - kPostSolveStep * (mu - resource_min_lb_),
                            std::memory_order_relaxed);
        } else if (bw_lc > 1.2 * fw_lc) {
            midpoint_.store(mu + kPostSolveStep * (resource_max_ub_ - mu),
                            std::memory_order_relaxed);
        }
    }

    /// Whether this solve chooses its midpoint while it labels
    /// (balance_midpoint, #328). Exact only: the heuristic stages' dominance
    /// and Enumerate's lack of it say little about where the labels grow.
    [[nodiscard]] bool balance_midpoint_active() const {
        return opts_.balance_midpoint && opts_.stage == Stage::Exact && opts_.bidirectional &&
               !opts_.symmetric;
    }

    /// Whether this solve drops backward labels below its midpoint at birth
    /// (drop_below_midpoint, #350). What reads backward labels or their
    /// bounds after labelling does without them. A path's forward load at a
    /// vertex is at most EPS over its backward one (over_window, the join), so
    /// where the backward one is dropped, the forward one is below the
    /// midpoint. The join: that forward label was extended, or a cap cut the
    /// solve (past_mid). Elimination: below the midpoint bw_suffix_bound() takes the
    /// completion bound, never above their cost, and labels_cover_arc() asks
    /// for backward buckets at or above it. Fixing: a path whose backward
    /// load at a vertex is dropped has its forward one below the midpoint too,
    /// in that bucket, an earlier one, or the next when they lie within EPS of
    /// the edge between, and there c_best and the suffix completion bound it.
    /// They dominate no label at or above the midpoint, as that has the
    /// greater q[0]. Exact only: Heuristic1 keeps one label a bucket, which
    /// may be one of them. label_path_bounds() needs every backward label and
    /// gets it: the drop goes by label_limit(), there -INF.
    [[nodiscard]] bool drop_below_midpoint_active() const {
        return mode_opts_.drop_below_midpoint && opts_.stage == Stage::Exact &&
               opts_.bidirectional && !opts_.symmetric && opts_.mid_frac > 0.0 &&
               !opts_.balance_midpoint;
    }

    /// Where balance_midpoint's k-th step from the low end of q[0]'s range ends.
    [[nodiscard]] double slab_end(int k) const {
        return resource_min_lb_ + (resource_max_ub_ - resource_min_lb_) * k / kMidpointSlabs;
    }

    /// One pass over every SCC of `dir`, extending the labels within its
    /// limit that no earlier pass extended.
    void label_direction(Direction dir) {
        auto t = Clock_::now();
        const bool fw = dir == Direction::Forward;
        const auto& buckets = fw ? fw_scc_buckets_ : bw_scc_buckets_;
        for (int scc : fw ? fw_scc_topo_order_ : bw_scc_topo_order_) {
            process_scc(scc, dir, buckets, fw ? fw_labels_ : bw_labels_);
        }
        (fw ? timings_.forward_labeling : timings_.backward_labeling) += Clock_::now() - t;
    }

    /// label_direction() for both, at once when `at_once`.
    void label_both(bool at_once) {
        const auto bw = [this] { label_direction(Direction::Backward); };
        const auto fw = [this] { label_direction(Direction::Forward); };
        if (at_once) {
            executor_.parallel_invoke(bw, fw);
        } else {
            bw();
            fw();
        }
    }

    /// Labels both directions up to a midpoint chosen on the way
    /// (balance_midpoint, #328): both label their first steps, then advance a
    /// step at a time until their limits meet. The direction whose last step
    /// made less work goes next; both go at once when their work is within
    /// kBothFactor and two steps are left. A direction a cap stopped makes
    /// little work whatever lies ahead, so after a cap both go on alike.
    ///
    /// Exact: at the end each direction has extended every label within the
    /// final midpoint that was not dominated, as a solve fixed there does. The
    /// steps only order the work, and they go with the range: q[0] never
    /// falls along a path (#271), so a later step makes no label within an
    /// earlier limit. The same holds backward, with bw_mid_offset_.
    void label_balanced(bool at_once) {
        constexpr double kBothFactor = 2.0;
        const auto work = [](const DirCounters& c) {
            return static_cast<double>(c.label_count) + static_cast<double>(c.dominance_checks);
        };
        int fw_end = kMidpointFirstSlabs;
        int bw_end = kMidpointSlabs - kMidpointFirstSlabs;
        label_both(at_once);
        double fw_total = work(fw_counters_);
        double bw_total = work(bw_counters_);
        double fw_step = fw_total;
        double bw_step = bw_total;
        while (fw_end < bw_end && !interrupted()) {
            const bool alike = fw_step <= kBothFactor * bw_step && bw_step <= kBothFactor * fw_step;
            const bool both =
                bw_end - fw_end >= 2 && (alike || label_cap_hit_.load(std::memory_order_relaxed));
            const bool fw = both || fw_step <= bw_step;
            const bool bw = both || !fw;
            fw_end += fw ? 1 : 0;
            bw_end -= bw ? 1 : 0;
            label_limit_ = {slab_end(fw_end), slab_end(bw_end)};
            if (both) {
                label_both(at_once);
            } else {
                label_direction(fw ? Direction::Forward : Direction::Backward);
            }
            if (fw) {
                fw_step = work(fw_counters_) - std::exchange(fw_total, work(fw_counters_));
            }
            if (bw) {
                bw_step = work(bw_counters_) - std::exchange(bw_total, work(bw_counters_));
            }
        }
        labelled_mid_ = slab_end(fw_end);
    }

    std::vector<Path> solve_bidirectional() {
        timings_.reset();
        // Setup runs up to the first labelling pass, and in sequential bidir
        // again from the end of the bw pass to the start of the fw one.
        auto setup_from = Clock_::now();
        refresh_arc_costs();
        prepare_ng_reachability();
        prepare_scan_index();

        int nb = static_cast<int>(buckets_.size());
        pool_.resize(nb, opts_.grow_label_blocks);
        bw_pool_.resize(nb, opts_.grow_label_blocks);
        reset_label_storage(bw_labels_);
        reset_solve_state();
        if (stop_asked_at_start()) {
            return {};
        }

        const bool run_parallel = labels_in_parallel();
        // A balanced solve labels both directions in turns, so on one thread
        // too it takes the parallel path: a pool each, and no pruning by the
        // other's labels, as neither can read them.
        const bool balanced = balance_midpoint_active();
        const bool interleaved = run_parallel || balanced;
        reset_release_state(interleaved);

        take_completion_bounds();
        if (opts_.stage == Stage::Enumerate) {
            if (fixed_.n_fixed() > 0 && std::abs(opts_.theta - fixing_theta_) > EPS) {
                fprintf(stderr,
                        "bgspprc: warning: enumerating with gap=%.6g but "
                        "buckets were fixed with theta=%.6g; consider "
                        "reset_elimination()\n",
                        opts_.theta, fixing_theta_);
            }
        }

        // Ensure midpoint_ and resource bounds are initialized; the midpoint
        // stays fixed until adjust_midpoint() after labelling. A balanced
        // solve sets labelled_mid_ once its directions meet.
        labelled_mid_ = get_midpoint();
        label_limit_ = {labelled_mid_, labelled_mid_};
        crossing_ = cross_join_active();
        if (crossing_) {
            set_cross_limits(labelled_mid_);
        }
        scc_labels_ = {};
        if (balanced) {
            scc_labels_[0].assign(fw_scc_buckets_.size(), 0);
            scc_labels_[1].assign(bw_scc_buckets_.size(), 0);
            label_limit_ = {slab_end(kMidpointFirstSlabs),
                            slab_end(kMidpointSlabs - kMidpointFirstSlabs)};
        }

        if (interleaved) {
            // ── Parallel (or balanced) bidirectional labeling ──
            // Create initial labels before spawning threads (pool_for needs
            // parallel_ = false during seed creation on main thread for fw,
            // but bw seed goes to bw_pool_ when parallel_ is true).
            auto* src = create_initial_label(Direction::Forward);
            if (!src) {
                return {};
            }
            int src_bi = src->bucket;
            push_entry(fw_labels_, src_bi, src);

            // Set parallel_ before creating bw seed so it uses bw_pool_
            parallel_ = true;

            auto* snk = create_initial_label(Direction::Backward);
            if (!snk) {
                parallel_ = false;
                return {};
            }
            int snk_bi = snk->bucket;
            push_entry(bw_labels_, snk_bi, snk);

            if (!warm_labels_.empty()) {
                inject_warm_labels(src, fw_labels_);
            }

            auto t_parallel_start = Clock_::now();
            timings_.setup += t_parallel_start - setup_from;

            // Run forward and backward labeling via the executor. Without
            // balance_midpoint the midpoint is fixed for the duration of the
            // solve, and adjust_midpoint() balances between solves; with it,
            // label_balanced() moves the two limits, never past each other.
            // Each side's compact_labels then dispatches a nested parallel_for:
            // StdThreadExecutor fans it out, ThreadPoolExecutor runs it inline,
            // so there compaction uses at most these 2 threads (#136).
            start_label_memory(Direction::Backward);
            start_label_memory(Direction::Forward);
            if (balanced) {
                label_balanced(run_parallel);
            } else {
                label_both(true);
            }

            if (run_parallel) {
                timings_.parallel_labeling = Clock_::now() - t_parallel_start;
            }
            parallel_ = false;
        } else if (!opts_.symmetric) {
            // ── Sequential backward-first labeling ──
            auto* snk = create_initial_label(Direction::Backward);
            if (!snk) {
                return {};  // infeasible sink state
            }
            int snk_bi = snk->bucket;
            push_entry(bw_labels_, snk_bi, snk);
            if (opts_.stage == Stage::Enumerate) {
                ++bw_counters_.total_enum_labels;
                ++bw_counters_.enum_sink_labels;
            }

            // Backward labeling
            auto t_bw_start = Clock_::now();
            timings_.setup += t_bw_start - setup_from;
            start_label_memory(Direction::Backward);
            for (int scc : bw_scc_topo_order_) {
                process_scc(scc, Direction::Backward, bw_scc_buckets_, bw_labels_);
            }
            setup_from = Clock_::now();
            timings_.backward_labeling = setup_from - t_bw_start;
            take_partner_completion();
        }

        // Forward labeling (common to sequential-bidir and symmetric paths)
        if (!interleaved) {
            auto* src = create_initial_label(Direction::Forward);
            if (!src) {
                return {};  // infeasible source state
            }
            int src_bi = src->bucket;
            push_entry(fw_labels_, src_bi, src);
            if (opts_.stage == Stage::Enumerate) {
                ++fw_counters_.total_enum_labels;
            }

            if (!warm_labels_.empty()) {
                inject_warm_labels(src, fw_labels_);
            }

            auto t_fw_start = Clock_::now();
            timings_.setup += t_fw_start - setup_from;
            start_label_memory(Direction::Forward);
            for (int scc : fw_scc_topo_order_) {
                process_scc(scc, Direction::Forward, fw_scc_buckets_, fw_labels_);
            }
            timings_.forward_labeling = Clock_::now() - t_fw_start;
        }

        sum_dir_counters();
        if (stop_asked_between()) {
            return stopped_paths();
        }

        auto t_comp_start = Clock_::now();
        // c_best of a heuristic or capped solve misses labels it dropped.
        completion_ready_ = exact_complete();

        // Fixing and elimination need bw_c_best over every bw label, before
        // the prune below drops some by fw c_best (#111).
        if (!opts_.symmetric) {
            save_c_best_bounds();
        }

        // Post-pass: prune bw labels incompatible with any fw path
        if (!opts_.symmetric && opts_.stage != Stage::Enumerate) {
            // Precompute min fw arrival cost per vertex
            vertex_min_fw_arrival_.assign(pv_.n_vertices, INF);
            for (int a = 0; a < pv_.n_arcs; ++a) {
                int i = pv_.arc_from[a];
                int j = pv_.arc_to[a];
                double cost = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
                vertex_min_fw_arrival_[j] =
                    std::min(vertex_min_fw_arrival_[j], vertex_min_c_best_[i] + cost);
            }
            // Prune ALL bw labels incompatible with any fw path
            prune_bw_incompatible(opts_.theta);
            partners_theta_ = opts_.theta;
            // Compact bw SoA + recompute bw_c_best
            compact_labels(bw_labels_, static_cast<int>(buckets_.size()));
            recompute_bw_c_best();
        }

        if (opts_.symmetric) {
            // Symmetric: populate bw_c_best from fw c_best via mirror
            populate_symmetric_bw_c_best();
            save_c_best_bounds();
        }
        timings_.completion_bounds = Clock_::now() - t_comp_start;
        if (bounds_only_) {
            return {};
        }
        if (stop_asked_between()) {
            return stopped_paths();
        }

        // A solve the memory cap cut stopped each direction at its share,
        // so its label counts say nothing about the balance (#230).
        if (opts_.stage == Stage::Exact && !opts_.symmetric && !balanced &&
            !memory_cap_hit_.load(std::memory_order_relaxed)) {
            adjust_midpoint();
        }

        // The labelling was cut, and the caller wants every path or none.
        if (enumeration_void()) {
            return {};
        }

        // Concatenation
        std::vector<PathCandidate> candidates;
        candidates.reserve(1024);
        auto t_concat_start = Clock_::now();
        if (join_dominance_active()) {
            mark_dominated_before_join();
        }
        // Under max_enum_paths the sink's paths count before the first join.
        const bool sinks_first = enum_path_cap() > 0;
        if (sinks_first) {
            collect_sink_candidates(candidates, fw_labels_);
        }
        const std::size_t left_out = collect_concat_candidates(candidates);
        timings_.concatenation = Clock_::now() - t_concat_start;
        if (enumeration_void()) {
            return {};
        }

        // Path extraction (sink candidates + sorting + realization)
        auto t_path_start = Clock_::now();
        if (!sinks_first) {
            collect_sink_candidates(candidates, fw_labels_);
        }
        auto result = select_and_realize(candidates, left_out);
        // The paths a limit asks for are all there if they are as many.
        if (const std::size_t most = paths_wanted(); most > 0 && result.size() >= most) {
            paths_cut_ = false;
        }
        timings_.path_extraction = Clock_::now() - t_path_start;

        return result;
    }

    // ── Labelling for path bounds (#302) ──

    /// label_path_bounds() once stage and theta are set and the grid is whole.
    /// It labels as parallel bidir does, each direction with a pool of its own
    /// and pruned by completion bound alone, but with neither limit at a
    /// midpoint and without warm labels.
    std::optional<PathBounds> label_whole_window() {
        timings_.reset();
        const auto t_setup_start = Clock_::now();
        if (!opts_.bidirectional) {
            // Unfiltered (#288): a suffix the caller's lists refuse only
            // lowers a bound, and the backward lists need not be there.
            arc_costs_dirty_ = true;
            fill_bucket_arcs(Direction::Backward, pv_.arc_base_cost, {});
            compute_sccs(Direction::Backward);
        }
        refresh_arc_costs();
        lay_backward_if_missing();  // nothing outside symmetric mode
        ng_reach_on_ = false;       // its backward limits are made only for bidir
        prepare_scan_index();

        const int nb = n_buckets();
        pool_.resize(nb, opts_.grow_label_blocks);
        bw_pool_.resize(nb, opts_.grow_label_blocks);
        reset_label_storage(bw_labels_);
        reset_solve_state();
        bw_labels_pruned_ = 0;
        reset_release_state(true);
        if (stop_asked_at_start()) {
            return std::nullopt;
        }
        prune_by_completion_ = true;  // whatever the option: it keeps every label else
        compute_completion_bounds_both();
        bounds_theta_ = opts_.theta;
        partners_theta_ = opts_.theta;
        // Both c_best vectors come out complete at every load, so elimination
        // and fixing may split the window anywhere.
        labelled_mid_ = opts_.bidirectional ? get_midpoint() : INF;
        label_limit_ = {INF, -INF};
        scc_labels_ = {};

        // A start label the pack refuses leaves its direction without labels:
        // then there is no path.
        if (auto* src = create_initial_label(Direction::Forward)) {
            push_entry(fw_labels_, src->bucket, src);
        }
        parallel_ = true;
        if (auto* snk = create_initial_label(Direction::Backward)) {
            push_entry(bw_labels_, snk->bucket, snk);
        }
        start_label_memory(Direction::Backward);
        start_label_memory(Direction::Forward);
        const auto t_label_start = Clock_::now();
        timings_.setup = t_label_start - t_setup_start;
        const bool at_once = !std::is_same_v<Exec, SequentialExecutor> && opts_.parallel_bidir;
        label_both(at_once);
        if (at_once) {
            timings_.parallel_labeling = Clock_::now() - t_label_start;
        }
        parallel_ = false;
        sum_dir_counters();
        completion_ready_ = !stop_asked_between() && exact_complete();

        std::optional<PathBounds> out;
        if (completion_ready_) {
            out = bounds_from_labels();
        }
        if (opts_.symmetric) {
            // As after a solve there: no backward labels, and the mirrored
            // forward bounds in bw_c_best.
            bw_labels_.clear();
            bw_pool_.resize(0);
            populate_symmetric_bw_c_best();
        }
        save_c_best_bounds();
        return out;
    }

    /// Forward only: gives up what label_path_bounds() laid and labelled
    /// backward. Whatever else a build adds per backward direction goes here.
    void drop_backward() {
        bw_labels_.clear();
        bw_pool_.resize(0);
        drop_backward_tables();
        drop_partner_completion();
    }

    /// The least costs label_whole_window()'s labels give.
    PathBounds bounds_from_labels() {
        PathBounds out;
        out.n_main = n_main_;
        out.valid_below = opts_.theta;
        out.from_labels = true;
        std::vector<PathBounds::Step> points;
        for (const Direction dir : {Direction::Forward, Direction::Backward}) {
            const bool fw = dir == Direction::Forward;
            const BucketLabels& bl = fw ? fw_labels_ : bw_labels_;
            for (int v = 0; v < pv_.n_vertices; ++v) {
                points.clear();
                const auto [start, end] = vertex_bucket_range(v);
                for (int bi = start; bi < end; ++bi) {
                    for (const auto* L : bl.at(bi).labels) {
                        auto& p = points.emplace_back();
                        p.cost = L->cost;
                        for (int r = 0; r < n_main_; ++r) {
                            p.load[r] = L->q[r];
                        }
                    }
                }
                detail::append_steps(points, fw ? 1.0 : -1.0, fw ? out.prefixes : out.suffixes);
            }
        }
        out.through.resize(static_cast<std::size_t>(pv_.n_arcs));
        executor_.parallel_for_chunked(0, pv_.n_arcs, [&](int c_begin, int c_end, int /*chunk*/) {
            // Asked to stop, any value does: label_path_bounds() returns none.
            PollPace pace = new_pace(Direction::Forward, kMaxJoinStride);
            for (int a = c_begin; a < c_end && !stop_asked(pace); ++a) {
                out.through[a] = least_join(a);
            }
        });
        return out;
    }

    /// The least cost of a forward label at arc a's tail joined across a with
    /// a backward label at its head, or theta when none costs less. The tests
    /// are the join's (collect_concat_candidates), but on every forward label,
    /// extended ones too, and on backward labels in symmetric mode as well.
    [[nodiscard]] double least_join(int a) const {
        const int i = pv_.arc_from[a];
        const int j = pv_.arc_to[a];
        double best = opts_.theta;
        if (never_labelled(a)) {
            return best;
        }
        const double arc_cost = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
        // The least any backward label at j adds, as the join bounds it.
        const double least_rest = arc_cost + vertex_min_bw_c_best_[j] + min_dom_cost_;
        const int bw_start = vertex_bucket_start_[j];
        const std::array<int, 2> bw_nb = vertex_n_buckets_[j];
        const auto [fw_start, fw_end] = vertex_bucket_range(i);
        for (int fbi = fw_start; fbi < fw_end; ++fbi) {
            const BucketColumn& fw_col = fw_labels_.at(fbi);
            for (std::size_t fi = 0; fi < fw_col.labels.size(); ++fi) {
                if (fw_col.costs[fi] + least_rest >= best) {
                    break;  // sorted
                }
                const Label<Pack>* fw = fw_col.labels[fi];
                if (fw->dominated || (i == pv_.source && !never_left(fw, i))) {
                    continue;
                }
                std::array<double, 2> q{};
                std::array<int, 2> k_lo{};
                for (int r = 0; r < n_main_; ++r) {
                    q[r] = std::max(fw->q[r] + pv_.arc_resource[r][a], pv_.vertex_lb[r][j]);
                    k_lo[r] = bucket_axis_offset(j, r, q[r] - join_pad(j, r, q[r]));
                }
                std::pair<typename Pack::StatesTuple, double> across{fw->resource_states, 0.0};
                if constexpr (Pack::size > 0) {
                    across = pack_.extend_along_arc(Direction::Forward, fw->resource_states, a);
                    if (across.second >= INF) {
                        continue;
                    }
                }
                for (int k0 = k_lo[0]; k0 < bw_nb[0]; ++k0) {
                    for (int k1 = k_lo[1]; k1 < bw_nb[1]; ++k1) {
                        best = least_join_in(bw_labels_.at(bw_start + (k0 * bw_nb[1]) + k1), j, q,
                                             fw->cost + arc_cost, across, best);
                    }
                }
            }
        }
        return best;
    }

    /// The least of `best` and the joins of a forward label with the backward
    /// labels of one bucket of j. `cost` is the label's and its arc's into j,
    /// q its loads there, and `across` what extend_along_arc gave: the states
    /// and a cost that min_dom_cost_ bounds only together with the
    /// concatenation cost, so the break leaves it out (#335).
    [[nodiscard]] double least_join_in(const BucketColumn& col, int j,
                                       const std::array<double, 2>& q, double cost,
                                       const std::pair<typename Pack::StatesTuple, double>& across,
                                       double best) const {
        for (std::size_t k = 0; k < col.labels.size(); ++k) {
            const Label<Pack>* bw = col.labels[k];
            double total = cost + col.costs[k];
            if (total + min_dom_cost_ >= best) {
                break;  // sorted
            }
            bool fits = !bw->dominated && (j != pv_.sink || never_left(bw, j));
            for (int r = 0; r < n_main_; ++r) {
                fits = fits && bw->q[r] >= q[r] - EPS;
            }
            if (!fits) {
                continue;
            }
            if constexpr (Pack::size > 0) {
                total +=
                    across.second + pack_.concatenation_cost(Symmetry::Asymmetric, j, across.first,
                                                             bw->resource_states);
            }
            best = std::min(best, total);
        }
        return best;
    }

    // ── Candidate collection and path realization ──

    // Lightweight proxy for a path: stores just enough to reconstruct later.
    // Pointers into pool_ which is stable between collect and realize.
    struct PathCandidate {
        double reduced_cost;
        double original_cost;
        const Label<Pack>* fw_label;  // always set
        const Label<Pack>* bw_label;  // null for sink paths
        int concat_arc;               // -1 for sink paths
    };

    /// The one order of the candidates (#361), in the join's heaps and in every
    /// sort: by reduced cost, then sink paths before joins, by the arc joined
    /// at, and by the arcs away from there. It reads what a path is, never when
    /// it was found, so which of equal-cost paths a limit keeps depends neither
    /// on the pruning nor on the thread count. Two candidates tie only as
    /// copies of one path (select_distinct). The chains are walked only on
    /// equal cost and arc, and no further than the first arc that differs.
    struct CandidateOrder {
        bool operator()(const PathCandidate& x, const PathCandidate& y) const {
            if (x.reduced_cost != y.reduced_cost) {
                return x.reduced_cost < y.reduced_cost;
            }
            if (x.concat_arc != y.concat_arc) {
                return x.concat_arc < y.concat_arc;
            }
            if (const int fw = compare_chains(x.fw_label, y.fw_label); fw != 0) {
                return fw < 0;
            }
            return compare_chains(x.bw_label, y.bw_label) < 0;
        }

    private:
        /// Below, at or above 0 as x's arcs, from its label back to the start
        /// of its chain, come before, equal or come after y's.
        static int compare_chains(const Label<Pack>* x, const Label<Pack>* y) {
            while (x != y) {  // a shared parent has one chain
                if (x == nullptr || y == nullptr) {
                    // What is left of the longer chain may be a start label,
                    // which has no arc.
                    const Label<Pack>* rest = x == nullptr ? y : x;
                    while (rest != nullptr && rest->parent_arc < 0) {
                        rest = rest->parent;
                    }
                    if (rest == nullptr) {
                        return 0;
                    }
                    return x == nullptr ? -1 : 1;
                }
                if (x->parent_arc < 0) {
                    x = x->parent;
                } else if (y->parent_arc < 0) {
                    y = y->parent;
                } else if (x->parent_arc != y->parent_arc) {
                    return x->parent_arc < y->parent_arc ? -1 : 1;
                } else {
                    x = x->parent;
                    y = y->parent;
                }
            }
            return 0;
        }
    };

    /// Leaves the k cheapest of the candidates, in no order, and frees the
    /// memory of the rest. In time linear in their number, without a sort.
    static void keep_cheapest(std::vector<PathCandidate>& candidates, std::size_t k) {
        if (candidates.size() <= k) {
            return;
        }
        const auto end = candidates.begin() + static_cast<std::ptrdiff_t>(k);
        std::nth_element(candidates.begin(), end, candidates.end(), CandidateOrder{});
        candidates = std::vector<PathCandidate>(candidates.begin(), end);
    }

    /// The candidates a stopped solve sorts and builds from (#383): it
    /// promises no more than some valid paths, so not all it has.
    [[nodiscard]] std::size_t stopped_candidates_cap() const {
        const std::size_t built = built_paths_cap();
        return max_path_copies() * (built > 0 ? std::min(built, kUnpolledPaths) : kUnpolledPaths);
    }

    void collect_sink_candidates(std::vector<PathCandidate>& candidates, const BucketLabels& bl) {
        auto [start, end] = vertex_bucket_range(pv_.sink);
        for (int bi = start; bi < end; ++bi) {
            for (const auto* L : bl.at(bi).labels) {
                if (L->dominated) {
                    continue;
                }
                // A symmetric depot's start label is no tour: cost_of refuses
                // the empty walk there, and under a positive theta it was
                // returned as one (#263).
                if (opts_.symmetric && L->parent == nullptr) {
                    continue;
                }
                if (L->cost < opts_.theta) {
                    candidates.push_back({L->cost, L->real_cost, L, nullptr, -1});
                }
            }
        }
    }

    /// True when every label on L's parent chain is at v and the chain starts
    /// at a start label (parent_arc -1): the start label at v, possibly
    /// jump-boosted, rather than a path that left v and came back.
    static bool never_left(const Label<Pack>* L, int v) {
        for (; L != nullptr; L = L->parent) {
            if (L->vertex != v) {
                return false;
            }
        }
        return true;
    }

    /// Whether this solve filters the join's forward labels (join_dominance).
    /// Exact only: a heuristic stage's dominance ignores resources, so it may
    /// drop a label whose join the dominator cannot make. Eager dominance has
    /// compared these labels already.
    [[nodiscard]] bool join_dominance_active() const {
        return opts_.join_dominance && opts_.stage == Stage::Exact && !eager_dominance_active();
    }

    /// Marks each forward label left for the join that a label in another
    /// bucket of its vertex dominates (#208, #321): labelling skips a label
    /// past the midpoint before its lazy check. Only labels the join's cost
    /// bounds let it read are checked. They stay in their buckets, marked: the
    /// join and the elimination skip them, c_best keeps its lower value, and
    /// none is released, so nothing points to a reused slot. Backward labels
    /// are not checked: one past the midpoint is below every head of a join
    /// with a forward label past it, so the join reads none of them.
    void mark_dominated_before_join() {
        const int64_t labelling_checks = fw_counters_.dominance_checks;
        const AdjacencyView adj = adj_.view();
        // Asked to stop, it leaves the rest unmarked, for a join that stops too.
        PollPace pace = new_pace(Direction::Forward, kMaxJoinStride);
        pace.work_due = labelling_checks + kWorkPerRead;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            // As in passes_must_end(): vertices with few labels grow a stride
            // that would skip all the crowded ones after them.
            if (fw_counters_.dominance_checks >= pace.work_due) {
                pace.work_due = fw_counters_.dominance_checks + kWorkPerRead;
                pace.left = 1;
            }
            if (stop_asked(pace)) {
                break;
            }
            // Nothing joins out of the sink, nor out of a finished depot tour,
            // and the source label is extended.
            if (v == pv_.source || v == pv_.sink) {
                continue;
            }
            // The least a join adds to a label at v, as the join bounds it.
            double least = INF;
            for (const int a : adj.outgoing(v)) {
                const int j = pv_.arc_to[a];
                if (!opts_.symmetric && j == pv_.source) {
                    continue;
                }
                const double arc_cost = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
                least = std::min(least, arc_cost + vertex_min_bw_c_best_[j] + min_dom_cost_);
            }
            const auto [start, end] = vertex_bucket_range(v);
            for (int bi = start; bi < end; ++bi) {
                const BucketColumn& col = fw_labels_.at(bi);
                for (std::size_t i = 0; i < col.labels.size(); ++i) {
                    if (col.costs[i] + least >= opts_.theta) {
                        break;  // sorted
                    }
                    auto* L = col.labels[i];
                    if (!L->dominated && !L->extended &&
                        dominated_in_adjacent_buckets(L, bi, Direction::Forward, fw_labels_)) {
                        L->dominated = true;
                        ++join_dominated_labels_;
                    }
                }
            }
        }
        fw_counters_.dominance_checks = labelling_checks;
    }

    /// The least restrictive join states of each bw bucket a join chunk has
    /// read (side_join_bound, #336), made at its first read.
    struct JoinRelaxations {
        static constexpr int kUnread = -1;
        static constexpr int kEmpty = -2;  // no label to join
        std::vector<int> slot;             // by bucket: into states, or the above
        std::vector<typename Pack::StatesTuple> states;
    };

    /// Whether the pack refuses fw_states, already across the join's arc, at
    /// every label the join reads in bucket bi of vertex v, whose column is
    /// col. False says nothing.
    bool join_bucket_refused(JoinRelaxations& relaxed, Symmetry sym, int v, int bi,
                             const BucketColumn& col, const Pack::StatesTuple& fw_states) const {
        int& slot = relaxed.slot[bi];
        if (slot == JoinRelaxations::kUnread) {
            slot = JoinRelaxations::kEmpty;
            for (const auto* L : col.labels) {
                if (L->dominated) {
                    continue;
                }
                if (slot == JoinRelaxations::kEmpty) {
                    slot = static_cast<int>(relaxed.states.size());
                    relaxed.states.push_back(L->resource_states);
                } else {
                    pack_.relax_for_join(sym, relaxed.states.back(), L->resource_states);
                }
            }
        }
        return slot == JoinRelaxations::kEmpty ||
               pack_.refuses_relaxed(sym, v, fw_states, relaxed.states[slot]);
    }

    /// Appends the joins under theta to candidates and returns how many more
    /// it left out (see `keep` below), for select_and_realize. Under
    /// max_enum_paths those already in candidates count too, and past the cap
    /// it appends none and marks the enumeration cut.
    std::size_t collect_concat_candidates(std::vector<PathCandidate>& candidates) {
        Symmetry sym = opts_.symmetric ? Symmetry::Symmetric : Symmetry::Asymmetric;

        // Across-arc concatenation: for each arc a = (i,j), join fw labels at i
        // with bw labels at j using on-the-fly extend through arc a.
        // Each path is joined once, at the arc out of the one fw label on its
        // chain that was stored but never extended: normally its first label
        // past the midpoint, or one left over when a
        // label cap stopped the labeling. A path whose fw labels all stay at or
        // below the midpoint, or first pass it at the sink, is a fw sink label
        // instead.
        // With cross_join, an extended label is joined too, across the arcs
        // that cross the midpoint: it has no child there (crosses()). An
        // unextended one, past_mid() yet within the pad or left by a cap, is
        // joined across every arc. So a chain still has one join: at its
        // first crossing arc or its unextended end, whichever it has.
        // Parallelized over arc chunks via executor. Each thread accumulates
        // into a stack-local vector, then moves it into a per-chunk slot at
        // the end. This avoids false sharing on shared vector headers during
        // the hot loop (each push_back only touches stack memory).
        int n_arcs = pv_.n_arcs;
        int n_chunks = executor_.n_threads();
        std::vector<std::vector<PathCandidate>> chunk_candidates(n_chunks);
        std::vector<std::size_t> chunk_dropped(n_chunks, 0);

        // With path_limit() = K and each path joined once (no multi-jump
        // front, which needs every copy for select_distinct), select_and_realize
        // returns only the K cheapest joins: a chunk keeps those in a
        // max-heap, not every join under theta, which ran to tens of GB at
        // ng24 on spprclib instances (#197). Outside Enumerate, the heap's
        // worst cost then prunes the chunk's search nearly as theta does;
        // Enumerate still visits and counts every join, since one past K
        // marks it cut.
        // Symmetric mode joins a tour once per orientation, and the two are
        // one path (#268): the heap keeps 2K, so a full heap still holds K
        // distinct tours, and one join past it still means more than K.
        const bool multi_front = multi_jump_front_[0].load(std::memory_order_relaxed) ||
                                 multi_jump_front_[1].load(std::memory_order_relaxed);
        const int limit = path_limit();
        // Under max_enum_paths (#381) a chunk keeps every join, and counts
        // them towards the cap for all chunks, kJoinBatch at a time.
        const std::size_t cap = enum_candidate_cap();
        const std::size_t keep = (limit > 0 && !multi_front && cap == 0)
                                     ? max_path_copies() * static_cast<std::size_t>(limit)
                                     : 0;
        const bool tighten = keep > 0 && opts_.stage != Stage::Enumerate;
        // A chunk that keeps every join outside Enumerate also counts them for
        // all chunks, and past max_join_candidates each turns to a heap of
        // the past_bound cheapest (#383). The chunks pass it together or not
        // at all, as the joins under theta are the same in any chunks.
        const std::size_t bound_at =
            keep == 0 && opts_.stage != Stage::Enumerate ? opts_.max_join_candidates : 0;
        const std::size_t past_bound = bound_at > 0 ? candidates_past_bound() : 0;
        const std::size_t count_to = cap > 0 ? cap : bound_at;
        // Opt-in (#210): the chunks also prune by the least of their heaps'
        // worst costs. A chunk whose heap is full at cost B holds `keep`
        // joins costing B or less, so a join costing more than B is not
        // needed beyond them, whichever chunk finds it. One costing B is
        // kept, for the sort to settle (#361).
        const bool share = tighten && opts_.shared_join_bound && n_chunks > 1;
        // A cache line of its own: a CAS must not evict the stack data the
        // chunks read beside it.
        struct alignas(64) SharedBound {
            std::atomic<double> v;
        } shared{.v{INF}};
        std::atomic<double>& shared_last = shared.v;
        struct alignas(64) SharedCount {
            std::atomic<std::size_t> v;
        } shared_count{.v{candidates.size()}};
        std::atomic<std::size_t>& gathered = shared_count.v;
        constexpr CandidateOrder kOrder;

        const bool side_bound = Pack::relaxes_for_join && mode_opts_.side_join_bound;

        // A bound on the bw labels in each bucket the join reads. Symmetric
        // mode reads the raw fw buckets, so there it is their own c_best:
        // bw_c_best_ holds the mirror bucket's, which on a 2D grid does not
        // cover a raw label high on one axis only (#270).
        const std::vector<double>& join_c_best = opts_.symmetric ? c_best_ : bw_c_best_;
        const bool cross = crossing_;
        // Not with cross, which joins extended labels across some arcs.
        const bool skip_extended = opts_.join_skip_extended && !cross;
        // A cap left labels unextended below the midpoint too. Those of an
        // enumeration (max_enum_labels, max_paths) set no label_cap_hit_.
        const bool capped = label_cap_hit_.load(std::memory_order_relaxed) || !enum_complete_;
        // The least of it from each bucket to its vertex's last (#207).
        std::vector<double> bw_c_best_suffix(buckets_.size());
        for (int v = 0; v < pv_.n_vertices; ++v) {
            auto [start, end] = vertex_bucket_range(v);
            double least = INF;
            for (int bi = end - 1; bi >= start; --bi) {
                least = std::min(least, join_c_best[bi]);
                bw_c_best_suffix[bi] = least;
            }
        }

        executor_.parallel_for_chunked(0, n_arcs, [&](int c_begin, int c_end, int chunk_idx) {
            std::vector<PathCandidate> local;
            std::size_t dropped = 0;
            std::size_t counted = 0;  // of local, in gathered
            // The heap's size, 0 = keep every join, and whether it prunes:
            // keep and tighten, until the chunk turns to a heap.
            std::size_t heap_size = keep;
            bool prunes = tighten;
            JoinRelaxations relaxed;
            if (side_bound) {
                relaxed.slot.assign(buckets_.size(), JoinRelaxations::kUnread);
            }
            // By fw bucket, how many of its first labels this chunk has found
            // extended or dominated: no arc joins those, so the next one
            // starts after them (join_skip_extended, #349).
            std::vector<std::size_t> spent;
            if (skip_extended) {
                spent.assign(buckets_.size(), 0);
            }
            // A join is kept below theta and at `last` or below: the worst
            // cost of a full heap, this chunk's or with `share` any chunk's.
            // One at `last` itself may come before those kept there (#361).
            double last = INF;
            // The search skips what its lower bounds put at `bound` or above:
            // theta, or `last` and the pad of the arc at hand. A bound adds a
            // join's costs up in another order than the join does, so without
            // the pad rounding could skip one that costs `last` or an ulp less.
            double bound = opts_.theta;
            double arc_magnitude = 0.0;  // of the terms a bound over the arc adds up
            auto set_bound = [&] {
                // No partial sum passes 4 times the magnitudes' sum, and a join
                // and its bound round about five times each, by half an ulp.
                // That takes a pack that charges for a join or nothing, as
                // rank-1 cuts do: a large charge that a negative
                // concatenation_cost takes back rounds by more.
                constexpr double kPad = 32 * std::numeric_limits<double>::epsilon();
                bound = std::min(opts_.theta, last + (kPad * (std::abs(last) + arc_magnitude)));
            };
            PollPace pace = new_pace(Direction::Forward, kMaxJoinStride);
            // The bound, first lowered to the shared one when that is on.
            auto cur_bound = [&] {
                if (share) {
                    const double other = shared_last.load(std::memory_order_relaxed);
                    if (other < last) {
                        last = other;
                        set_bound();
                    }
                }
                return bound;
            };
            auto lower_last = [&] {
                if (prunes && local.size() == heap_size && local.front().reduced_cost < last) {
                    last = local.front().reduced_cost;
                    set_bound();
                }
            };
            auto turn_to_heap = [&] {
                heap_size = past_bound;
                prunes = true;
                keep_cheapest(local, heap_size);
                std::ranges::make_heap(local, kOrder);
                lower_last();
            };
            auto emit = [&](const PathCandidate& c) {
                if (heap_size == 0 || local.size() < heap_size) {
                    local.push_back(c);
                    if (heap_size > 0) {
                        std::ranges::push_heap(local, kOrder);
                    } else if (count_to > 0 && local.size() - counted == kJoinBatch) {
                        counted = local.size();
                        if (gathered.fetch_add(kJoinBatch, std::memory_order_relaxed) + kJoinBatch >
                            count_to) {
                            if (cap > 0) {
                                // Nothing costs less than these: every test
                                // against them skips the rest of the chunk.
                                last = -INF;
                                bound = -INF;
                            } else {
                                turn_to_heap();
                            }
                        }
                    }
                } else {
                    ++dropped;
                    if (!kOrder(c, local.front())) {
                        return;
                    }
                    std::ranges::pop_heap(local, kOrder);
                    local.back() = c;
                    std::ranges::push_heap(local, kOrder);
                }
                const double before = last;
                lower_last();
                if (share && last < before) {
                    double cur = shared_last.load(std::memory_order_relaxed);
                    while (last < cur && !shared_last.compare_exchange_weak(
                                             cur, last, std::memory_order_relaxed)) {
                    }
                }
            };
            for (int a = c_begin; a < c_end; ++a) {
                int i = pv_.arc_from[a];
                int j = pv_.arc_to[a];
                // No path leaves the sink or enters the source (#124, #125; with
                // source == sink outside symmetric mode, depot_is_empty_path).
                // A symmetric depot (source == sink, #126) holds both start
                // labels and finished tours; the guards below join only labels
                // whose whole chain stayed at the depot.
                if (!opts_.symmetric && (i == pv_.sink || j == pv_.source)) {
                    continue;
                }
                const bool from_source = i == pv_.source;
                const bool to_sink = j == pv_.sink;

                double arc_cost = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
                double arc_real_cost = pv_.arc_base_cost[a];
                // Also while the chunk prunes by theta alone: it may turn to a
                // heap within this arc.
                arc_magnitude = std::abs(vertex_min_c_best_[i]) +
                                std::abs(vertex_min_bw_c_best_[j]) + std::abs(arc_cost) +
                                std::abs(min_dom_cost_);
                if (prunes) {
                    set_bound();
                }

                // Arc-level skip: if even the cheapest fw@i + bw@j can't beat theta
                if (vertex_min_c_best_[i] + vertex_min_bw_c_best_[j] + arc_cost + min_dom_cost_ >=
                    cur_bound()) {
                    continue;
                }
                // Asked to stop, the chunk keeps the joins it has. Not asked at
                // an arc skipped above: those take no time (#325).
                if (stop_asked(pace)) {
                    break;
                }
                // Another chunk may have passed the cap, or the bound.
                if (count_to > 0 && heap_size == 0 &&
                    gathered.load(std::memory_order_relaxed) > count_to) {
                    if (cap > 0) {
                        break;
                    }
                    turn_to_heap();
                }

                auto [fw_start, fw_end] = vertex_bucket_range(i);
                const int bw_start = vertex_bucket_start_[j];
                const std::array<int, 2> bw_nb = vertex_n_buckets_[j];
                if (cross && !capped) {
                    fw_start +=
                        bucket_axis_offset(i, 0, least_cross_joined(a)) * vertex_n_buckets_[i][1];
                }

                for (int fbi = fw_start; fbi < fw_end; ++fbi) {
                    // Per-fw-bucket c_best skip
                    if (c_best_[fbi] + arc_cost + vertex_min_bw_c_best_[j] + min_dom_cost_ >=
                        cur_bound()) {
                        continue;
                    }

                    const BucketColumn& fw_col = fw_labels_.at(fbi);
                    const auto& fw_costs = fw_col.costs;
                    for (std::size_t fi = skip_extended ? spent[fbi] : 0; fi < fw_col.labels.size();
                         ++fi) {
                        // Sorted fw cost break
                        if (fw_costs[fi] + arc_cost + vertex_min_bw_c_best_[j] + min_dom_cost_ >=
                            cur_bound()) {
                            break;
                        }
                        const auto* fw = fw_col.labels[fi];
                        if (skip_extended && fi == spent[fbi] && (fw->dominated || fw->extended)) {
                            ++spent[fbi];
                            continue;
                        }
                        // An extended fw went on along a: the path is joined
                        // further on, or is a sink label. Not so where
                        // cross_join has a join take it across.
                        if (fw->dominated || (fw->extended && !(cross && crosses(fw, a))) ||
                            warm_extended(fw, a) || (from_source && !never_left(fw, pv_.source))) {
                            continue;
                        }

                        double fw_arc = fw->cost + arc_cost;

                        // Hoist per-resource feasibility thresholds out of the bbi loop —
                        // they depend only on fw, arc a, and vertex j, all fixed here.
                        // Asymmetric: test bw->q[r] >= q_thr_forward[r].
                        // Symmetric: bw stores raw q; the mirrored q_bw = lb + ub - bw->q[r]
                        // must satisfy q_bw >= q_thr_forward[r], which rearranges to
                        // bw->q[r] <= q_thr_mirror[r] = lb + ub - q_thr_forward[r].
                        // The tests keep an EPS on q, which dominance does not (#114):
                        // fw and bw labels sum a path's consumptions from opposite
                        // ends, so the two round apart.
                        double q_thr_forward[2] = {0.0, 0.0};
                        double q_thr_mirror[2] = {0.0, 0.0};
                        // The bw buckets of j that can hold a feasible bw
                        // label, as offsets [k_lo, k_hi] per axis (#207):
                        // asymmetric, those holding a q >= q_thr_forward −
                        // EPS; symmetric, a raw q <= q_thr_mirror + EPS.
                        // Padded past the feasibility tests below, whose
                        // rounding they need not match: a bucket left out
                        // holds no label those tests pass, so the joins and
                        // their order are as without the range.
                        std::array<int, 2> k_lo = {0, 0};
                        std::array<int, 2> k_hi = {bw_nb[0] - 1, bw_nb[1] - 1};
                        for (int r = 0; r < n_main_; ++r) {
                            const double lb_j = pv_.vertex_lb[r][j];
                            const double ub_j = pv_.vertex_ub[r][j];
                            double fw_after_arc = fw->q[r] + pv_.arc_resource[r][a];
                            fw_after_arc = std::max(fw_after_arc, lb_j);
                            q_thr_forward[r] = fw_after_arc;
                            q_thr_mirror[r] = lb_j + ub_j - fw_after_arc;
                            const double pad = join_pad(j, r, fw_after_arc);
                            if (opts_.symmetric) {
                                k_hi[r] = bucket_axis_offset(j, r, q_thr_mirror[r] + pad);
                            } else {
                                k_lo[r] = bucket_axis_offset(j, r, fw_after_arc - pad);
                            }
                        }
                        // From this fw label's bound: a later, tighter one
                        // is still checked at emission. A shared bound is
                        // read again at each bw bucket.
                        double break_thr = bound - fw_arc - min_dom_cost_;

                        // c_best_ covers the buckets below its own on both
                        // axes, so its value at k_hi bounds all those the
                        // loop below visits, and the skip there refuses each.
                        if (opts_.symmetric && opts_.arrival_join_bound &&
                            fw_arc + c_best_[bw_start + k_hi[0] * bw_nb[1] + k_hi[1]] +
                                    min_dom_cost_ >=
                                bound) {
                            continue;
                        }

                        // fw's states across a, the same for every bw label:
                        // extended once, at the first pair that passes the
                        // filters (#335), since often none does, or with
                        // side_join_bound at the first bucket. Its cost is
                        // not in break_thr: min_dom_cost_ bounds it and the
                        // concatenation cost together, neither one alone.
                        std::optional<std::pair<typename Pack::StatesTuple, double>> fw_ext;

                        // Set when no bw label still to visit can join fw.
                        bool rest_skipped = false;

                        // Makes fw_ext; false, ending the scan, when fw
                        // cannot cross a.
                        auto extend_fw = [&] {
                            if (!fw_ext) {
                                fw_ext.emplace(pack_.extend_along_arc(Direction::Forward,
                                                                      fw->resource_states, a));
                                rest_skipped = fw_ext->second >= INF;
                            }
                            return !rest_skipped;
                        };

                        // Unified emission path for any (bw, bw_cost) pair that has
                        // already passed feasibility. Keeps the SIMD per-lane loop
                        // and the scalar tail from drifting.
                        auto try_emit_concat = [&](const Label<Pack>* bw, double bw_cost) {
                            if (to_sink && !never_left(bw, pv_.sink)) {
                                return;
                            }
                            double total_cost = fw_arc + bw_cost;
                            double total_real_cost = fw->real_cost + bw->real_cost + arc_real_cost;
                            if constexpr (Pack::size > 0) {
                                if (!extend_fw()) {
                                    return;
                                }
                                const auto& [ext_states, ext_cost] = *fw_ext;
                                total_cost += ext_cost;
                                double cc = pack_.concatenation_cost(sym, j, ext_states,
                                                                     bw->resource_states);
                                if (cc >= INF) {
                                    return;
                                }
                                total_cost += cc;
                            }
                            if (total_cost < opts_.theta && total_cost <= last) {
                                emit({total_cost, total_real_cost, fw, bw, a});
                            }
                        };

                        // Buckets in increasing index, so bw_c_best_suffix
                        // bounds every bucket still to visit: once it fails
                        // the bw_c_best skip below, so does each of them.
                        for (int k0 = k_lo[0]; k0 <= k_hi[0] && !rest_skipped; ++k0) {
                            const int row = bw_start + k0 * bw_nb[1];
                            for (int bbi = row + k_lo[1]; bbi <= row + k_hi[1] && !rest_skipped;
                                 ++bbi) {
                                if (share) {
                                    break_thr = cur_bound() - fw_arc - min_dom_cost_;
                                }
                                if (fw_arc + bw_c_best_suffix[bbi] + min_dom_cost_ >= bound) {
                                    rest_skipped = true;
                                    break;
                                }
                                // Per-bw-bucket c_best skip
                                if (fw_arc + join_c_best[bbi] + min_dom_cost_ >= bound) {
                                    continue;
                                }

                                const BucketColumn& bw_col =
                                    opts_.symmetric ? fw_labels_.at(bbi) : bw_labels_.at(bbi);
                                if (side_bound) {
                                    if (!extend_fw()) {
                                        break;
                                    }
                                    if (join_bucket_refused(relaxed, sym, j, bbi, bw_col,
                                                            fw_ext->first)) {
                                        continue;
                                    }
                                }
                                const auto& bw_costs = bw_col.costs;
#ifdef BGSPPRC_HAS_SIMD
                                const auto& bw_q0 = bw_col.q0;
                                const auto& bw_q1 = bw_col.q1;
#endif
                                const auto& bw_labels = bw_col.labels;
                                const std::size_t n_bw = bw_labels.size();

                                std::size_t li = 0;
#ifdef BGSPPRC_HAS_SIMD
                                namespace stdx = std::experimental;
                                using simd_d = stdx::native_simd<double>;
                                constexpr std::size_t W = simd_d::size();

                                const simd_d break_vec(break_thr);
                                const simd_d q0_thr_fw(q_thr_forward[0] - EPS);
                                const simd_d q0_thr_mr(q_thr_mirror[0] + EPS);
                                const simd_d q1_thr_fw(q_thr_forward[1] - EPS);
                                const simd_d q1_thr_mr(q_thr_mirror[1] + EPS);

                                for (; li + W <= n_bw && !rest_skipped; li += W) {
                                    // Prefetch label pointers for this chunk.
                                    for (std::size_t pf = 0; pf < W; ++pf) {
                                        BGSPPRC_PREFETCH_R(bw_labels[li + pf]);
                                    }

                                    simd_d cost_vec(bw_costs.data() + li, stdx::element_aligned);
                                    // Sorted-cost break: if every lane already exceeds break_thr,
                                    // the rest of the bucket cannot succeed either. Falling
                                    // through to the scalar tail will re-detect this on its
                                    // first iteration and break, so no flag is needed.
                                    auto cost_mask = cost_vec < break_vec;
                                    if (!stdx::any_of(cost_mask)) {
                                        break;
                                    }

                                    auto mask = cost_mask;
                                    if (n_main_ >= 1) {
                                        simd_d q0_vec(bw_q0.data() + li, stdx::element_aligned);
                                        if (opts_.symmetric) {
                                            mask = mask & (q0_vec <= q0_thr_mr);
                                        } else {
                                            mask = mask & (q0_vec >= q0_thr_fw);
                                        }
                                        if (!stdx::any_of(mask)) {
                                            continue;
                                        }
                                    }
                                    if (n_main_ >= 2) {
                                        simd_d q1_vec(bw_q1.data() + li, stdx::element_aligned);
                                        if (opts_.symmetric) {
                                            mask = mask & (q1_vec <= q1_thr_mr);
                                        } else {
                                            mask = mask & (q1_vec >= q1_thr_fw);
                                        }
                                        if (!stdx::any_of(mask)) {
                                            continue;
                                        }
                                    }

                                    for (std::size_t k = 0; k < W; ++k) {
                                        if (!mask[k]) {
                                            continue;
                                        }
                                        const auto* bw = bw_labels[li + k];
                                        if (bw->dominated) {
                                            continue;
                                        }
                                        try_emit_concat(bw, bw_costs[li + k]);
                                    }
                                }
#endif

                                for (; li < n_bw && !rest_skipped; ++li) {
                                    // Prefetch next bw label while processing current one
                                    if (li + 1 < n_bw) {
                                        BGSPPRC_PREFETCH_R(bw_labels[li + 1]);
                                    }
                                    // Sorted bw cost break
                                    if (bw_costs[li] >= break_thr) {
                                        break;
                                    }

                                    const auto* bw = bw_labels[li];
                                    if (bw->dominated) {
                                        continue;
                                    }

                                    bool feasible = true;
                                    for (int r = 0; r < n_main_; ++r) {
                                        double q_bw = opts_.symmetric
                                                          ? (pv_.vertex_lb[r][j] +
                                                             pv_.vertex_ub[r][j] - bw->q[r])
                                                          : bw->q[r];
                                        if (q_thr_forward[r] > q_bw + EPS) {
                                            feasible = false;
                                            break;
                                        }
                                    }
                                    if (!feasible) {
                                        continue;
                                    }

                                    try_emit_concat(bw, bw_costs[li]);
                                }
                            }
                        }
                    }
                }
            }
            // So that without a chunk turned to a heap they are all counted.
            if (bound_at > 0 && heap_size == 0) {
                gathered.fetch_add(local.size() - counted, std::memory_order_relaxed);
            }
            // Single move into the shared slot — only touches the shared
            // vector header once per chunk, not once per push_back.
            chunk_candidates[chunk_idx] = std::move(local);
            chunk_dropped[chunk_idx] = dropped;
        });

        auto count = [&] {
            std::size_t total = candidates.size();
            for (const auto& chunk : chunk_candidates) {
                total += chunk.size();
            }
            return total;
        };
        if (const std::size_t total = count(); cap > 0 && total > cap) {
            path_candidates_ = static_cast<int64_t>(total);
            enum_complete_ = false;
            return 0;
        }
        // What is not to be sorted is not merged either: all but the few a
        // stopped solve takes, or past max_join_candidates all but the
        // cheapest, of the chunks that ended before it was passed too.
        const bool stopped = stop_asked_between();
        past_join_bound_ = bound_at > 0 && gathered.load(std::memory_order_relaxed) > bound_at;
        if (stopped || past_join_bound_) {
            const std::size_t most = stopped ? stopped_candidates_cap() : past_bound;
            executor_.parallel_for(0, n_chunks,
                                   [&](int c) { keep_cheapest(chunk_candidates[c], most); });
        }
        // Merge per-chunk results into output. Reserve once to avoid
        // repeated reallocations as chunks are appended, and free each chunk
        // once copied: the block allocated here is as large as all of them, but
        // its pages are first written as they are filled, so what is in use
        // beyond the joins is about the largest chunk at most. That is all of
        // them with one thread. The sink's labels come next, and must not make
        // it grow to twice its size.
        std::size_t at_sink = 0;
        for (auto [bi, end] = vertex_bucket_range(pv_.sink); bi < end; ++bi) {
            at_sink += fw_labels_.at(bi).labels.size();
        }
        candidates.reserve(count() + at_sink);
        for (auto& chunk : chunk_candidates) {
            candidates.insert(candidates.end(), chunk.begin(), chunk.end());
            chunk = std::vector<PathCandidate>();
        }
        if (past_join_bound_) {
            return 0;  // select_and_realize cuts the candidates itself
        }
        std::size_t dropped = 0;
        for (std::size_t d : chunk_dropped) {
            dropped += d;
        }
        return dropped;
    }

    Path realize_path(const PathCandidate& c) {
        Path p;
        if (c.bw_label == nullptr) {
            // Sink path — just walk the forward label's parent chain
            c.fw_label->get_path(p.vertices, p.arcs);
        } else {
            // Concatenation path: fw subpath + arc + bw subpath
            c.fw_label->get_path(p.vertices, p.arcs);
            p.arcs.push_back(c.concat_arc);
            int j = pv_.arc_to[c.concat_arc];
            p.vertices.push_back(j);
            if (opts_.symmetric) {
                append_symmetric_bw_subpath(p, c.bw_label);
            } else {
                append_bw_subpath(p, c.bw_label);
            }
        }
        p.reduced_cost = c.reduced_cost;
        p.original_cost = c.original_cost;
        return p;
    }

    /// left_out: candidates under theta the collection did not keep, each
    /// costing no less than the path_limit() cheapest kept
    /// (collect_concat_candidates); they count toward cutting Enumerate.
    std::vector<Path> select_and_realize(std::vector<PathCandidate>& candidates,
                                         std::size_t left_out = 0) {
        // The sort is not polled, so a solve asked to stop by now sorts only
        // the few it returns, and one past max_join_candidates its cheapest.
        if (stop_asked_between()) {
            keep_cheapest(candidates, stopped_candidates_cap());
        } else if (past_join_bound_) {
            const std::size_t most = candidates_past_bound();
            // As many as that may be all there are, but a full heap does not
            // say whether the search skipped more.
            paths_cut_ = candidates.size() >= most;
            keep_cheapest(candidates, most);
        }
        path_candidates_ = static_cast<int64_t>(candidates.size());
        constexpr CandidateOrder kOrder;

        const bool multi_front = multi_jump_front_[0].load(std::memory_order_relaxed) ||
                                 multi_jump_front_[1].load(std::memory_order_relaxed);
        if (multi_front || opts_.symmetric) {
            assert(!multi_front || left_out == 0);
            return select_distinct(candidates, left_out);
        }

        int limit = static_cast<int>(candidates.size());
        if (const int most = path_limit();
            most > 0 && candidates.size() + left_out > static_cast<std::size_t>(most)) {
            limit = std::min(limit, most);  // a stopped solve may hold fewer
            std::partial_sort(candidates.begin(), candidates.begin() + limit, candidates.end(),
                              kOrder);
            candidates.resize(limit);
            if (opts_.stage == Stage::Enumerate) {
                enum_complete_ = false;
            }
        } else if (limit > 1) {
            parallel_sort(executor_, candidates.begin(), candidates.end(), kOrder);
        }

        // max_built_paths builds only a prefix of the sorted candidates (#324).
        std::size_t build = candidates.size();
        if (const std::size_t cap = built_paths_cap(); cap > 0) {
            build = std::min(build, cap);
        }
        std::vector<Path> paths;
        paths.reserve(build);
        for (std::size_t i = 0; i < build; ++i) {
            if (i >= kUnpolledPaths && stop_asked(pace_[0])) {
                break;
            }
            paths.push_back(realize_path(candidates[i]));
        }
        return paths;
    }

    /// The cheapest paths a solve builds without asking whether to stop: some
    /// milliseconds, and what a stopped solve returns at most of those it has.
    static constexpr std::size_t kUnpolledPaths = 4096;

    /// The paths a solve without a limit on them returns once it is past
    /// max_join_candidates (#383): many more than a caller prices with, and
    /// few enough to keep that many joins a thread (2.6 MB).
    static constexpr std::size_t kPathsPastBound = 65536;

    /// How many paths max_built_paths lets a solve build, 0 = all (#324).
    /// Stage::Enumerate ignores it: an enumeration returns every path.
    [[nodiscard]] std::size_t built_paths_cap() const {
        return opts_.stage == Stage::Enumerate ? 0
                                               : static_cast<std::size_t>(opts_.max_built_paths);
    }

    /// The most paths a solve outside Stage::Enumerate returns, 0 = all: the
    /// smaller of max_paths and max_built_paths.
    [[nodiscard]] std::size_t paths_wanted() const {
        const auto paths = static_cast<std::size_t>(std::max(opts_.max_paths, 0));
        const std::size_t built = built_paths_cap();
        return paths > 0 && built > 0 ? std::min(paths, built) : std::max(paths, built);
    }

    /// The candidates a solve past max_join_candidates sorts and builds from
    /// (#383), and the size of a chunk's heap there: enough for the paths
    /// wanted, but where a multi-jump front may find one path many times. With
    /// no limit on the paths, or such a front, kPathsPastBound.
    [[nodiscard]] std::size_t candidates_past_bound() const {
        const bool multi_front = multi_jump_front_[0].load(std::memory_order_relaxed) ||
                                 multi_jump_front_[1].load(std::memory_order_relaxed);
        const std::size_t wanted = paths_wanted();
        const std::size_t some = std::min(opts_.max_join_candidates, kPathsPastBound);
        return max_path_copies() * (wanted == 0 || multi_front ? std::max(wanted, some) : wanted);
    }

    /// The joins a chunk gathers before it counts them towards max_enum_paths
    /// or max_join_candidates, so that the threads do not meet at the count for
    /// each.
    static constexpr std::size_t kJoinBatch = 256;

    /// The distinct paths this solve may find under max_enum_paths (#381), with
    /// max_paths the smaller of the two; 0 = no such cap, or another stage.
    [[nodiscard]] int enum_path_cap() const {
        if (opts_.stage != Stage::Enumerate || opts_.max_enum_paths == 0) {
            return 0;
        }
        return opts_.max_paths > 0 ? std::min(opts_.max_paths, opts_.max_enum_paths)
                                   : opts_.max_enum_paths;
    }

    /// enum_path_cap() in candidates: more of them are more paths than it
    /// allows, repeats of a multi-jump front aside.
    [[nodiscard]] std::size_t enum_candidate_cap() const {
        return max_path_copies() * static_cast<std::size_t>(enum_path_cap());
    }

    /// Whether this solve is an enumeration under max_enum_paths that was cut
    /// or stopped, and so returns no path.
    [[nodiscard]] bool enumeration_void() const {
        return enum_path_cap() > 0 &&
               (!enum_complete_.load(std::memory_order_relaxed) || interrupted());
    }

    /// The K the join and the sort are pruned to, 0 = none: max_paths, or
    /// with prune_to_built_paths the smaller of it and max_built_paths (#332),
    /// which Stage::Enumerate ignores, or enum_path_cap(). Prune by this, never
    /// by max_paths alone.
    [[nodiscard]] int path_limit() const {
        if (const int cap = enum_path_cap(); cap > 0) {
            return cap;
        }
        const int built = opts_.prune_to_built_paths ? static_cast<int>(built_paths_cap()) : 0;
        if (built == 0) {
            return opts_.max_paths;
        }
        return opts_.max_paths > 0 ? std::min(opts_.max_paths, built) : built;
    }

    /// select_and_realize when one path may be among the candidates more
    /// than once (#164). On a 2D grid a bucket lacking arc a jumps to every
    /// Pareto-minimal (fw) / maximal (bw) bucket of its vertex holding a, so
    /// one label extended along a can become two, for the same arcs at
    /// incomparable q. Neither dominates the other, and Enumerate keeps both
    /// anyway, so the path, and every path extending it, reaches the sink or
    /// is joined once per such label. Dropping one label would lose the paths
    /// only its q admits, so the result is made distinct instead: every
    /// candidate is realized in cost order and a repeat of an earlier one's
    /// arcs is skipped, keeping the cheapest (repeats cost the same up to the
    /// rounding of the order they were summed in). max_paths caps the distinct
    /// paths returned, and a distinct one past it marks Enumerate cut. Its
    /// labelling stops earlier, at max_paths sink labels (passes_must_end),
    /// which counts repeats, so a cut enumeration may return fewer. Its
    /// max_enum_labels counts every copy too, and copies multiply along a
    /// path through several such fronts, so either cap can clear
    /// enumeration_complete() where the distinct paths alone would not.
    ///
    /// Symmetric mode comes here too (#268): it reaches each tour once per
    /// orientation, and a tour and its reverse are one path. Each candidate
    /// is turned to its canonical orientation (canonicalize_tour) before the
    /// repeat check. The orientations cannot be told apart before realizing,
    /// since dominance may keep either one's labels and drop the other's.
    /// left_out (symmetric only: a multi-jump front keeps every join) counts
    /// joins past each chunk's 2·max_paths cheapest; one means more than
    /// max_paths distinct tours, so it marks Enumerate cut.
    std::vector<Path> select_distinct(std::vector<PathCandidate>& candidates,
                                      std::size_t left_out) {
        constexpr CandidateOrder kOrder;
        if (left_out > 0 && opts_.stage == Stage::Enumerate) {
            enum_complete_ = false;
        }
        // With a path_limit(), sort only a prefix in cost order, as
        // select_and_realize does, and widen it when repeats leave it short.
        const std::size_t n = candidates.size();
        std::size_t sorted = 0;
        auto sort_to = [&](std::size_t k) {
            k = std::min(k, n);
            if (sorted == 0 && k == n) {
                if (n > 1) {
                    parallel_sort(executor_, candidates.begin(), candidates.end(), kOrder);
                }
            } else {
                std::partial_sort(candidates.begin() + static_cast<std::ptrdiff_t>(sorted),
                                  candidates.begin() + static_cast<std::ptrdiff_t>(k),
                                  candidates.end(), kOrder);
            }
            sorted = k;
        };
        const int limit = path_limit();
        sort_to(limit > 0 ? max_path_copies() * static_cast<std::size_t>(limit) : n);
        auto hash_of = [](const std::vector<int>& arcs) {
            std::size_t h = arcs.size();
            for (int a : arcs) {
                h ^= std::hash<int>{}(a) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            }
            return h;
        };
        const std::size_t built_cap = built_paths_cap();
        // An enumeration's own cap where it has one (#381).
        const int most = opts_.stage == Stage::Enumerate ? limit : opts_.max_paths;
        std::vector<Path> paths;
        std::unordered_multimap<std::size_t, std::size_t> seen;  // hash -> paths index
        for (std::size_t i = 0; i < n; ++i) {
            if (i >= kUnpolledPaths && stop_asked(pace_[0])) {
                break;
            }
            const bool full = most > 0 && std::cmp_equal(paths.size(), most);
            if (full && opts_.stage != Stage::Enumerate) {
                break;  // only Enumerate asks whether a distinct one is left
            }
            if (i == sorted) {
                if (full) {
                    sorted = n;  // whether one is left needs no order
                } else {
                    sort_to(2 * sorted);
                }
            }
            Path p = realize_path(candidates[i]);
            if (opts_.symmetric) {
                canonicalize_tour(p);
            }
            const std::size_t h = hash_of(p.arcs);
            auto [lo, hi] = seen.equal_range(h);
            if (std::any_of(lo, hi,
                            [&](const auto& e) { return paths[e.second].arcs == p.arcs; })) {
                continue;
            }
            if (full) {
                enum_complete_ = false;
                break;
            }
            seen.emplace(h, paths.size());
            paths.push_back(std::move(p));
            // max_built_paths counts distinct paths, so a repeat skipped
            // above never leaves fewer (#324). Apart from `full`, which is
            // max_paths' (or max_enum_paths') and also asks Enumerate whether one is left.
            if (built_cap > 0 && paths.size() == built_cap) {
                break;
            }
        }
        return paths;
    }

    // ── Symmetric mode helpers ──

    /// How many candidates one path may be among, multi-jump fronts aside:
    /// 2 in symmetric mode, one per orientation (#268), else 1.
    std::size_t max_path_copies() const { return opts_.symmetric ? 2 : 1; }

    /// Turn a symmetric tour to its canonical orientation (#268): the one
    /// whose vertex sequence is lexicographically no greater than its
    /// reverse, ties (a palindrome) going to the smaller arc ids. The
    /// reverse takes each arc's paired_arc, which prices as it does, so the
    /// costs stand. A tour with an arc that has none is left as it is.
    void canonicalize_tour(Path& p) const {
        const auto& v = p.vertices;
        if (std::lexicographical_compare(v.begin(), v.end(), v.rbegin(), v.rend())) {
            return;
        }
        const bool palindrome = std::equal(v.begin(), v.end(), v.rbegin());
        std::vector<int> back;
        back.reserve(p.arcs.size());
        for (auto it = p.arcs.rbegin(); it != p.arcs.rend(); ++it) {
            const int opp = paired_arc(*it);
            if (opp < 0) {
                return;
            }
            back.push_back(opp);
        }
        if (palindrome && !std::ranges::lexicographical_compare(back, p.arcs)) {
            return;
        }
        std::ranges::reverse(p.vertices);
        p.arcs = std::move(back);
    }

    /// The arc a tour's reverse takes for arc a (#268), or -1 when there is
    /// none: among the arcs back over a (head to tail) alike it, the one
    /// whose rank by id is a's among the arcs along a alike it. Alike is the
    /// same resource use and original cost, and a reduced cost within
    /// kPairedCostTol of a's relative to the larger magnitude, since a
    /// caller's duals may price an arc and its arc back apart by rounding.
    /// Unlike mirror_arc, which gives parallel arcs alike one arc back, the
    /// pairing is an involution, checked: a tour turned around twice is
    /// itself, so two tours never turn into one. Ranked by id, whatever
    /// order a borrowed CSR lists the arcs in.
    int paired_arc(int a) const {
        const int b = rank_paired_arc(a);
        return b >= 0 && rank_paired_arc(b) == a ? b : -1;
    }

    static constexpr double kPairedCostTol = 1e-9;

    /// paired_arc before its involution check.
    int rank_paired_arc(int a) const {
        const int tail = pv_.arc_from[a];
        const int head = pv_.arc_to[a];
        const double rc = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
        auto alike = [&](int b) {
            const double brc = reduced_costs_ ? reduced_costs_[b] : pv_.arc_base_cost[b];
            if (!(std::abs(brc - rc) <=
                  kPairedCostTol * std::max({1.0, std::abs(brc), std::abs(rc)})) ||
                pv_.arc_base_cost[b] != pv_.arc_base_cost[a]) {
                return false;
            }
            for (int r = 0; r < pv_.n_resources; ++r) {
                if (pv_.arc_resource[r][b] != pv_.arc_resource[r][a]) {
                    return false;
                }
            }
            return true;
        };
        int rank = 0;
        for (int b : adj_.view().outgoing(tail)) {
            rank += static_cast<int>(pv_.arc_to[b] == head && b < a && alike(b));
        }
        // The back arc alike a with `rank` such arcs of lower id.
        for (int b : adj_.view().outgoing(head)) {
            if (pv_.arc_to[b] != tail || !alike(b)) {
                continue;
            }
            int below = 0;
            for (int c : adj_.view().outgoing(head)) {
                below += static_cast<int>(pv_.arc_to[c] == tail && c < b && alike(c));
            }
            if (below == rank) {
                return b;
            }
        }
        return -1;
    }

    /// Map a bucket to its resource-mirrored counterpart at the same vertex.
    /// With uniform windows, bucket κ = (k0, k1) mirrors to
    /// (nb[0]-1-k0, nb[1]-1-k1).
    int mirror_bucket(int bi) const {
        int v = buckets_[bi].vertex;
        int vstart = vertex_bucket_start_[v];
        const auto& nb_v = vertex_n_buckets_[v];
        int k0 = (bi - vstart) / nb_v[1];
        int k1 = (bi - vstart) % nb_v[1];
        int mk0 = nb_v[0] - 1 - k0;
        int mk1 = nb_v[1] - 1 - k1;
        return vstart + mk0 * nb_v[1] + mk1;
    }

    /// After forward labeling, mirror c_best into bw_c_best.
    void populate_symmetric_bw_c_best() {
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            int mbi = mirror_bucket(bi);
            bw_c_best_[bi] = c_best_[mbi];
        }
        for (int v = 0; v < pv_.n_vertices; ++v) {
            auto [start, end] = vertex_bucket_range(v);
            double vmin = INF;
            for (int bi = start; bi < end; ++bi) {
                vmin = std::min(vmin, bw_c_best_[bi]);
            }
            vertex_min_bw_c_best_[v] = vmin;
        }
    }

    /// Keep c_best and bw_c_best for fixing and elimination. Fixing takes both
    /// at one bucket, though a path's fw and bw loads at a vertex may round to
    /// either side of a bucket edge: it then fixed a bucket the path uses
    /// (#348). So a label within join_pad of an edge counts in the bucket
    /// across it too. Whole loads do not round, and there a fw label often
    /// lies right on an edge, so they keep the tighter bounds. (After
    /// elimination a jump can raise one to an edge that is not whole; that has
    /// lost no path in 460,000 random instances with steps in tenths, but is
    /// not proven.) Symmetric mode has no bw labels to count, only the mirrored
    /// c_best, but needs the fw ones counted too: label_path_bounds() labels
    /// backward there, and a tour's bw load may lie in the bucket under the one
    /// its fw label is in (#358). Past the midpoint bucket_bound_exceeds takes
    /// the completion bound besides.
    void save_c_best_bounds() {
        c_best_bound_ = c_best_;
        bw_c_best_bound_ = bw_c_best_;
        if (whole_loads_) {
            return;
        }
        count_across_edges(Direction::Forward, fw_labels_, c_best_bound_);
        if (!opts_.symmetric) {
            count_across_edges(Direction::Backward, bw_labels_, bw_c_best_bound_);
        }
    }

    /// Lower best, direction dir's c_best, by the labels within join_pad of
    /// the edge of the next bucket the opposite direction may have them in:
    /// fw labels just above a bucket's lb, bw ones just below its ub.
    void count_across_edges(Direction dir, const BucketLabels& bl,
                            std::vector<double>& best) const {
        const bool fw = dir == Direction::Forward;
        for (int v = 0; v < pv_.n_vertices; ++v) {
            const auto [start, end] = vertex_bucket_range(v);
            const auto& nb = vertex_n_buckets_[v];
            const std::array<int, 2> stride{nb[1], 1};
            bool lowered = false;
            for (int bi = start; bi < end; ++bi) {
                const std::array<int, 2> offset{(bi - start) / nb[1], (bi - start) % nb[1]};
                const auto& column = bl.at(bi);
                for (std::size_t i = 0; i < column.costs.size(); ++i) {
                    int across = bi;
                    for (int r = 0; r < n_main_; ++r) {
                        const double q = r == 0 ? column.q0[i] : column.q1[i];
                        const double pad = join_pad(v, r, q);
                        int k = offset[r];
                        if (fw) {
                            for (; k > 0 && q - pad < buckets_[across].lb[r]; --k) {
                                across -= stride[r];
                            }
                        } else {
                            for (; k + 1 < nb[r] && q + pad >= buckets_[across].ub[r]; ++k) {
                                across += stride[r];
                            }
                        }
                    }
                    if (column.costs[i] < best[across]) {
                        best[across] = column.costs[i];
                        lowered = true;
                    }
                }
            }
            if (lowered) {
                propagate_over_vertex(v, dir, best);
            }
        }
    }

    /// Make best, direction dir's c_best, monotone over vertex v's buckets: a
    /// bucket's is at most that of the one below it (backward: above) on
    /// either axis, as update_c_best's second pass has it.
    void propagate_over_vertex(int v, Direction dir, std::vector<double>& best) const {
        const int start = vertex_bucket_start_[v];
        const auto& nb = vertex_n_buckets_[v];
        if (dir == Direction::Forward) {
            for (int k0 = 0; k0 < nb[0]; ++k0) {
                for (int k1 = 0; k1 < nb[1]; ++k1) {
                    const int bi = start + k0 * nb[1] + k1;
                    if (k0 > 0) {
                        best[bi] = std::min(best[bi], best[bi - nb[1]]);
                    }
                    if (k1 > 0) {
                        best[bi] = std::min(best[bi], best[bi - 1]);
                    }
                }
            }
            return;
        }
        for (int k0 = nb[0] - 1; k0 >= 0; --k0) {
            for (int k1 = nb[1] - 1; k1 >= 0; --k1) {
                const int bi = start + k0 * nb[1] + k1;
                if (k0 + 1 < nb[0]) {
                    best[bi] = std::min(best[bi], best[bi + nb[1]]);
                }
                if (k1 + 1 < nb[1]) {
                    best[bi] = std::min(best[bi], best[bi + 1]);
                }
            }
        }
    }

    /// Recompute bw_c_best per bucket and vertex_min_bw_c_best_ per vertex
    /// from surviving bw labels (call after compaction removes dominated).
    /// Includes monotone propagation (larger → smaller buckets) matching
    /// update_c_best's backward pass.
    void recompute_bw_c_best() {
        // First pass: per-bucket min from labels
        for (int bi = 0; bi < static_cast<int>(buckets_.size()); ++bi) {
            double best = INF;
            for (const auto* L : bw_labels_.at(bi).labels) {
                best = std::min(best, L->cost);
            }
            bw_c_best_[bi] = best;
        }
        // Second pass: monotone propagation (larger → smaller) + vertex min
        for (int v = 0; v < pv_.n_vertices; ++v) {
            propagate_over_vertex(v, Direction::Backward, bw_c_best_);
            auto [start, end] = vertex_bucket_range(v);
            double vmin = INF;
            for (int bi = start; bi < end; ++bi) {
                vmin = std::min(vmin, bw_c_best_[bi]);
            }
            vertex_min_bw_c_best_[v] = vmin;
        }
    }

    /// The arc back over arc a (head to tail) that a symmetric join's
    /// reversed half takes for it when a has no paired_arc, or -1 when
    /// there is none. With parallel
    /// arcs a vertex pair names no arc (#253): it is the opposite of a
    /// itself, an arc back with a's resource use, reduced cost and original
    /// cost, so the path is priced as its label was. Symmetric data has one;
    /// otherwise the nearest, by resource use, then reduced, then original
    /// cost. Ties go to the lowest id, whatever order a borrowed CSR lists
    /// the arcs in. The pack is not consulted: one that tells arcs alike in
    /// the view apart by id (R1C arc memory) must price the chosen one as
    /// it priced a (Options::symmetric).
    int mirror_arc(int a) const {
        const int head = pv_.arc_to[a];
        const int tail = pv_.arc_from[a];
        const double rc = reduced_costs_ ? reduced_costs_[a] : pv_.arc_base_cost[a];
        // (resources differ, |reduced cost difference|, |original cost difference|, id)
        using Key = std::tuple<bool, double, double, int>;
        std::optional<Key> best;
        for (int b : adj_.view().outgoing(head)) {
            if (pv_.arc_to[b] != tail) {
                continue;
            }
            bool resources_differ = false;
            for (int r = 0; r < pv_.n_resources; ++r) {
                resources_differ =
                    resources_differ || pv_.arc_resource[r][b] != pv_.arc_resource[r][a];
            }
            const double brc = reduced_costs_ ? reduced_costs_[b] : pv_.arc_base_cost[b];
            const Key key{resources_differ, std::abs(brc - rc),
                          std::abs(pv_.arc_base_cost[b] - pv_.arc_base_cost[a]), b};
            if (!best || key < *best) {
                best = key;
            }
        }
        return best ? std::get<3>(*best) : -1;
    }

    /// Append backward label's subpath (forward order, skipping first vertex
    /// which is already in the path).
    void append_bw_subpath(Path& p, const Label<Pack>* bw) {
        scratch_path_verts_.clear();
        scratch_path_arcs_.clear();
        bw->get_backward_subpath(scratch_path_verts_, scratch_path_arcs_);
        for (std::size_t k = 1; k < scratch_path_verts_.size(); ++k) {
            p.vertices.push_back(scratch_path_verts_[k]);
        }
        p.arcs.insert(p.arcs.end(), scratch_path_arcs_.begin(), scratch_path_arcs_.end());
    }

    /// Append the reversed forward path of a symmetric "bw" label.
    /// The bw label is actually a forward label; we reverse its path
    /// and take the arc back over each of its arcs: its paired_arc, so the
    /// join reaches every pairing of alike parallel arcs and the tour's
    /// other orientation turns into this one (#268), else mirror_arc.
    void append_symmetric_bw_subpath(Path& p, const Label<Pack>* bw) {
        scratch_path_verts_.clear();
        scratch_path_arcs_.clear();
        bw->get_path(scratch_path_verts_, scratch_path_arcs_);
        assert(scratch_path_arcs_.size() + 1 == scratch_path_verts_.size());
        // scratch_path_verts_ = [source, ..., j], we need j→...→source reversed;
        // j is already appended, so start from index size()-2. Arc k runs
        // from vertex k to vertex k+1.
        for (int k = static_cast<int>(scratch_path_verts_.size()) - 2; k >= 0; --k) {
            p.vertices.push_back(scratch_path_verts_[k]);
            const int a = scratch_path_arcs_[k];
            const int paired = paired_arc(a);
            const int opp = paired >= 0 ? paired : mirror_arc(a);
            assert(opp >= 0 && "symmetric mode requires opposite arc for every arc");
            p.arcs.push_back(opp);
        }
    }

    // ── Timing ──

    using Clock_ = std::chrono::high_resolution_clock;
    SolveTimings timings_;
    BuildTimings build_timings_;

    // ── Data ──

    const ProblemView& pv_;
    Pack pack_;
    Options opts_;              // bidirectional: the mode in force (read_view_setup)
    bool bidir_asked_ = false;  // the mode Options asked for
    [[no_unique_address]] Exec executor_;
    detail::EngineAdjacency adj_;
    int n_main_ = 1;
    // The options with a default by mode, in force: set_view_setup(). Read
    // these, never opts_: there each is an optional, and as a bool says only
    // whether it is set.
    detail::ModeOptions mode_opts_;
    // The depot when the source is also the sink (#110), else -1: read by
    // dominates() on every call, so kept here rather than behind pv_ (#130).
    int shared_depot_ = -1;
    double xi_ = 100.0;                                  // current ξ (BG2021 §6.3)
    std::array<bool, 2> derived_step_ = {false, false};  // step r follows ξ
    std::array<bool, 2> main_nondisposable_ = {false, false};
    bool whole_loads_ = false;  // see main_loads_whole()
    // Whether an arc into the depot ends the completion bound's path: in
    // symmetric mode without a loop at the depot (for_each_completion_edge).
    bool tours_end_at_depot_ = false;
    // Read by dominates() and the column keys while ng_reach_on_, which each
    // solve sets (prepare_ng_reachability, #338).
    bool ng_reach_on_ = false;
    detail::NgReachability<NgKey> ng_reach_;

    const double* reduced_costs_ = nullptr;
    // Set by update_arc_costs and build_bucket_arcs, cleared by
    // refresh_arc_costs, and by build() with arc_costs_at_build (#258).
    bool arc_costs_dirty_ = true;

    std::vector<Bucket> buckets_;
    // Bucket arcs by vertex, with a mask per bucket (#368), and jump arcs by
    // bucket index (#237); the backward tables have no buckets outside bidir,
    // nor in symmetric mode while not laid.
    detail::BucketArcTable fw_bucket_arcs_;
    detail::BucketArcTable bw_bucket_arcs_;
    detail::ArcTable<JumpArc> fw_jump_arcs_;
    detail::ArcTable<JumpArc> bw_jump_arcs_;
    std::vector<std::array<double, 2>> vertex_bucket_steps_;  // in force if per_vertex_steps_
    bool per_vertex_steps_ = false;                           // else opts_.bucket_steps
    std::vector<std::array<double, 2>> grid_steps_;           // per-vertex steps of the built grid
    std::optional<BuiltRequest> built_request_;               // what grid_steps_ came from
    // False before the first build() is through (#190), while build() replaces
    // the grid, and after it threw there (#183): solve() builds first.
    bool grid_whole_ = false;
    // Whether the backward arcs and SCCs are in place for this grid: false
    // forward only, and in symmetric mode until something needs them (#372).
    bool backward_laid_ = false;
    std::vector<double> backward_costs_;  // per arc, to lay them at (keep_costs_for_backward)
    bool arcs_whole_ = true;              // false while change_arcs() runs, and after it threw
    BucketFixBitmap fixed_;               // ruled out at a gap so far
    // Those closed to forward [0] and backward [1] labels (close_buckets):
    // labelling reads these, never fixed_ (#273).
    std::array<BucketFixBitmap, 2> closed_;
    // Least fw (bw) label cost in bucket b or a bucket below (above) it at
    // its vertex, by bucket index: a vertex's buckets are contiguous, so the
    // adjacent-bucket dominance check reads its skips from one array (#218).
    std::vector<double> c_best_;
    std::vector<double> bw_c_best_;
    std::vector<double> fw_completion_;  // forward cost-to-go (b → sink)
    std::vector<double> bw_completion_;  // backward cost-to-go (b → source)
    // What a forward label in b still adds before it is part of a candidate,
    // by this solve's backward labels, and whether process_scc goes by it
    // (take_partner_completion).
    std::vector<double> fw_partner_completion_;
    bool partner_completion_ready_ = false;
    // Its bound where no candidate comes of a label: over any theta but INF,
    // and finite, as the completion prunes let INF be.
    static constexpr double kNoCandidate = std::numeric_limits<double>::max() / 4;
    // c_best and bw_c_best (before the bw post-pass prune) as fixing and
    // elimination read them (save_c_best_bounds).
    std::vector<double> c_best_bound_;
    std::vector<double> bw_c_best_bound_;
    bool completion_ready_ = false;  // last solve() computed completions for this grid
    // Largest gap the last solve's c_best (bounds_theta_) and its bw labels
    // as label-based partners (partners_theta_) cover: the theta it pruned
    // them against, or INF when it pruned none (bounds_cover_gap).
    double bounds_theta_ = INF;
    double partners_theta_ = INF;
    bool bounds_only_ = false;  // label_bounds(): stop before concatenation
    // Whether process_scc drops labels by completion bound, set per solve
    // (completion_prune); Enumerate's own prune does not go by it.
    bool prune_by_completion_ = false;
    std::vector<int> vertex_bucket_start_;
    std::vector<std::array<int, 2>> vertex_n_buckets_;

    // Per-vertex min c_best / bw_c_best caches
    std::vector<double> vertex_min_c_best_;
    std::vector<double> vertex_min_bw_c_best_;
    std::vector<double> vertex_min_fw_arrival_;  // min over incoming arcs of (vertex_min_c_best_[i]
                                                 // + arc_cost(i,j))

    // Forward SCC data
    std::vector<std::vector<int>> fw_scc_buckets_;
    std::vector<int> fw_scc_topo_order_;
    std::vector<int> fw_bucket_scc_id_;
    std::vector<std::vector<int>> fw_scc_vertices_;

    // Backward SCC data
    std::vector<std::vector<int>> bw_scc_buckets_;
    std::vector<int> bw_scc_topo_order_;
    std::vector<int> bw_bucket_scc_id_;
    std::vector<std::vector<int>> bw_scc_vertices_;

    // compute_completion_bounds' scratch, one per direction so the two can
    // run concurrently (#257), kept to reuse its allocations.
    std::array<CompletionScratch, 2> completion_scratch_;
    CompletionScratch& completion_scratch(Direction dir) {
        return completion_scratch_[dir == Direction::Forward ? 0 : 1];
    }

    // self_loop_refused_[v]: the pack refuses every move v -> v out of a
    // state at v (#246), as its resources say at the last
    // compute_completion_bounds, which refreshes it. Empty for a pack none
    // of whose resources can say so.
    std::vector<char> self_loop_refused_;

    // Label storage (forward and backward)
    // Options::scan_index_from, or 0 where it does not act (prepare_scan_index).
    std::size_t scan_index_from_ = 0;
    BucketLabels fw_labels_;
    BucketLabels bw_labels_;

    // Warm labels: the labels saved by the previous solve, as a prefix tree
    // of arcs from the source. Each node is the label its parent reaches
    // along `arc`; parents come before their children. The tree is
    // re-extended from the new source label, so the labels keep a parent
    // chain and are costed under the current duals.
    struct WarmNode {
        int parent;  // -1: the source label
        int arc;
    };
    std::vector<WarmNode> warm_labels_;
    // Each label the solve's warm injection extended, with the arc it
    // extended it along, sorted: unextended, yet parents, so release_dropped
    // keeps them, and the join does not join one across that arc (#266).
    std::vector<std::pair<const Label<Pack>*, int>> warm_parents_;
    // This solve's bw labels come from bw_pool_ (parallel bidir) rather
    // than pool_.
    bool bw_own_pool_ = false;
    // inject_warm_labels is under way: release_dropped releases nothing.
    bool holding_releases_ = false;

    void collect_warm_labels(const BucketLabels& bl, double fraction) {
        // Gather all non-dominated labels
        std::vector<const Label<Pack>*> all_labels;
        // By bucket, in index order, as before the columns were lazy (#236).
        for (int bi = 0; bi < static_cast<int>(bl.size()); ++bi) {
            for (const auto* L : bl.at(bi).labels) {
                if (!L->dominated) {
                    all_labels.push_back(L);
                }
            }
        }

        // Sort by cost
        std::sort(all_labels.begin(), all_labels.end(),
                  [](const Label<Pack>* a, const Label<Pack>* b) { return a->cost < b->cost; });

        // Keep top fraction
        int keep = std::max(1, static_cast<int>(all_labels.size() * fraction));
        keep = std::min(keep, static_cast<int>(all_labels.size()));

        std::unordered_map<const Label<Pack>*, int> node_of;
        // One node per walk: a Pareto front of jump arcs gives one walk
        // several labels (#275).
        std::map<std::pair<int, int>, int> node_at;
        std::vector<const Label<Pack>*> chain;
        for (int i = 0; i < keep; ++i) {
            const auto* L = all_labels[i];
            if (L->parent_arc == -1) {
                continue;  // the source label, which every solve starts from
            }
            // A finished depot tour (#123): injected, it could replace the
            // depot start label before that is extended.
            if (pv_.source == pv_.sink && L->vertex == pv_.source && !never_left(L, pv_.source)) {
                continue;
            }
            chain.clear();
            const auto* cur = L;
            while (cur->parent_arc != -1 && !node_of.contains(cur)) {
                chain.push_back(cur);
                cur = cur->parent;
            }
            int parent = (cur->parent_arc == -1) ? -1 : node_of.at(cur);
            for (const auto* c : std::views::reverse(chain)) {
                const auto [it, added] = node_at.try_emplace(std::pair{parent, c->parent_arc},
                                                             static_cast<int>(warm_labels_.size()));
                if (added) {
                    warm_labels_.push_back({parent, c->parent_arc});
                }
                parent = it->second;
                node_of.emplace(c, parent);
            }
        }
    }

    /// Extend `parent` along arc `a` the way labeling would: by its bucket's
    /// bucket arc for `a`, or else by a jump arc for `a`. Null when its
    /// bucket has neither, or the extension is infeasible.
    Label<Pack>* extend_warm(const Label<Pack>* parent, int a) {
        constexpr Direction dir = Direction::Forward;
        const auto arcs = std::as_const(fw_bucket_arcs_).arcs(parent->vertex);
        const auto va = std::ranges::find(arcs, a, &detail::VertexArc::arc_id);
        if (va != arcs.end() &&
            detail::test_bit(std::as_const(*this).live_mask(parent->bucket, dir),
                             static_cast<int>(va - arcs.begin()))) {
            const BucketArc ba{
                .to_bucket = arc_target(bucket_corner(parent->bucket, dir), *va, dir),
                .arc_id = a,
                .cost = va->cost};
            return extend_label(parent, ba, dir);
        }
        for (const auto& ja : std::as_const(fw_jump_arcs_).arcs(parent->bucket)) {
            if (ja.arc_id == a) {
                if (auto* L = extend_label(parent, ja, dir)) {
                    return L;
                }
            }
        }
        return nullptr;
    }

    /// Re-extend the warm tree from `src` and insert its labels: the saved
    /// ones, and the prefixes they are reached through, since labelling does
    /// not extend a warm parent along its warm arc again and so never makes
    /// them itself (#275). A label past the midpoint is not extended further,
    /// since labeling never extends one, and with cross_join none is made
    /// across an arc that crosses it, which the join takes (crosses(), #356).
    /// A node that is now infeasible, or lands in a closed bucket, is dropped
    /// with its subtree. Enumerate keeps every label without dominance, so
    /// there a warm label would only return its paths twice: it injects none.
    /// The labels it extends are parents that labelling has not extended, so
    /// it lists them, each with its arc, in warm_parents_: release_dropped
    /// keeps them, and the join skips them across that arc (warm_extended).
    /// An insertion here may drop a warm label before its child is extended
    /// from it, so nothing is released until the injection ends
    /// (holding_releases_); a label it drops stays in the pool, as every
    /// dropped label did before #231.
    void inject_warm_labels(const Label<Pack>* src, BucketLabels& bl) {
        if (opts_.stage == Stage::Enumerate) {
            return;
        }
        holding_releases_ = true;
        const double mid = label_limit(Direction::Forward);
        int label_count = 0;  // local counter for try_insert_label
        // The label each node reached, null when it was dropped, not made or
        // is past the midpoint, so that its subtree is not extended.
        std::vector<const Label<Pack>*> reached(warm_labels_.size(), nullptr);
        for (std::size_t i = 0; i < warm_labels_.size(); ++i) {
            const WarmNode& node = warm_labels_[i];
            const Label<Pack>* parent = (node.parent == -1) ? src : reached[node.parent];
            if (!parent || (crossing_ && crosses(parent, node.arc))) {
                continue;
            }
            auto* L = extend_warm(parent, node.arc);
            if (!L || closed_to(Direction::Forward).test(L->bucket)) {
                continue;
            }
            warm_parents_.emplace_back(parent, node.arc);
            // Not given back when it is not inserted, unlike labelling's fresh
            // labels (release_label): the nodes below extend it all the same,
            // so it may be a parent.
            try_insert_label(L, L->bucket, Direction::Forward, bl, label_count, -1);
            // Asked to stop (#325), it leaves the rest out: process_scc() then
            // extends none.
            if (stop_asked(pace_for(Direction::Forward))) {
                break;
            }
            // Only a node at or below this solve's midpoint (in a balanced
            // solve, the forward direction's first limit) becomes a parent,
            // and labelling goes that far or further, so every warm parent in
            // a bucket is one labelling extends: warm_extended skips no join
            // that an uncapped solve covers no other way, even after the
            // midpoint moved since the labels were saved.
            if (!past_mid(L, Direction::Forward, mid)) {
                reached[i] = L;
            }
        }
        std::ranges::sort(warm_parents_);
        const auto dup = std::ranges::unique(warm_parents_);
        warm_parents_.erase(dup.begin(), dup.end());
        holding_releases_ = false;
    }

    int total_enum_labels_ = 0;  // global label counter for enumeration
    std::atomic<bool> enum_complete_ = true;
    std::atomic<bool> label_cap_hit_ = false;         // label_cap_hit()
    std::atomic<bool> memory_cap_hit_ = false;        // memory_cap_hit()
    Interrupt interrupt_;                             // set_interrupt()
    PollClock::duration poll_every_ = kPollInterval;  // set_interrupt()
    // interrupted(): the interrupt's first true, for the rest of the solve
    // (stop_asked, which const scans ask too).
    mutable std::atomic<bool> interrupted_ = false;
    // Per direction (fw, bw), its labelling thread's. Between and after the
    // labelling passes the solve's own thread takes the forward one.
    std::array<PollPace, 2> pace_{};
    // Pool bytes when each direction's passes began (start_label_memory):
    // [0] forward, [1] backward, each written and read by its own thread.
    std::array<std::size_t, 2> dir_pool_base_{};
    // Per direction (fw, bw): some bucket has two or more jump arcs for one
    // arc, so labelling may reach one path twice (select_and_realize, #164).
    std::array<std::atomic<bool>, 2> multi_jump_front_{};
    Stage solved_stage_ = Stage::Exact;  // stage of the last solve()
    bool solved_ = false;                // solve() ran since build()
    int enum_sink_labels_ = 0;           // labels that landed in sink buckets
    double fixing_theta_ = INF;          // theta used in last fix_buckets call

    DirCounters fw_counters_;
    DirCounters bw_counters_;

    // Bidirectional midpoint, adaptive with mid_frac 0
    int bw_labels_pruned_ = 0;
    int64_t join_dominated_labels_ = 0;  // join_dominated_labels()
    int64_t path_candidates_ = 0;        // path_candidates()
    bool past_join_bound_ = false;       // the join passed max_join_candidates
    bool paths_cut_ = false;             // paths_cut()
    std::atomic<double> midpoint_{0.0};
    bool midpoint_initialized_ = false;
    // How far each direction ([0] forward, [1] backward) labels now: the
    // midpoint, or in a balanced solve the end of its current step. Written
    // only between the directions' passes.
    std::array<double, 2> label_limit_{INF, -INF};
    // Balanced solves only, else empty: labels made in each SCC so far, over
    // process_scc's several passes, which max_scc_labels caps together.
    std::array<std::vector<int>, 2> scc_labels_;
    std::vector<double> bw_mid_offset_;  // per vertex, see least_consumption_in()
    double labelled_mid_ = INF;          // midpoint the last bidir solve labelled with
    // Per head, the landing value past which an arc crosses the midpoint, INF
    // where none does (set_cross_limits, #333). Set by each solve
    // that joins across it.
    std::vector<double> cross_limit_;
    // The labelling under way, or the last one, joins across the midpoint: a
    // solve() that is cross_join_active(), never label_path_bounds(), which
    // is Stage::Exact too but labels every load.
    bool crossing_ = false;

    // Cached resource bounds for post-solve midpoint adjustment.
    double resource_min_lb_ = 0.0;
    double resource_max_ub_ = 0.0;

    // Every cost early exit of a dominance scan adds it: a resource's
    // domination cost may be negative, so a costlier label can still dominate.
    double min_dom_cost_ = 0.0;  // cached pack_.min_domination_cost()
    // Cached pack_.domination_costs_only_add(). dominates() gives the pack a
    // limit only then (#373), never because min_dom_cost_ is 0.
    bool dom_costs_only_add_ = false;

    // BG2021 §6.3 A+: dominance check counters (reset per solve)
    mutable int64_t dominance_checks_ = 0;  // same-bucket dominates() calls
    int64_t non_dominated_labels_ = 0;      // labels surviving dominance

    int64_t initial_bucket_arc_count_ = 0;              // of the tables as laid
    std::optional<BucketArcFilter> bucket_arc_filter_;  // the caller's, borrowed (#288)

    BucketLabelPool<Pack> pool_;
    BucketLabelPool<Pack> bw_pool_;  // separate pool for backward labels in parallel mode

    bool parallel_ = false;  // true during parallel labeling section

    // Scratch buffers — reused across calls
    std::vector<uint8_t> scratch_visited_;
    std::vector<int> scratch_walk_;
    std::vector<uint64_t> scratch_b_bar_;
    std::vector<int> scratch_arc_local_;
    std::array<std::vector<BucketArc>, 2> scratch_bucket_arcs_;  // process_scc's, fw and bw
    std::vector<int> scratch_path_verts_;                        // path reconstruction
    std::vector<int> scratch_path_arcs_;                         // path reconstruction
};

}  // namespace bgspprc
