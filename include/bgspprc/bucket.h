#pragma once

#include "arc.h"
#include "types.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

namespace bgspprc {

struct Bucket {
    int vertex = -1;
    int scc_id = -1;

    // Main resource interval for this bucket
    std::array<double, 2> lb = {0.0, 0.0};
    std::array<double, 2> ub = {0.0, 0.0};

    // Its bucket and jump arcs are BucketGraph's, by bucket index
    // (BucketGraph::bucket_arcs, jump_arcs; #237).
};

namespace detail {

/// The jump arcs of one direction for every bucket, in one array (#237):
/// bucket bi's arcs are the `count` slots from `begin` in its range record.
///
/// lay_out() leaves the slots unwritten, so that the build's parallel fill
/// touches the array's pages first, not the thread laying it out; a build
/// fills every slot before slots() is read.
///
/// The counts never reach past the array, also after a throw, so that a
/// caller that catches one reads only arcs that are there: reset() leaves 0
/// or n buckets, none with an arc, and a build that throws between
/// set_count() and the last arc filled calls clear_counts(), which also
/// drops the slots it may have left unwritten.
template <typename T>
class ArcTable {
    static_assert(std::is_trivially_default_constructible_v<T> && std::is_trivially_copyable_v<T>,
                  "lay_out() leaves slots unwritten until the build fills them");

public:
    /// n buckets, none with an arc. Keeps the array for the same grid's next
    /// build; release() gives it back.
    void reset(int n) {
        ranges_.clear();  // 0 buckets until the vector below has n
        n_slots_ = 0;
        ranges_.assign(static_cast<std::size_t>(n), Range{});
    }

    /// No buckets and no memory held: for a grid being replaced.
    void release() noexcept {
        std::vector<Range>().swap(ranges_);
        data_.reset();
        capacity_ = 0;
        n_slots_ = 0;
    }

    /// Every bucket without arcs and no slots, the array kept.
    void clear_counts() noexcept {
        for (Range& r : ranges_) {
            r.count = 0;
        }
        n_slots_ = 0;
    }

    /// Calls clear_counts() when its scope is left by a throw: for a build
    /// whose set_count() and fill run in code too long to wrap in a try.
    class ClearCountsOnThrow {
    public:
        explicit ClearCountsOnThrow(ArcTable& table) : table_(table) {}
        ClearCountsOnThrow(const ClearCountsOnThrow&) = delete;
        ClearCountsOnThrow& operator=(const ClearCountsOnThrow&) = delete;
        ClearCountsOnThrow(ClearCountsOnThrow&&) = delete;
        ClearCountsOnThrow& operator=(ClearCountsOnThrow&&) = delete;
        ~ClearCountsOnThrow() {
            if (std::uncaught_exceptions() > uncaught_) {
                table_.clear_counts();
            }
        }

    private:
        ArcTable& table_;
        int uncaught_ = std::uncaught_exceptions();
    };

    /// Bucket count; 0 for a direction never built (mono's backward).
    [[nodiscard]] int n_buckets() const { return static_cast<int>(ranges_.size()); }

    /// bi's live arc count, 0 for a bucket past n_buckets().
    [[nodiscard]] int size(int bi) const {
        return bi < n_buckets() ? ranges_[static_cast<std::size_t>(bi)].count : 0;
    }

    /// Set bi's arc count before lay_out(), in an empty array (after
    /// reset()): until lay_out() returns the counts reach past it, so a throw
    /// in between must end in clear_counts().
    void set_count(int bi, int n) { ranges_[static_cast<std::size_t>(bi)].count = n; }

    /// Give each bucket its count's slots, in bucket order, with the array
    /// sized for them and left unwritten for the caller to fill.
    void lay_out() {
        std::int64_t total = 0;
        for (const Range& r : ranges_) {
            total += r.count;
        }
        const auto n = static_cast<std::size_t>(total);
        if (n > capacity_) {
            // The old array goes first, so the two are never held together.
            // A throw here leaves every begin at reset()'s 0, so no bucket
            // points past a missing array.
            data_.reset();
            capacity_ = 0;
            data_ = std::make_unique_for_overwrite<T[]>(n);
            capacity_ = n;
        }
        std::int64_t at = 0;
        for (Range& r : ranges_) {
            r.set_begin(at);
            at += r.count;
        }
        n_slots_ = n;
    }

    /// bi's live arcs (bi < n_buckets()).
    [[nodiscard]] std::span<T> arcs(int bi) {
        assert(bi >= 0 && bi < n_buckets());
        const Range& r = ranges_[static_cast<std::size_t>(bi)];
        return {data_.get() + r.begin(), static_cast<std::size_t>(r.count)};
    }
    [[nodiscard]] std::span<const T> arcs(int bi) const {
        assert(bi >= 0 && bi < n_buckets());
        const Range& r = ranges_[static_cast<std::size_t>(bi)];
        return {data_.get() + r.begin(), static_cast<std::size_t>(r.count)};
    }

    /// Every slot (for refreshing inlined costs).
    [[nodiscard]] std::span<T> slots() { return {data_.get(), n_slots_}; }

private:
    /// A bucket's slots, begin and count in one record, so a lookup reads one
    /// array (the completion passes do one per bucket). Its begin is split in
    /// two 32-bit halves: 12 B and 4-aligned, as separate int64 and int32
    /// arrays were.
    struct Range {
        std::uint32_t begin_lo = 0;
        std::uint32_t begin_hi = 0;
        std::int32_t count = 0;

        [[nodiscard]] std::int64_t begin() const {
            return static_cast<std::int64_t>((static_cast<std::uint64_t>(begin_hi) << 32U) |
                                             begin_lo);
        }
        void set_begin(std::int64_t b) {
            const auto u = static_cast<std::uint64_t>(b);
            begin_lo = static_cast<std::uint32_t>(u);
            begin_hi = static_cast<std::uint32_t>(u >> 32U);
        }
    };
    static_assert(sizeof(Range) == 12);

    std::vector<Range> ranges_;
    std::unique_ptr<T[]> data_;  // capacity_ slots, n_slots_ of them laid out
    std::size_t capacity_ = 0;
    std::size_t n_slots_ = 0;
};

/// An arc of a vertex in one direction, as all the vertex's buckets share it
/// (#368).
struct VertexArc {
    int arc_id;
    int to_vertex;            // its head forward, its tail backward
    double cost;              // reduced_costs_[arc_id] or arc_base_cost[arc_id]
    std::array<double, 2> d;  // main resource consumption, 0 past n_main_
};
static_assert(sizeof(VertexArc) == 32);

/// The bucket arcs of one direction (#368): each vertex's arcs once, in
/// adjacency order, and per bucket a mask of those it has, bit i for the
/// vertex's i-th arc. So a bucket's arcs are always in adjacency order.
/// Elimination clears bits.
///
/// Where the vertex's i-th arc leads from a bucket is targets()[i], i as in
/// the mask: the target's offset among its vertex's buckets, 2 B, written only
/// for the arcs the bucket was laid with. A grid with more buckets at some
/// vertex than 2 B can tell apart has no targets, and BucketGraph computes
/// them.
///
/// Buckets are named by vertex and offset in the vertex. Each has its own
/// words and targets, so threads may write different buckets' at once.
class BucketArcTable {
public:
    /// The most buckets a vertex may have for the table to hold targets.
    static constexpr int max_target_buckets = 1 << 16;

    /// n_buckets(v) buckets and n_arcs(v) arcs for each vertex v, no bucket
    /// with an arc, and the arcs and targets unset. A throw leaves no buckets.
    template <typename NBuckets, typename NArcs>
    void reset(int n_vertices, NBuckets&& n_buckets, NArcs&& n_arcs) {
        n_buckets_ = 0;
        vertices_.assign(static_cast<std::size_t>(n_vertices) + 1, {});
        std::size_t arc = 0;
        std::size_t word = 0;
        std::size_t target = 0;
        int total = 0;
        int most = 0;
        for (int v = 0; v < n_vertices; ++v) {
            const auto n = static_cast<std::size_t>(n_arcs(v));
            const std::size_t words = (n + 63) / 64;
            const int nb = n_buckets(v);
            vertices_[static_cast<std::size_t>(v)] = {
                .first_arc = arc, .first_word = word, .words = words, .first_target = target};
            arc += n;
            word += words * static_cast<std::size_t>(nb);
            target += n * static_cast<std::size_t>(nb);
            total += nb;
            most = std::max(most, nb);
        }
        vertices_.back() = {
            .first_arc = arc, .first_word = word, .words = 0, .first_target = target};
        arcs_.resize(arc);
        live_.assign(word, 0);
        has_targets_ = most <= max_target_buckets;
        if (has_targets_ && target > target_capacity_) {
            // The old array goes first, so the two are never held together.
            targets_.reset();
            target_capacity_ = 0;
            // Unwritten, so that the parallel fill touches its pages first.
            targets_ = std::make_unique_for_overwrite<std::uint16_t[]>(target);
            target_capacity_ = target;
        }
        n_buckets_ = total;
    }

    /// No buckets and no memory held: for a grid being replaced.
    void release() noexcept {
        n_buckets_ = 0;
        std::vector<Vertex>().swap(vertices_);
        std::vector<VertexArc>().swap(arcs_);
        std::vector<std::uint64_t>().swap(live_);
        targets_.reset();
        target_capacity_ = 0;
        has_targets_ = false;
    }

    /// Every bucket without arcs.
    void clear_live() noexcept { std::ranges::fill(live_, 0); }

    /// Bucket count; 0 for a direction never built (mono's backward).
    [[nodiscard]] int n_buckets() const { return n_buckets_; }

    /// v's arcs, in adjacency order.
    [[nodiscard]] std::span<VertexArc> arcs(int v) {
        const auto i = static_cast<std::size_t>(v);
        return std::span(arcs_).subspan(vertices_[i].first_arc,
                                        vertices_[i + 1].first_arc - vertices_[i].first_arc);
    }
    [[nodiscard]] std::span<const VertexArc> arcs(int v) const {
        const auto i = static_cast<std::size_t>(v);
        return std::span(arcs_).subspan(vertices_[i].first_arc,
                                        vertices_[i + 1].first_arc - vertices_[i].first_arc);
    }

    /// Every vertex's arcs (for refreshing their costs).
    [[nodiscard]] std::span<VertexArc> all_arcs() { return arcs_; }

    /// The mask of the bucket at offset k of vertex v.
    [[nodiscard]] std::span<std::uint64_t> live(int v, int k) {
        const Vertex& x = vertices_[static_cast<std::size_t>(v)];
        return std::span(live_).subspan(x.first_word + (static_cast<std::size_t>(k) * x.words),
                                        x.words);
    }
    [[nodiscard]] std::span<const std::uint64_t> live(int v, int k) const {
        const Vertex& x = vertices_[static_cast<std::size_t>(v)];
        return std::span(live_).subspan(x.first_word + (static_cast<std::size_t>(k) * x.words),
                                        x.words);
    }

    /// The targets of the bucket at offset k of vertex v, one for each arc of
    /// v; empty where the table holds none. Read only those of the arcs the
    /// bucket was laid with: the others are never written.
    [[nodiscard]] std::span<std::uint16_t> targets(int v, int k) {
        const auto [first, n] = target_range(v, k);
        return {targets_.get() + first, n};
    }
    [[nodiscard]] std::span<const std::uint16_t> targets(int v, int k) const {
        const auto [first, n] = target_range(v, k);
        return {targets_.get() + first, n};
    }

    /// Every bucket's mask, to copy before an elimination; live_in() reads
    /// the copy.
    [[nodiscard]] const std::vector<std::uint64_t>& masks() const { return live_; }

    /// live(v, k) in a copy of masks().
    [[nodiscard]] std::span<const std::uint64_t> live_in(const std::vector<std::uint64_t>& masks,
                                                         int v, int k) const {
        const Vertex& x = vertices_[static_cast<std::size_t>(v)];
        return std::span(masks).subspan(x.first_word + (static_cast<std::size_t>(k) * x.words),
                                        x.words);
    }

private:
    struct Vertex {
        std::size_t first_arc = 0;
        std::size_t first_word = 0;
        std::size_t words = 0;  // per bucket
        std::size_t first_target = 0;
    };

    /// First and count of targets(v, k) in targets_.
    [[nodiscard]] std::pair<std::size_t, std::size_t> target_range(int v, int k) const {
        if (!has_targets_) {
            return {0, 0};
        }
        const Vertex& x = vertices_[static_cast<std::size_t>(v)];
        const std::size_t n = vertices_[static_cast<std::size_t>(v) + 1].first_arc - x.first_arc;
        return {x.first_target + (static_cast<std::size_t>(k) * n), n};
    }

    std::vector<Vertex> vertices_;  // and one past the last
    std::vector<VertexArc> arcs_;
    std::vector<std::uint64_t> live_;
    std::unique_ptr<std::uint16_t[]> targets_;  // target_capacity_ slots
    std::size_t target_capacity_ = 0;
    bool has_targets_ = false;
    int n_buckets_ = 0;
};

/// Calls f(i) for each set bit i of a mask, in order.
template <typename F>
void for_each_bit(std::span<const std::uint64_t> mask, F&& f) {
    for (std::size_t w = 0; w < mask.size(); ++w) {
        for (std::uint64_t rest = mask[w]; rest != 0; rest &= rest - 1) {
            f(static_cast<int>(w * 64) + std::countr_zero(rest));
        }
    }
}

[[nodiscard]] inline bool test_bit(std::span<const std::uint64_t> mask, int i) {
    return ((mask[static_cast<std::size_t>(i) / 64] >> (static_cast<unsigned>(i) % 64)) & 1U) != 0;
}

}  // namespace detail

/// Bitmap for fast bucket-fixed queries.  O(1) test, cache-friendly.
class BucketFixBitmap {
public:
    /// All buckets unfixed. A throw (std::bad_alloc) leaves the size and count
    /// as they were, but the words as they were or (libc++) empty: test()
    /// nothing until a resize succeeds.
    void resize(int n_buckets) {
        // In size_t: n_buckets + 63 overflows int for a grid near INT_MAX (#161).
        const std::size_t n_words = (static_cast<std::size_t>(n_buckets) + 63) / 64;
        bits_.assign(n_words, 0);
        n_ = n_buckets;
        n_fixed_ = 0;
    }

    void clear() {
        std::ranges::fill(bits_, 0ULL);
        n_fixed_ = 0;
    }

    void set(int i) {
        int w = i / 64;
        int b = i % 64;
        if (!(bits_[w] & (1ULL << b))) {
            bits_[w] |= (1ULL << b);
            ++n_fixed_;
        }
    }

    /// Thread-safe set using atomic_ref. Returns true if the bit was newly set.
    bool atomic_set(int i) {
        int w = i / 64;
        int b = i % 64;
        uint64_t mask = 1ULL << b;
        std::atomic_ref<uint64_t> word(bits_[w]);
        uint64_t old = word.fetch_or(mask, std::memory_order_relaxed);
        return !(old & mask);
    }

    [[nodiscard]] bool test(int i) const { return (bits_[i / 64] >> (i % 64)) & 1; }

    /// Thread-safe test using atomic_ref. Use when concurrent atomic_set() calls may
    /// modify the same word.
    [[nodiscard]] bool atomic_test(int i) const {
        std::atomic_ref<uint64_t> word(const_cast<uint64_t&>(bits_[i / 64]));
        return (word.load(std::memory_order_relaxed) >> (i % 64)) & 1;
    }

    [[nodiscard]] int n_fixed() const { return n_fixed_; }
    [[nodiscard]] int n_total() const { return n_; }

    /// Add to the fixed counter. Used after atomic_set() to update the count,
    /// also when the dispatch of those calls threw partway.
    void add_fixed(int count) { n_fixed_ += count; }

private:
    std::vector<uint64_t> bits_;
    int n_ = 0;
    int n_fixed_ = 0;
};

}  // namespace bgspprc
