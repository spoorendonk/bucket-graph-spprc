#pragma once

#include "arc.h"
#include "types.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <span>
#include <type_traits>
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

/// One kind of arc in one direction (bucket arcs or jump arcs) for every
/// bucket, in one array (#237): bucket bi's arcs are the `count` slots from
/// `begin` in its range record. Elimination lowers a count and leaves the
/// slots past it unread until the next build lays the table out again.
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

    /// Make bi's first n slots its arcs: n at most its count, or for
    /// put_back() the count it was laid out with.
    void truncate(int bi, int n) { ranges_[static_cast<std::size_t>(bi)].count = n; }

    /// Drop bi's arcs that match pred, keeping the others' order.
    template <typename Pred>
    void erase_if(int bi, Pred pred) {
        const auto live = arcs(bi);
        truncate(bi,
                 static_cast<int>(std::remove_if(live.begin(), live.end(), pred) - live.begin()));
    }

    /// Give bi these arcs, some of those it was laid out with, after
    /// erase_if() or truncate() dropped too many.
    void put_back(int bi, std::span<const T> arcs_of_bi) {
        truncate(bi, static_cast<int>(arcs_of_bi.size()));
        std::ranges::copy(arcs_of_bi, arcs(bi).begin());
    }

    /// Every slot, live or past a count (for refreshing inlined costs).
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
