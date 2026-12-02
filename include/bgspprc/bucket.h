#pragma once

#include "arc.h"
#include "types.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bgspprc {

struct Bucket {
    int vertex = -1;
    int scc_id = -1;

    // Main resource interval for this bucket
    std::array<double, 2> lb = {0.0, 0.0};
    std::array<double, 2> ub = {0.0, 0.0};

    // Completion bound: best cost of any label in this bucket or reachable
    // buckets
    double c_best = INF;
    double bw_c_best = INF;  // backward completion bound

    std::vector<BucketArc> bucket_arcs;     // forward bucket arcs
    std::vector<BucketArc> bw_bucket_arcs;  // backward bucket arcs
    std::vector<JumpArc> jump_arcs;         // forward jump arcs
    std::vector<JumpArc> bw_jump_arcs;      // backward jump arcs
};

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
