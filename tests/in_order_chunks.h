#pragma once

// An executor of several chunks that runs them one after the other, for the
// tests of what one join chunk reads of another.
#include <algorithm>
#include <bgspprc/executor.h>

/// Reports four threads but runs everything on the caller's, chunks in index
/// order: what a chunk reads of the ones before it is the same every run.
struct InOrderChunksExecutor {
    static constexpr int kChunks = 4;

    void parallel_for(int begin, int end, auto&& f) const {
        bgspprc::SequentialExecutor{}.parallel_for(begin, end, f);
    }
    void parallel_for_chunked(int begin, int end, auto&& f) const {
        const int size = (std::max(end - begin, 0) + kChunks - 1) / kChunks;
        for (int c = 0; c < kChunks; ++c) {
            const int lo = std::min(begin + c * size, end);
            const int hi = std::min(lo + size, end);
            if (lo < hi) {
                f(lo, hi, c);
            }
        }
    }
    void parallel_invoke(auto&& f, auto&& g) const {
        bgspprc::SequentialExecutor{}.parallel_invoke(f, g);
    }
    [[nodiscard]] int n_threads() const { return kChunks; }
};
static_assert(bgspprc::Executor<InOrderChunksExecutor>);
