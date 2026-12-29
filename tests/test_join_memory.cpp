// The memory a join takes under max_join_candidates (#383). Its own executable,
// since it replaces operator new to count the bytes in use.

#include "join_instance.h"

#include <algorithm>
#include <atomic>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <new>
#include <utility>

using namespace bgspprc;
using join_instance::Graph;
using join_instance::Mode;

namespace {

std::atomic<std::int64_t> in_use{0};
std::atomic<std::int64_t> peak{0};

void raise_peak(std::int64_t to) {
    std::int64_t cur = peak.load();
    while (cur < to && !peak.compare_exchange_weak(cur, to)) {
    }
}

/// Before each block, its size; as large as the strictest alignment of new.
constexpr std::size_t kHeader = __STDCPP_DEFAULT_NEW_ALIGNMENT__;

void release(void* p) {
    if (p == nullptr) {
        return;
    }
    void* block = static_cast<std::byte*>(p) - kHeader;
    in_use -= static_cast<std::int64_t>(*static_cast<std::size_t*>(block));
    std::free(block);
}

}  // namespace

// Not inlined, and the parameter's name: see test_thread_start.cpp.
// NOLINTNEXTLINE(readability-inconsistent-declaration-parameter-name)
[[gnu::noinline]] void* operator new(std::size_t size) {
    void* block = std::malloc(size + kHeader);
    if (block == nullptr) {
        throw std::bad_alloc();
    }
    *static_cast<std::size_t*>(block) = size;
    raise_peak(in_use += static_cast<std::int64_t>(size));
    return static_cast<std::byte*>(block) + kHeader;
}

[[gnu::noinline]] void operator delete(void* p) noexcept {
    release(p);
}

[[gnu::noinline]] void operator delete(void* p, std::size_t /*size*/) noexcept {
    release(p);
}

namespace {

/// Keeps every label, and at the first join notes the bytes in use and starts
/// the peak from there.
struct Gauge {
    struct State {};
    std::atomic<std::int64_t>* at_join;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return {}; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int /*arc*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*v*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*v*/, State /*a*/,
                                         State /*b*/) const {
        return INF;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*v*/, State /*a*/,
                                            State /*b*/) const {
        std::int64_t none = -1;
        const std::int64_t now = in_use;
        if (at_join->load(std::memory_order_relaxed) == none &&
            at_join->compare_exchange_strong(none, now)) {
            peak = now;
        }
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

struct Used {
    std::int64_t bytes = 0;  // most in use from the first join on, above it
    std::int64_t candidates = 0;
};

template <typename Exec>
Used solve(const Graph& g, Mode mode, std::size_t bound, Exec exec) {
    std::atomic<std::int64_t> at_join{-1};
    using BG = BucketGraph<ResourcePack<Gauge>, Exec>;
    BG bg(g.pv, ResourcePack<Gauge>(Gauge{&at_join}),
          {.bucket_steps = {2.0, 0.0},
           .max_built_paths = 50,
           .prune_to_built_paths = false,
           .max_join_candidates = bound,
           .theta = 2.5,
           .bidirectional = true,
           .symmetric = mode == Mode::Symmetric,
           .stage = Stage::Exact},
          std::move(exec));
    bg.build();
    CHECK(bg.solve().size() == 50);
    REQUIRE(at_join >= 0);
    return {.bytes = peak - at_join, .candidates = bg.path_candidates()};
}

}  // namespace

TEST_CASE("max_join_candidates bounds the memory of the join (#383)") {
    constexpr std::int64_t kCandidate = 40;  // bytes
    constexpr std::int64_t kBatch = 256;     // BucketGraph's kJoinBatch
    constexpr std::int64_t kBound = 2000;
    ThreadPool four(4);
    for (const Mode mode : {Mode::Bidirectional, Mode::Symmetric}) {
        const Graph g(6, 16.0, 1, mode, 1);
        const std::int64_t kept = mode == Mode::Symmetric ? 100 : 50;
        auto check = [&](auto exec) {
            const std::int64_t threads = exec.n_threads();
            CAPTURE(static_cast<int>(mode), threads);
            const Used all = solve(g, mode, 0, exec);
            CAPTURE(all.candidates, all.bytes);
            CHECK(all.bytes > all.candidates * kCandidate);
            const Used some = solve(g, mode, kBound, exec);
            CAPTURE(some.bytes);
            CHECK(some.candidates == kept);
            // A growing vector holds its old and its new block, up to three
            // times what is in it. Beside the joins: the paths, and little else.
            const std::int64_t held = kBound + (threads * (kBatch + kept));
            const std::int64_t most = (3 * held * kCandidate) + (64 << 10);
            REQUIRE(all.bytes > 4 * most);  // or the bound would say little
            CHECK(some.bytes <= most);
        };
        check(SequentialExecutor{});
        check(ThreadPoolExecutor(four));
    }
}
