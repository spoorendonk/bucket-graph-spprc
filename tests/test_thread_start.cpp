// StdThreadExecutor when threads or memory run out (#181), and a solve (#183),
// the label pool and elimination (#186), and a build or bucket fixing (#190, #192) when memory
// does.
// Its own executable, since it replaces
// pthread_create, operator new and aligned_alloc: nothing here uses up the machine's threads or
// memory. A failure of these tests is often a hang, so they run under a ctest timeout.

#include <array>
#include <atomic>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <dlfcn.h>
#include <functional>
#include <limits>
#include <memory>
#include <new>
#include <pthread.h>
#include <thread>
#include <vector>

using namespace bgspprc;

namespace {

constexpr int kNoLimit = std::numeric_limits<int>::max();

// What the next calls on this thread may still do before they fail.
thread_local int thread_starts_left = kNoLimit;
thread_local int allocations_left = kNoLimit;
thread_local int blocks_left = kNoLimit;  // of aligned_alloc

// Blocks this thread has got from aligned_alloc.
thread_local int blocks_allocated = 0;

// Threads this thread has started.
thread_local int threads_started = 0;

/// Takes one from a limit; false when it is used up.
bool take(int& left) {
    if (left == kNoLimit) {
        return true;
    }
    if (left == 0) {
        return false;
    }
    --left;
    return true;
}

/// Limits this thread for the scope's lifetime.
class Limit {
public:
    Limit(int& left, int n) : left_(left) { left_ = n; }
    ~Limit() { left_ = kNoLimit; }
    Limit(const Limit&) = delete;
    Limit& operator=(const Limit&) = delete;

private:
    int& left_;
};

using StartRoutine = void* (*)(void*);
using PthreadCreate = int (*)(pthread_t*, const pthread_attr_t*, StartRoutine, void*);

// glibc declares pthread_create noexcept and macOS does not; a redeclaration
// must agree.
constexpr bool kCreateNoexcept =
    noexcept(::pthread_create(nullptr, nullptr, static_cast<StartRoutine>(nullptr), nullptr));
constexpr bool kAlignedNoexcept = noexcept(::aligned_alloc(64, 64));

}  // namespace

extern "C" int pthread_create(pthread_t* thread, const pthread_attr_t* attr, StartRoutine routine,
                              void* arg) noexcept(kCreateNoexcept) {
    if (!take(thread_starts_left)) {
        // Time for the workers already started to wait on the pool: destroying
        // it under them is what hung.
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return EAGAIN;
    }
    static auto* real = reinterpret_cast<PthreadCreate>(dlsym(RTLD_NEXT, "pthread_create"));
    const int rc = real(thread, attr, routine, arg);
    if (rc == 0) {
        ++threads_started;
    }
    return rc;
}

extern "C" void* aligned_alloc(std::size_t alignment, std::size_t size) noexcept(kAlignedNoexcept) {
    void* p = nullptr;
    if (!take(blocks_left) || posix_memalign(&p, alignment, size) != 0) {
        return nullptr;
    }
    ++blocks_allocated;
    return p;
}

// Not inlined: GCC would otherwise see free() on memory from operator new and
// warn (-Wmismatched-new-delete). libc++ declares the parameter `__sz`, a
// reserved name we cannot match; clang-tidy checks that system declaration.
// NOLINTNEXTLINE(readability-inconsistent-declaration-parameter-name)
[[gnu::noinline]] void* operator new(std::size_t size) {
    void* p = take(allocations_left) ? std::malloc(size) : nullptr;
    if (p == nullptr) {
        throw std::bad_alloc();
    }
    return p;
}

[[gnu::noinline]] void operator delete(void* p) noexcept {
    std::free(p);
}

[[gnu::noinline]] void operator delete(void* p, std::size_t /*size*/) noexcept {
    std::free(p);
}

namespace {

/// Runs n counting tasks on the pool; returns how many ran.
int run_batch(detail::ThreadPool& pool, int n) {
    std::atomic<int> ran{0};
    std::vector<std::function<void()>> tasks(static_cast<std::size_t>(n), [&ran] { ++ran; });
    detail::ThreadPool::Batch batch;
    pool.submit(batch, tasks.data(), n);
    pool.wait(batch);
    return ran.load();
}

/// 1 and 2 share an SCC, whose negative cycle has the completion bounds use
/// all their scratch.
struct CycleGraph {
    int from[6] = {0, 0, 1, 2, 1, 2};
    int to[6] = {1, 2, 2, 1, 3, 3};
    double cost[6] = {1.0, 2.0, -5.0, 3.0, 1.0, 1.0};
    double time_d[6] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double lb[4] = {0.0, 0.0, 0.0, 0.0};
    double ub[4] = {10.0, 10.0, 10.0, 10.0};
    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {lb};
    const double* v_ub[1] = {ub};
    ProblemView pv;

    CycleGraph() {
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
    }
    CycleGraph(const CycleGraph&) = delete;  // the view points into it
    CycleGraph& operator=(const CycleGraph&) = delete;
};

/// Runs f, and returns whether it threw std::bad_alloc with only `n` left.
/// Not CHECK_THROWS_AS: Catch2 may allocate.
bool runs_out(int& left, int n, const auto& f) {
    const Limit limit(left, n);
    try {
        f();
    } catch (const std::bad_alloc&) {
        return true;
    }
    return false;
}

/// Runs a parallel_for in order, taking one allocation per index as a
/// dispatch may, so running out of memory stops it partway.
struct AllocatingExecutor : SequentialExecutor {
    void parallel_for(int begin, int end, auto&& f) const {
        for (int i = begin; i < end; ++i) {
            void* slot = ::operator new(sizeof(int));
            f(i);
            ::operator delete(slot);
        }
    }
};

/// The buckets of `bg` that are fixed, read one by one.
template <typename BG>
int count_fixed(const BG& bg) {
    int n = 0;
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        n += bg.is_bucket_fixed(bi) ? 1 : 0;
    }
    return n;
}

/// non_fixed_arc_count() of `bg`, counted from its buckets.
template <typename BG>
std::int64_t count_non_fixed_arcs(const BG& bg, bool bidir) {
    std::int64_t n = 0;
    for (int bi = 0; bi < bg.n_buckets(); ++bi) {
        if (bg.is_bucket_fixed(bi)) {
            continue;
        }
        for (const auto dir : {Direction::Forward, Direction::Backward}) {
            if (dir == Direction::Forward || bidir) {
                n += static_cast<std::int64_t>(bg.bucket_arcs(bi, dir).size() +
                                               bg.jump_arcs(bi, dir).size());
            }
        }
    }
    return n;
}

// Pools are leaked, as global_thread_pool's is: the workers of one that has any
// are detached and wait on it.

}  // namespace

TEST_CASE("StdThreadExecutor runs inline when no thread can start") {
    // The first use in this process of the executor's pool.
    const StdThreadExecutor exec;
    {
        const Limit limit(thread_starts_left, 0);
        CHECK(exec.n_threads() == 1);
    }

    std::vector<int> hits(1000, 0);
    exec.parallel_for(0, 1000, [&](int i) { ++hits[static_cast<std::size_t>(i)]; });
    CHECK(hits == std::vector<int>(1000, 1));

    int f = 0;
    int g = 0;
    exec.parallel_invoke([&] { ++f; }, [&] { ++g; });
    CHECK(f == 1);
    CHECK(g == 1);
}

TEST_CASE("ThreadPool keeps the workers started before one fails") {
    // Most first: an exception after some have started is the case that hung.
    for (int started = 3; started >= 0; --started) {
        CAPTURE(started);
        detail::ThreadPool* pool = nullptr;
        {
            const Limit limit(thread_starts_left, started);
            pool = new detail::ThreadPool(4);
        }
        CHECK(pool->n_workers() == started);
        CHECK(run_batch(*pool, 100) == 100);
    }
}

TEST_CASE("ThreadPool survives any one failing allocation") {
    // One more allocation each round, until both workers start: the pool's own
    // members (a throw, before any worker runs) and then each thread's state.
    int workers = 0;
    for (int n = 0; workers < 2; ++n) {
        CAPTURE(n);
        REQUIRE(n < 100);
        detail::ThreadPool* pool = nullptr;
        const int before = threads_started;
        {
            const Limit limit(allocations_left, n);
            try {
                pool = new detail::ThreadPool(2);
            } catch (const std::bad_alloc&) {
                pool = nullptr;
            }
        }
        if (pool == nullptr) {
            // Its members went with the exception, so no worker may be running.
            CHECK(threads_started == before);
            continue;
        }
        workers = pool->n_workers();
        CHECK(workers == threads_started - before);
        CHECK(run_batch(*pool, 100) == 100);
    }
}

TEST_CASE("ThreadPool submit takes back only its own tasks when the queue cannot grow") {
    // No worker, so the first batch is still queued when the second fails.
    detail::ThreadPool* pool = nullptr;
    {
        const Limit limit(thread_starts_left, 0);
        pool = new detail::ThreadPool(2);
    }
    REQUIRE(pool->n_workers() == 0);

    std::atomic<int> first_ran{0};
    std::vector<std::function<void()>> first_tasks(10, [&first_ran] { ++first_ran; });
    detail::ThreadPool::Batch first;
    pool->submit(first, first_tasks.data(), 10);
    {
        std::atomic<int> ran{0};
        std::vector<std::function<void()>> tasks(1000, [&ran] { ++ran; });
        detail::ThreadPool::Batch batch;
        bool threw = false;
        {
            // Not CHECK_THROWS_AS: Catch2 may allocate.
            const Limit limit(allocations_left, 3);
            try {
                pool->submit(batch, tasks.data(), 1000);
            } catch (const std::bad_alloc&) {
                threw = true;
            }
        }
        CHECK(threw);
        CHECK(batch.remaining.load() == 0);
        pool->wait(first);  // runs what is queued, until `first` is done
        CHECK(first_ran.load() == 10);
        pool->wait(batch);
        CHECK(ran.load() == 0);
    }
    // Nothing of that batch is left to run, and the pool still works.
    CHECK(run_batch(*pool, 1000) == 1000);
}

TEST_CASE("A solve that runs out of memory can be solved again (#183)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = [&] {
            auto bg = std::make_unique<BG>(
                g.pv, ResourcePack<>{},
                BG::Options{.bucket_steps = {20.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
            bg->build();
            return bg;
        };
        auto fresh = make();
        const auto expected = fresh->solve();
        REQUIRE(!expected.empty());
        REQUIRE(fresh->exact_complete());

        int threw = 0;
        for (int n = 0;; ++n) {
            CAPTURE(n);
            auto bg = make();
            try {
                const Limit limit(allocations_left, n);
                bg->solve();
                break;
            } catch (const std::bad_alloc&) {
                ++threw;
            }
            CHECK_FALSE(bg->exact_complete());
            CHECK_FALSE(bg->bounds_cover_gap(-1e9));

            const auto paths = bg->solve();
            CHECK(bg->exact_complete());
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == expected[0].reduced_cost);
        }
        CHECK(threw > 0);
    }
}

TEST_CASE("A solve whose refinement runs out of memory leaves no claim (#183)") {
    // Parallel arcs 0 -> 1, then 1 -> 2: one label dominates the rest, so an
    // empty exact solve refines the grid (A+) and solves again.
    constexpr int kArcs = 3000;
    std::vector<int> from(kArcs + 1, 0);
    std::vector<int> to(kArcs + 1, 1);
    from[kArcs] = 1;
    to[kArcs] = 2;
    const std::vector<double> cost(kArcs + 1, 1.0);
    const std::vector<double> cheap(kArcs + 1, -1.0);
    const std::vector<double> time_d(kArcs + 1, 1.0);
    double lb[] = {0.0, 0.0, 0.0};
    double ub[] = {10.0, 10.0, 10.0};
    const double* arc_res[] = {time_d.data()};
    const double* v_lb[] = {lb};
    const double* v_ub[] = {ub};
    ProblemView pv;
    pv.n_vertices = 3;
    pv.source = 0;
    pv.sink = 2;
    pv.n_arcs = kArcs + 1;
    pv.arc_from = from.data();
    pv.arc_to = to.data();
    pv.arc_base_cost = cost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_res;
    pv.vertex_lb = v_lb;
    pv.vertex_ub = v_ub;
    pv.n_main_resources = 1;

    int threw_refining = 0;
    for (int n = 0;; ++n) {
        CAPTURE(n);
        Solver<ResourcePack<>> solver(
            pv, ResourcePack<>{},
            {.bucket_steps = {10.0, 1.0}, .completion_prune = false});  // else none to refine for
        solver.set_stage(Stage::Exact);
        solver.build();
        const double xi = solver.xi();
        bool threw = false;
        std::vector<Solver<ResourcePack<>>::Path> none;
        try {  // no checks in here: Catch2 allocates too
            const Limit limit(allocations_left, n);
            none = solver.solve();
        } catch (const std::bad_alloc&) {
            threw = true;
        }
        if (!threw) {
            CHECK(none.empty());
            CHECK(solver.xi() > xi);  // it did refine
            break;
        }
        threw_refining += solver.xi() > xi ? 1 : 0;
        CHECK_FALSE(solver.exact_complete());
        // Every path costs 2, so a proof would fix and eliminate here.
        // The count is from the last whole build, so only its change says.
        const auto eliminated = solver.eliminated_bucket_arcs();
        solver.eliminate_arcs(0.5);
        CHECK(solver.fix_buckets(0.5) == 0);
        CHECK(solver.eliminated_bucket_arcs() == eliminated);

        // The next solve sees the whole grid: it finds the paths at costs
        // that make them worth finding.
        solver.update_arc_costs(cheap);
        const auto paths = solver.solve();
        CHECK(solver.exact_complete());
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == -2.0);
    }
    CHECK(threw_refining > 0);
}

TEST_CASE("BucketLabelPool throws and leaks nothing when memory runs out (#186)") {
    BucketLabelPool<ResourcePack<>> pool;
    pool.resize(1);
    const auto allocate = [&] { pool.allocate(0); };

    CHECK(runs_out(blocks_left, 0, allocate));
    CHECK(pool.count() == 0);

    // No room to keep a block: none may have been got, as it would be lost.
    BucketLabelPool<ResourcePack<>> other;
    other.resize(1);
    const int before = blocks_allocated;
    CHECK(runs_out(allocations_left, 0, [&] { other.allocate(0); }));
    CHECK(blocks_allocated == before);
    CHECK(other.count() == 0);

    // Both go on, past their first block.
    for (int i = 0; i < 100; ++i) {
        pool.allocate(0);
        other.allocate(0);
    }
    CHECK(pool.count() == 100);
    CHECK(other.count() == 100);
    CHECK(blocks_allocated > before + 2);
}

TEST_CASE("A solve out of label memory throws and can be solved again (#186)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        BG bg(g.pv, ResourcePack<>{},
              {.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
        bg.build();
        const double best = bg.solve().at(0).reduced_cost;
        int n = 0;
        while (runs_out(blocks_left, n, [&] { bg.solve(); })) {
            CAPTURE(n);
            CHECK_FALSE(bg.exact_complete());
            CHECK_FALSE(bg.bounds_cover_gap(-1e9));
            const auto paths = bg.solve();
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == best);
            CHECK(bg.exact_complete());
            ++n;
        }
        CHECK(n > 0);
    }
}

TEST_CASE("Elimination that runs out of memory proves nothing (#186)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        for (bool label_based : {false, true}) {
            CAPTURE(bidir);
            CAPTURE(label_based);
            auto make = [&] {
                auto bg = std::make_unique<BG>(
                    g.pv, ResourcePack<>{},
                    BG::Options{.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
                bg->build();
                bg->solve();
                return bg;
            };
            const auto expected = make()->solve();
            const double gap = expected.at(0).reduced_cost + 0.5;
            auto eliminate = [&](BG& bg) {
                label_based ? bg.eliminate_arcs_label_based(gap) : bg.eliminate_arcs(gap);
            };
            for (int n = 0;; ++n) {
                CAPTURE(n);
                auto bg = make();
                if (!runs_out(allocations_left, n, [&] { eliminate(*bg); })) {
                    CHECK(n > 0);
                    CHECK(bg->exact_complete());
                    CHECK(bg->eliminated_bucket_arcs() > 0);
                    break;
                }
                CHECK_FALSE(bg->exact_complete());
                CHECK_FALSE(bg->bounds_cover_gap(-1e9));
                const auto paths = bg->solve();
                CHECK(bg->exact_complete());
                CHECK(bg->eliminated_bucket_arcs() == 0);
                REQUIRE(paths.size() == expected.size());
                for (std::size_t i = 0; i < paths.size(); ++i) {
                    CHECK(paths[i].reduced_cost == expected[i].reduced_cost);
                }
            }
        }
    }
}

TEST_CASE("A reset of a grid left half built leaves it to the next solve (#186)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = [&] {
            auto bg = std::make_unique<BG>(
                g.pv, ResourcePack<>{},
                BG::Options{.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
            bg->build();
            return bg;
        };
        auto fresh = make();
        const double best = fresh->solve().at(0).reduced_cost;
        for (int n = 0;; ++n) {
            CAPTURE(n);
            auto bg = make();
            bg->solve();
            if (!runs_out(allocations_left, n, [&] { bg->build(); })) {
                CHECK(n > 0);
                break;
            }
            // The reset indexes the whole grid, so it leaves this one alone.
            // Every arc the half-built grid gives is there to read, and
            // leads into it (#237: no count reaches past its table).
            const auto n_arcs = [&bg] {
                std::size_t n_fw_bw = 0;
                for (int bi = 0; bi < bg->n_buckets(); ++bi) {
                    for (const auto dir : {Direction::Forward, Direction::Backward}) {
                        for (const auto& ba : bg->bucket_arcs(bi, dir)) {
                            CHECK(ba.to_bucket >= 0);
                            CHECK(ba.to_bucket < bg->n_buckets());
                            ++n_fw_bw;
                        }
                        for (const auto& ja : bg->jump_arcs(bi, dir)) {
                            CHECK(ja.jump_bucket >= 0);
                            CHECK(ja.jump_bucket < bg->n_buckets());
                        }
                    }
                }
                return n_fw_bw;
            };
            const std::size_t before = n_arcs();
            bg->reset_elimination();
            CHECK(n_arcs() == before);
            CHECK_FALSE(bg->bounds_cover_gap(-1e9));
            CHECK_FALSE(bg->exact_complete());
            const auto paths = bg->solve();
            CHECK(bg->exact_complete());
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == best);
        }
    }
}

TEST_CASE("Buckets fixed before a throw are counted (#190)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>, AllocatingExecutor>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        // 1000 buckets a vertex: past the 1024 in all that has fixing dispatch.
        auto make = [&] {
            auto bg = std::make_unique<BG>(
                g.pv, ResourcePack<>{},
                BG::Options{.bucket_steps = {0.01, 1.0}, .theta = 1e9, .bidirectional = bidir});
            bg->build();
            return bg;
        };
        auto fresh = make();
        const double gap = fresh->solve().at(0).reduced_cost + 0.5;
        const int all = fresh->fix_buckets(gap);
        REQUIRE(fresh->n_buckets() > 1024);
        REQUIRE(all > 0);
        REQUIRE(count_fixed(*fresh) == all);

        for (int n : {0, 1, 1000, 3999}) {
            CAPTURE(n);
            auto bg = make();
            bg->solve();
            CHECK(runs_out(allocations_left, n, [&] { bg->fix_buckets(gap); }));
            // Each bucket fixed so far is proven, and counted: an enumeration
            // at another gap warns of them.
            const int fixed = count_fixed(*bg);
            CHECK(bg->n_fixed_buckets() == fixed);
            if (n >= 1000) {
                CHECK(fixed > 0);
            }
            CHECK(bg->exact_complete());
            const int more = bg->fix_buckets(gap);
            CHECK(fixed + more == all);
            CHECK(bg->n_fixed_buckets() == all);
            CHECK(count_fixed(*bg) == all);
        }
    }
}

TEST_CASE("A rebuild that runs out of memory keeps the fixed buckets readable (#190)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        auto make = [&] {
            auto bg = std::make_unique<BG>(
                g.pv, ResourcePack<>{},
                BG::Options{.bucket_steps = {5.0, 1.0}, .theta = 1e9, .bidirectional = bidir});
            bg->build();
            return bg;
        };
        auto fresh = make();
        const double best = fresh->solve().at(0).reduced_cost;
        const double gap = best + 0.5;
        // From 2 buckets a vertex to 100: past the one word the bitmap had.
        const std::vector<std::array<double, 2>> fine(4, {0.1, 1.0});
        int threw = 0;
        for (int n = 0;; ++n) {
            CAPTURE(n);
            auto bg = make();
            bg->solve();
            bg->fix_buckets(gap);
            bg->set_vertex_bucket_steps(fine);
            if (!runs_out(allocations_left, n, [&] { bg->build(); })) {
                CHECK(bg->n_buckets() >= 400);
                break;
            }
            ++threw;
            // Read within the bitmap (AddressSanitizer), and agreeing with it.
            CHECK(bg->n_fixed_buckets() == count_fixed(*bg));
            CHECK(bg->non_fixed_arc_count() == count_non_fixed_arcs(*bg, bidir));
            CHECK_FALSE(bg->exact_complete());

            bg->reset_midpoint();
            const auto paths = bg->solve();
            CHECK(bg->exact_complete());
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == best);
        }
        CHECK(threw > 0);
    }
}

TEST_CASE("Solver: a build that runs out of memory leaves no claim (#190)") {
    const CycleGraph g;
    using S = Solver<ResourcePack<>>;
    for (bool adapt : {false, true}) {
        CAPTURE(adapt);
        double best = 0.0;
        int threw = 0;
        for (int n = 0;; ++n) {
            CAPTURE(n);
            S solver(g.pv, ResourcePack<>{}, {.bucket_steps = {1.0, 1.0}, .theta = 1e9});
            solver.set_stage(Stage::Exact);
            solver.build();
            const auto first = solver.solve();
            REQUIRE(solver.exact_complete());
            REQUIRE(!first.empty());
            best = first[0].reduced_cost;
            // 10 buckets a vertex, over the threshold of 5: the steps halve.
            bool changed = true;
            const bool out = runs_out(allocations_left, n, [&] {
                if (adapt) {
                    changed = solver.adapt_bucket_steps(5.0);
                } else {
                    solver.build();
                }
            });
            CHECK(changed);
            if (!out) {
                CHECK_FALSE(solver.exact_complete());  // a new grid, not yet solved
                break;
            }
            ++threw;
            CHECK_FALSE(solver.exact_complete());

            const auto paths = solver.solve();
            CHECK(solver.exact_complete());
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == best);
            // The steps reported are the grid's: a throw before the grid was
            // cleared put the halved ones back, so a rebuild changes nothing (#192).
            const int solved_on = solver.n_buckets();
            solver.build();
            CHECK(solver.n_buckets() == solved_on);
        }
        CHECK(threw > 0);
    }
}

TEST_CASE("A rebuild out of memory before the grid is cleared keeps its request (#192)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    // ξ = 3 on windows of 10: the derived step is 10/3 rounded, 3.3. Halved
    // by adapt_bucket_steps, it is 1.65 and explicit.
    const BG::Options opts{.bucket_steps = {0.0, 0.0}, .xi = 3.0, .theta = 1e9};
    double best = 0.0;
    int kept = 0;
    int restored = 0;
    int cleared = 0;
    int threw = 0;
    for (int n = 0;; ++n) {
        CAPTURE(n);
        BG bg(g.pv, ResourcePack<>{}, opts);
        bg.build();
        best = bg.solve().at(0).reduced_cost;
        REQUIRE(bg.bucket_steps()[0] == 3.3);
        kept = bg.n_buckets();
        REQUIRE(bg.adapt_bucket_steps(2.0));
        REQUIRE(bg.bucket_steps()[0] == 1.65);
        if (!runs_out(allocations_left, n, [&] { bg.build(); })) {
            CHECK(bg.n_buckets() != kept);
            break;
        }
        ++threw;
        if (bg.bucket_steps()[0] == 3.3) {
            // Put back: the kept grid's steps, ξ, and its step derived from
            // ξ, so doubling ξ derives it again (10/6 rounds to 1.7) rather
            // than halving 3.3.
            ++restored;
            CHECK(bg.xi() == 3.0);
            CHECK(bg.n_buckets() == kept);
        } else {
            // Thrown past clearing the grid: the request is the halved one,
            // and a second rebuild that throws early puts that back, not the
            // grid before it.
            ++cleared;
            CHECK(bg.bucket_steps()[0] == 1.65);
            REQUIRE(bg.adapt_bucket_steps(2.0));
            REQUIRE(bg.bucket_steps()[0] == 0.825);
            CHECK(runs_out(allocations_left, 0, [&] { bg.build(); }));
            CHECK(bg.bucket_steps()[0] == 1.65);
            CHECK(bg.xi() == 3.0);
        }
        // Either way the request is the grid's once solved: a rebuild keeps it.
        const auto paths = bg.solve();
        REQUIRE(!paths.empty());
        CHECK(paths[0].reduced_cost == best);
        const int solved_on = bg.n_buckets();
        bg.build();
        CHECK(bg.n_buckets() == solved_on);
        if (solved_on == kept) {
            bg.double_xi();
            CHECK(bg.bucket_steps()[0] == 1.7);
        }
    }
    CHECK(threw > 0);
    CHECK(restored > 0);
    CHECK(cleared > 0);
}

TEST_CASE("A rebuild out of memory puts back per-vertex steps without allocating (#192)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    // Kept: per-vertex steps of 2; requested: the uniform step of 1.
    const BG::Options opts{.bucket_steps = {1.0, 1.0}, .theta = 1e9};
    int restored = 0;
    int threw = 0;
    for (int n = 0;; ++n) {
        CAPTURE(n);
        BG bg(g.pv, ResourcePack<>{}, opts);
        bg.set_vertex_bucket_steps(std::vector<std::array<double, 2>>(4, {2.0, 1.0}));
        bg.build();
        const int kept = bg.n_buckets();
        bg.set_vertex_bucket_steps({});
        if (!runs_out(allocations_left, n, [&] { bg.build(); })) {
            CHECK(bg.n_buckets() > kept);
            break;
        }
        ++threw;
        // The restore ran with no memory left, so it must not allocate.
        bg.solve();
        const int solved_on = bg.n_buckets();
        restored += solved_on == kept ? 1 : 0;
        bg.build();
        CHECK(bg.n_buckets() == solved_on);
    }
    CHECK(threw > 0);
    CHECK(restored > 0);
}

TEST_CASE("A solve without a whole first build builds first (#190)") {
    const CycleGraph g;
    using BG = BucketGraph<ResourcePack<>>;
    for (bool bidir : {false, true}) {
        CAPTURE(bidir);
        const BG::Options opts{.bucket_steps = {1.0, 1.0}, .theta = 1e9, .bidirectional = bidir};
        BG fresh(g.pv, ResourcePack<>{}, opts);
        fresh.build();
        const double best = fresh.solve().at(0).reduced_cost;

        // No build() at all.
        BG unbuilt(g.pv, ResourcePack<>{}, opts);
        CHECK(unbuilt.n_buckets() == 0);
        const auto unbuilt_paths = unbuilt.solve();
        CHECK(unbuilt.exact_complete());
        REQUIRE(!unbuilt_paths.empty());
        CHECK(unbuilt_paths[0].reduced_cost == best);
        CHECK(unbuilt.n_buckets() == fresh.n_buckets());

        // A first build() out of memory anywhere, its sizing included.
        int threw = 0;
        for (int n = 0;; ++n) {
            CAPTURE(n);
            BG bg(g.pv, ResourcePack<>{}, opts);
            if (!runs_out(allocations_left, n, [&] { bg.build(); })) {
                break;
            }
            ++threw;
            CHECK(bg.n_fixed_buckets() == count_fixed(bg));
            CHECK_FALSE(bg.exact_complete());
            const auto paths = bg.solve();
            CHECK(bg.exact_complete());
            REQUIRE(!paths.empty());
            CHECK(paths[0].reduced_cost == best);
            CHECK(bg.n_buckets() == fresh.n_buckets());
        }
        CHECK(threw > 0);
    }
}
