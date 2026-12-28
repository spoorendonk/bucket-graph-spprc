// Which of equal-cost paths a limit returns, and in what order (#361): the
// first K of the unlimited solve, whatever prunes the join and however many
// threads run it. The instances have few distinct costs, so most limits fall
// between two paths of one cost. Half of them cost tenths, whose sums round by
// the order they are taken in: a bound on a join is then an ulp off its cost.

#include "in_order_chunks.h"
#include "never_dominates.h"

#include <algorithm>
#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resource.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

using KeepAllPack = ResourcePack<keep_all::NeverDominates>;

/// Charges a unit or nothing for an edge, so that the pack's costs, which the
/// join adds last, round too.
struct Tolls {
    struct State {};
    double unit;

    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(Direction /*dir*/) const { return {}; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(Direction /*dir*/, State s,
                                                            int arc) const {
        return {s, (arc / 2) % 2 == 0 ? unit : 0.0};  // an edge's two arcs alike
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(Direction /*dir*/, State s,
                                                            int /*v*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(Direction /*dir*/, int /*v*/, State /*a*/,
                                         State /*b*/) const {
        return 0.0;
    }
    [[nodiscard]] double concatenation_cost(Symmetry /*sym*/, int /*v*/, State /*a*/,
                                            State /*b*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

/// Every edge of a small complete graph both ways at one cost of -1, 0 or 1
/// units and one whole load per resource. The depot is vertex 0; with `split`
/// the arcs into it end at a sink of their own, for the modes that need one.
struct TieInstance {
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> load;
    std::vector<double> lb;
    std::array<std::vector<double>, 2> ub;
    std::array<const double*, 2> res{}, vlb{}, vub{};
    ProblemView pv;
    bool cross_join;

    TieInstance(int seed, int n_main, double unit, bool split) : cross_join(seed % 4 < 2) {
        std::mt19937 rng(static_cast<unsigned>(seed));
        auto pick = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
        const int n = pick(4, 5);
        const int sink = split ? n : 0;
        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const double c = unit * pick(-1, 1);
                const std::array<double, 2> d = {static_cast<double>(pick(1, 3)),
                                                 static_cast<double>(pick(1, 3))};
                for (const auto& [u, v] : {std::pair(i, j), std::pair(j, i)}) {
                    from.push_back(u);
                    to.push_back(v == 0 ? sink : v);
                    cost.push_back(c);
                    load[0].push_back(d[0]);
                    load[1].push_back(d[1]);
                }
            }
        }
        const auto n_vertices = static_cast<std::size_t>(split ? n + 1 : n);
        lb.assign(n_vertices, 0.0);
        for (std::size_t r = 0; r < 2; ++r) {
            ub[r].assign(n_vertices, pick(8, 10));
            res[r] = load[r].data();
            vlb[r] = lb.data();
            vub[r] = ub[r].data();
        }
        pv.n_vertices = static_cast<int>(n_vertices);
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 2;
        pv.n_main_resources = n_main;
        pv.arc_resource = res.data();
        pv.vertex_lb = vlb.data();
        pv.vertex_ub = vub.data();
    }
    TieInstance(const TieInstance&) = delete;
    TieInstance& operator=(const TieInstance&) = delete;
};

/// What limits a solve to K paths.
struct Limit {
    bool built = false;   // max_built_paths, else max_paths
    bool prune = false;   // prune_to_built_paths
    bool shared = false;  // shared_join_bound
};

constexpr std::array<Limit, 5> kLimits = {{{.built = true},
                                           {.built = true, .prune = true},
                                           {.built = true, .prune = true, .shared = true},
                                           {},
                                           {.shared = true}}};

/// K of the instance's paths, or all of them with K = 0.
template <typename Pack, typename Exec>
auto solve(const TieInstance& inst, const Pack& pack, bool bidirectional, double theta, int k,
           Limit limit, Exec exec) {
    using BG = BucketGraph<Pack, Exec>;
    typename BG::Options o{
        .bucket_steps = {2.0, inst.pv.n_main_resources == 2 ? 2.0 : 0.0},
        .theta = theta,
        .bidirectional = bidirectional,
        .symmetric = inst.pv.source == inst.pv.sink,
        .shared_join_bound = limit.shared,
    };
    (limit.built ? o.max_built_paths : o.max_paths) = k;
    o.prune_to_built_paths = limit.prune;
    if (!inst.cross_join) {
        o.cross_join = false;
    }
    BG bg(inst.pv, pack, o, std::move(exec));
    bg.build();
    auto paths = bg.solve();
    REQUIRE(bg.exact_complete());
    return std::pair{std::move(paths), bg.path_candidates()};
}

struct Tally {
    int cut_ties = 0;      // limits that fall between two paths of one cost
    int fewer_joined = 0;  // solves that prune_to_built_paths kept candidates from
};

/// Compares every limit at 1, 2 and 4 threads with the unlimited solve on one.
template <typename Pack>
void compare_limits(const TieInstance& inst, const Pack& pack, bool bidirectional, double theta,
                    ThreadPool& two, ThreadPool& four, Tally& tally) {
    const auto all =
        solve(inst, pack, bidirectional, theta, 0, Limit{}, SequentialExecutor{}).first;
    for (const int k : {0, 1, 2, 5, 20}) {
        const auto want = k == 0 ? all.size() : std::min<std::size_t>(k, all.size());
        if (want < all.size() && all[want - 1].reduced_cost == all[want].reduced_cost) {
            ++tally.cut_ties;
        }
        auto check = [&](auto exec) {
            const int threads = exec.n_threads();
            int64_t unpruned = 0;
            for (const Limit& limit : kLimits) {
                CAPTURE(k, threads, limit.built, limit.prune, limit.shared);
                const auto [got, candidates] =
                    solve(inst, pack, bidirectional, theta, k, limit, exec);
                REQUIRE(got.size() == want);
                for (std::size_t i = 0; i < want; ++i) {
                    CAPTURE(i);
                    REQUIRE(got[i].arcs == all[i].arcs);
                    REQUIRE(got[i].reduced_cost == all[i].reduced_cost);
                    REQUIRE(got[i].original_cost == all[i].original_cost);
                }
                if (limit.built && !limit.prune) {
                    unpruned = candidates;
                } else if (limit.prune) {
                    CHECK(candidates <= unpruned);
                    tally.fewer_joined += candidates < unpruned ? 1 : 0;
                }
            }
        };
        check(SequentialExecutor{});
        check(ThreadPoolExecutor(two));
        check(ThreadPoolExecutor(four));
        check(StdThreadExecutor{});
        // A later chunk prunes by the shared bound of the ones before it, every run.
        check(InOrderChunksExecutor{});
    }
}

}  // namespace

TEST_CASE("Equal-cost paths come back alike with any limit, pruning and thread count (#361)") {
    ThreadPool two(2);
    ThreadPool four(4);
    enum class Mode : uint8_t { Mono, Bidirectional, Symmetric };
    for (const Mode mode : {Mode::Mono, Mode::Bidirectional, Mode::Symmetric}) {
        for (int n_main = 1; n_main <= 2; ++n_main) {
            Tally tally;
            for (int seed = 0; seed < 24; ++seed) {
                const double unit = seed % 2 == 0 ? 1.0 : 0.1;
                CAPTURE(static_cast<int>(mode), n_main, seed);
                const TieInstance inst(seed, n_main, unit, mode != Mode::Symmetric);
                // Paths of cost 0 and below: a cutoff between two costs.
                const double theta = 0.5 * unit;
                compare_limits(inst, EmptyPack{}, mode != Mode::Mono, theta, two, four, tally);
                // Dominance drops most equal-cost paths, so also without it.
                compare_limits(inst, KeepAllPack(keep_all::NeverDominates{}), mode != Mode::Mono,
                               theta, two, four, tally);
                compare_limits(inst, ResourcePack<Tolls>(Tolls{.unit = unit}), mode != Mode::Mono,
                               theta, two, four, tally);
            }
            CAPTURE(static_cast<int>(mode), n_main);
            CHECK(tally.cut_ties > 50);
            CHECK((mode == Mode::Mono || tally.fewer_joined > 50));
        }
    }
}

TEST_CASE("prune_to_built_paths is on by default (#361)") {
    CHECK(BucketGraph<EmptyPack>::Options{}.prune_to_built_paths);
    CHECK(Solver<EmptyPack>::Options{}.prune_to_built_paths);
}
