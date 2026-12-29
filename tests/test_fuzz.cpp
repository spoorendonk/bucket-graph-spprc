// Randomized brute-force harness (#262): seeded random instances, solved by
// Solver under random packs, modes and options through column-generation-like
// sequences of steps, and checked on every solve against an independent
// oracle that enumerates the walks the resources allow.
//
// The oracle never calls a pack's code. Each resource is evaluated from its
// documented semantics, in plain terms (a window with waiting, a load, a set
// of visits, a sum per memory run), so a bug shared by the forward, backward
// and concatenation rules (#252) shows as a disagreement with it.
//
// Usage: test_fuzz [--seeds A:B] [--replay FILE]... [--no-shrink] [--out DIR]
//                  [--isolate] [--verbose]
// Without --seeds or --replay it runs the gate's seed range. A failing seed is
// shrunk (unless --no-shrink) to a scenario that still fails the same way,
// printed in the text form --replay reads (and written to DIR with --out).
// --isolate runs each scenario in a forked child, so an assertion abort is
// shrunk too; --verbose names each seed on stderr before it runs.

#include <algorithm>
#include <array>
#include <bgspprc/bgspprc.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/resources/cumulative_cost.h>
#include <bgspprc/resources/pickup_delivery.h>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <print>
#include <random>
#include <ranges>
#include <set>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/wait.h>
#include <unistd.h>
#include <utility>
#include <vector>

namespace fuzz {

using bgspprc::Stage;

// ── Options and features ──────────────────────────────────────────────────
//
// One table holds the instance features the generator draws and the solver
// options, each a list of values with a default. A scenario stores a value
// per entry; the sweep counts which pairs of values it ran together.

enum Opt : uint8_t {
    // Instance features.
    kSym,           // symmetric depot tours (source == sink)
    kNMain,         // main resources: 1 or 2
    kNSide,         // side resources past the main ones
    kNg,            // ng memories
    kCc,            // cumulative cost
    kPd,            // pickup and delivery
    kCuts,          // R1C: none, arc memory (global), arc memory (per vertex), vertex memory
    kParallelArcs,  // parallel arcs
    kSelfLoops,     // self-loops
    kNegCons,       // negative consumptions: none, main resource 0, main resource 1 only
    kZeroWidth,     // zero-width windows
    kTerminalArcs,  // arcs into the source and out of the sink
    kUnreachable,   // no arc into the sink
    kTies,          // costs from a small range, so many paths tie
    kZeroCons,      // arcs consuming no main resource 0 (#344); not symmetric
    // Solver options.
    kPack,
    kExec,
    kBidir,
    kParallelBidir,
    kNoJumpArcs,
    kMaxPaths,
    kMaxBuiltPaths,
    kPruneToBuiltPaths,
    kMaxJoinCandidates,
    kMaxSccLabels,
    kMaxEnumLabels,
    kMaxEnumPaths,
    kMaxLabelBytes,
    kSharedJoinBound,
    kSideJoinBound,
    kArrivalPrune,
    kArrivalJoinBound,
    kJoinSkipExtended,
    kMidFrac,
    kAcyclicSteps,
    kEagerDominance,
    kBalanceMidpoint,
    kJoinDominance,
    kCrossJoin,  // not in mono mode (#333, #357)
    kCompletionPrune,
    kEarlyCompletionPrune,
    kCompletionFromBackward,
    kScanIndexFrom,
    kDropBelowMidpoint,
    kNgReachability,
    kReleaseDominated,
    kReleaseParents,
    kShrinkLabelColumns,
    kGrowLabelBlocks,
    kConcurrentSetup,
    kArcCostsAtBuild,
    kSccCBest,
    kSkipBatchSorts,
    kStep0,
    kStep1,
    kXi,
    kExplicitBuild,
    kNumOpts
};

constexpr int kFirstSolverOpt = kPack;

struct OptSpec {
    std::string_view name;
    std::vector<double> values;  // values[0] is the default
};

enum PackKind : uint8_t { kFullPack, kPlainPack, kNgSetPack, kSymPack, kEmptyPack };
enum ExecKind : uint8_t { kSequential, kStdThread, kPool };
enum CutKind : uint8_t { kNoCuts, kArcGlobal, kArcPerVertex, kVertexMemory };
// kNegFirst turns a bidirectional solve forward only (#271), so kNegSecond,
// resource 0 non-negative, is what checks negative consumption in bidir.
enum NegKind : uint8_t { kNoNeg, kNegFirst, kNegSecond };

const std::array<OptSpec, kNumOpts>& opt_specs() {
    static const std::array<OptSpec, kNumOpts> specs = {{
        {.name = "sym", .values = {0, 1}},
        {.name = "n_main", .values = {1, 2}},
        {.name = "n_side", .values = {0, 1, 2}},
        {.name = "ng", .values = {0, 1}},
        {.name = "cc", .values = {0, 1}},
        {.name = "pd", .values = {0, 1}},
        {.name = "cuts", .values = {0, 1, 2, 3}},
        {.name = "parallel_arcs", .values = {0, 1}},
        {.name = "self_loops", .values = {0, 1}},
        {.name = "neg_cons", .values = {0, kNegFirst, kNegSecond}},
        {.name = "zero_width", .values = {0, 1}},
        {.name = "terminal_arcs", .values = {0, 1}},
        {.name = "unreachable", .values = {0, 1}},
        {.name = "ties", .values = {0, 1}},
        {.name = "zero_cons", .values = {0, 1}},
        {.name = "pack", .values = {kFullPack, kPlainPack, kNgSetPack, kSymPack, kEmptyPack}},
        {.name = "exec", .values = {kSequential, kStdThread, kPool}},
        {.name = "bidirectional", .values = {1, 0}},
        {.name = "parallel_bidir", .values = {1, 0}},
        {.name = "no_jump_arcs", .values = {0, 1}},
        {.name = "max_paths", .values = {0, 1, 3}},
        {.name = "max_built_paths", .values = {0, 1, 3}},
        {.name = "prune_to_built_paths", .values = {0, 1}},
        {.name = "max_join_candidates", .values = {0, 1, 4, 300}},
        {.name = "max_scc_labels", .values = {500000, 3, 30}},
        {.name = "max_enum_labels", .values = {5000000, 10, 100}},
        {.name = "max_enum_paths", .values = {0, 1, 5, 1000}},
        {.name = "max_label_bytes", .values = {0, 2048, 32768}},
        {.name = "shared_join_bound", .values = {0, 1}},
        {.name = "side_join_bound", .values = {0, 1, -1}},
        {.name = "arrival_prune", .values = {0, 1}},
        {.name = "arrival_join_bound", .values = {1, 0}},
        {.name = "join_skip_extended", .values = {0, 1}},
        {.name = "mid_frac", .values = {0.5, 0, 0.3, 0.7}},
        {.name = "acyclic_steps", .values = {0, 1}},
        {.name = "eager_dominance", .values = {-1, 0, 1}},
        {.name = "balance_midpoint", .values = {0, 1}},
        {.name = "join_dominance", .values = {0, 1}},
        {.name = "cross_join", .values = {0, 1, -1}},
        {.name = "completion_prune", .values = {1, 0}},
        {.name = "early_completion_prune", .values = {1, 0}},
        {.name = "completion_from_backward", .values = {1, 0}},
        // 1 and 4, as few buckets here ever hold the default's 64 labels.
        {.name = "scan_index_from", .values = {1, 0, 4}},
        {.name = "drop_below_midpoint", .values = {0, 1, -1}},
        {.name = "ng_reachability", .values = {0, 1}},
        {.name = "release_dominated", .values = {1, 0}},
        {.name = "release_parents", .values = {1, 0}},
        {.name = "shrink_label_columns", .values = {1, 0}},
        {.name = "grow_label_blocks", .values = {1, 0}},
        {.name = "concurrent_setup", .values = {1, 0}},
        {.name = "arc_costs_at_build", .values = {0, 1}},
        {.name = "scc_c_best", .values = {1, 0}},
        {.name = "skip_batch_sorts", .values = {1, 0}},
        {.name = "step0", .values = {0, 0.5, 1, 3}},
        {.name = "step1", .values = {0, 0.5, 2}},
        {.name = "xi", .values = {100, 2, 10}},
        {.name = "explicit_build", .values = {1, 0}},
    }};
    return specs;
}

/// Value index per option.
using Opts = std::array<int, kNumOpts>;

// ── Scenario ──────────────────────────────────────────────────────────────

struct Cut {
    int d = 2;
    std::vector<std::pair<int, int>> coef;  // (vertex, numerator in [1, d - 1])
    std::vector<int> memory;                // arc ids (arc memory) or vertices
    double dual = 0.0;                      // σ; β = max(0, -σ)
};

/// Instance data in plain vectors. A resource is off where its data is empty.
struct Instance {
    int n_vertices = 0;
    int source = 0;
    int sink = 0;
    std::vector<int> from, to, rev;  // rev: the opposite arc of a symmetric pair, else -1
    std::vector<double> cost;
    int n_main = 1;
    int n_side = 0;
    std::vector<std::vector<double>> cons;   // [resource][arc]
    std::vector<std::vector<double>> lb;     // [resource][vertex]
    std::vector<std::vector<double>> ub;     // [resource][vertex]
    std::vector<int> nondisposable;          // [resource]
    std::vector<std::vector<int>> ng;        // [vertex]; empty: no ng
    std::vector<double> cc_time, cc_weight;  // [arc]; empty: no cumulative cost
    double cc_scale = 1.0;                   // W_max, T_max are the oracle's maxima times this
    std::vector<double> pickup, delivery;    // [vertex]; empty: no pickup and delivery
    double pd_q = 0.0;
    int cut_kind = kNoCuts;
    std::vector<Cut> cuts;

    [[nodiscard]] int n_arcs() const { return static_cast<int>(from.size()); }
    [[nodiscard]] int n_resources() const { return n_main + n_side; }
};

enum StepKind : uint8_t {
    kSolve,
    kDuals,
    kCutDuals,
    kTheta,
    kElim,
    kElimLabel,
    kFix,
    kReset,
    kEnumerate,
    kSaveWarm,
    kBuild,
    kAdapt,
    kChange,  // other consumptions, windows, flags and base costs, then build()
    kNumStepKinds
};

constexpr std::array<std::string_view, kNumStepKinds> kStepNames = {
    "solve", "duals",     "cut_duals", "theta", "elim",  "elim_label", "fix",
    "reset", "enumerate", "save_warm", "build", "adapt", "change"};

struct Step {
    int kind = kSolve;
    int stage = -1;     // kSolve: -1 keeps the solver's own stage, else a Stage
    uint64_t seed = 0;  // kDuals, kCutDuals: draws the duals; kChange: the new numbers
    int anchor = 0;     // kTheta, kElim*, kFix, kEnumerate: 0 absolute, 1 oracle best + rel;
                        // kChange: 0 overwrites in place, 1 points the view at other arrays
    double rel = 0.0;
};

struct Scenario {
    uint64_t seed = 0;
    Opts opts{};
    Instance inst;
    std::vector<Step> steps;

    [[nodiscard]] double opt(Opt o) const {
        return opt_specs()[o].values[static_cast<std::size_t>(opts[o])];
    }
    [[nodiscard]] bool on(Opt o) const { return opt(o) != 0.0; }
    /// For an option whose -1 leaves it unset, to the mode's default.
    [[nodiscard]] std::optional<bool> choice(Opt o) const {
        return opt(o) < 0.0 ? std::nullopt : std::optional<bool>(on(o));
    }
};

// ── Generator ─────────────────────────────────────────────────────────────

class Rng {
public:
    explicit Rng(uint64_t seed) : gen_(seed) {}
    int uniform(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(gen_); }
    bool coin(double p) { return std::bernoulli_distribution(p)(gen_); }
    uint64_t next() { return gen_(); }

private:
    std::mt19937_64 gen_;
};

/// Draws the option values: the default half the time, else any value.
Opts draw_opts(Rng& rng) {
    Opts o{};
    for (int i = 0; i < kNumOpts; ++i) {
        const int n = static_cast<int>(opt_specs()[static_cast<std::size_t>(i)].values.size());
        o[static_cast<std::size_t>(i)] = rng.coin(0.5) ? 0 : rng.uniform(0, n - 1);
    }
    // Uniform over the features that shape the instance.
    o[kSym] = rng.coin(0.25) ? 1 : 0;
    o[kNMain] = rng.uniform(0, 1);
    o[kCuts] = rng.uniform(0, 3);
    o[kUnreachable] = rng.coin(0.08) ? 1 : 0;
    if (o[kSym] != 0) {
        o[kPack] = rng.coin(0.6) ? kSymPack : kEmptyPack;
        o[kNSide] = 0;
        o[kCc] = 0;
        o[kPd] = 0;
        o[kTerminalArcs] = 0;
        o[kZeroCons] = 0;
        o[kAcyclicSteps] = 0;
        o[kMidFrac] = rng.coin(0.5) ? 0 : 1;  // 0.5 or 0
        if (o[kNegCons] == kNegFirst) {
            // An edge consuming a negative amount both ways is a cycle that
            // does: only full ng sets keep the walks finite (draw_instance).
            o[kPack] = kSymPack;
            o[kNg] = 1;
        }
    } else {
        const std::array<int, 4> packs = {kFullPack, kPlainPack, kNgSetPack, kEmptyPack};
        o[kPack] = packs[static_cast<std::size_t>(rng.uniform(0, 3))];
        if (o[kBidir] != 0 && o[kCrossJoin] == 1) {  // {1, 0}: mono, which refuses it
            o[kCrossJoin] = 0;
        }
    }
    if (o[kCrossJoin] == 1) {  // on, refused with either; unset, it gives way
        o[kJoinDominance] = 0;
        o[kBalanceMidpoint] = 0;
    }
    return o;
}

void add_arc(Instance& g, int u, int v, int rev, double cost) {
    g.from.push_back(u);
    g.to.push_back(v);
    g.rev.push_back(rev);
    g.cost.push_back(cost);
}

/// Draws g's consumptions; `base` holds one per arc, positive around every
/// cycle, a symmetric pair's alike. Resource 0: every cycle consumes, so walks stay finite.
/// Negative consumptions (`neg_first`) come from a potential:
/// base + π(head) − π(tail). Symmetric ones cannot, both arcs of a pair
/// consuming alike: there ng sets full of customers keep the walks finite
/// instead. `neg_second`: main resource 1 may be negative.
void draw_consumptions(Rng& rng, bool sym, bool neg_first, bool neg_second,
                       const std::vector<double>& base, Instance& g) {
    std::vector<int> pot(static_cast<std::size_t>(g.n_vertices), 0);
    if (!sym && neg_first) {
        for (auto& p : pot) {
            p = rng.uniform(0, 3);
        }
    }
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        const int rv = g.rev[ua];
        if (sym && neg_first && rv >= 0 && rv < a) {
            g.cons[0][ua] = g.cons[0][static_cast<std::size_t>(rv)];
        } else if (sym && neg_first && rng.coin(0.35)) {
            g.cons[0][ua] = -rng.uniform(1, 3);
        } else {
            g.cons[0][ua] = base[ua] + pot[static_cast<std::size_t>(g.to[ua])] -
                            pot[static_cast<std::size_t>(g.from[ua])];
        }
    }
    // The other resources: symmetric pairs consume alike.
    for (int r = 1; r < g.n_resources(); ++r) {
        auto& c = g.cons[static_cast<std::size_t>(r)];
        for (int a = 0; a < g.n_arcs(); ++a) {
            const auto ua = static_cast<std::size_t>(a);
            const int rv = g.rev[ua];
            const int least = neg_second && r == 1 && r < g.n_main ? -3 : 0;
            c[ua] = rv >= 0 && rv < a ? c[static_cast<std::size_t>(rv)] : rng.uniform(least, 3);
        }
    }
}

/// Takes half of the consumptions in `base` to zero (kZeroCons), on arcs from
/// a lower to a higher vertex only: every cycle has another arc, so it still
/// consumes and walks stay finite.
void draw_zero_consumptions(Rng& rng, const Instance& g, std::vector<double>& base) {
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        if (g.from[ua] < g.to[ua] && rng.coin(0.5)) {
            base[ua] = 0.0;
        }
    }
}

/// Draws g's windows, resource 0's within [0, horizon].
void draw_windows(Rng& rng, const Scenario& sc, int horizon, Instance& g) {
    for (int r = 0; r < g.n_resources(); ++r) {
        const auto ur = static_cast<std::size_t>(r);
        const int top = r == 0 ? horizon : rng.uniform(3, 10);
        for (int v = 0; v < g.n_vertices; ++v) {
            const auto uv = static_cast<std::size_t>(v);
            double lo = 0;
            double hi = top;
            if (!sc.on(kSym) && v != g.source && rng.coin(0.5)) {
                const int x = rng.uniform(0, top);
                const int y = rng.uniform(0, top);
                lo = std::min(x, y);
                hi = std::max(x, y);
                if (sc.on(kZeroWidth) && rng.coin(0.4)) {
                    hi = lo;
                }
            }
            g.lb[ur][uv] = lo;
            g.ub[ur][uv] = hi;
        }
    }
}

/// Integer data only, so every sum below is exact.
Instance draw_instance(Rng& rng, const Scenario& sc) {
    Instance g;
    const bool sym = sc.on(kSym);
    const int n = sym ? rng.uniform(3, 7) : rng.uniform(3, 8);
    g.n_vertices = n;
    g.source = rng.uniform(0, n - 1);
    g.sink = g.source;
    while (!sym && g.sink == g.source) {
        g.sink = rng.uniform(0, n - 1);
    }
    const int max_cost = sc.on(kTies) ? 3 : 20;
    const double density = 0.3 + (0.1 * rng.uniform(0, 4));
    const int horizon = rng.uniform(6, 14);
    g.n_main = static_cast<int>(sc.opt(kNMain));
    g.n_side = static_cast<int>(sc.opt(kNSide));

    // Topology: an arc's first resource-0 consumption is drawn with it.
    std::vector<double> base;
    const auto arc_with = [&](int u, int v, int rev) {
        add_arc(g, u, v, rev, rng.uniform(0, max_cost));
        base.push_back(rng.uniform(1, 4));
    };
    if (sym) {
        for (int u = 0; u < n; ++u) {
            for (int v = u + 1; v < n; ++v) {
                int copies = 0;
                if (rng.coin(density)) {
                    copies = sc.on(kParallelArcs) && rng.coin(0.3) ? 2 : 1;
                }
                for (int k = 0; k < copies; ++k) {
                    const int a = g.n_arcs();
                    arc_with(u, v, a + 1);
                    add_arc(g, v, u, a, g.cost.back());
                    base.push_back(base.back());
                }
            }
            if (sc.on(kSelfLoops) && u != g.source && rng.coin(0.4)) {
                arc_with(u, u, g.n_arcs());
            }
        }
        if (sc.on(kUnreachable)) {
            // No tour: each arc at the depot becomes a self-loop at its other
            // end, so both arcs of a pair still mirror each other.
            for (int a = g.n_arcs() - 1; a >= 0; --a) {
                const auto ua = static_cast<std::size_t>(a);
                if (g.to[ua] == g.source) {
                    g.to[ua] = g.from[ua];
                } else if (g.from[ua] == g.source) {
                    g.from[ua] = g.to[ua];
                }
            }
        }
    } else {
        for (int u = 0; u < n; ++u) {
            for (int v = 0; v < n; ++v) {
                if (u == v) {
                    if (sc.on(kSelfLoops) && rng.coin(0.4) &&
                        (sc.on(kTerminalArcs) || (u != g.source && u != g.sink))) {
                        arc_with(u, u, -1);
                    }
                    continue;
                }
                const bool terminal = v == g.source || u == g.sink;
                if ((terminal && !sc.on(kTerminalArcs)) || (sc.on(kUnreachable) && v == g.sink)) {
                    continue;
                }
                if (rng.coin(density)) {
                    arc_with(u, v, -1);
                    if (sc.on(kParallelArcs) && rng.coin(0.3)) {
                        arc_with(u, v, -1);
                    }
                }
            }
        }
    }
    const int m = g.n_arcs();
    const int n_res = g.n_resources();
    g.cons.assign(static_cast<std::size_t>(n_res),
                  std::vector<double>(static_cast<std::size_t>(m)));
    g.lb.assign(static_cast<std::size_t>(n_res), std::vector<double>(static_cast<std::size_t>(n)));
    g.ub = g.lb;
    g.nondisposable.assign(static_cast<std::size_t>(n_res), 0);
    for (int r = 0; r < n_res; ++r) {
        g.nondisposable[static_cast<std::size_t>(r)] = rng.coin(0.15) ? 1 : 0;
    }

    if (sc.on(kZeroCons)) {
        draw_zero_consumptions(rng, g, base);
    }
    const auto neg = static_cast<int>(sc.opt(kNegCons));
    const bool sym_neg_first = sym && neg == kNegFirst;
    draw_consumptions(rng, sym, neg == kNegFirst, neg == kNegSecond, base, g);
    draw_windows(rng, sc, horizon, g);

    if (sc.on(kNg)) {
        g.ng.assign(static_cast<std::size_t>(n), {});
        for (int v = 0; v < n; ++v) {
            auto& nv = g.ng[static_cast<std::size_t>(v)];
            if (sym_neg_first) {
                // Not the depot: in every set, it could not be returned to,
                // and there would be no tour to check.
                for (int w = 0; w < n; ++w) {
                    if (w != g.source) {
                        nv.push_back(w);
                    }
                }
                continue;
            }
            if (rng.coin(0.5)) {
                nv.push_back(v);
            }
            const int k = rng.uniform(0, 3);
            for (int i = 0; i < k; ++i) {
                const int w = rng.uniform(0, n - 1);
                if (std::ranges::find(nv, w) == nv.end()) {
                    nv.push_back(w);
                }
            }
        }
    }
    if (sc.on(kCc)) {
        for (int a = 0; a < m; ++a) {
            g.cc_time.push_back(rng.uniform(0, 3));
            g.cc_weight.push_back(rng.uniform(0, 2));
        }
        g.cc_scale = rng.coin(0.7) ? 1.0 : 2.0;
    }
    if (sc.on(kPd)) {
        for (int v = 0; v < n; ++v) {
            const bool end = v == g.source || v == g.sink;
            g.pickup.push_back(end && rng.coin(0.7) ? 0 : rng.uniform(0, 3));
            g.delivery.push_back(end && rng.coin(0.7) ? 0 : rng.uniform(0, 3));
        }
        g.pd_q = rng.uniform(3, 8);
    }
    g.cut_kind = static_cast<int>(sc.opt(kCuts));
    if (g.cut_kind != kNoCuts) {
        std::vector<int> inner;
        for (int v = 0; v < n; ++v) {
            if (v != g.source && v != g.sink) {
                inner.push_back(v);
            }
        }
        const int n_cuts = inner.empty() ? 0 : rng.uniform(1, 3);
        for (int c = 0; c < n_cuts; ++c) {
            Cut cut;
            cut.d = rng.uniform(2, 8);
            const int k = rng.uniform(1, 4);
            for (int i = 0; i < k; ++i) {
                const int v = inner[static_cast<std::size_t>(
                    rng.uniform(0, static_cast<int>(inner.size()) - 1))];
                const bool listed =
                    std::ranges::any_of(cut.coef, [&](auto p) { return p.first == v; });
                if (!listed || rng.coin(0.2)) {
                    cut.coef.emplace_back(v, rng.uniform(1, cut.d - 1));
                }
            }
            if (g.cut_kind == kVertexMemory) {
                for (int v = 0; v < n; ++v) {
                    if (rng.coin(0.4)) {
                        cut.memory.push_back(v);
                    }
                }
            } else {
                for (int a = 0; a < m; ++a) {
                    const int rv = g.rev[static_cast<std::size_t>(a)];
                    if (rv >= 0 && rv < a) {
                        // A symmetric pair is remembered together.
                        if (std::ranges::find(cut.memory, rv) != cut.memory.end()) {
                            cut.memory.push_back(a);
                        }
                    } else if (rng.coin(0.5)) {
                        cut.memory.push_back(a);
                    }
                }
            }
            cut.dual = rng.coin(0.1) ? 1.0 : -rng.uniform(0, 6);
            g.cuts.push_back(std::move(cut));
        }
    }
    return g;
}

/// The scenario's instance with the numbers a kChange step draws from
/// `seed`: consumptions, windows, nondisposable flags and, half the time,
/// base costs. The arcs, the counts and the pack's own data stay. Resource 0
/// may turn negative, or stop being so, whatever the instance started with.
Instance changed_instance(const Scenario& sc, uint64_t seed) {
    Rng rng(seed);
    Instance g = sc.inst;
    const bool sym = sc.on(kSym);
    const int top = rng.uniform(1, 4);
    const bool neg_first = sym ? static_cast<int>(sc.opt(kNegCons)) == kNegFirst : rng.coin(0.35);
    const bool neg_second = rng.coin(0.3);
    const bool other_costs = rng.coin(0.5);
    std::vector<double> base;
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        const int rv = g.rev[ua];
        const bool second = rv >= 0 && rv < a;
        base.push_back(second ? base[static_cast<std::size_t>(rv)] : rng.uniform(1, top));
        if (other_costs) {
            g.cost[ua] = second ? g.cost[static_cast<std::size_t>(rv)]
                                : rng.uniform(0, sc.on(kTies) ? 3 : 20);
        }
    }
    if (sc.on(kZeroCons)) {
        draw_zero_consumptions(rng, g, base);
    }
    draw_consumptions(rng, sym, neg_first && rng.coin(0.7), neg_second, base, g);
    draw_windows(rng, sc, rng.uniform(6, 14), g);
    for (auto& x : g.nondisposable) {
        x = rng.coin(0.15) ? 1 : 0;
    }
    return g;
}

Step draw_step(Rng& rng, bool first) {
    Step s;
    s.seed = rng.next();
    if (first) {
        s.kind = rng.coin(0.7) ? kDuals : kSolve;
        return s;
    }
    // Weights per kind, in StepKind order.
    constexpr std::array<int, kNumStepKinds> weights = {30, 15, 5, 10, 7, 7, 7, 3, 6, 5, 3, 2, 8};
    int x = rng.uniform(0, std::accumulate(weights.begin(), weights.end(), 0) - 1);
    s.kind = 0;
    while (x >= weights[static_cast<std::size_t>(s.kind)]) {
        x -= weights[static_cast<std::size_t>(s.kind)];
        ++s.kind;
    }
    switch (s.kind) {
        case kSolve: {
            constexpr std::array<int, 10> stages = {-1, -1, -1, -1, 2, 2, 2, 0, 1, 3};
            s.stage = stages[static_cast<std::size_t>(rng.uniform(0, 9))];
            break;
        }
        case kTheta: {
            // Offsets of 1/8 never tie with a cost, a multiple of 1/4.
            constexpr std::array<double, 5> rels = {0.125, 1.125, 3.125, 10.125, -0.875};
            s.anchor = rng.coin(0.75) ? 1 : 0;
            if (s.anchor == 1) {
                s.rel = rels[static_cast<std::size_t>(rng.uniform(0, 4))];
            } else {
                s.rel = rng.coin(0.5) ? -1e-6 : 1e9;
            }
            break;
        }
        case kElim:
        case kElimLabel:
        case kFix:
        case kEnumerate: {
            constexpr std::array<double, 4> rels = {0.125, 2.125, 5.125, 20.125};
            s.anchor = 1;
            s.rel = rels[static_cast<std::size_t>(rng.uniform(0, 3))];
            break;
        }
        case kSaveWarm:
            s.rel = rng.coin(0.5) ? 0.7 : 1.0;
            break;
        case kAdapt:
            s.rel = rng.coin(0.5) ? 20.0 : 2.0;
            break;
        case kChange:
            s.anchor = rng.coin(0.5) ? 1 : 0;
            break;
        default:
            break;
    }
    return s;
}

Scenario generate(uint64_t seed) {
    Rng rng(seed);
    Scenario sc;
    sc.seed = seed;
    sc.opts = draw_opts(rng);
    sc.inst = draw_instance(rng, sc);
    const int n_steps = rng.uniform(3, 12);
    for (int i = 0; i < n_steps; ++i) {
        sc.steps.push_back(draw_step(rng, i == 0));
    }
    return sc;
}

// ── Oracle ────────────────────────────────────────────────────────────────

/// Which of the instance's resources the pack enforces.
struct Active {
    bool side = false;
    bool ng = false;
    bool cc = false;
    bool pd = false;
    bool cuts = false;
};

Active active_for(const Scenario& sc) {
    const Instance& g = sc.inst;
    const auto pack = static_cast<int>(sc.opt(kPack));
    Active a;
    a.side = g.n_side > 0 && (pack == kFullPack || pack == kPlainPack || pack == kNgSetPack);
    a.ng = !g.ng.empty() && (pack == kFullPack || pack == kNgSetPack || pack == kSymPack);
    a.cc = !g.cc_time.empty() && (pack == kFullPack || pack == kPlainPack);
    a.pd = !g.pickup.empty() && (pack == kFullPack || pack == kPlainPack);
    a.cuts = !g.cuts.empty() && (pack == kFullPack || pack == kNgSetPack || pack == kSymPack);
    return a;
}

struct Walk {
    std::vector<int> arcs;
    double base = 0.0;  // Σ base cost
    double cc = 0.0;    // cumulative cost Σ w_a · T_a
    double time = 0.0;  // Σ cumulative-cost travel time
    double weight = 0.0;
    std::vector<int> coef;  // per cut
};

struct Oracle {
    std::vector<Walk> walks;
    std::map<std::vector<int>, int> index;  // arcs → walk
    bool overflow = false;
    double w_max = 0.0;
    double t_max = 0.0;
};

/// The instance between two kChange steps, and its walks.
struct Phase {
    Instance inst;
    Oracle oracle;
};

constexpr std::size_t kMaxWalks = 20000;
constexpr std::size_t kMaxWalkLength = 40;
// Partial walks: with arcs that consume nothing (kZeroCons) most may reach the
// sink too late, so that kMaxWalks never stops a search of many minutes.
constexpr std::size_t kMaxPartialWalks = 1000000;

/// The R1C coefficient of a walk: the sum of ⌊Σ k_v / d⌋ over its maximal
/// runs on memory, a run's sum counting every visit to a coefficient vertex.
int r1c_coefficient(const Instance& g, const Cut& cut, std::span<const int> verts,
                    std::span<const int> arcs) {
    std::set<int> in_memory;  // vertex memory: M' = memory ∪ coefficient vertices
    if (g.cut_kind == kVertexMemory) {
        in_memory.insert(cut.memory.begin(), cut.memory.end());
        for (const auto& [v, k] : cut.coef) {
            in_memory.insert(v);
        }
    }
    const auto keeps = [&](int a) {
        if (g.cut_kind == kVertexMemory) {
            return in_memory.contains(g.from[static_cast<std::size_t>(a)]) &&
                   in_memory.contains(g.to[static_cast<std::size_t>(a)]);
        }
        return std::ranges::find(cut.memory, a) != cut.memory.end();
    };
    const auto numerator = [&](int v) {
        int k = 0;
        for (const auto& [w, kw] : cut.coef) {
            k += w == v ? kw : 0;
        }
        return k;
    };
    int coef = 0;
    int run = numerator(verts[0]);
    for (std::size_t i = 0; i < arcs.size(); ++i) {
        if (!keeps(arcs[i])) {
            coef += run / cut.d;
            run = 0;
        }
        run += numerator(verts[i + 1]);
    }
    return coef + run / cut.d;
}

/// The load of a simultaneous pickup and delivery route: it leaves with
/// every delivery aboard and, after each vertex, carries the pickups made
/// and the deliveries still to make, never more than Q.
bool pd_feasible(const Instance& g, std::span<const int> verts) {
    double ahead = 0.0;
    for (const int v : verts) {
        ahead += g.delivery[static_cast<std::size_t>(v)];
    }
    double behind = 0.0;
    if (ahead > g.pd_q) {
        return false;
    }
    for (const int v : verts) {
        ahead -= g.delivery[static_cast<std::size_t>(v)];
        behind += g.pickup[static_cast<std::size_t>(v)];
        if (ahead + behind > g.pd_q) {
            return false;
        }
    }
    return true;
}

/// ng-route rule: a visit to u is refused when u was visited before and
/// every vertex since that visit has u in its ng set; a move u → u is
/// refused when u is in its own ng set.
bool ng_refuses(const Instance& g, std::span<const int> verts, int u) {
    const auto in_ng = [&](int v, int w) {
        const auto& nv = g.ng[static_cast<std::size_t>(v)];
        return std::ranges::find(nv, w) != nv.end();
    };
    const auto last = static_cast<int>(verts.size()) - 1;
    for (int i = last; i >= 0; --i) {
        if (verts[static_cast<std::size_t>(i)] == u) {
            if (i == last) {
                return in_ng(u, u);
            }
            for (int s = i + 1; s <= last; ++s) {
                if (!in_ng(verts[static_cast<std::size_t>(s)], u)) {
                    return false;
                }
            }
            return true;
        }
    }
    return false;
}

class OracleBuilder {
public:
    OracleBuilder(const Instance& g, Active act, bool sym) : g_(g), act_(act), sym_(sym) {
        out_.resize(static_cast<std::size_t>(g.n_vertices));
        for (int a = 0; a < g.n_arcs(); ++a) {
            out_[static_cast<std::size_t>(g.from[static_cast<std::size_t>(a)])].push_back(a);
        }
    }

    Oracle build() {
        const int n_res = act_.side ? g_.n_resources() : g_.n_main;
        std::vector<double> q(static_cast<std::size_t>(n_res));
        for (int r = 0; r < n_res; ++r) {
            q[static_cast<std::size_t>(r)] =
                g_.lb[static_cast<std::size_t>(r)][static_cast<std::size_t>(g_.source)];
        }
        verts_ = {g_.source};
        dfs(q);
        for (const auto& w : oracle_.walks) {
            oracle_.w_max = std::max(oracle_.w_max, w.weight);
            oracle_.t_max = std::max(oracle_.t_max, w.time);
        }
        for (int i = 0; i < static_cast<int>(oracle_.walks.size()); ++i) {
            oracle_.index.emplace(oracle_.walks[static_cast<std::size_t>(i)].arcs, i);
        }
        return std::move(oracle_);
    }

private:
    void dfs(const std::vector<double>& q) {
        if (oracle_.overflow) {
            return;
        }
        const int v = verts_.back();
        if (!arcs_.empty() && v == g_.sink) {
            record();
            return;
        }
        if (arcs_.size() >= kMaxWalkLength || ++partial_walks_ > kMaxPartialWalks) {
            oracle_.overflow = true;
            return;
        }
        for (const int a : out_[static_cast<std::size_t>(v)]) {
            const auto ua = static_cast<std::size_t>(a);
            const int u = g_.to[ua];
            // A path leaves the source once and ends at the first sink
            // arrival; a symmetric tour ends where it first comes back.
            if (!sym_ && u == g_.source) {
                continue;
            }
            std::vector<double> next = q;
            bool ok = true;
            for (std::size_t r = 0; r < next.size(); ++r) {
                next[r] = std::max(next[r] + g_.cons[r][ua], g_.lb[r][static_cast<std::size_t>(u)]);
                ok = ok && !bgspprc::over_window(next[r], g_.ub[r][static_cast<std::size_t>(u)]);
            }
            if (!ok || (act_.ng && ng_refuses(g_, verts_, u))) {
                continue;
            }
            arcs_.push_back(a);
            verts_.push_back(u);
            dfs(next);
            arcs_.pop_back();
            verts_.pop_back();
        }
    }

    void record() {
        if (act_.pd && !pd_feasible(g_, verts_)) {
            return;
        }
        Walk w;
        w.arcs = arcs_;
        double t = 0.0;
        for (const int a : arcs_) {
            const auto ua = static_cast<std::size_t>(a);
            w.base += g_.cost[ua];
            if (act_.cc) {
                t += g_.cc_time[ua];
                w.cc += g_.cc_weight[ua] * t;
                w.weight += g_.cc_weight[ua];
            }
        }
        w.time = t;
        if (act_.cuts) {
            for (const auto& cut : g_.cuts) {
                w.coef.push_back(r1c_coefficient(g_, cut, verts_, arcs_));
            }
        }
        oracle_.walks.push_back(std::move(w));
        if (oracle_.walks.size() > kMaxWalks) {
            oracle_.overflow = true;
        }
    }

    const Instance& g_;
    Active act_;
    bool sym_;
    std::vector<std::vector<int>> out_;
    std::vector<int> verts_;
    std::vector<int> arcs_;
    std::size_t partial_walks_ = 0;
    Oracle oracle_;
};

/// A walk's reduced cost under arc costs `red` and cut duals `duals`.
double walk_cost(const Walk& w, std::span<const double> red, std::span<const double> duals) {
    double c = w.cc;
    for (const int a : w.arcs) {
        c += red[static_cast<std::size_t>(a)];
    }
    for (std::size_t i = 0; i < w.coef.size(); ++i) {
        c += std::max(0.0, -duals[i]) * w.coef[i];
    }
    return c;
}

// ── Runner ────────────────────────────────────────────────────────────────

struct Failure {
    std::string kind;
    std::string message;
};

struct Stats {
    int64_t scenarios = 0;
    int64_t refused = 0;
    int64_t overflow = 0;
    int64_t solves = 0;
    int64_t complete_solves = 0;
    int64_t complete_enumerations = 0;
    int64_t paths = 0;
    int64_t eliminations = 0;
    int64_t changes = 0;

    Stats& operator+=(const Stats& o) {
        scenarios += o.scenarios;
        refused += o.refused;
        overflow += o.overflow;
        solves += o.solves;
        complete_solves += o.complete_solves;
        complete_enumerations += o.complete_enumerations;
        paths += o.paths;
        eliminations += o.eliminations;
        changes += o.changes;
        return *this;
    }
};

Stats& stats() {
    static Stats s;
    return s;
}

constexpr double kTol = 1e-6;

/// The instance's arrays in the layout ProblemView borrows.
struct ViewData {
    std::vector<const double*> cons, lb, ub;
    std::unique_ptr<bool[]> nondisposable;
    bgspprc::ProblemView pv;

    explicit ViewData(const Instance& g) {
        const int n_res = g.n_resources();
        nondisposable = std::make_unique<bool[]>(static_cast<std::size_t>(n_res));
        cons.resize(static_cast<std::size_t>(n_res));
        lb.resize(static_cast<std::size_t>(n_res));
        ub.resize(static_cast<std::size_t>(n_res));
        point_at(g);
        set_nondisposable(g);
        pv.n_vertices = g.n_vertices;
        pv.source = g.source;
        pv.sink = g.sink;
        pv.n_arcs = g.n_arcs();
        pv.arc_from = g.from.data();
        pv.arc_to = g.to.data();
        pv.n_resources = n_res;
        pv.arc_resource = cons.data();
        pv.vertex_lb = lb.data();
        pv.vertex_ub = ub.data();
        pv.n_main_resources = g.n_main;
        pv.resource_nondisposable = nondisposable.get();
    }

    /// Points the view at g's numbers. The tables stay where they are, since
    /// SideResources keeps them.
    void point_at(const Instance& g) {
        for (std::size_t r = 0; r < cons.size(); ++r) {
            cons[r] = g.cons[r].data();
            lb[r] = g.lb[r].data();
            ub[r] = g.ub[r].data();
        }
        pv.arc_base_cost = g.cost.data();
    }

    void set_nondisposable(const Instance& g) const {
        for (std::size_t r = 0; r < cons.size(); ++r) {
            nondisposable[r] = g.nondisposable[r] != 0;
        }
    }
};

using bgspprc::CumulativeCostResource;
using bgspprc::EmptyPack;
using bgspprc::NgPathResource;
using bgspprc::NgSetResource;
using bgspprc::PickupDeliveryResource;
using bgspprc::R1CResource;
using bgspprc::ResourcePack;
using bgspprc::SideResources;

using FullPack = ResourcePack<NgPathResource, SideResources, CumulativeCostResource,
                              PickupDeliveryResource, R1CResource>;
using PlainPack = ResourcePack<SideResources, CumulativeCostResource, PickupDeliveryResource>;
using NgSetPack = ResourcePack<NgSetResource<1>, SideResources, R1CResource>;
using SymPack = ResourcePack<NgPathResource, R1CResource>;

/// Resource data a pack borrows, alive as long as the solver.
struct PackData {
    std::vector<double> zero_arcs, zero_vertices;
    std::vector<std::vector<int>> ng;
};

template <typename Pack>
Pack make_pack(const Instance& g, const bgspprc::ProblemView& pv, const Active& act,
               std::span<const Phase> phases, PackData& data) {
    const int n = g.n_vertices;
    const int m = g.n_arcs();
    data.zero_arcs.assign(static_cast<std::size_t>(m), 0.0);
    data.zero_vertices.assign(static_cast<std::size_t>(n), 0.0);
    data.ng = act.ng ? g.ng : std::vector<std::vector<int>>(static_cast<std::size_t>(n));
    const auto side = [&] { return SideResources(pv, g.n_main, act.side ? g.n_side : 0); };
    const auto cc = [&] {
        if (!act.cc) {
            return CumulativeCostResource(data.zero_arcs.data(), data.zero_arcs.data(), 0.0, 0.0,
                                          m);
        }
        // The pack keeps its limits through every kChange step.
        double w_max = 0.0;
        double t_max = 0.0;
        for (const Phase& ph : phases) {
            w_max = std::max(w_max, ph.oracle.w_max);
            t_max = std::max(t_max, ph.oracle.t_max);
        }
        return CumulativeCostResource(g.cc_time.data(), g.cc_weight.data(), w_max * g.cc_scale,
                                      t_max * g.cc_scale, m);
    };
    const auto pd = [&] {
        if (!act.pd) {
            return PickupDeliveryResource(data.zero_vertices.data(), data.zero_vertices.data(), 1.0,
                                          n);
        }
        return PickupDeliveryResource(g.pickup.data(), g.delivery.data(), g.pd_q, n);
    };
    if constexpr (std::is_same_v<Pack, FullPack>) {
        return Pack(NgPathResource(n, m, g.from.data(), g.to.data(), data.ng), side(), cc(), pd(),
                    R1CResource{});
    } else if constexpr (std::is_same_v<Pack, PlainPack>) {
        return Pack(side(), cc(), pd());
    } else if constexpr (std::is_same_v<Pack, NgSetPack>) {
        return Pack(NgSetResource<1>(n, m, g.from.data(), g.to.data(), data.ng), side(),
                    R1CResource{});
    } else if constexpr (std::is_same_v<Pack, SymPack>) {
        return Pack(NgPathResource(n, m, g.from.data(), g.to.data(), data.ng), R1CResource{});
    } else {
        return Pack{};
    }
}

template <typename Pack>
constexpr bool kHasR1C = std::is_same_v<Pack, FullPack> || std::is_same_v<Pack, NgSetPack> ||
                         std::is_same_v<Pack, SymPack>;

/// Hands the cuts, at duals `duals`, to the pack's R1C resource.
template <typename Pack, typename Solver>
void set_cuts(Solver& solver, const Instance& g, const bgspprc::ProblemView& pv,
              std::span<const double> duals) {
    if constexpr (kHasR1C<Pack>) {
        auto& r1c = solver.template resource<R1CResource>();
        if (g.cut_kind == kVertexMemory) {
            std::vector<bgspprc::R1VertexCut> cuts;
            for (std::size_t c = 0; c < g.cuts.size(); ++c) {
                const Cut& cut = g.cuts[c];
                cuts.push_back({.coefficients = cut.coef,
                                .denominator = cut.d,
                                .memory = cut.memory,
                                .dual = duals[c]});
            }
            r1c.set_cuts(std::span<const bgspprc::R1VertexCut>(cuts), pv);
            return;
        }
        std::vector<bgspprc::R1Cut> cuts;
        for (std::size_t c = 0; c < g.cuts.size(); ++c) {
            const Cut& cut = g.cuts[c];
            bgspprc::R1Cut r;
            for (const auto& [v, k] : cut.coef) {
                r.base_set.push_back(v);
                r.multipliers.push_back(static_cast<double>(k) / cut.d);
            }
            for (const int a : cut.memory) {
                r.memory_arcs.emplace_back(a, 0);
            }
            r.dual_value = duals[c];
            cuts.push_back(std::move(r));
        }
        if (g.cut_kind == kArcGlobal) {
            r1c.set_cuts(std::span<const bgspprc::R1Cut>(cuts), g.n_vertices, g.n_arcs());
        } else {
            r1c.set_cuts(std::span<const bgspprc::R1Cut>(cuts), pv);
        }
    }
}

bgspprc::Solver<EmptyPack>::Options solver_options(const Scenario& sc) {
    bgspprc::Solver<EmptyPack>::Options o;
    o.bucket_steps = {sc.opt(kStep0), sc.inst.n_main == 2 ? sc.opt(kStep1) : 0.0};
    o.xi = sc.opt(kXi);
    o.bidirectional = sc.on(kBidir) || sc.on(kSym);
    o.symmetric = sc.on(kSym);
    o.no_jump_arcs = sc.on(kNoJumpArcs);
    o.parallel_bidir = sc.on(kParallelBidir);
    o.max_paths = static_cast<int>(sc.opt(kMaxPaths));
    o.max_built_paths = static_cast<int>(sc.opt(kMaxBuiltPaths));
    o.prune_to_built_paths = sc.on(kPruneToBuiltPaths);
    o.max_join_candidates = static_cast<std::size_t>(sc.opt(kMaxJoinCandidates));
    o.max_enum_labels = static_cast<int>(sc.opt(kMaxEnumLabels));
    o.max_enum_paths = static_cast<int>(sc.opt(kMaxEnumPaths));
    o.max_scc_labels = static_cast<int>(sc.opt(kMaxSccLabels));
    o.max_label_bytes = static_cast<std::size_t>(sc.opt(kMaxLabelBytes));
    o.shared_join_bound = sc.on(kSharedJoinBound);
    o.side_join_bound = sc.choice(kSideJoinBound);
    o.arrival_prune = sc.on(kArrivalPrune);
    o.arrival_join_bound = sc.on(kArrivalJoinBound);
    o.join_skip_extended = sc.on(kJoinSkipExtended);
    o.mid_frac = sc.opt(kMidFrac);
    o.acyclic_steps = sc.on(kAcyclicSteps);
    if (o.acyclic_steps) {
        o.bucket_steps[0] = 0.0;
    }
    if (const double e = sc.opt(kEagerDominance); e >= 0) {
        o.eager_dominance = e > 0;
    }
    o.balance_midpoint = sc.on(kBalanceMidpoint);
    o.join_dominance = sc.on(kJoinDominance);
    o.cross_join = sc.choice(kCrossJoin);
    o.completion_prune = sc.on(kCompletionPrune);
    o.early_completion_prune = sc.on(kEarlyCompletionPrune);
    o.completion_from_backward = sc.on(kCompletionFromBackward);
    o.scan_index_from = static_cast<std::size_t>(sc.opt(kScanIndexFrom));
    o.drop_below_midpoint = sc.choice(kDropBelowMidpoint);
    o.ng_reachability = sc.on(kNgReachability);
    o.release_dominated = sc.on(kReleaseDominated);
    o.release_parents = sc.on(kReleaseParents);
    o.shrink_label_columns = sc.on(kShrinkLabelColumns);
    o.grow_label_blocks = sc.on(kGrowLabelBlocks);
    o.concurrent_setup = sc.on(kConcurrentSetup);
    o.arc_costs_at_build = sc.on(kArcCostsAtBuild);
    o.scc_c_best = sc.on(kSccCBest);
    o.skip_batch_sorts = sc.on(kSkipBatchSorts);
    return o;
}

/// Whether the solver may refuse the scenario's options with
/// std::invalid_argument: acyclic_steps where an arc off the source and sink
/// consumes no main resource 0 (BucketGraph::acyclic_step()), and cross_join
/// in mono mode, with join_dominance or, out of symmetric mode, with balance_midpoint, which
/// the generator never draws but shrinking reaches.
bool refusal_expected(const Scenario& sc) {
    const Instance& g = sc.inst;
    const bool mono = !sc.on(kSym) && !sc.on(kBidir);
    if (sc.opt(kCrossJoin) > 0 &&
        (mono || sc.on(kJoinDominance) || (sc.on(kBalanceMidpoint) && !sc.on(kSym)))) {
        return true;
    }
    if (!sc.on(kAcyclicSteps)) {
        return false;
    }
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        const bool off = g.from[ua] != g.source && g.from[ua] != g.sink && g.to[ua] != g.source &&
                         g.to[ua] != g.sink;
        if (off && !(g.cons[0][ua] > 0.0)) {
            return true;
        }
    }
    return false;
}

/// The duals a kDuals step draws: a multiple of 1/2 per vertex, none at the
/// terminals. Arc (u, v) is priced at its cost less v's dual, or in
/// symmetric mode half of u's and v's, so a pair keeps one cost.
std::vector<double> reduced_costs(const Instance& g, bool sym, uint64_t seed) {
    Rng rng(seed);
    std::vector<double> dual(static_cast<std::size_t>(g.n_vertices), 0.0);
    const int top = rng.uniform(5, 30);
    for (int v = 0; v < g.n_vertices; ++v) {
        if (v != g.source && v != g.sink) {
            dual[static_cast<std::size_t>(v)] = 0.5 * rng.uniform(0, top);
        }
    }
    std::vector<double> red = g.cost;
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        const double du = dual[static_cast<std::size_t>(g.from[ua])];
        const double dv = dual[static_cast<std::size_t>(g.to[ua])];
        red[ua] -= sym ? (du + dv) / 2 : dv;
    }
    return red;
}

std::vector<double> cut_duals(const Instance& g, uint64_t seed) {
    Rng rng(seed);
    std::vector<double> d;
    d.reserve(g.cuts.size());
    for (std::size_t c = 0; c < g.cuts.size(); ++c) {
        d.push_back(rng.coin(0.1) ? 1.0 : -rng.uniform(0, 6));
    }
    return d;
}

std::string arcs_text(std::span<const int> arcs) {
    std::string s = "[";
    for (std::size_t i = 0; i < arcs.size(); ++i) {
        s += std::format("{}{}", i == 0 ? "" : " ", arcs[i]);
    }
    return s + "]";
}

template <typename Pack, typename Exec>
class Runner {
public:
    using SolverT = bgspprc::Solver<Pack, Exec>;
    using Path = SolverT::Path;

    Runner(const Scenario& sc, std::span<const Phase> phases, Exec exec)
        : sc_(sc),
          phases_(phases),
          g_(sc.inst),
          oracle_(&phases.front().oracle),
          view_(g_),
          exec_(std::move(exec)) {}

    std::optional<Failure> run() {
        const Active act = active_for(sc_);
        const bool sym = sc_.on(kSym);
        auto opts = solver_options(sc_);
        typename SolverT::Options o;
        copy_options(opts, o);
        std::optional<SolverT> solver;
        try {
            solver.emplace(view_.pv, make_pack<Pack>(g_, view_.pv, act, phases_, pack_data_), o,
                           exec_);
        } catch (const std::invalid_argument& e) {
            if (refusal_expected(sc_)) {
                ++stats().refused;
                return std::nullopt;
            }
            return Failure{.kind = "throw",
                           .message = std::format("constructor threw: {}", e.what())};
        } catch (const std::exception& e) {
            return Failure{.kind = "throw",
                           .message = std::format("constructor threw: {}", e.what())};
        }
        theta_ = o.theta;
        if (refusal_expected(sc_)) {
            return Failure{.kind = "refusal",
                           .message = "the constructor took options it should refuse"};
        }
        if (const bool both = expect_bidirectional(sym); solver->bidirectional() != both) {
            return Failure{
                .kind = "mode",
                .message = std::format("bidirectional() is {}, expected {}", !both, both)};
        }
        duals_.assign(g_.cuts.size(), 0.0);
        for (std::size_t c = 0; c < g_.cuts.size(); ++c) {
            duals_[c] = g_.cuts[c].dual;
        }
        if (!act.cuts) {
            std::ranges::fill(duals_, 0.0);
        }
        protected_.assign(oracle_->walks.size(), 1);
        costs_.push_back(g_.cost);
        try {
            if (act.cuts) {
                set_cuts<Pack>(*solver, g_, view_.pv, duals_);
            }
            solver->update_arc_costs(costs_.back());
            if (sc_.on(kExplicitBuild)) {
                solver->build();
            }
            for (std::size_t i = 0; i < sc_.steps.size(); ++i) {
                step_ = static_cast<int>(i);
                if (auto f = apply(*solver, sc_.steps[i], act, sym)) {
                    f->message = std::format(
                        "step {} ({}): {}", i,
                        kStepNames[static_cast<std::size_t>(sc_.steps[i].kind)], f->message);
                    return f;
                }
            }
        } catch (const std::exception& e) {
            return Failure{.kind = "throw",
                           .message = std::format("step {} threw: {}", step_, e.what())};
        }
        return std::nullopt;
    }

private:
    static void copy_options(const bgspprc::Solver<EmptyPack>::Options& from,
                             SolverT::Options& to) {
        to.bucket_steps = from.bucket_steps;
        to.xi = from.xi;
        to.bidirectional = from.bidirectional;
        to.symmetric = from.symmetric;
        to.no_jump_arcs = from.no_jump_arcs;
        to.parallel_bidir = from.parallel_bidir;
        to.max_paths = from.max_paths;
        to.max_built_paths = from.max_built_paths;
        to.prune_to_built_paths = from.prune_to_built_paths;
        to.max_join_candidates = from.max_join_candidates;
        to.theta = from.theta;
        to.max_enum_labels = from.max_enum_labels;
        to.max_enum_paths = from.max_enum_paths;
        to.max_scc_labels = from.max_scc_labels;
        to.max_label_bytes = from.max_label_bytes;
        to.shared_join_bound = from.shared_join_bound;
        to.side_join_bound = from.side_join_bound;
        to.arrival_prune = from.arrival_prune;
        to.arrival_join_bound = from.arrival_join_bound;
        to.join_skip_extended = from.join_skip_extended;
        to.mid_frac = from.mid_frac;
        to.acyclic_steps = from.acyclic_steps;
        to.eager_dominance = from.eager_dominance;
        to.balance_midpoint = from.balance_midpoint;
        to.join_dominance = from.join_dominance;
        to.cross_join = from.cross_join;
        to.completion_prune = from.completion_prune;
        to.early_completion_prune = from.early_completion_prune;
        to.completion_from_backward = from.completion_from_backward;
        to.scan_index_from = from.scan_index_from;
        to.drop_below_midpoint = from.drop_below_midpoint;
        to.ng_reachability = from.ng_reachability;
        to.release_dominated = from.release_dominated;
        to.shrink_label_columns = from.shrink_label_columns;
        to.release_parents = from.release_parents;
        to.grow_label_blocks = from.grow_label_blocks;
        to.concurrent_setup = from.concurrent_setup;
        to.arc_costs_at_build = from.arc_costs_at_build;
        to.scc_c_best = from.scc_c_best;
        to.skip_batch_sorts = from.skip_batch_sorts;
    }

    /// Asked for, and no arc a label can take consumes a negative amount of
    /// resource 0 (#271).
    [[nodiscard]] bool expect_bidirectional(bool sym) const {
        for (int a = 0; a < g_.n_arcs(); ++a) {
            const auto ua = static_cast<std::size_t>(a);
            const bool labelled = sym || (g_.from[ua] != g_.sink && g_.to[ua] != g_.source);
            if (labelled && g_.cons[0][ua] < 0.0) {
                return false;
            }
        }
        return sym || sc_.on(kBidir);
    }

    [[nodiscard]] double cost(int w) const {
        return walk_cost(oracle_->walks[static_cast<std::size_t>(w)], costs_.back(), duals_);
    }

    /// The oracle's best cost under the current costs, 0 without a walk.
    [[nodiscard]] double best() const {
        double b = bgspprc::INF;
        for (int w = 0; w < static_cast<int>(oracle_->walks.size()); ++w) {
            b = std::min(b, cost(w));
        }
        return std::isfinite(b) ? b : 0.0;
    }

    [[nodiscard]] double value(const Step& s) const {
        return s.anchor == 1 ? best() + s.rel : s.rel;
    }

    /// Elimination or fixing at `gap` keeps every path below it, if the
    /// last solve was exact or an enumeration cut only to max_paths (or
    /// max_enum_paths), which made every label (else it does nothing).
    void protect_below(double gap, bool was_complete) {
        ++stats().eliminations;
        if (!was_complete && !cut_to_max_paths_) {
            return;
        }
        for (int w = 0; w < static_cast<int>(oracle_->walks.size()); ++w) {
            if (!(cost(w) < gap - kTol)) {
                protected_[static_cast<std::size_t>(w)] = 0;
            }
        }
    }

    /// A rebuild brings eliminated arcs and fixed buckets back, and drops the
    /// bounds.
    void rebuilt() {
        protected_.assign(oracle_->walks.size(), 1);
        cut_to_max_paths_ = false;
    }

    /// Gives the view the next phase's numbers and builds (#277), without
    /// update_arc_costs(): the reduced costs stay.
    std::optional<Failure> change(SolverT& solver, bool other_arrays, bool sym) {
        const Phase& ph = phases_[++phase_];
        oracle_ = &ph.oracle;
        if (other_arrays) {
            Instance& old = retired_.emplace_back();
            old.cost = std::exchange(g_.cost, ph.inst.cost);
            old.cons = std::exchange(g_.cons, ph.inst.cons);
            old.lb = std::exchange(g_.lb, ph.inst.lb);
            old.ub = std::exchange(g_.ub, ph.inst.ub);
            view_.point_at(g_);
            constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
            std::ranges::fill(old.cost, kNan);
            for (auto* arrays : {&old.cons, &old.lb, &old.ub}) {
                for (auto& xs : *arrays) {
                    std::ranges::fill(xs, kNan);
                }
            }
        } else {
            std::ranges::copy(ph.inst.cost, g_.cost.begin());
            for (std::size_t r = 0; r < g_.cons.size(); ++r) {
                std::ranges::copy(ph.inst.cons[r], g_.cons[r].begin());
                std::ranges::copy(ph.inst.lb[r], g_.lb[r].begin());
                std::ranges::copy(ph.inst.ub[r], g_.ub[r].begin());
            }
        }
        g_.nondisposable = ph.inst.nondisposable;
        view_.set_nondisposable(g_);
        solver.build();
        ++stats().changes;
        rebuilt();
        if (const bool both = expect_bidirectional(sym); solver.bidirectional() != both) {
            return Failure{
                .kind = "mode",
                .message = std::format("bidirectional() is {}, expected {}", !both, both)};
        }
        if (solver.exact_complete()) {
            return Failure{.kind = "status",
                           .message = "exact_complete after a build over other numbers"};
        }
        return std::nullopt;
    }

    std::optional<Failure> apply(SolverT& solver, const Step& s, const Active& act, bool sym) {
        switch (s.kind) {
            case kSolve: {
                if (s.stage >= 0) {
                    solver.set_stage(static_cast<Stage>(s.stage));
                }
                const Stage stage = solver.current_stage();
                // The cutoff the harness set, not the solver's own word for
                // it: a solver that lost a set_theta would agree with itself.
                if (solver.theta() != theta_) {
                    return Failure{
                        .kind = "theta",
                        .message = std::format("solver theta {}, set {}", solver.theta(), theta_)};
                }
                auto paths = solver.solve();
                return check(solver, paths, stage, theta_, sym);
            }
            case kDuals:
                costs_.push_back(reduced_costs(g_, sym, s.seed));
                solver.update_arc_costs(costs_.back());
                cut_to_max_paths_ = false;
                return std::nullopt;
            case kCutDuals:
                if (act.cuts) {
                    duals_ = cut_duals(g_, s.seed);
                    set_cuts<Pack>(solver, g_, view_.pv, duals_);
                    solver.update_arc_costs(costs_.back());
                    cut_to_max_paths_ = false;
                }
                return std::nullopt;
            case kTheta:
                theta_ = value(s);
                solver.set_theta(theta_);
                return std::nullopt;
            case kElim: {
                const bool complete = solver.exact_complete();
                const double gap = value(s);
                solver.eliminate_arcs(gap);
                protect_below(gap, complete);
                return std::nullopt;
            }
            case kElimLabel: {
                const bool complete = solver.exact_complete();
                const double gap = value(s);
                solver.eliminate_arcs_label_based(gap);
                protect_below(gap, complete);
                return std::nullopt;
            }
            case kFix: {
                const bool complete = solver.exact_complete();
                const double gap = value(s);
                solver.fix_buckets(gap);
                protect_below(gap, complete);
                return std::nullopt;
            }
            case kReset:
                solver.reset_elimination();
                std::ranges::fill(protected_, 1);
                // It drops the bounds: elimination does nothing until a solve.
                cut_to_max_paths_ = false;
                return std::nullopt;
            case kEnumerate: {
                const double gap = value(s);
                auto paths = solver.enumerate(gap);
                return check(solver, paths, Stage::Enumerate, gap, sym);
            }
            case kSaveWarm:
                solver.save_warm_labels(s.rel);
                return std::nullopt;
            case kBuild:
                solver.build();
                rebuilt();
                return std::nullopt;
            case kAdapt:
                if (solver.adapt_bucket_steps(s.rel)) {
                    rebuilt();
                }
                return std::nullopt;
            case kChange:
                return change(solver, s.anchor == 1, sym);
            default:
                return std::nullopt;
        }
    }

    /// Checks (b)-(e) of #262 on every path, and (a)/(d) on a complete solve.
    std::optional<Failure> check(const SolverT& solver, const std::vector<Path>& paths, Stage stage,
                                 double theta, bool sym) {
        ++stats().solves;
        stats().paths += static_cast<int64_t>(paths.size());
        const bool complete = solver.exact_complete();
        const bool capped = solver.label_cap_hit();
        const auto max_paths = static_cast<int64_t>(sc_.opt(kMaxPaths));
        const auto enum_paths = static_cast<int64_t>(sc_.opt(kMaxEnumPaths));
        // Under max_enum_paths the result does not say what cut it.
        cut_to_max_paths_ =
            stage == Stage::Enumerate && !complete && !capped &&
            (enum_paths > 0 || (max_paths > 0 && std::cmp_equal(paths.size(), max_paths)));
        if (stage == Stage::Enumerate && enum_paths > 0 &&
            (complete ? std::cmp_greater(paths.size(), enum_paths) : !paths.empty())) {
            return Failure{.kind = "max_enum_paths",
                           .message = std::format("{} paths, complete {}, max_enum_paths {}",
                                                  paths.size(), complete, enum_paths)};
        }
        // (e) What the solve says of itself.
        if (solver.memory_cap_hit() && !capped) {
            return Failure{.kind = "status", .message = "memory_cap_hit without label_cap_hit"};
        }
        if ((stage == Stage::Heuristic1 || stage == Stage::Heuristic2) && complete) {
            return Failure{.kind = "status", .message = "a heuristic solve is exact_complete"};
        }
        if (stage == Stage::Exact && complete == capped) {
            return Failure{.kind = "status",
                           .message = std::format("Exact: exact_complete {} with label_cap_hit {}",
                                                  complete, capped)};
        }
        if (stage == Stage::Enumerate && complete != (!capped && solver.enumeration_complete())) {
            return Failure{.kind = "status",
                           .message = std::format("Enumerate: exact_complete {}, label_cap_hit {}, "
                                                  "enumeration_complete {}",
                                                  complete, capped, solver.enumeration_complete())};
        }
        // max_built_paths caps every solve but an enumeration, whose
        // completeness (d) checks (#324).
        if (const auto built = static_cast<int64_t>(sc_.opt(kMaxBuiltPaths));
            built > 0 && stage != Stage::Enumerate && std::cmp_greater(paths.size(), built)) {
            return Failure{
                .kind = "max_built_paths",
                .message = std::format("{} paths, max_built_paths {}", paths.size(), built)};
        }
        // Only a pricing solve past max_join_candidates leaves paths out, and
        // not when it has as many as a limit asks for (#383).
        if (solver.paths_cut()) {
            const auto built = static_cast<int64_t>(sc_.opt(kMaxBuiltPaths));
            const auto reached = [&](int64_t most) {
                return most > 0 && std::cmp_greater_equal(paths.size(), most);
            };
            if (stage == Stage::Enumerate || sc_.opt(kMaxJoinCandidates) == 0 || paths.empty() ||
                reached(max_paths) || reached(built)) {
                return Failure{.kind = "status",
                               .message = std::format("paths_cut with {} paths, max_paths {}, "
                                                      "max_built_paths {}",
                                                      paths.size(), max_paths, built)};
            }
        }
        // (b), (c) Every path.
        // A symmetric tour and its reverse are one path (#268): keyed as
        // one, and returned in the orientation whose vertex sequence is the
        // lexicographically smaller.
        std::set<std::vector<int>> seen_tours;
        double min_cost = bgspprc::INF;
        for (const auto& p : paths) {
            const std::string at = arcs_text(p.arcs);
            if (!seen_tours.insert(sym ? canonical(p.arcs) : p.arcs).second) {
                return Failure{.kind = "duplicate",
                               .message = std::format("path {} returned twice", at)};
            }
            if (auto f = check_vertices(p)) {
                return f;
            }
            if (sym &&
                std::ranges::lexicographical_compare(std::views::reverse(p.vertices), p.vertices)) {
                return Failure{
                    .kind = "orientation",
                    .message = std::format("path {} is not in canonical orientation", at)};
            }
            const auto it = oracle_->index.find(p.arcs);
            if (it == oracle_->index.end()) {
                return Failure{
                    .kind = "infeasible",
                    .message = std::format("path {} (cost {}) is no walk the resources allow", at,
                                           p.reduced_cost)};
            }
            const double c = cost(it->second);
            const double base = oracle_->walks[static_cast<std::size_t>(it->second)].base;
            if (std::abs(p.reduced_cost - c) > kTol || std::abs(p.original_cost - base) > kTol) {
                return Failure{
                    .kind = "cost",
                    .message = std::format("path {}: reduced {} original {}, oracle {} {}", at,
                                           p.reduced_cost, p.original_cost, c, base)};
            }
            const auto wc = solver.cost_of(p.arcs);
            if (!wc || std::abs(wc->reduced_cost - c) > kTol ||
                std::abs(wc->original_cost - base) > kTol) {
                return Failure{
                    .kind = "cost_of",
                    .message = std::format("path {}: cost_of {} {}, oracle {} {}", at,
                                           wc ? wc->reduced_cost : bgspprc::INF,
                                           wc ? wc->original_cost : bgspprc::INF, c, base)};
            }
            if (!(p.reduced_cost < theta + kTol)) {
                return Failure{.kind = "theta",
                               .message = std::format("path {} costs {}, theta {}", at,
                                                      p.reduced_cost, theta)};
            }
            min_cost = std::min(min_cost, p.reduced_cost);
        }
        if (!complete) {
            return std::nullopt;
        }
        // (a) The best path elimination and fixing kept.
        double best_kept = bgspprc::INF;
        int best_walk = -1;
        for (int w = 0; w < static_cast<int>(oracle_->walks.size()); ++w) {
            if (protected_[static_cast<std::size_t>(w)] != 0 && cost(w) < best_kept) {
                best_kept = cost(w);
                best_walk = w;
            }
        }
        if (stage == Stage::Exact && best_kept < theta - kTol) {
            ++stats().complete_solves;  // one with a best to find
            if (!(min_cost <= best_kept + kTol)) {
                return Failure{
                    .kind = "missed_best",
                    .message = std::format(
                        "exact solve returned best {} ({} paths), oracle has {} at {}", min_cost,
                        paths.size(), best_kept,
                        arcs_text(oracle_->walks[static_cast<std::size_t>(best_walk)].arcs))};
            }
        }
        // (d) Every path below theta that elimination and fixing kept.
        if (stage == Stage::Enumerate) {
            bool required = false;  // counted only with a walk to return
            for (int w = 0; w < static_cast<int>(oracle_->walks.size()); ++w) {
                const auto& arcs = oracle_->walks[static_cast<std::size_t>(w)].arcs;
                if (protected_[static_cast<std::size_t>(w)] == 0 || !(cost(w) < theta - kTol)) {
                    continue;
                }
                required = true;
                if (!seen_tours.contains(sym ? canonical(arcs) : arcs)) {
                    return Failure{
                        .kind = "missed_enum",
                        .message = std::format("enumeration (theta {}, {} paths) misses {} at {}",
                                               theta, paths.size(), arcs_text(arcs), cost(w))};
                }
            }
            if (required) {
                ++stats().complete_enumerations;
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] std::optional<Failure> check_vertices(const Path& p) const {
        bool ok = p.vertices.size() == p.arcs.size() + 1 && !p.vertices.empty() &&
                  p.vertices.front() == g_.source;
        for (std::size_t i = 0; ok && i < p.arcs.size(); ++i) {
            const int a = p.arcs[i];
            ok = a >= 0 && a < g_.n_arcs() &&
                 g_.from[static_cast<std::size_t>(a)] == p.vertices[i] &&
                 g_.to[static_cast<std::size_t>(a)] == p.vertices[i + 1];
        }
        if (!ok) {
            return Failure{.kind = "vertices",
                           .message = std::format("path {}: vertices do not follow its arcs",
                                                  arcs_text(p.arcs))};
        }
        return std::nullopt;
    }

    /// A tour and its reverse, as one key.
    [[nodiscard]] std::vector<int> canonical(const std::vector<int>& arcs) const {
        std::vector<int> back;
        for (const int a : std::views::reverse(arcs)) {
            back.push_back(g_.rev[static_cast<std::size_t>(a)]);
        }
        return std::min(arcs, back);
    }

    const Scenario& sc_;
    std::span<const Phase> phases_;
    std::size_t phase_ = 0;         // kChange steps taken
    Instance g_;                    // the numbers in force, which view_ borrows
    const Oracle* oracle_;          // g_'s walks
    std::deque<Instance> retired_;  // arrays the view has left, all NaN
    ViewData view_;
    PackData pack_data_;
    Exec exec_;
    std::deque<std::vector<double>> costs_;  // every cost array handed over, kept alive
    std::vector<double> duals_;
    std::vector<char> protected_;  // walks elimination and fixing must keep
    // The last solve was an enumeration whose result max_paths cut: elimination
    // and fixing may still run on its labels, though exact_complete() is false.
    bool cut_to_max_paths_ = false;
    int step_ = 0;
    double theta_ = 0.0;  // the cutoff the options and kTheta steps set
};

bgspprc::ThreadPool& thread_pool() {
    static bgspprc::ThreadPool pool(3);
    return pool;
}

template <typename Pack>
std::optional<Failure> run_pack(const Scenario& sc, std::span<const Phase> phases) {
    switch (static_cast<int>(sc.opt(kExec))) {
        case kStdThread:
            return Runner<Pack, bgspprc::StdThreadExecutor>(sc, phases, {}).run();
        case kPool:
            if constexpr (std::is_same_v<Pack, FullPack> || std::is_same_v<Pack, SymPack>) {
                return Runner<Pack, bgspprc::ThreadPoolExecutor>(
                           sc, phases, bgspprc::ThreadPoolExecutor(thread_pool()))
                    .run();
            } else {
                return Runner<Pack, bgspprc::StdThreadExecutor>(sc, phases, {}).run();
            }
        default:
            return Runner<Pack, bgspprc::SequentialExecutor>(sc, phases, {}).run();
    }
}

/// Runs a scenario; nullopt when it passes (or is refused, or too big for
/// the oracle).
std::optional<Failure> run_here(const Scenario& sc) {
    ++stats().scenarios;
    std::vector<Phase> phases;
    const auto add_phase = [&](Instance inst) {
        Oracle oracle = OracleBuilder(inst, active_for(sc), sc.on(kSym)).build();
        phases.push_back({.inst = std::move(inst), .oracle = std::move(oracle)});
        return !phases.back().oracle.overflow;
    };
    bool fits = add_phase(sc.inst);
    for (const Step& s : sc.steps) {
        if (fits && s.kind == kChange) {
            fits = add_phase(changed_instance(sc, s.seed));
        }
    }
    if (!fits) {
        ++stats().overflow;
        return std::nullopt;
    }
    switch (static_cast<int>(sc.opt(kPack))) {
        case kFullPack:
            return run_pack<FullPack>(sc, phases);
        case kPlainPack:
            return run_pack<PlainPack>(sc, phases);
        case kNgSetPack:
            return run_pack<NgSetPack>(sc, phases);
        case kSymPack:
            return run_pack<SymPack>(sc, phases);
        default:
            return run_pack<EmptyPack>(sc, phases);
    }
}

/// --isolate: each scenario runs in a forked child, so an assertion or a
/// crash is a failure (kind "abort") the shrinker can reduce rather than the
/// end of the sweep. The child sends its counts up the pipe ahead of any
/// failure text; a child that died sends none, and counts as one scenario.
bool& isolate() {
    static bool on = false;
    return on;
}

std::optional<Failure> run_isolated(const Scenario& sc) {
    std::array<int, 2> fds{};
    if (pipe(fds.data()) != 0) {
        throw std::runtime_error("pipe failed");
    }
    std::fflush(nullptr);
    const pid_t pid = fork();
    if (pid < 0) {
        throw std::runtime_error("fork failed");
    }
    if (pid == 0) {
        close(fds[0]);
        stats() = Stats{};
        const auto f = run_here(sc);
        std::string out(sizeof(Stats), '\0');
        std::memcpy(out.data(), &stats(), sizeof(Stats));
        if (f) {
            out += f->kind + '\n' + f->message;
        }
        std::size_t done = 0;
        while (done < out.size()) {
            const ssize_t n = write(fds[1], out.data() + done, out.size() - done);
            if (n <= 0) {
                break;
            }
            done += static_cast<std::size_t>(n);
        }
        _exit(0);
    }
    close(fds[1]);
    std::string got;
    std::array<char, 4096> buf{};
    for (ssize_t n; (n = read(fds[0], buf.data(), buf.size())) > 0;) {
        got.append(buf.data(), static_cast<std::size_t>(n));
    }
    close(fds[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    if (got.size() < sizeof(Stats)) {
        ++stats().scenarios;
    } else {
        Stats child{};
        std::memcpy(&child, got.data(), sizeof(Stats));
        got.erase(0, sizeof(Stats));
        stats() += child;
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        return Failure{.kind = "abort",
                       .message = WIFSIGNALED(status)
                                      ? std::format("killed by signal {}", WTERMSIG(status))
                                      : std::format("exit status {}", WEXITSTATUS(status))};
    }
    if (got.empty()) {
        return std::nullopt;
    }
    const auto nl = got.find('\n');
    return Failure{.kind = got.substr(0, nl), .message = got.substr(nl + 1)};
}

std::optional<Failure> run(const Scenario& sc) {
    return isolate() ? run_isolated(sc) : run_here(sc);
}

// ── Text form ─────────────────────────────────────────────────────────────

template <typename T>
void put_list(std::string& out, std::string_view key, const std::vector<T>& xs) {
    out += key;
    for (const auto& x : xs) {
        out += std::format(" {}", x);
    }
    out += '\n';
}

std::string to_text(const Scenario& sc) {
    const Instance& g = sc.inst;
    std::string out = std::format("bgspprc-fuzz 1\nseed {}\n", sc.seed);
    for (int i = 0; i < kNumOpts; ++i) {
        out += std::format("opt {} {}\n", opt_specs()[static_cast<std::size_t>(i)].name,
                           sc.opt(static_cast<Opt>(i)));
    }
    out +=
        std::format("graph {} {} {} {} {}\n", g.n_vertices, g.source, g.sink, g.n_main, g.n_side);
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        out += std::format("arc {} {} {} {}\n", g.from[ua], g.to[ua], g.rev[ua], g.cost[ua]);
    }
    for (int r = 0; r < g.n_resources(); ++r) {
        const auto ur = static_cast<std::size_t>(r);
        out += std::format("nondisposable {}\n", g.nondisposable[ur]);
        put_list(out, "cons", g.cons[ur]);
        put_list(out, "lb", g.lb[ur]);
        put_list(out, "ub", g.ub[ur]);
    }
    for (const auto& nv : g.ng) {
        put_list(out, "ng", nv);
    }
    if (!g.cc_time.empty()) {
        out += std::format("cc_scale {}\n", g.cc_scale);
        put_list(out, "cc_time", g.cc_time);
        put_list(out, "cc_weight", g.cc_weight);
    }
    if (!g.pickup.empty()) {
        out += std::format("pd_q {}\n", g.pd_q);
        put_list(out, "pickup", g.pickup);
        put_list(out, "delivery", g.delivery);
    }
    out += std::format("cut_kind {}\n", g.cut_kind);
    for (const auto& cut : g.cuts) {
        out += std::format("cut {} {} {}", cut.d, cut.dual, cut.coef.size());
        for (const auto& [v, k] : cut.coef) {
            out += std::format(" {} {}", v, k);
        }
        out += std::format(" {}", cut.memory.size());
        for (const int x : cut.memory) {
            out += std::format(" {}", x);
        }
        out += '\n';
    }
    for (const auto& s : sc.steps) {
        out += std::format("step {} {} {} {} {}\n", kStepNames[static_cast<std::size_t>(s.kind)],
                           s.stage, s.seed, s.anchor, s.rel);
    }
    return out + "end\n";
}

template <typename T>
std::vector<T> read_list(std::istringstream& in) {
    std::vector<T> xs;
    T x{};
    while (in >> x) {
        xs.push_back(x);
    }
    return xs;
}

/// Parses to_text's form; throws std::runtime_error on anything else.
Scenario from_text(const std::string& text) {
    Scenario sc;
    Instance& g = sc.inst;
    std::istringstream lines(text);
    std::string line;
    bool ended = false;
    while (std::getline(lines, line)) {
        std::istringstream in(line);
        std::string key;
        if (!(in >> key) || key.starts_with('#')) {
            continue;
        }
        if (key == "bgspprc-fuzz") {
            continue;
        }
        if (key == "seed") {
            in >> sc.seed;
        } else if (key == "opt") {
            std::string name;
            double v = 0;
            in >> name >> v;
            const auto& specs = opt_specs();
            const auto* const it = std::ranges::find(specs, name, &OptSpec::name);
            if (it == specs.end()) {
                throw std::runtime_error("unknown option " + name);
            }
            const auto vi = std::ranges::find(it->values, v);
            if (vi == it->values.end()) {
                throw std::runtime_error(std::format("option {}: no value {}", name, v));
            }
            sc.opts[static_cast<std::size_t>(it - specs.begin())] =
                static_cast<int>(vi - it->values.begin());
        } else if (key == "graph") {
            in >> g.n_vertices >> g.source >> g.sink >> g.n_main >> g.n_side;
        } else if (key == "arc") {
            int u = 0;
            int v = 0;
            int r = 0;
            double c = 0;
            in >> u >> v >> r >> c;
            add_arc(g, u, v, r, c);
        } else if (key == "nondisposable") {
            int x = 0;
            in >> x;
            g.nondisposable.push_back(x);
        } else if (key == "cons") {
            g.cons.push_back(read_list<double>(in));
        } else if (key == "lb") {
            g.lb.push_back(read_list<double>(in));
        } else if (key == "ub") {
            g.ub.push_back(read_list<double>(in));
        } else if (key == "ng") {
            g.ng.push_back(read_list<int>(in));
        } else if (key == "cc_scale") {
            in >> g.cc_scale;
        } else if (key == "cc_time") {
            g.cc_time = read_list<double>(in);
        } else if (key == "cc_weight") {
            g.cc_weight = read_list<double>(in);
        } else if (key == "pd_q") {
            in >> g.pd_q;
        } else if (key == "pickup") {
            g.pickup = read_list<double>(in);
        } else if (key == "delivery") {
            g.delivery = read_list<double>(in);
        } else if (key == "cut_kind") {
            in >> g.cut_kind;
        } else if (key == "cut") {
            Cut cut;
            std::size_t n_coef = 0;
            in >> cut.d >> cut.dual >> n_coef;
            for (std::size_t i = 0; i < n_coef; ++i) {
                int v = 0;
                int k = 0;
                in >> v >> k;
                cut.coef.emplace_back(v, k);
            }
            std::size_t n_mem = 0;
            in >> n_mem;
            cut.memory.resize(n_mem);
            for (auto& x : cut.memory) {
                in >> x;
            }
            g.cuts.push_back(std::move(cut));
        } else if (key == "step") {
            Step s;
            std::string kind;
            in >> kind >> s.stage >> s.seed >> s.anchor >> s.rel;
            const auto* const it = std::ranges::find(kStepNames, kind);
            if (it == kStepNames.end()) {
                throw std::runtime_error("unknown step " + kind);
            }
            s.kind = static_cast<int>(it - kStepNames.begin());
            sc.steps.push_back(s);
        } else if (key == "end") {
            ended = true;
        } else {
            throw std::runtime_error("unknown line: " + line);
        }
        if (in.fail() && !in.eof()) {
            throw std::runtime_error("malformed line: " + line);
        }
    }
    if (!ended) {
        throw std::runtime_error("no end line");
    }
    return sc;
}

// ── Shrinker ──────────────────────────────────────────────────────────────

/// The instance without the arcs `drop` marks; arc ids in cuts and rev move.
Instance without_arcs(const Instance& g, const std::vector<char>& drop) {
    Instance h = g;
    std::vector<int> id(static_cast<std::size_t>(g.n_arcs()), -1);
    h.from.clear();
    h.to.clear();
    h.rev.clear();
    h.cost.clear();
    for (auto& c : h.cons) {
        c.clear();
    }
    h.cc_time.clear();
    h.cc_weight.clear();
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        if (drop[ua] != 0) {
            continue;
        }
        id[ua] = h.n_arcs();
        add_arc(h, g.from[ua], g.to[ua], g.rev[ua], g.cost[ua]);
        for (std::size_t r = 0; r < h.cons.size(); ++r) {
            h.cons[r].push_back(g.cons[r][ua]);
        }
        if (!g.cc_time.empty()) {
            h.cc_time.push_back(g.cc_time[ua]);
            h.cc_weight.push_back(g.cc_weight[ua]);
        }
    }
    for (auto& r : h.rev) {
        r = r >= 0 ? id[static_cast<std::size_t>(r)] : -1;
    }
    if (h.cut_kind != kVertexMemory) {
        for (auto& cut : h.cuts) {
            std::vector<int> mem;
            for (const int a : cut.memory) {
                if (id[static_cast<std::size_t>(a)] >= 0) {
                    mem.push_back(id[static_cast<std::size_t>(a)]);
                }
            }
            cut.memory = mem;
        }
    }
    return h;
}

/// The instance without vertex v and its arcs; v is neither terminal.
Instance without_vertex(const Instance& g, int v) {
    std::vector<char> drop(static_cast<std::size_t>(g.n_arcs()), 0);
    for (int a = 0; a < g.n_arcs(); ++a) {
        const auto ua = static_cast<std::size_t>(a);
        drop[ua] = g.from[ua] == v || g.to[ua] == v ? 1 : 0;
    }
    Instance h = without_arcs(g, drop);
    const auto re = [v](int w) { return w > v ? w - 1 : w; };
    h.n_vertices = g.n_vertices - 1;
    h.source = re(g.source);
    h.sink = re(g.sink);
    for (auto& x : h.from) {
        x = re(x);
    }
    for (auto& x : h.to) {
        x = re(x);
    }
    const auto erase_at = [v](auto& xs) {
        if (!xs.empty()) {
            xs.erase(xs.begin() + v);
        }
    };
    for (auto& x : h.lb) {
        erase_at(x);
    }
    for (auto& x : h.ub) {
        erase_at(x);
    }
    erase_at(h.ng);
    for (auto& nv : h.ng) {
        std::erase(nv, v);
        for (auto& w : nv) {
            w = re(w);
        }
    }
    erase_at(h.pickup);
    erase_at(h.delivery);
    for (auto& cut : h.cuts) {
        std::erase_if(cut.coef, [v](auto p) { return p.first == v; });
        for (auto& [w, k] : cut.coef) {
            w = re(w);
        }
        if (h.cut_kind == kVertexMemory) {
            std::erase(cut.memory, v);
            for (auto& w : cut.memory) {
                w = re(w);
            }
        }
    }
    std::erase_if(h.cuts, [](const Cut& c) { return c.coef.empty(); });
    if (h.cuts.empty()) {
        h.cut_kind = kNoCuts;
    }
    return h;
}

/// Smaller scenarios to try, most reducing first.
std::vector<Scenario> candidates(const Scenario& sc) {
    std::vector<Scenario> out;
    const Instance& g = sc.inst;
    for (std::size_t i = 0; i < sc.steps.size(); ++i) {
        Scenario c = sc;
        c.steps.erase(c.steps.begin() + static_cast<std::ptrdiff_t>(i));
        if (!c.steps.empty()) {
            out.push_back(std::move(c));
        }
    }
    for (int v = 0; v < g.n_vertices; ++v) {
        if (v != g.source && v != g.sink) {
            Scenario c = sc;
            c.inst = without_vertex(g, v);
            out.push_back(std::move(c));
        }
    }
    for (int a = 0; a < g.n_arcs(); ++a) {
        std::vector<char> drop(static_cast<std::size_t>(g.n_arcs()), 0);
        drop[static_cast<std::size_t>(a)] = 1;
        const int r = g.rev[static_cast<std::size_t>(a)];
        if (r >= 0) {
            if (r < a) {
                continue;  // dropped with its pair
            }
            drop[static_cast<std::size_t>(r)] = 1;
        }
        Scenario c = sc;
        c.inst = without_arcs(g, drop);
        out.push_back(std::move(c));
    }
    for (std::size_t i = 0; i < g.cuts.size(); ++i) {
        Scenario c = sc;
        c.inst.cuts.erase(c.inst.cuts.begin() + static_cast<std::ptrdiff_t>(i));
        if (c.inst.cuts.empty()) {
            c.inst.cut_kind = kNoCuts;
        }
        out.push_back(std::move(c));
    }
    const auto with = [&](auto change) {
        Scenario c = sc;
        change(c.inst);
        out.push_back(std::move(c));
    };
    if (!g.ng.empty()) {
        with([](Instance& h) { h.ng.clear(); });
        for (int v = 0; v < g.n_vertices; ++v) {
            if (!g.ng[static_cast<std::size_t>(v)].empty()) {
                with([v](Instance& h) { h.ng[static_cast<std::size_t>(v)].clear(); });
            }
        }
    }
    if (!g.cc_time.empty()) {
        with([](Instance& h) {
            h.cc_time.clear();
            h.cc_weight.clear();
        });
    }
    if (!g.pickup.empty()) {
        with([](Instance& h) {
            h.pickup.clear();
            h.delivery.clear();
        });
    }
    if (g.n_side > 0) {
        with([](Instance& h) {
            --h.n_side;
            const auto r = static_cast<std::size_t>(h.n_resources());
            h.cons.resize(r);
            h.lb.resize(r);
            h.ub.resize(r);
            h.nondisposable.resize(r);
        });
    }
    for (int i = kFirstSolverOpt; i < kNumOpts; ++i) {
        if (sc.opts[static_cast<std::size_t>(i)] != 0 && i != kPack) {
            Scenario c = sc;
            c.opts[static_cast<std::size_t>(i)] = 0;
            out.push_back(std::move(c));
        }
    }
    for (std::size_t i = 0; i < sc.steps.size(); ++i) {
        if (sc.steps[i].kind == kSolve && sc.steps[i].stage != static_cast<int>(Stage::Exact)) {
            Scenario c = sc;
            c.steps[i].stage = static_cast<int>(Stage::Exact);
            out.push_back(std::move(c));
        }
        if (sc.steps[i].kind == kChange && sc.steps[i].anchor != 0) {
            Scenario c = sc;
            c.steps[i].anchor = 0;
            out.push_back(std::move(c));
        }
    }
    return out;
}

Scenario shrink(Scenario sc, const std::string& kind) {
    for (bool progress = true; progress;) {
        progress = false;
        for (auto& c : candidates(sc)) {
            const auto f = run(c);
            if (f && f->kind == kind) {
                sc = std::move(c);
                progress = true;
                break;
            }
        }
    }
    return sc;
}

// ── Coverage ──────────────────────────────────────────────────────────────

/// Pairs of option values the sweep ran together.
class Coverage {
public:
    void add(const Opts& o) {
        for (int i = 0; i < kNumOpts; ++i) {
            for (int j = i + 1; j < kNumOpts; ++j) {
                seen_.insert(
                    {i, o[static_cast<std::size_t>(i)], j, o[static_cast<std::size_t>(j)]});
            }
        }
    }

    /// Pairs never run, skipping those the generator never draws together.
    [[nodiscard]] std::vector<std::string> missing() const {
        std::vector<std::string> out;
        const auto& specs = opt_specs();
        for (int i = 0; i < kNumOpts; ++i) {
            for (int j = i + 1; j < kNumOpts; ++j) {
                const auto ni = static_cast<int>(specs[static_cast<std::size_t>(i)].values.size());
                const auto nj = static_cast<int>(specs[static_cast<std::size_t>(j)].values.size());
                for (int a = 0; a < ni; ++a) {
                    for (int b = 0; b < nj; ++b) {
                        if (!seen_.contains({i, a, j, b}) && compatible(i, a, j, b)) {
                            out.push_back(std::format("{}={} {}={}",
                                                      specs[static_cast<std::size_t>(i)].name,
                                                      specs[static_cast<std::size_t>(i)]
                                                          .values[static_cast<std::size_t>(a)],
                                                      specs[static_cast<std::size_t>(j)].name,
                                                      specs[static_cast<std::size_t>(j)]
                                                          .values[static_cast<std::size_t>(b)]));
                        }
                    }
                }
            }
        }
        return out;
    }

private:
    /// Whether the generator draws the pair: symmetric scenarios take the
    /// symmetric packs and none of the asymmetric features, and the other way.
    [[nodiscard]] static bool compatible(int i, int a, int j, int b) {
        const auto value = [](int o, int v) {
            return opt_specs()[static_cast<std::size_t>(o)].values[static_cast<std::size_t>(v)];
        };
        constexpr auto kSymV = static_cast<double>(kSymPack);
        constexpr auto kEmptyV = static_cast<double>(kEmptyPack);
        const auto sym_only = [&](int o, int v) { return o == kPack && value(o, v) == kSymV; };
        const auto asym_only = [&](int o, int v) {
            return (o == kPack && value(o, v) != kSymV && value(o, v) != kEmptyV) ||
                   ((o == kNSide || o == kCc || o == kPd || o == kTerminalArcs ||
                     o == kAcyclicSteps) &&
                    value(o, v) != 0) ||
                   (o == kMidFrac && value(o, v) != 0.5 && value(o, v) != 0);
        };
        const auto sym = [&](int o, int v) { return o == kSym && value(o, v) != 0; };
        const auto asym = [&](int o, int v) { return o == kSym && value(o, v) == 0; };
        const auto clash = [&](int o1, int v1, int o2, int v2) {
            return (sym(o1, v1) && asym_only(o2, v2)) || (asym(o1, v1) && sym_only(o2, v2)) ||
                   (sym_only(o1, v1) && asym_only(o2, v2));
        };
        const auto refused = [&](int o1, int v1, int o2, int v2) {
            return o1 == kCrossJoin && (o2 == kJoinDominance || o2 == kBalanceMidpoint) &&
                   value(o1, v1) > 0 && value(o2, v2) != 0;
        };
        return !clash(i, a, j, b) && !clash(j, b, i, a) && !refused(i, a, j, b) &&
               !refused(j, b, i, a);
    }

    std::set<std::array<int, 4>> seen_;
};

// ── Driver ────────────────────────────────────────────────────────────────

struct Args {
    uint64_t first = 0;
    uint64_t last = 0;
    bool sweep = false;
    std::vector<std::string> replay;
    bool shrink = true;
    bool verbose = false;
    std::string out_dir;
};

/// The gate's sweep: seconds long.
constexpr uint64_t kGateSeeds = 300;

int report_failure(const Scenario& sc, const Failure& f, const Args& args) {
    std::println(stderr, "FAIL seed {} [{}]: {}", sc.seed, f.kind, f.message);
    Scenario small = sc;
    Failure last = f;
    if (args.shrink) {
        small = shrink(sc, f.kind);
        if (auto again = run(small)) {
            last = *again;
        }
        std::println(stderr, "shrunk to {} vertices, {} arcs, {} steps: [{}] {}",
                     small.inst.n_vertices, small.inst.n_arcs(), small.steps.size(), last.kind,
                     last.message);
    }
    const std::string text = to_text(small);
    std::println(stderr, "--- reproducer (tests/fuzz/seed{}.txt; test_fuzz --replay FILE) ---\n{}",
                 sc.seed, text);
    if (!args.out_dir.empty()) {
        std::filesystem::create_directories(args.out_dir);
        std::ofstream(std::filesystem::path(args.out_dir) / std::format("seed{}.txt", sc.seed))
            << text;
    }
    return 1;
}

int main_impl(const Args& args) {
    int failures = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (const auto& file : args.replay) {
        std::ifstream in(file);
        std::stringstream buf;
        buf << in.rdbuf();
        if (!in) {
            std::println(stderr, "cannot read {}", file);
            return 2;
        }
        const Scenario sc = from_text(buf.str());
        if (const auto f = run(sc)) {
            std::println(stderr, "FAIL {} [{}]: {}", file, f->kind, f->message);
            ++failures;
        } else if (args.verbose) {
            std::println("ok {}", file);
        }
    }
    Coverage coverage;
    if (args.sweep) {
        for (uint64_t seed = args.first; seed < args.last; ++seed) {
            const Scenario sc = generate(seed);
            // A scenario must survive its own text form.
            if (to_text(from_text(to_text(sc))) != to_text(sc)) {
                std::println(stderr, "seed {}: the text form does not round-trip", seed);
                return 2;
            }
            if (args.verbose) {
                // Before the run, unbuffered, so an abort names its seed.
                std::println(stderr, "seed {}", seed);
            }
            const auto f = run(sc);
            coverage.add(sc.opts);
            if (f) {
                failures += report_failure(sc, *f, args);
            }
        }
    }
    const auto& s = stats();
    const double secs =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::println(
        "{} scenarios ({} refused, {} too big for the oracle), {} solves ({} complete exact with a "
        "best below theta, {} complete enumerations with a path to return), {} paths checked, {} "
        "eliminations/fixings, {} changes of the view; {} failures; {:.1f} s",
        s.scenarios, s.refused, s.overflow, s.solves, s.complete_solves, s.complete_enumerations,
        s.paths, s.eliminations, s.changes, failures, secs);
    if (args.sweep) {
        const auto missing = coverage.missing();
        std::println("option pairs never run together: {}", missing.size());
        for (std::size_t i = 0; i < std::min<std::size_t>(missing.size(), 20); ++i) {
            std::println("  {}", missing[i]);
        }
        // Checks (a) and (d) run only on solves that report themselves
        // complete: a sweep where none does, say because every solve claims
        // a cap, would pass them all unchecked.
        constexpr uint64_t kVacuousSweep = 100;
        if (args.last - args.first >= kVacuousSweep &&
            (s.complete_solves == 0 || s.complete_enumerations == 0 || s.paths == 0)) {
            std::println(stderr, "FAIL: no complete solve, complete enumeration or path checked");
            ++failures;
        }
    }
    return failures == 0 ? 0 : 1;
}

}  // namespace fuzz

int main(int argc, char** argv) {
    try {
        fuzz::Args args;
        const std::vector<std::string_view> argl(argv + 1, argv + argc);
        for (std::size_t i = 0; i < argl.size(); ++i) {
            const auto next = [&] {
                if (i + 1 >= argl.size()) {
                    throw std::runtime_error(std::format("{} needs a value", argl[i]));
                }
                return std::string(argl[++i]);
            };
            if (argl[i] == "--seeds") {
                const std::string v = next();
                const auto colon = v.find(':');
                if (colon == std::string::npos) {
                    throw std::runtime_error("--seeds takes A:B");
                }
                args.first = std::stoull(v.substr(0, colon));
                args.last = std::stoull(v.substr(colon + 1));
                args.sweep = true;
            } else if (argl[i] == "--replay") {
                args.replay.push_back(next());
            } else if (argl[i] == "--no-shrink") {
                args.shrink = false;
            } else if (argl[i] == "--out") {
                args.out_dir = next();
            } else if (argl[i] == "--verbose") {
                args.verbose = true;
            } else if (argl[i] == "--isolate") {
                fuzz::isolate() = true;
            } else {
                throw std::runtime_error(std::format("unknown argument {}", argl[i]));
            }
        }
        if (!args.sweep && args.replay.empty()) {
            args.first = 0;
            args.last = fuzz::kGateSeeds;
            args.sweep = true;
        }
        return fuzz::main_impl(args);
    } catch (const std::exception& e) {
        // stdio, which does not throw, where std::println could.
        std::fputs("test_fuzz: ", stderr);
        std::fputs(e.what(), stderr);
        std::fputs("\n", stderr);
        return 2;
    }
}
