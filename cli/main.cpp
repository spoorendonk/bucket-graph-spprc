/// bgspprc-solve — instance-driven CLI for the bucket-graph SPPRC solver.
/// Its options are in kUsage below.

#include "instance_io.h"
#include "pricing_io.h"
#include "sppg_io.h"
#include "version.h"

#include <algorithm>
#include <array>
#include <bgspprc/dynamic_ng.h>
#include <bgspprc/executor_thread.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/resources/ng_set.h>
#include <bgspprc/resources/side.h>
#include <bgspprc/solver.h>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <print>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

using namespace bgspprc;
namespace fs = std::filesystem;

#ifndef BGSPPRC_NG_WORDS
#define BGSPPRC_NG_WORDS 0
#endif

#ifndef BGSPPRC_R1C_WORDS
#define BGSPPRC_R1C_WORDS
#endif

/// Words of the global ng set (#223), from the CMake option BGSPPRC_NG_WORDS;
/// 0 keeps the local remap, NgPathResource.
constexpr std::size_t kNgWords = BGSPPRC_NG_WORDS;
/// kNgWords as an NgSetData argument, which needs one word at least.
constexpr std::size_t kNgSetWords = kNgWords > 0 ? kNgWords : 1;

/// The rank-1 cut state widths, in words, that a pricing file's cuts may take
/// (#281), ascending, from the CMake option BGSPPRC_R1C_WORDS. Without any,
/// the default, the CLI reads no pricing files: .json is an unknown extension.
using R1cWidths = std::index_sequence<BGSPPRC_R1C_WORDS>;
constexpr bool kPricing = R1cWidths::size() > 0;

/// The widths as text, as in "1,2,4".
template <std::size_t... Words>
static std::string r1c_widths(std::index_sequence<Words...> /*widths*/) {
    std::string s;
    ((s += (s.empty() ? "" : ",") + std::to_string(Words)), ...);
    return s;
}

/// The banner of --version and of every run: a build on the global ng set
/// says so, since with ng sets past 31 entries its costs differ.
static std::string version_line() {
    std::string s = std::format("bgspprc {} ({})", BGSPPRC_VERSION, BGSPPRC_GIT_HASH);
    if constexpr (kNgWords > 0) {
        s += std::format(" [ng set: {} words]", kNgWords);
    }
    if constexpr (kPricing) {
        s += std::format(" [cut states: {} words]", r1c_widths(R1cWidths{}));
    }
    return s;
}

// ── Options & Result ──

// The CLI has no defaults of its own for xi, the midpoint and the bw offset
// (#224): it passes what is given and leaves the rest to Solver::Options.
struct Options {
    bool bidir = true;
    Stage stage = Stage::Exact;
    int ng = -1;                       // -1 = use file default, 0 = disable ng-path
    int ng_metric = -1;                // -1 = auto: cost everywhere (parity with Pathwyse)
                                       //  0 = cost, 1 = distance
    bool capacity_first = false;       // .graph: capacity, not time, is resource 0 (#291)
    double step1 = 0, step2 = 0;       // 0 = per-type default
    double xi = 0;                     // > 0: --xi X; 0: the Solver default
    bool auto_steps = false;           // use per-vertex auto-computed steps
    bool acyclic_steps = false;        // first step under the least arc use (#221)
    bool no_jump_arcs = false;         // disable jump arcs (for ablation studies)
    double theta = NAN;                // NAN = use Solver default (-1e-6)
    int max_paths = 1;                 // 0 = all, 1 = best only, N = top N
    int max_built_paths = 0;           // > 0: build only the first N paths found (#324)
    int64_t max_join_candidates = -1;  // >= 0: joins kept (#383), else the Solver default
    int max_scc_labels = 0;            // > 0: label cap per SCC, else the Solver default
    int max_label_mib = 0;             // > 0: label pool cap in MiB (#230), else none
    std::optional<double> mid_frac;    // --mid-frac F; none: the Solver default
    bool stats = false;                // print solve statistics
    bool csv = false;                  // machine-readable CSV output
    bool timing = false;               // print phase timing breakdown
    bool parallel = true;              // use parallel executor (StdThreadExecutor)
    bool parallel_bidir = true;        // concurrent fw/bw labeling (requires parallel)
    int threads = 0;                   // > 0: at most this many threads, the caller's included
    std::string write_sppg_dir;        // non-empty: convert to .sppg instead of solving
    std::string write_ng_dir;          // non-empty: write the --ng K sets instead of solving
    std::string write_routes_dir;      // non-empty: also write the routes found (kPricing)
    std::string write_path_dir;        // non-empty: also write the best path (#315)
    bool bucket_arcs = false;          // keep only the file's bucket arcs (kPricing, #288)
    bool file_step = false;            // the first step is the file's bucket width (kPricing)
    bool symmetric = false;            // one depot, the library's symmetric mode (#317, #391)
    // The join and the sort prune to max_built_paths (#332, #361).
    bool prune_to_built_paths = true;
    // An exact bidir solve chooses its midpoint (#328).
    bool balance_midpoint = false;
    // The join's chunks prune by one shared bound (#210).
    bool shared_join_bound = false;
    // The join skips bw buckets the side resources refuse whole (#336). This,
    // cross_join, drop_below_midpoint, scc_c_best and skip_batch_sorts follow
    // the mode and the main resources when unset (#347).
    std::optional<bool> side_join_bound = std::nullopt;
    // fw labels past the midpoint pruned at their arrival bucket (#351).
    bool arrival_prune = false;
    // The symmetric join's one test per label and arc (#349).
    bool arrival_join_bound = true;
    // The join starts each fw bucket after its leading extended labels (#349).
    bool join_skip_extended = false;
    // Joins across the midpoint instead of labels past it (#333, #357).
    std::optional<bool> cross_join = std::nullopt;
    // Node-wide dominance at insertion (#222); unset follows the grid (#226).
    std::optional<bool> eager_dominance = std::nullopt;
    // Labels past the midpoint checked for dominance before the join (#321).
    bool join_dominance = false;
    // Labels dropped by completion bound (#318), at any thread count (#371).
    bool completion_prune = true;
    // That bound tested before a label is built too (#374).
    bool early_completion_prune = true;
    // Forward labels held against the finished backward ones (#376).
    bool completion_from_backward = true;
    // The least labels of a bucket with a scan index, 0 for none (#369).
    int scan_index_from = 64;
    // Backward labels below the midpoint dropped when made (#350).
    std::optional<bool> drop_below_midpoint = std::nullopt;
    // Customers out of a label's reach count as visited in ng dominance (#338).
    bool ng_reachability = false;
    // Release labels dominated before their extension (#231).
    bool release_dominated = true;
    // Trim slack bucket columns at compaction (#234).
    bool shrink_label_columns = true;
    // Also free dominated parents through a child count (#240).
    bool release_parents = true;
    // Label blocks grow from 8 labels to 64 (#235).
    bool grow_label_blocks = true;
    // fw and bw SCCs and completion bounds at once (#257).
    bool concurrent_setup = true;
    // Bucket arcs laid at the current costs, no first refresh (#258).
    bool arc_costs_at_build = false;
    // c_best updated from an SCC's own buckets, not its whole vertices (#339).
    std::optional<bool> scc_c_best = std::nullopt;
    // Skip the sorts a batch of new labels does not need (#352).
    std::optional<bool> skip_batch_sorts = std::nullopt;
    // After the solve, fix buckets (--fix) or eliminate bucket arcs
    // (--eliminate) at this gap, or both at the same one, then solve again
    // (#264); none: the step does not run.
    std::optional<double> fix;
    std::optional<double> eliminate;
    bool eliminate_label_based = false;  // --eliminate-label-based: from the labels
    bool enumerate = false;              // --enumerate: then enumerate the paths below the gap
    // Grow the ng sets on the best path's cycles until it is elementary (#310).
    bool dynamic_ng = false;
    int dynamic_ng_rounds = 0;            // > 0: at most this many solves
    double dynamic_ng_seconds = 0.0;      // > 0: no new round after this long
    bool dynamic_ng_cutoff = false;       // rounds at an elementary path's cost (#337)
    std::optional<int> dynamic_ng_paths;  // paths a round grows by, 0 = those returned (#364)

    /// The gap of --fix or --eliminate (run_main refuses two); none: neither.
    [[nodiscard]] std::optional<double> gap() const { return fix ? fix : eliminate; }
};

// No result shows these three, so no CLI test would see a default of the CLI
// part from the library's, which the tests hold on (#367).
static_assert(Options{}.arrival_join_bound == Solver<EmptyPack>::Options{}.arrival_join_bound &&
                  Options{}.concurrent_setup == Solver<EmptyPack>::Options{}.concurrent_setup &&
                  Options{}.arc_costs_at_build == Solver<EmptyPack>::Options{}.arc_costs_at_build,
              "the CLI's defaults must be the library's");

/// What --fix and --eliminate measured (#264): the solve, the fixing or
/// elimination at the gap, and the solve again on what is left. A step not
/// asked for leaves its numbers at 0.
struct GapResult {
    bool on = false;
    bool fixed = false;       // --fix ran
    bool eliminated = false;  // --eliminate ran
    double gap = 0;
    bool exact = false;  // the first solve was exact: fixing and elimination may act
    double fix_ms = 0, elim_ms = 0, resolve_ms = 0;
    int n_buckets = 0;          // the grid's buckets
    int n_fixed = 0;            // those fixed
    int n_closed_fw = 0;        // of those, closed to forward labels
    int n_closed_bw = 0;        // and to backward labels
    int64_t n_bucket_arcs = 0;  // bucket arcs before the elimination
    int64_t n_eliminated = 0;   // those it took out
    int64_t n_jump_arcs = 0;    // jump arcs it added; fixing adds none
    double cost = 0;            // the solve again: best cost, paths, labels
    int n_paths = 0;
    int64_t n_labels_created = 0;
    int64_t n_non_dominated = 0;
    int64_t n_dominance_checks = 0;
    bool rebuilt = false;  // the solve again rebuilt the grid (A+): only with nothing fixed (#267)
    std::string check;     // ok, differ, or none: both solves found no path below theta
    bool enumerated = false;
    int64_t n_enum_paths = 0;
    double enum_ms = 0;
    bool enum_complete = false;
};

/// What --dynamic-ng did (#310).
struct DynamicNgReport {
    bool on = false;
    int rounds = 0;
    int entries_added = 0;
    DynamicNgStatus status = DynamicNgStatus::NoPath;
};

/// A DynamicNgStatus as the output says it.
static std::string_view status_name(DynamicNgStatus s) {
    switch (s) {
        case DynamicNgStatus::Elementary:
            return "elementary";
        case DynamicNgStatus::NoPath:
            return "no-path";
        case DynamicNgStatus::CannotForbid:
            return "cannot-forbid";
        case DynamicNgStatus::RoundLimit:
            return "round-limit";
        case DynamicNgStatus::TimeLimit:
            return "time-limit";
        case DynamicNgStatus::Interrupted:
            return "interrupted";
    }
    return "unknown";
}

struct Result {
    std::string name;
    std::string type;
    std::string error;  // non-empty: the instance was not solved
    int n_verts = 0;
    int n_arcs = 0;
    double theta = 0;
    double cost = 0;
    int n_paths = 0;
    double ms = 0;        // construction, steps, build and solve
    double solve_ms = 0;  // solver.solve() alone (#280)
    std::vector<int> best_path;
    std::vector<int> file_path;   // best_path as the instance file numbers it (--write-path)
    bool label_cap_hit = false;   // a label cap cut the solve: the result is not exact
    bool memory_cap_hit = false;  // --max-label-mib did it
    bool paths_cut = false;       // --max-join-candidates left paths out (#383)
    bool unbounded = false;       // a cap hit, and the best path can lap a cycle for ever (#345)
    bool forced_mono = false;     // a negative consumption turned bidir off (#271)

    // Solve statistics (populated when --stats or --csv is set)
    int n_buckets = 0;
    int64_t n_labels_created = 0;
    int64_t n_label_slots = 0;       // slots the pools carved, in labels (#231)
    int64_t label_column_bytes = 0;  // the bucket columns' capacity (#234)
    int64_t label_pool_bytes = 0;    // the label pools' blocks (#235)
    int64_t n_dominance_checks = 0;
    int64_t n_non_dominated = 0;
    int64_t n_join_dominated = 0;   // kept out of the join by --join-dominance (#321)
    int64_t n_path_candidates = 0;  // gathered to sort and build from (#332)
    double midpoint = 0.0;          // the one the solve labelled with (#328)
    // Per-direction counters (fw / bw). bw is 0 for mono.
    int64_t n_dom_fw = 0;
    int64_t n_dom_bw = 0;
    int64_t n_nondom_fw = 0;
    int64_t n_nondom_bw = 0;
    int n_fixed_buckets = 0;
    int64_t n_eliminated_arcs = 0;
    std::size_t label_state_bytes = 0;
    // #221: passes over the SCCs, labels dominated after their extension,
    // and SCCs of more than one bucket (fw / bw; bw is 0 for mono).
    int64_t n_passes_fw = 0;
    int64_t n_passes_bw = 0;
    int64_t n_dom_after_ext_fw = 0;
    int64_t n_dom_after_ext_bw = 0;
    int n_cyclic_sccs_fw = 0;
    int n_cyclic_sccs_bw = 0;

    SolveTimings timings;
    // Before the solve (#255): options and the Solver constructor, the
    // --auto-steps steps, and the build() call, whose phases are build_timings.
    double construct_ms = 0.0;
    double steps_ms = 0.0;
    double build_ms = 0.0;
    BuildTimings build_timings;

    GapResult gap;
    DynamicNgReport dynamic_ng;

    std::vector<std::vector<int>> routes;  // every path's vertices, for --write-routes
};

// ── Helpers ──

template <typename Pack, Executor Exec>
Solver<Pack, Exec>::Options make_solver_opts(double s1, double s2, const Options& opts) {
    typename Solver<Pack, Exec>::Options so{
        .bucket_steps = {s1, s2},
        .bidirectional = opts.bidir,
        .symmetric = opts.symmetric,
        .no_jump_arcs = opts.no_jump_arcs,
        .parallel_bidir = opts.parallel_bidir,
        .max_paths = opts.max_paths,
        .max_built_paths = opts.max_built_paths,
        .prune_to_built_paths = opts.prune_to_built_paths,
        .shared_join_bound = opts.shared_join_bound,
        .side_join_bound = opts.side_join_bound,
        .arrival_prune = opts.arrival_prune,
        .arrival_join_bound = opts.arrival_join_bound,
        .join_skip_extended = opts.join_skip_extended,
        .acyclic_steps = opts.acyclic_steps,
        .eager_dominance = opts.eager_dominance,
        .join_dominance = opts.join_dominance,
        .cross_join = opts.cross_join,
        .completion_prune = opts.completion_prune,
        .early_completion_prune = opts.early_completion_prune,
        .completion_from_backward = opts.completion_from_backward,
        .scan_index_from = static_cast<std::size_t>(opts.scan_index_from),
        .drop_below_midpoint = opts.drop_below_midpoint,
        .ng_reachability = opts.ng_reachability,
        .release_dominated = opts.release_dominated,
        .shrink_label_columns = opts.shrink_label_columns,
        .release_parents = opts.release_parents,
        .grow_label_blocks = opts.grow_label_blocks,
        .concurrent_setup = opts.concurrent_setup,
        .arc_costs_at_build = opts.arc_costs_at_build,
        .scc_c_best = opts.scc_c_best,
        .skip_batch_sorts = opts.skip_batch_sorts,
    };
    if (opts.mid_frac) {
        so.mid_frac = *opts.mid_frac;
    }
    so.balance_midpoint = opts.balance_midpoint;
    if (!std::isnan(opts.theta)) {
        so.theta = opts.theta;
    }
    if (opts.max_scc_labels > 0) {
        so.max_scc_labels = opts.max_scc_labels;
    }
    if (opts.max_join_candidates >= 0) {
        so.max_join_candidates = static_cast<std::size_t>(opts.max_join_candidates);
    }
    so.max_label_bytes = static_cast<std::size_t>(opts.max_label_mib) << 20U;
    if (opts.xi > 0) {
        so.bucket_steps = {0.0, 0.0};
        so.xi = opts.xi;
    }
    if (opts.acyclic_steps) {
        // acyclic_steps sets the first step, and a second not given takes
        // the xi rule.
        so.bucket_steps[0] = 0.0;
        if (!(opts.step2 > 0)) {
            so.bucket_steps[1] = 0.0;
        }
    }
    return so;
}

template <typename P, Executor Exec>
void apply_auto_steps(Solver<P, Exec>& solver) {
    auto steps = solver.compute_min_inbound_arc_resource();
    solver.set_vertex_bucket_steps(std::move(steps));
}

template <typename P, Executor Exec>
void collect_stats(const Solver<P, Exec>& solver, Result& r) {
    r.n_buckets = solver.n_buckets();
    r.n_labels_created = solver.labels_created();
    r.n_label_slots = solver.label_slots();
    r.label_column_bytes = solver.label_column_bytes();
    r.label_pool_bytes = solver.label_pool_bytes();
    r.n_dominance_checks = solver.dominance_checks();
    r.n_non_dominated = solver.non_dominated_labels();
    r.n_join_dominated = solver.join_dominated_labels();
    r.n_path_candidates = solver.path_candidates();
    r.midpoint = solver.labelled_midpoint();
    r.n_dom_fw = solver.dominance_checks(Direction::Forward);
    r.n_dom_bw = solver.dominance_checks(Direction::Backward);
    r.n_nondom_fw = solver.non_dominated_labels(Direction::Forward);
    r.n_nondom_bw = solver.non_dominated_labels(Direction::Backward);
    r.n_fixed_buckets = solver.n_fixed_buckets();
    r.n_eliminated_arcs = solver.eliminated_bucket_arcs();
    r.label_state_bytes = Solver<P, Exec>::label_state_size();
    r.n_passes_fw = solver.scc_passes(Direction::Forward);
    r.n_passes_bw = solver.scc_passes(Direction::Backward);
    r.n_dom_after_ext_fw = solver.dominated_after_extension(Direction::Forward);
    r.n_dom_after_ext_bw = solver.dominated_after_extension(Direction::Backward);
    r.n_cyclic_sccs_fw = solver.n_cyclic_sccs(Direction::Forward);
    r.n_cyclic_sccs_bw = solver.n_cyclic_sccs(Direction::Backward);
}

/// The steps of every type but .sppg: none (the Solver's xi rule) unless a
/// step or --auto-steps was given, and then the type's fallback for one not
/// given (a step not above 0 is none, as a malformed --steps is).
static std::array<double, 2> default_steps(const Options& opts, double fallback1,
                                           double fallback2) {
    if (!(opts.step1 > 0) && !(opts.step2 > 0) && !opts.auto_steps) {
        return {0.0, 0.0};
    }
    return {opts.step1 > 0 ? opts.step1 : fallback1, opts.step2 > 0 ? opts.step2 : fallback2};
}

/// Whether two solves' best paths agree: "ok" when both found one and the
/// costs agree to rounding, "none" when neither found one below theta, and
/// "differ" otherwise.
static std::string compare_costs(int n_paths1, double cost1, int n_paths2, double cost2) {
    if (n_paths1 == 0 && n_paths2 == 0) {
        return "none";
    }
    if (n_paths1 == 0 || n_paths2 == 0) {
        return "differ";
    }
    return std::abs(cost1 - cost2) <= 1e-6 * std::max(1.0, std::abs(cost1)) ? "ok" : "differ";
}

/// Reprice the solve's paths with cost_of: an error where one is infeasible or
/// costs anything else than the solve says, which would be a bug, and empty
/// otherwise.
template <typename Pack, Executor Exec>
static std::string reprice(const Solver<Pack, Exec>& solver,
                           const std::vector<typename Solver<Pack, Exec>::Path>& paths) {
    for (std::size_t k = 0; k < paths.size(); ++k) {
        const auto walk = solver.cost_of(paths[k].arcs);
        if (!walk || compare_costs(1, walk->reduced_cost, 1, paths[k].reduced_cost) != "ok") {
            return std::format("path {} of {} does not reprice to its cost", k + 1, paths.size());
        }
    }
    return {};
}

/// --fix and --eliminate (#264), after the solve: fix the buckets, eliminate
/// the bucket arcs, or both in that order, at the gap, solve again at the same
/// costs and theta, and with --enumerate list the paths below the gap. The
/// first step's time includes the labelling at the gap the Solver runs before
/// it when the solve pruned below the gap (#116); label-based elimination
/// after fixing may label once more.
template <typename Pack, Executor Exec>
static void run_gap(Solver<Pack, Exec>& solver, Result& r, const Options& opts, double gap) {
    using Clock = std::chrono::high_resolution_clock;
    const auto ms_since = [](Clock::time_point a) {
        return std::chrono::duration<double, std::milli>(Clock::now() - a).count();
    };
    GapResult& g = r.gap;
    g.on = true;
    g.gap = gap;
    g.exact = solver.exact_complete();
    g.n_buckets = solver.n_buckets();
    g.n_bucket_arcs = solver.n_bucket_arcs();
    g.fixed = opts.fix.has_value();
    g.eliminated = opts.eliminate.has_value();

    auto t = Clock::now();
    if (g.fixed) {
        solver.fix_buckets(g.gap);
        g.fix_ms = ms_since(t);
        g.n_fixed = solver.n_fixed_buckets();
        g.n_closed_fw = solver.n_closed_buckets(Direction::Forward);
        g.n_closed_bw = solver.n_closed_buckets(Direction::Backward);
    }
    if (g.eliminated) {
        t = Clock::now();
        if (opts.eliminate_label_based) {
            solver.eliminate_arcs_label_based(g.gap);
        } else {
            solver.eliminate_arcs(g.gap);
        }
        g.elim_ms = ms_since(t);
        g.n_eliminated = solver.eliminated_bucket_arcs();
    }
    g.n_jump_arcs = solver.n_jump_arcs();

    // A solve without a path may refine the grid (A+) and so rebuild it,
    // but not while a bucket is fixed or an arc eliminated (#267): it does
    // only when the steps fixed and eliminated nothing, and says so.
    solver.set_stage(opts.stage);
    t = Clock::now();
    auto paths = solver.solve();
    g.resolve_ms = ms_since(t);
    g.rebuilt = solver.n_buckets() != g.n_buckets || solver.n_fixed_buckets() != g.n_fixed ||
                solver.eliminated_bucket_arcs() != g.n_eliminated;
    g.n_paths = static_cast<int>(paths.size());
    g.cost = paths.empty() ? 0.0 : paths[0].reduced_cost;
    g.n_labels_created = solver.labels_created();
    g.n_non_dominated = solver.non_dominated_labels();
    g.n_dominance_checks = solver.dominance_checks();
    g.check = compare_costs(r.n_paths, r.cost, g.n_paths, g.cost);

    if (opts.enumerate) {
        t = Clock::now();
        g.n_enum_paths = static_cast<int64_t>(solver.enumerate(g.gap).size());
        g.enum_ms = ms_since(t);
        g.enumerated = true;
        g.enum_complete = solver.enumeration_complete() && solver.exact_complete();
    }
}

/// Whether a path shows that no label cap is large enough (#345): it does a
/// cycle twice running on arcs that consume no resource, and still more laps of
/// it are feasible and cheaper. The solver's walk pricing decides that, under
/// the ng sets and rank-1 cuts of the solve. An ng memory is the same after
/// every lap, and a cut's sum mod d <= 8 after every d laps at the most, so
/// kLaps, a multiple of each d, brings the state back and can be added without
/// end. Linear in the path. A cycle that takes one arc twice is not seen.
template <typename Pack, Executor Exec>
static bool laps_for_free(const Solver<Pack, Exec>& solver, const std::vector<int>& arcs) {
    constexpr std::ptrdiff_t kLaps = 840;  // lcm(2, ..., 8)
    const ProblemView& pv = solver.view();
    const auto free_arc = [&](int a) {
        for (int k = 0; k < pv.n_resources; ++k) {
            if (pv.arc_resource[k][a] != 0.0) {
                return false;
            }
        }
        return true;
    };
    const auto cheaper_with_laps = [&](std::ptrdiff_t end, std::ptrdiff_t period) {
        const auto lap_end = arcs.begin() + end;
        const std::vector<int> lap(lap_end - period, lap_end);
        double lap_cost = 0.0;
        for (const int a : lap) {
            lap_cost += pv.arc_base_cost[a];
        }
        if (lap_cost >= 0.0) {
            return false;
        }
        std::vector<int> longer(arcs.begin(), lap_end);
        for (std::ptrdiff_t k = 0; k < kLaps; ++k) {
            longer.insert(longer.end(), lap.begin(), lap.end());
        }
        longer.insert(longer.end(), lap_end, arcs.end());
        const auto now = solver.cost_of(arcs);
        const auto then = solver.cost_of(longer);
        return now && then && then->reduced_cost < now->reduced_cost;
    };

    // The arcs just walked are two laps of one cycle once each of the last
    // `period` of them was last taken `period` arcs before.
    std::vector<std::ptrdiff_t> last(static_cast<std::size_t>(pv.n_arcs), -1);
    std::ptrdiff_t period = 0;
    std::ptrdiff_t run = 0;
    for (std::ptrdiff_t i = 0; i < std::ssize(arcs); ++i) {
        const int a = arcs[i];
        const std::ptrdiff_t gap = last[a] < 0 ? 0 : i - last[a];
        last[a] = i;
        if (gap == 0 || !free_arc(a)) {
            period = 0;
            run = 0;
            continue;
        }
        run = gap == period ? run + 1 : 1;
        period = gap;
        if (run == period && cheaper_with_laps(i + 1, period)) {
            return true;
        }
    }
    return false;
}

// ── Per-type runners ──

template <typename Pack, Executor Exec>
static void solve_into(Result& r, const ProblemView& pv, Pack pack, double s1, double s2,
                       bool auto_steps, const Options& opts, Exec executor,
                       std::optional<BucketArcFilter> filter = std::nullopt,
                       const std::vector<std::vector<int>>* ng_sets = nullptr) {
    r.n_verts = pv.n_vertices;
    r.n_arcs = pv.n_arcs;
    constexpr bool kGrowable = !std::is_void_v<growable_ng_t<Pack>>;
    if (opts.dynamic_ng && (!kGrowable || ng_sets == nullptr)) {
        r.error = "--dynamic-ng grows ng sets: give --ng K";
        return;
    }

    using Clock = std::chrono::high_resolution_clock;
    const auto ms_between = [](Clock::time_point a, Clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    auto t0 = Clock::now();
    auto so = make_solver_opts<Pack, Exec>(s1, s2, opts);
    r.theta = so.theta;
    Solver<Pack, Exec> solver(pv, std::move(pack), so, executor);
    if (filter) {
        solver.set_bucket_arc_filter(filter);
    }
    const auto t_constructed = Clock::now();
    if (auto_steps) {
        apply_auto_steps(solver);
    }
    const auto t_steps = Clock::now();
    solver.build();
    const auto t_built = Clock::now();
    r.build_timings = solver.build_timings();  // before solve(), which may rebuild
    solver.set_stage(opts.stage);
    const auto t_solve = Clock::now();
    std::vector<typename Solver<Pack, Exec>::Path> paths;
    if constexpr (kGrowable) {
        if (opts.dynamic_ng) {
            std::vector<std::vector<int>> sets = *ng_sets;
            auto grown = solve_dynamic_ng(
                solver, sets,
                {.max_rounds = opts.dynamic_ng_rounds,
                 .time_limit_seconds = opts.dynamic_ng_seconds,
                 .elementary_cutoff = opts.dynamic_ng_cutoff,
                 .grow_paths = opts.dynamic_ng_paths.value_or(DynamicNgOptions{}.grow_paths)});
            paths = std::move(grown.paths);
            r.dynamic_ng = {.on = true,
                            .rounds = grown.rounds,
                            .entries_added = grown.entries_added,
                            .status = grown.status};
        }
    }
    if (!r.dynamic_ng.on) {
        paths = solver.solve();
    }
    auto t1 = Clock::now();

    r.construct_ms = ms_between(t0, t_constructed);
    r.steps_ms = ms_between(t_constructed, t_steps);
    r.build_ms = ms_between(t_steps, t_built);
    r.timings = solver.solve_timings();
    r.label_cap_hit = solver.label_cap_hit();
    r.memory_cap_hit = solver.memory_cap_hit();
    r.paths_cut = solver.paths_cut();
    r.forced_mono = opts.bidir && !solver.bidirectional();
    r.n_paths = static_cast<int>(paths.size());
    r.ms = ms_between(t0, t1);
    r.solve_ms = ms_between(t_solve, t1);
    if (!paths.empty()) {
        r.cost = paths[0].reduced_cost;
        r.best_path = paths[0].vertices;
        r.unbounded = r.label_cap_hit && laps_for_free(solver, paths[0].arcs);
    }
    if constexpr (kPricing) {
        r.error = reprice(solver, paths);
        if (!opts.write_routes_dir.empty()) {
            for (const auto& path : paths) {
                r.routes.push_back(path.vertices);
            }
        }
    }
    // Before run_gap, whose labelling at the gap and solve again replace them.
    if (opts.stats || opts.csv) {
        collect_stats(solver, r);
    }
    if (const std::optional<double> gap = opts.gap()) {
        run_gap(solver, r, opts, *gap);
    }
}

/// Calls f with the ng resource over `sets`: the global set of
/// BGSPPRC_NG_WORDS words (#223) when the build asks for one and the view
/// fits it, else the local remap, with a note on stderr when the view is
/// too large for the words.
template <typename F>
static void with_ng(const ProblemView& pv, const std::vector<std::vector<int>>& sets, F&& f) {
    if constexpr (kNgWords > 0) {
        if (pv.n_vertices <= NgSetData<kNgSetWords>::kMaxVertices) {
            f(NgSetResource<kNgSetWords>(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets));
            return;
        }
        std::println(stderr,
                     "bgspprc-solve: {} vertices exceed the {}-word ng set; using the local ng "
                     "remap",
                     pv.n_vertices, kNgWords);
    }
    f(NgPathResource(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets));
}

/// The most entries --ng K gives a set of a view of n_vertices vertices
/// (#310): every vertex where with_ng takes the global ng set, which keeps
/// them all, else the kMaxNgNeighbors the local remap keeps.
static int ng_set_entries(int n_vertices) {
    if constexpr (kNgWords > 0) {
        if (n_vertices <= NgSetData<kNgSetWords>::kMaxVertices) {
            return n_vertices;
        }
    }
    return kMaxNgNeighbors;
}

/// compute_ng_neighbors for --ng K, at the entries the solve's ng resource keeps.
static void compute_ng(io::Instance& inst, const Options& opts, bool use_distance) {
    io::compute_ng_neighbors(inst, opts.ng, use_distance, ng_set_entries(inst.n_vertices));
}

/// A one-depot solve's routes in the file's numbering: its sink is the vertex
/// the one-depot form dropped, and a route ends there.
static void split_depot(Result& r, int sink) {
    r.n_verts = sink + 1;
    const auto end_at_sink = [sink](std::vector<int>& route) {
        if (!route.empty()) {
            route.back() = sink;
        }
    };
    end_at_sink(r.best_path);
    std::ranges::for_each(r.routes, end_at_sink);
}

/// path as a .sppcc or .vrp file numbers its vertices (#315): their loaders
/// read the file's vertex v + 1 as v and add the sink, a copy of the depot,
/// whose id in the file is depot_id.
static std::vector<int> depot_file_ids(const std::vector<int>& path, int sink, int depot_id) {
    std::vector<int> ids;
    ids.reserve(path.size());
    for (const int v : path) {
        ids.push_back(v == sink ? depot_id : v + 1);
    }
    return ids;
}

template <Executor Exec>
static Result run_sppcc(const std::string& path, const Options& opts, Exec executor = {}) {
    auto inst = io::load_sppcc(path);

    const auto [s1, s2] = default_steps(opts, 10.0, 1.0);

    Result r;
    r.name = fs::path(path).stem().string();
    r.type = "sppcc";

    const int sink = inst.sink;
    if (opts.ng > 0) {
        bool use_dist = opts.ng_metric == 1;  // auto (-1) defaults to cost (parity with Pathwyse)
        compute_ng(inst, opts, use_dist);
    }
    if (opts.symmetric) {
        io::to_symmetric_form(inst);  // after the ng sets, which rank the costs as read
    }
    if (opts.ng > 0) {
        auto pv = inst.problem_view();
        with_ng(pv, inst.ng_neighbors, [&](auto ng) {
            solve_into(r, pv, make_resource_pack(std::move(ng)), s1, s2, opts.auto_steps, opts,
                       executor, std::nullopt, &inst.ng_neighbors);
        });
    } else {
        solve_into(r, inst.problem_view(), EmptyPack{}, s1, s2, opts.auto_steps, opts, executor);
    }
    if (opts.symmetric) {
        split_depot(r, sink);
    }
    r.file_path = depot_file_ids(r.best_path, sink, inst.source + 1);  // the depot is 1
    return r;
}

template <Executor Exec>
static Result run_vrp(const std::string& path, const Options& opts, Exec executor = {}) {
    auto inst = io::load_roberti_vrp(path);

    const auto [s1, s2] = default_steps(opts, 10.0, 1.0);

    Result r;
    r.name = fs::path(path).stem().string();
    r.type = "vrp";

    const int sink = inst.sink;
    if (opts.ng > 0) {
        bool use_dist = opts.ng_metric == 1;  // auto (-1) defaults to cost (parity with Pathwyse)
        compute_ng(inst, opts, use_dist);
    }
    if (opts.symmetric) {
        io::to_symmetric_form(inst);  // after the ng sets, which rank the costs as read
    }
    if (opts.ng > 0) {
        auto pv = inst.problem_view();
        with_ng(pv, inst.ng_neighbors, [&](auto ng) {
            solve_into(r, pv, make_resource_pack(std::move(ng)), s1, s2, opts.auto_steps, opts,
                       executor, std::nullopt, &inst.ng_neighbors);
        });
    } else {
        solve_into(r, inst.problem_view(), EmptyPack{}, s1, s2, opts.auto_steps, opts, executor);
    }
    if (opts.symmetric) {
        split_depot(r, sink);
    }
    r.file_path = depot_file_ids(r.best_path, sink, inst.source + 1);  // the DEPOT_SECTION's
    return r;
}

template <Executor Exec>
static Result run_graph(const std::string& path, const Options& opts, Exec executor = {}) {
    auto inst = io::load_rcspp_graph(path);
    inst.capacity_first = opts.capacity_first;

    constexpr double kTimeStep = 50.0;
    constexpr double kCapacityStep = 20.0;
    const auto [s1, s2] = opts.capacity_first ? default_steps(opts, kCapacityStep, kTimeStep)
                                              : default_steps(opts, kTimeStep, kCapacityStep);

    Result r;
    r.name = inst.name.empty() ? fs::path(path).stem().string() : inst.name;
    r.type = "graph";

    if (opts.ng == 0) {
        // --ng 0: disable ng-path, use EmptyPack
        solve_into(r, inst.problem_view(), EmptyPack{}, s1, s2, opts.auto_steps, opts, executor);
    } else {
        // Use ng-path resource: the loader's sets, unless --ng asks for another
        // size, or the size asked (--ng, else the file's) is past the
        // kMaxNgNeighbors the loader cut its computed sets to, where the solve
        // keeps more (#310)
        const int k = opts.ng > 0 ? opts.ng : inst.ng_size;
        const bool loader_cut = !inst.ng_sets_from_file && k > kMaxNgNeighbors &&
                                ng_set_entries(inst.n_vertices) > kMaxNgNeighbors;
        if ((opts.ng > 0 && opts.ng != inst.ng_size) || loader_cut) {
            // auto (-1) defaults to cost for graph; the file's own size keeps
            // the cost metric the loader used
            bool use_dist = opts.ng > 0 && opts.ng_metric == 1;
            io::compute_ng_neighbors(inst, k, use_dist, ng_set_entries(inst.n_vertices));
        }
        auto pv = inst.problem_view();
        with_ng(pv, inst.ng_neighbors, [&](auto ng) {
            solve_into(r, pv, make_resource_pack(std::move(ng)), s1, s2, opts.auto_steps, opts,
                       executor, std::nullopt, &inst.ng_neighbors);
        });
    }
    r.file_path = r.best_path;  // the file's own ids
    return r;
}

/// Why bgspprc cannot solve a view read from .sppg, or empty if it can.
static std::string sppg_unsupported(const ProblemView& pv) {
    if (pv.n_main_resources < 1 || pv.n_main_resources > pv.n_resources) {
        return "needs 1 <= n_main_resources <= n_resources: the bucket grid is built on the "
               "main resources";
    }
    const int n_main = std::min(pv.n_main_resources, 2);
    if (pv.n_resources - n_main > kMaxSideResources) {
        return "more than " + std::to_string(kMaxSideResources) +
               " resources past the first two main ones";
    }
    // inf is a valid sppg number, but an infinite cost is no solution, and
    // -inf + inf in a resource is NaN, which passes every window check.
    for (int a = 0; a < pv.n_arcs; ++a) {
        if (!std::isfinite(pv.arc_base_cost[a])) {
            return "arc " + std::to_string(a) + " has a non-finite cost";
        }
        for (int r = 0; r < pv.n_resources; ++r) {
            if (!std::isfinite(pv.arc_resource[r][a])) {
                return "arc " + std::to_string(a) + " has a non-finite consumption of resource " +
                       std::to_string(r);
            }
        }
    }
    for (int r = 0; r < n_main; ++r) {
        for (int v = 0; v < pv.n_vertices; ++v) {
            // The range too: [-1e308, 1e308] is finite, its width is not.
            if (!std::isfinite(pv.vertex_ub[r][v] - pv.vertex_lb[r][v])) {
                return "main resource " + std::to_string(r) +
                       " has an unbounded window at vertex " + std::to_string(v) +
                       ": the bucket grid needs finite windows";
            }
        }
    }
    return {};
}

/// Solve an .sppg instance. Its steps default to the library's ξ rule; there
/// are no ng sets in the format, so ng-path is off unless --ng K asks for
/// sets of the K cheapest outgoing arcs. Main resources past the first two,
/// and every non-main one, are enforced by SideResources.
template <Executor Exec>
static Result run_sppg(const std::string& path, const Options& opts, Exec executor = {}) {
    Result r;
    r.name = fs::path(path).stem().string();
    r.type = "sppg";

    auto inst = io::load_sppg(path);
    if (!inst) {
        r.error = inst.error();
        return r;
    }
    auto pv = inst->problem_view();
    r.error = sppg_unsupported(pv);
    if (!r.error.empty()) {
        return r;
    }

    const int side_first = std::min(pv.n_main_resources, 2);
    const int n_side = pv.n_resources - side_first;
    const bool ng = opts.ng > 0;
    if (ng) {
        if (opts.ng_metric == 1) {
            r.error = "--ng-metric distance needs coordinates, which sppg does not carry";
            return r;
        }
        compute_ng(*inst, opts, false);
    }
    const int sink = inst->sink;
    if (opts.symmetric) {
        io::general_to_symmetric_form(*inst);
        pv = inst->problem_view();
    }
    const double s1 = opts.step1;
    const double s2 = opts.step2;
    if (ng && n_side > 0) {
        with_ng(pv, inst->ng_neighbors, [&](auto ng_res) {
            solve_into(r, pv,
                       make_resource_pack(std::move(ng_res), SideResources(pv, side_first, n_side)),
                       s1, s2, opts.auto_steps, opts, executor, std::nullopt, &inst->ng_neighbors);
        });
    } else if (ng) {
        with_ng(pv, inst->ng_neighbors, [&](auto ng_res) {
            solve_into(r, pv, make_resource_pack(std::move(ng_res)), s1, s2, opts.auto_steps, opts,
                       executor, std::nullopt, &inst->ng_neighbors);
        });
    } else if (n_side > 0) {
        solve_into(r, pv, make_resource_pack(SideResources(pv, side_first, n_side)), s1, s2,
                   opts.auto_steps, opts, executor);
    } else {
        solve_into(r, pv, EmptyPack{}, s1, s2, opts.auto_steps, opts, executor);
    }
    if (opts.symmetric) {
        split_depot(r, sink);
    }
    r.file_path = r.best_path;  // the file's own ids
    return r;
}

/// Calls f with the cuts at a state of Words words on the per-vertex layout
/// and returns true, or returns false when they need more.
template <std::size_t Words, typename Cut, typename F>
static bool with_r1c_words(const ProblemView& pv, const std::vector<Cut>& cuts, F& f) {
    using R1c = BasicR1CResource<Words>;
    if (!R1c::fit(cuts, pv).unplaced.empty()) {
        return false;
    }
    R1c r1c;
    r1c.set_cuts(cuts, pv);
    f(std::move(r1c));
    return true;
}

/// Calls f with the cuts at the first of the widths that holds them all.
/// Returns an error, and calls nothing, when none does: a cut left out would
/// price another problem.
template <typename Cut, typename F, std::size_t... Words>
static std::string with_r1c(const ProblemView& pv, const std::vector<Cut>& cuts, F f,
                            std::index_sequence<Words...> widths) {
    if ((with_r1c_words<Words>(pv, cuts, f) || ...)) {
        return {};
    }
    return std::format(
        "its {} cuts need a wider state than this build's ({} words): configure with a larger "
        "BGSPPRC_R1C_WORDS",
        cuts.size(), r1c_widths(widths));
}

/// Solve a VRPSolver pricing problem (#281): the file's arcs, ng sets and
/// rank-1 cuts. Its steps default to the library's ξ rule, as .sppg's do.
template <Executor Exec>
static Result run_pricing(const std::string& path, const Options& opts, Exec executor = {}) {
    Result r;
    r.name = fs::path(path).stem().string();
    r.type = "json";
    if (opts.ng >= 0) {
        r.error = "its ng sets are the file's: drop --ng";
        return r;
    }

    auto pricing = io::load_pricing(path, opts.symmetric);
    if ((opts.bucket_arcs || opts.file_step) && !pricing.has_bucket_arcs) {
        r.error = "the file has no bucket_arcs: drop --bucket-arcs and --file-step";
        return r;
    }
    const auto pv = pricing.inst.problem_view();
    // A set the ng resource would cut prices another problem (#314).
    const auto entries = static_cast<std::size_t>(ng_set_entries(pv.n_vertices));
    const auto& ng_sets = pricing.inst.ng_neighbors;
    const auto cut =
        std::ranges::find_if(ng_sets, [&](const auto& s) { return s.size() > entries; });
    if (cut != ng_sets.end()) {
        r.error = std::format("more than {} entries in the ng set of customer {}", entries,
                              cut - ng_sets.begin());
        return r;
    }
    // The file's bucket arcs (#288), borrowed from `pricing` for the solve.
    std::optional<BucketArcFilter> filter;
    if (opts.bucket_arcs) {
        const auto view = [](const io::ArcLoadIntervals& iv) {
            return ArcIntervals{.begin = iv.begin, .lo = iv.lo, .hi = iv.hi};
        };
        filter = BucketArcFilter{.forward = view(pricing.forward_loads),
                                 .backward = view(pricing.backward_loads)};
    }
    const double step1 = opts.file_step ? pricing.bucket_step : opts.step1;
    with_ng(pv, pricing.inst.ng_neighbors, [&](auto ng) {
        const auto solve = [&](auto pack) {
            solve_into(r, pv, std::move(pack), step1, opts.step2, opts.auto_steps, opts, executor,
                       filter, &pricing.inst.ng_neighbors);
        };
        if (pricing.n_cuts() == 0) {
            solve(make_resource_pack(std::move(ng)));
            return;
        }
        const auto solve_cuts = [&](auto r1c) {
            solve(make_resource_pack(std::move(ng), std::move(r1c)));
        };
        const std::string refused = pricing.arc_cuts.empty()
                                        ? with_r1c(pv, pricing.vertex_cuts, solve_cuts, R1cWidths{})
                                        : with_r1c(pv, pricing.arc_cuts, solve_cuts, R1cWidths{});
        if (!refused.empty()) {
            r.error = refused;
        }
    });
    if (opts.symmetric) {
        split_depot(r, pricing.inst.n_vertices);
    }
    return r;
}

// ── Dispatch ──

template <Executor Exec>
static Result run_instance(const std::string& path, const Options& opts, Exec executor = {}) {
    auto ext = fs::path(path).extension().string();
    if ((opts.bucket_arcs || opts.file_step) && ext != ".json") {
        // Only a pricing file has bucket arcs (#288): never solve without them.
        Result r;
        r.name = fs::path(path).filename().string();
        r.error = "--bucket-arcs and --file-step read only .json pricing files";
        return r;
    }
    if (opts.symmetric && ext == ".graph") {
        // Time windows make a route and its reverse differ; the other readers
        // check for symmetry and join the depot's two ends (#317, #391, #393).
        Result r;
        r.name = fs::path(path).filename().string();
        r.error = kPricing ? "--symmetric takes .sppcc, .vrp, .sppg and .json files"
                           : "--symmetric takes .sppcc, .vrp and .sppg files";
        return r;
    }
    if (ext == ".sppcc") {
        return run_sppcc(path, opts, executor);
    }
    if (ext == ".vrp") {
        return run_vrp(path, opts, executor);
    }
    if (ext == ".graph") {
        return run_graph(path, opts, executor);
    }
    if (ext == ".sppg") {
        return run_sppg(path, opts, executor);
    }
    if constexpr (kPricing) {
        if (ext == ".json") {
            return run_pricing(path, opts, executor);
        }
    }
    Result r;
    r.name = fs::path(path).filename().string();
    r.error = "unknown extension";
    return r;
}

/// What --write-routes puts after an instance's stem.
static constexpr std::string_view kRoutesSuffix = ".routes.json";

/// Whether a directory's file is an instance to solve; the routes written
/// beside one are not.
static bool is_instance_file(const fs::path& p) {
    const auto ext = p.extension().string();
    return ext == ".sppcc" || ext == ".vrp" || ext == ".graph" || ext == ".sppg" ||
           (kPricing && ext == ".json" && !p.filename().string().ends_with(kRoutesSuffix));
}

/// Write the instance at `path` as `<dir>/<stem>.sppg`: the view the solver
/// would get, so a .graph file's ng sets are not carried over. Never
/// overwrites a file: two inputs sharing a stem, or an output that would
/// replace its own input, are refused. Returns an error message, or empty.
static std::string convert_to_sppg(const std::string& path, const Options& opts) {
    const auto ext = fs::path(path).extension().string();
    io::Instance inst;
    if (ext == ".sppcc") {
        inst = io::load_sppcc(path);
    } else if (ext == ".vrp") {
        inst = io::load_roberti_vrp(path);
    } else if (ext == ".graph") {
        inst = io::load_rcspp_graph(path);
        inst.capacity_first = opts.capacity_first;
    } else if (ext == ".sppg") {
        auto read = io::load_sppg(path);
        if (!read) {
            return read.error();
        }
        inst = std::move(*read);
    } else if (kPricing && ext == ".json") {
        return "--write-sppg does not take .json: .sppg carries neither cuts nor ng sets";
    } else {
        return "unknown extension";
    }
    const auto out_path =
        fs::path(opts.write_sppg_dir) / (fs::path(path).stem().string() + ".sppg");
    if (fs::exists(out_path)) {
        return out_path.string() + " exists, not overwriting it";
    }
    std::ofstream out(out_path);
    if (!out) {
        return "cannot write " + out_path.string();
    }
    out << "c converted by bgspprc-solve from " << fs::path(path).filename().string() << '\n';
    io::write_sppg(out, inst.problem_view());
    out.close();
    if (!out) {
        // A partial file would block every rerun ("exists").
        std::error_code ec;
        fs::remove(out_path, ec);
        return "cannot write " + out_path.string();
    }
    if (ext == ".graph") {
        std::println(stderr,
                     "{}: ng sets are not carried over; solve the .sppg with --ng K for ng-path",
                     path);
    }
    std::println("{}", out_path.string());
    return {};
}

/// Write the ng sets a solve of `path` with --ng K (and --ng-metric) uses as
/// `<dir>/<stem>.ng<K>.csv`: an n × n matrix of 0/1, row v marking N(v), v
/// included. It is the form PathWyse reads from `algo/default/ng/set_path`,
/// so both solvers relax the same sets. Only .sppcc and .vrp, the formats
/// the PathWyse comparison runs, whose vertices convert_to_pathwyse.py
/// numbers as the loaders do. Never overwrites a file. Returns an error
/// message, or empty.
static std::string write_ng_sets(const std::string& path, const Options& opts) {
    const auto ext = fs::path(path).extension().string();
    io::Instance inst;
    if (ext == ".sppcc") {
        inst = io::load_sppcc(path);
    } else if (ext == ".vrp") {
        inst = io::load_roberti_vrp(path);
    } else {
        return "--write-ng takes .sppcc and .vrp only";
    }
    compute_ng(inst, opts, opts.ng_metric == 1);  // the sets a solve takes

    const auto out_path = fs::path(opts.write_ng_dir) /
                          std::format("{}.ng{}.csv", fs::path(path).stem().string(), opts.ng);
    if (fs::exists(out_path)) {
        return out_path.string() + " exists, not overwriting it";
    }
    std::ofstream out(out_path);
    if (!out) {
        return "cannot write " + out_path.string();
    }
    const auto nv = static_cast<std::size_t>(inst.n_vertices);
    std::string row;
    for (const auto& ng : inst.ng_neighbors) {
        row.assign(2 * nv, ',');
        for (std::size_t j = 0; j < nv; ++j) {
            row[2 * j] = '0';
        }
        for (const int j : ng) {
            row[2 * static_cast<std::size_t>(j)] = '1';
        }
        row.back() = '\n';
        out << row;
    }
    out.close();
    if (!out) {
        std::error_code ec;
        fs::remove(out_path, ec);
        return "cannot write " + out_path.string();
    }
    std::println("{}", out_path.string());
    return {};
}

/// Open out at out_path only when nothing is there: an output is checked
/// before the solve, which may be long, and another run may write it
/// meanwhile (#315). Returns an error message, or empty with out open; so a
/// later write error removes only a file this run made.
static std::string open_new(const fs::path& out_path, std::ofstream& out) {
    out.open(out_path, std::ios::out | std::ios::noreplace);
    if (out.is_open()) {
        return {};
    }
    return fs::exists(out_path) ? out_path.string() + " exists, not overwriting it"
                                : "cannot write " + out_path.string();
}

/// The file --write-routes writes for the instance at path.
static fs::path routes_path(const std::string& path, const Options& opts) {
    return fs::path(opts.write_routes_dir) /
           (fs::path(path).stem().string() + std::string(kRoutesSuffix));
}

/// Write the routes found for the instance at path, best first, as a JSON
/// list of vertex lists. Returns an error message, or empty.
static std::string write_routes(const std::string& path, const Options& opts,
                                const std::vector<std::vector<int>>& routes) {
    const auto out_path = routes_path(path, opts);
    std::ofstream out;
    if (std::string refused = open_new(out_path, out); !refused.empty()) {
        return refused;
    }
    out << '[';
    for (std::size_t k = 0; k < routes.size(); ++k) {
        out << (k == 0 ? "\n" : ",\n");
        char sep = '[';
        for (const int v : routes[k]) {
            out << sep << v;
            sep = ',';
        }
        out << ']';
    }
    out << "\n]\n";
    out.close();
    if (!out) {
        std::error_code ec;
        fs::remove(out_path, ec);
        return "cannot write " + out_path.string();
    }
    return {};
}

/// The file --write-path writes for the instance at path (#315).
static fs::path best_path_file(const std::string& path, const Options& opts) {
    return fs::path(opts.write_path_dir) / (fs::path(path).stem().string() + ".path");
}

/// Whether no vertex repeats on path.
static bool is_elementary(std::vector<int> path) {
    std::ranges::sort(path);
    return std::ranges::adjacent_find(path) == path.end();
}

/// Write the best path of r, the solve of the instance at path, in the file's
/// numbering (#315), after two comment lines: the version and file, then
/// whether no vertex repeats and whether the solve was exact (the exact stage,
/// no label cap). Writes nothing when the solve found no path. Returns an
/// error message, or empty.
static std::string write_best_path(const std::string& path, const Options& opts, const Result& r) {
    if (r.best_path.empty()) {
        return {};
    }
    const auto out_path = best_path_file(path, opts);
    std::ofstream out;
    if (std::string refused = open_new(out_path, out); !refused.empty()) {
        return refused;
    }
    const auto yes_no = [](bool b) { return b ? "yes" : "no"; };
    out << std::format("# {}: {}\n", version_line(), fs::path(path).filename().string())
        << std::format("# elementary: {}  exact: {}\n", yes_no(is_elementary(r.best_path)),
                       yes_no(opts.stage == Stage::Exact && !r.label_cap_hit))
        << std::format("cost {}\npath", r.cost);
    for (const int v : r.file_path) {
        out << ' ' << v;
    }
    out << '\n';
    out.close();
    if (!out) {
        std::error_code ec;
        fs::remove(out_path, ec);
        return "cannot write " + out_path.string();
    }
    return {};
}

/// The columns --fix and --eliminate add (#264), after the others: the
/// solve's own columns describe the first solve.
static constexpr std::string_view kGapCsvColumns =
    ",gap,gap_exact,fix_ms,elim_ms,resolve_ms,"
    "gap_fixed_buckets,gap_fixed_share,gap_closed_fw_buckets,gap_closed_bw_buckets,"
    "gap_bucket_arcs,gap_eliminated_arcs,gap_eliminated_share,gap_jump_arcs,gap_jump_share,"
    "resolve_cost,resolve_paths,resolve_labels_created,resolve_non_dominated,"
    "resolve_dominance_checks,resolve_rebuilt,cost_check,enum_paths,enum_ms,enum_complete";

/// The columns --dynamic-ng adds to a CSV row, after those of --fix and
/// --eliminate (#310). The row's counters and per-phase timings describe the
/// last round; ms and solve_ms span every round.
static constexpr std::string_view kDynamicNgCsvColumns = ",ng_rounds,ng_entries_added,ng_status";

static void print_csv_header(const Options& opts) {
    std::println(
        "name,type,n_verts,n_arcs,theta,cost,n_paths,ms,"
        "n_buckets,n_labels_created,n_dominance_checks,"
        "n_non_dominated,n_fixed_buckets,n_eliminated_arcs,"
        "label_state_bytes,"
        "n_dominance_checks_fw,n_dominance_checks_bw,"
        "n_non_dominated_fw,n_non_dominated_bw,n_label_slots,solve_ms{}{}",
        opts.gap() ? kGapCsvColumns : "", opts.dynamic_ng ? kDynamicNgCsvColumns : "");
}

/// A share of a total, 0 of none.
static double share(int64_t part, int64_t total) {
    return total > 0 ? static_cast<double>(part) / static_cast<double>(total) : 0.0;
}

/// kGapCsvColumns of a CSV row, from its leading comma. Those of a step that
/// did not run are empty, as the enumeration's are without --enumerate.
static std::string gap_csv(const Result& r) {
    const GapResult& g = r.gap;
    std::string s = std::format(",{:.6g},{},{},{},{:.1f},", g.gap, g.exact ? 1 : 0,
                                g.fixed ? std::format("{:.1f}", g.fix_ms) : "",
                                g.eliminated ? std::format("{:.1f}", g.elim_ms) : "", g.resolve_ms);
    s += g.fixed ? std::format("{},{:.4f},{},{},", g.n_fixed, share(g.n_fixed, g.n_buckets),
                               g.n_closed_fw, g.n_closed_bw)
                 : ",,,,";
    s += std::format("{},", g.n_bucket_arcs);
    s += g.eliminated
             ? std::format("{},{:.4f},", g.n_eliminated, share(g.n_eliminated, g.n_bucket_arcs))
             : ",,";
    s += std::format("{},{:.4f},{:.3f},{},{},{},{},{},{}", g.n_jump_arcs,
                     share(g.n_jump_arcs, g.n_bucket_arcs), g.cost, g.n_paths, g.n_labels_created,
                     g.n_non_dominated, g.n_dominance_checks, g.rebuilt ? 1 : 0, g.check);
    if (g.enumerated) {
        s += std::format(",{},{:.1f},{}", g.n_enum_paths, g.enum_ms, g.enum_complete ? 1 : 0);
    } else {
        s += ",,,";
    }
    return s;
}

/// The --fix and --eliminate lines of the text output: only the steps that ran.
static void print_gap(const Result& r, const Options& opts) {
    const GapResult& g = r.gap;
    std::println("  gap={:.6g}  exact={}  solve={:.1f}ms{}{}  resolve={:.1f}ms", g.gap,
                 g.exact ? "yes" : "no", r.solve_ms,
                 g.fixed ? std::format("  fix={:.1f}ms", g.fix_ms) : "",
                 g.eliminated ? std::format("  elim={:.1f}ms{}", g.elim_ms,
                                            opts.eliminate_label_based ? " (label-based)" : "")
                              : "",
                 g.resolve_ms);
    const std::string jump_arcs = std::format("  jump_arcs={} ({:.1f}%)", g.n_jump_arcs,
                                              100.0 * share(g.n_jump_arcs, g.n_bucket_arcs));
    if (g.fixed) {
        std::println("  fixed_buckets={}/{} ({:.1f}%)  closed_fw={}  closed_bw={}{}", g.n_fixed,
                     g.n_buckets, 100.0 * share(g.n_fixed, g.n_buckets), g.n_closed_fw,
                     g.n_closed_bw, g.eliminated ? "" : jump_arcs);
    }
    if (g.eliminated) {
        std::println("  eliminated_arcs={}/{} ({:.1f}%){}", g.n_eliminated, g.n_bucket_arcs,
                     100.0 * share(g.n_eliminated, g.n_bucket_arcs), jump_arcs);
    }
    std::println(
        "  resolve: cost={:.3f}  paths={}  n_labels_created={}  n_non_dominated={}  "
        "n_dominance_checks={}  check={}{}",
        g.cost, g.n_paths, g.n_labels_created, g.n_non_dominated, g.n_dominance_checks, g.check,
        g.rebuilt ? "  rebuilt" : "");
    if (g.enumerated) {
        std::println("  enumerate: paths={}  complete={}  {:.1f}ms", g.n_enum_paths,
                     g.enum_complete ? "yes" : "no", g.enum_ms);
    }
}

static void print_result(const Result& r, const Options& opts) {
    if (r.name.empty() || !r.error.empty()) {
        return;
    }

    if (opts.csv) {
        std::println(
            "{},{},{},{},{:.3g},{:.3f},{},{:.1f},{},{},{},{},{},{},{},{},{},{},{},{},{:.3f}{}{}",
            r.name, r.type, r.n_verts, r.n_arcs, r.theta, r.cost, r.n_paths, r.ms, r.n_buckets,
            r.n_labels_created, r.n_dominance_checks, r.n_non_dominated, r.n_fixed_buckets,
            r.n_eliminated_arcs, r.label_state_bytes, r.n_dom_fw, r.n_dom_bw, r.n_nondom_fw,
            r.n_nondom_bw, r.n_label_slots, r.solve_ms, r.gap.on ? gap_csv(r) : "",
            r.dynamic_ng.on
                ? std::format(",{},{},{}", r.dynamic_ng.rounds, r.dynamic_ng.entries_added,
                              status_name(r.dynamic_ng.status))
                : "");
        return;
    }

    std::println(
        "{:<30}  {:<5}  n={:<4}  arcs={:<6}  theta={:.3g}  cost={:.3f}  paths={:<3}  {:.1f}ms",
        r.name, r.type, r.n_verts, r.n_arcs, r.theta, r.cost, r.n_paths, r.ms);
    if (!r.best_path.empty()) {
        std::print(" ");
        for (int v : r.best_path) {
            std::print(" {}", v);
        }
        std::println("");
    }
    if (r.dynamic_ng.on) {
        std::println("  dynamic_ng: rounds={}  entries_added={}  status={}", r.dynamic_ng.rounds,
                     r.dynamic_ng.entries_added, status_name(r.dynamic_ng.status));
    }
    if (opts.stats) {
        std::println(
            "  n_buckets={}  n_labels_created={}  n_dominance_checks={}  n_non_dominated={}",
            r.n_buckets, r.n_labels_created, r.n_dominance_checks, r.n_non_dominated);
        std::println(
            "  n_dominance_checks_fw={}  n_dominance_checks_bw={}  "
            "n_non_dominated_fw={}  n_non_dominated_bw={}",
            r.n_dom_fw, r.n_dom_bw, r.n_nondom_fw, r.n_nondom_bw);
        std::println(
            "  n_fixed_buckets={}  n_eliminated_arcs={}  label_state_bytes={}  n_label_slots={}",
            r.n_fixed_buckets, r.n_eliminated_arcs, r.label_state_bytes, r.n_label_slots);
        std::println(
            "  n_passes_fw={}  n_passes_bw={}  n_dominated_after_extension_fw={}  "
            "n_dominated_after_extension_bw={}  n_cyclic_sccs_fw={}  n_cyclic_sccs_bw={}",
            r.n_passes_fw, r.n_passes_bw, r.n_dom_after_ext_fw, r.n_dom_after_ext_bw,
            r.n_cyclic_sccs_fw, r.n_cyclic_sccs_bw);
        std::println("  label_column_bytes={}  label_pool_bytes={}", r.label_column_bytes,
                     r.label_pool_bytes);
        if (opts.join_dominance) {
            std::println("  n_join_dominated={}", r.n_join_dominated);
        }
        if (opts.max_built_paths > 0) {
            std::println("  n_path_candidates={}", r.n_path_candidates);
        }
        // Infinite when the engine solved forward only (#271).
        if (opts.balance_midpoint && std::isfinite(r.midpoint)) {
            std::println("  midpoint={}", r.midpoint);
        }
    }
    if (r.gap.on) {
        print_gap(r, opts);
    }
    if (opts.timing) {
        const auto& b = r.build_timings;
        std::println(
            "  build:   construct={:.3f}ms  steps={:.3f}ms  build={:.3f}ms  (buckets={:.3f}ms"
            "  arcs={:.3f}ms  sccs={:.3f}ms)",
            r.construct_ms, r.steps_ms, r.build_ms, b.buckets.count(), b.bucket_arcs.count(),
            b.sccs.count());
        const auto& t = r.timings;
        std::println(
            "  timing:  setup={:.3f}ms  fw={:.3f}ms  bw={:.3f}ms  completion={:.3f}ms"
            "  concat={:.3f}ms  paths={:.3f}ms  sum={:.3f}ms",
            t.setup.count(), t.forward_labeling.count(), t.backward_labeling.count(),
            t.completion_bounds.count(), t.concatenation.count(), t.path_extraction.count(),
            t.total().count());
    }
}

/// Flush stdout, or throw std::system_error for what could not be written to
/// it: a failed flush drops the results, and no later write would say so. The
/// error flag is for a write that failed before this flush.
static void flush_stdout() {
    errno = 0;
    if (std::fflush(stdout) != 0 || std::ferror(stdout) != 0) {
        throw std::system_error(errno != 0 ? errno : EIO, std::generic_category(), "stdout");
    }
}

/// --fix's and --eliminate's warnings on stderr (#264), after the result: a
/// solve that was not exact, so they did nothing; a solve again that rebuilt
/// the grid, so it ran on another one (only when they did nothing, #267);
/// and best costs that differ.
static void warn_gap(const std::string& path, const GapResult& g) {
    if (!g.on) {
        return;
    }
    flush_stdout();
    if (!g.exact) {
        std::println(stderr,
                     "{}: warning: the solve was not exact: nothing was fixed or eliminated", path);
    }
    if (g.rebuilt) {
        std::println(stderr,
                     "{}: warning: the solve again refined the grid, as nothing was fixed or "
                     "eliminated",
                     path);
    }
    if (g.check == "differ") {
        std::string_view steps = "fixing";
        if (g.eliminated) {
            steps = g.fixed ? "fixing and elimination" : "elimination";
        }
        std::println(stderr, "{}: warning: the solve again found another best cost after {}", path,
                     steps);
    }
}

/// Why the files --write-routes and --write-path would write for the instance
/// at path cannot be written, or empty. Checked before the solve, which may be
/// long: an output is never overwritten.
static std::string refuse_outputs(const std::string& path, const Options& opts) {
    if (kPricing && !opts.write_routes_dir.empty()) {
        if (const auto out = routes_path(path, opts); fs::exists(out)) {
            return out.string() + " exists, not overwriting it";
        }
    }
    if (!opts.write_path_dir.empty()) {
        if (kPricing && fs::path(path).extension() == ".json") {
            return "--write-path takes .sppcc, .vrp, .graph and .sppg: write a pricing file's "
                   "routes with --write-routes";
        }
        if (const auto out = best_path_file(path, opts); fs::exists(out)) {
            return out.string() + " exists, not overwriting it";
        }
    }
    return {};
}

/// Solve (or convert) one file. Returns false when it failed.
template <Executor Exec>
static bool run_file(const std::string& path, const Options& opts, Exec executor) {
    if (!std::ifstream(path).is_open()) {
        std::println(stderr, "{}: cannot open", path);
        return false;
    }
    const bool convert = !opts.write_sppg_dir.empty() || !opts.write_ng_dir.empty();
    Result r;
    // What a loader or the solver throws is this file's error, and the other
    // files are still solved: malformed data, a view the solver refuses (#119),
    // an instance too large to allocate, a path the file system refuses (a
    // filesystem_error, which is a system_error too). Not what stdout throws:
    // that ends the run.
    try {
        if (!opts.write_sppg_dir.empty()) {
            r.error = convert_to_sppg(path, opts);
        } else if (!opts.write_ng_dir.empty()) {
            r.error = write_ng_sets(path, opts);
        } else if (const std::string refused = refuse_outputs(path, opts); !refused.empty()) {
            r.error = refused;
        } else {
            r = run_instance(path, opts, executor);
            if (r.error.empty() && kPricing && !opts.write_routes_dir.empty()) {
                r.error = write_routes(path, opts, r.routes);
            }
            if (r.error.empty() && !opts.write_path_dir.empty()) {
                r.error = write_best_path(path, opts, r);
            }
        }
    } catch (const fs::filesystem_error& e) {
        r.error = e.what();
    } catch (const std::system_error&) {
        throw;
    } catch (const std::exception& e) {
        r.error = e.what();
    }
    if (!r.error.empty()) {
        std::println(stderr, "{}: {}", path, r.error);
        return false;
    }
    if (convert) {
        return true;
    }
    print_result(r, opts);
    if (r.label_cap_hit) {
        // On stderr, so the stdout formats stay as they are. The flush puts it
        // after its result where the streams are merged, never inside a line:
        // the benchmark scripts take the first line with "cost=" as the result.
        flush_stdout();
        if (r.memory_cap_hit) {
            std::println(stderr,
                         "{}: warning: the memory limit stopped the solve: the result is not "
                         "exact (--max-label-mib sets the cap)",
                         path);
        } else {
            std::println(stderr,
                         "{}: warning: the label cap cut the solve: the result is not exact "
                         "(--max-scc-labels sets the cap)",
                         path);
        }
        if (r.unbounded) {
            std::println(stderr,
                         "{}: warning: the relaxation looks unbounded: the best path repeats a "
                         "cycle of negative cost that consumes no resource, so a larger cap will "
                         "not help (try --ng K with --dynamic-ng, a larger K, or for .sppcc and "
                         ".vrp --ng-metric distance)",
                         path);
        }
    }
    if (r.paths_cut) {
        flush_stdout();  // after the result, as above
        std::println(stderr,
                     "{}: warning: the join found more paths than it keeps: only the cheapest "
                     "are returned (--max-join-candidates sets the bound)",
                     path);
    }
    if (r.forced_mono) {
        flush_stdout();  // after the result, as above
        std::println(stderr,
                     "{}: warning: an arc consumes a negative amount of the first main "
                     "resource: solved forward only, as with --mono",
                     path);
    }
    // A capped last round bounds nothing: the cap's warning above says so.
    if (r.dynamic_ng.on && !r.label_cap_hit && r.dynamic_ng.status != DynamicNgStatus::Elementary &&
        r.dynamic_ng.status != DynamicNgStatus::NoPath) {
        flush_stdout();  // after the result, as above
        std::println(stderr,
                     "{}: warning: --dynamic-ng stopped ({}) with a cycle on the best path: its "
                     "cost is a lower bound on the elementary optimum",
                     path, status_name(r.dynamic_ng.status));
    }
    if (!opts.write_path_dir.empty() && r.best_path.empty()) {
        flush_stdout();  // after the result, as above
        std::println(stderr, "{}: no path below theta: --write-path wrote nothing", path);
    }
    warn_gap(path, r.gap);
    return true;
}

/// Returns the number of files that failed.
template <Executor Exec>
static int run_path_with(const std::string& path, const Options& opts, Exec executor) {
    int failed = 0;
    // Through error codes: a path the file system refuses is that path's
    // failure, and the others are still run. run_file reports it when it is
    // not known to be a directory.
    std::error_code ec;
    if (fs::is_directory(path, ec)) {
        std::vector<std::string> files;
        for (fs::directory_iterator it(path, ec), end; !ec && it != end; it.increment(ec)) {
            if (is_instance_file(it->path())) {
                files.push_back(it->path().string());
            }
        }
        if (ec) {
            std::println(stderr, "{}: cannot list: {}", path, ec.message());
            return 1;
        }
        std::ranges::sort(files);
        for (auto& f : files) {
            failed += run_file(f, opts, executor) ? 0 : 1;
        }
    } else {
        failed += run_file(path, opts, executor) ? 0 : 1;
    }
    return failed;
}

/// pool, when given, is the --threads N pool: every solve dispatches on it.
static int run_path(const std::string& path, const Options& opts, ThreadPool* pool) {
    if (pool != nullptr) {
        return run_path_with(path, opts, ThreadPoolExecutor{*pool});
    }
    if (opts.parallel) {
        return run_path_with(path, opts, StdThreadExecutor{});
    }
    return run_path_with(path, opts, SequentialExecutor{});
}

// ── CLI parsing ──

// kUsage's --eager-dominance default says on with two main resources, and
// --no-eager-dominance that it turns that off (#226, #294).
static_assert(kEagerDominanceOn2d,
              "kEagerDominanceOn2d turned off: update --eager-dominance's default and "
              "--no-eager-dominance's text in kUsage, docs/options.md, docs/internals.md, "
              "the Options comments in bucket_graph.h and solver.h, then this assert");

/// What `--help` prints on stdout, and a run without a path on stderr.
/// docs/options.md shows it verbatim; tests/test_cli.sh checks that it does.
static constexpr std::string_view kUsage =
    R"(Usage: bgspprc-solve [OPTIONS] <path>...

Arguments:
  <path>    Instance file, or a directory whose own instance files are solved
            (subdirectories are not entered; type by extension: .sppcc, .vrp,
            .graph, .sppg)

Options:
  -h, --help      Print this help, then exit
  --version       Print version and build git hash, then exit
  --mono          Use mono solver (default: bidir, but mono with a warning
                  where an arc consumes a negative amount of the first main
                  resource)
  --symmetric     Label forward only and join the labels with their own
                  reverses (default: off, forward and backward); same best
                  cost. Takes .sppcc, .vrp and .sppg, and refuses a file
                  where a route and its reverse can differ in cost or in what
                  they consume. A route may come back as its reverse. Not
                  with --mono, --acyclic-steps, --eliminate-label-based,
                  --balance-midpoint or a --mid-frac other than 0 and 0.5
  --arrival-join-bound  With --symmetric, have the join pass over a label at
                  once where no label it could join is cheap enough (default:
                  on); same paths
  --no-arrival-join-bound  Walk the buckets it could join in instead; the last
                  of the two given wins
  --stage STAGE   heuristic1|heuristic2|exact (default: exact; an unknown
                  STAGE warns and runs exact)
  --ng K          ng-neighborhood size, at most 31: a larger K is cut to 31,
                  but not in a build on the global ng set (its banner says
                  "ng set"), where K may be up to the vertex count; K = 1
                  builds the sets of K = 2 (default: 0/off for
                  sppcc/vrp/sppg; from file for graph, or 8 without one;
                  0 disables)
  --dynamic-ng    Grow the ng sets until the best path is elementary: after a
                  solve whose best path has a cycle v ... v, add v to the ng
                  set of every vertex inside it, and solve again (default:
                  off). An elementary best path is the elementary optimum;
                  a stop with a cycle (a set past 31 entries outside a
                  global ng set build, or a limit below) warns that the
                  cost is a lower bound. Prints the rounds, the entries
                  added and why it stopped
  --dynamic-ng-paths N  Grow the sets of --dynamic-ng by the cycles of the N
                  cheapest paths of each round (default: 100), or of those
                  --max-paths returns where they are more: same optimum from
                  fewer rounds. --max-paths still sets how many are returned.
                  0 turns it off: by those --max-paths returns alone, at its
                  default the best one
  --dynamic-ng-rounds N  Stop --dynamic-ng after N solves (default: no limit)
  --dynamic-ng-seconds S  Start no --dynamic-ng round after S seconds
                  (default: no limit)
  --dynamic-ng-cutoff  Solve each --dynamic-ng round at a theta just above
                  the cheapest elementary path known, from a heuristic solve
                  first and from the rounds: the same optimum from fewer
                  labels, but no path costing more than that one, which
                  --max-paths other than 1 may miss (default: off). It is
                  --completion-prune that makes the labels fewer
  --ng-metric M   distance|cost: how --ng K ranks neighbors (default: cost;
                  distance needs coordinates or a distance matrix: sppcc, vrp)
  --steps S1,S2   Bucket step sizes; one <= 0 takes its default, and a
                  malformed S1,S2 warns and takes both (default: the xi
                  rule, or beside one given 10,1 for sppcc/vrp and, for
                  graph, 50 for time and 20 for capacity; up to v0.2.0
                  --steps 10,1 for sppcc/vrp and --auto-steps for graph)
  --first-resource R  time|capacity: which of a .graph's two resources is the
                  first (default: time; up to v0.2.0 capacity). The first is
                  the one the bidir search splits on, and S1 is its step;
                  also the order --write-sppg writes. Costs do not depend on
                  it; no other type has both
  --xi X          Derive steps from xi = X buckets per vertex, about
                  sqrt(X) per main resource on a 2D grid (default: 100); not
                  with --steps or --auto-steps
  --auto-steps    Use per-vertex auto-computed steps (overrides --steps)
  --acyclic-steps  First step just under the least first-resource use of an
                  arc off the depot, so no bucket cycle forms and each
                  bucket is swept once, or with --balance-midpoint once a
                  step of it (default: off); the second step is --steps
                  0,S2's or the xi rule's; not with a first step or
                  --auto-steps
  --no-jump-arcs  Disable jump arcs (for ablation studies); elimination then
                  keeps the arcs they would stand in for. Only --eliminate
                  makes jump arcs, so this changes its elimination and the
                  second solve, never the first solve nor --fix alone
  --max-paths N   Number of paths to return (0=all, 1=best; default: 1)
  --max-built-paths N  Build and return only the N cheapest of the paths
                  --max-paths keeps, so give --max-paths 0 or more than N
                  (default: 0, all). Not with --enumerate
  --prune-to-built-paths  Prune the join and the sort to --max-built-paths N
                  too (default: on); does nothing without that option. Same
                  paths in the same order, from fewer candidates
                  (--stats: n_path_candidates)
  --no-prune-to-built-paths  Turn that off: the join and the sort run over
                  every path found; the last of the two given wins
  --max-join-candidates N  Joins a solve gathers before it keeps only the
                  cheapest (0: no bound; default: 16777216, 0.67 GB). Same
                  paths with --max-paths or --max-built-paths above 0.
                  Without either, a solve past it returns the 65536
                  cheapest paths (N, if smaller; up to twice that in
                  symmetric mode), and a warning on stderr says so. Not read
                  by --enumerate
  --theta T       Pricing threshold theta (default: -1e-6); cost=0.000
                  paths=0 means no path below it
  --max-scc-labels N  Label cap per SCC (default: 500000); a solve it cuts is
                  not exact, and a warning on stderr says so. A second one
                  says when no cap would do: the best path repeats a
                  negative cycle that consumes no resource
  --max-label-mib N  Stop labelling once the label pools hold N MiB (default:
                  no cap); the grid and the join come on top. A solve it
                  cuts returns the paths found so far, is not exact, and a
                  "memory limit" warning on stderr says so
  --shared-join-bound  Prune the join's chunks by one shared bound (default:
                  each by its own); same paths. Does nothing with
                  --max-paths 0 (unless --max-built-paths is given and
                  prunes, as by default), --mono or one thread
  --side-join-bound  Have the join skip a backward bucket none of whose labels
                  the resources outside the grid let a forward label join;
                  same paths, faster where such a resource refuses most joins
                  (default: on, off with --mono or --symmetric)
  --no-side-join-bound  Turn that off; the last of the two given wins
  --arrival-prune  Keep a forward label past the midpoint only if a backward
                  label with room for its load, not just any at the next
                  vertex, could complete it under the cutoff; same best cost,
                  fewer labels; only with --no-parallel-bidir or one thread,
                  where it turns --cross-join's default off, in --enumerate
                  too; no effect with --mono or --symmetric
  --join-skip-extended  Have the join pass only once, not once per arc,
                  over the extended labels at the head of a bucket; same
                  paths as with --no-cross-join alone; no effect with --mono
                  or --cross-join, whose default it turns off
  --cross-join    In an exact bidirectional solve or enumeration, make no fw
                  label past the midpoint and join the one below it across
                  the arc; same best cost, fewer labels; with --max-paths
                  other than 1 the other paths may differ. Not with --mono,
                  --join-dominance or --balance-midpoint (default: on, off
                  with those, with --join-skip-extended, and with
                  --arrival-prune as said there)
  --no-cross-join  Make those labels and join them; the last of the two given
                  wins
  --mid-frac F    Fix the bidir midpoint at fraction F in (0, 1) of the first
                  main resource's range (default: 0.5), or with 0 start it
                  in the middle and move it between exact solves (not
                  with --balance-midpoint), the default up to v0.2.0;
                  F > 0 not with --mono
  --balance-midpoint  In an exact bidirectional solve, choose the midpoint
                  while labelling: fw and bw advance towards each other in
                  steps, the one with less work first, until they meet
                  (default: off); same best cost (--stats: midpoint).
                  --mid-frac then sets only the midpoint of a heuristic
                  --stage and of enumeration, and 0 no longer moves it.
                  Not with --mono or --symmetric
  --eager-dominance  Check a new label against every bucket of its vertex,
                  not only its own, and take out the labels it dominates
                  there, so labels past the midpoint reach the join
                  filtered (default: on with two main resources, off with
                  one)
  --no-eager-dominance  Turn eager dominance off with two main resources too;
                  the last of the two given wins
  --join-dominance  Without eager dominance, check the fw labels past the
                  midpoint against their vertex's other buckets just before
                  the join, which skips the dominated ones (default: off);
                  same best cost (--stats: n_join_dominated). No effect with
                  --mono or a heuristic --stage
  --completion-prune  Drop each label whose cost plus completion bound
                  reaches --theta, in every mode and --stage and at any
                  --threads (default: on); same best cost in an exact solve,
                  fewer labels when --theta is close to it
  --no-completion-prune  Keep those labels, but in --enumerate; the last of
                  the two given wins
  --early-completion-prune  Test that bound before a label is built too, from
                  its parent's cost and the arc's (default: on); fewer labels
                  built (--stats: n_labels_created), same paths from an exact
                  solve; with --balance-midpoint, or --mid-frac 0 in a
                  second solve, perhaps others beside the best, with
                  --bucket-arcs perhaps others the list allows. No effect with
                  --no-completion-prune or --enumerate
  --no-early-completion-prune  Test it only once a label is built; the last of
                  the two given wins
  --completion-from-backward  Where a bidirectional solve labels backward first
                  (--threads 1), take the forward labels' bound from the
                  backward labels (default: on); fewer forward labels, same
                  paths from an exact solve but as --early-completion-prune
                  says. No effect with --mono, --symmetric,
                  --balance-midpoint, --no-completion-prune or --enumerate
  --no-completion-from-backward  Take it from the arcs alone; the last of the
                  two given wins
  --scan-index-from N  In an exact solve without rank-1 cuts, keep the labels of
                  a bucket of N or more a second time, by the size of the ng
                  set, to find sooner what dominates a new label (default: 64;
                  0: never); same labels and paths, but with
                  --balance-midpoint, or --mid-frac 0 in a second solve,
                  perhaps other labels, and other paths beside the best; about
                  twice the memory for the label columns (--stats:
                  label_column_bytes), up to about 24% on the peak of the
                  process where measured
  --drop-below-midpoint  In an exact bidirectional solve, drop each bw label
                  below the midpoint when it is made, as no join needs it
                  (default: on with two main resources, off with one); same
                  best cost, fewer dominance checks where time windows bind.
                  A solve cut by a label or memory cap may return a costlier
                  path with it. No effect with --mono, --symmetric,
                  --balance-midpoint, --mid-frac 0, a heuristic --stage or
                  --enumerate
  --no-drop-below-midpoint  Keep those labels with two main resources too; the
                  last of the two given wins
  --ng-reachability  With --ng, let dominance count a customer a label can no
                  longer reach, within the main resources' windows, as
                  visited by it (default: off); same best cost, fewer labels
                  where the windows bind. No effect with a heuristic --stage
                  or --enumerate
  --release-dominated  Give a label dominated before it was extended back to
                  the label pool for reuse (default: on); same results,
                  fewer label slots (--stats: n_label_slots)
  --no-release-dominated  Keep those labels in the pool instead; the last of
                  the two given wins
  --shrink-label-columns  Trim a bucket's label columns at compaction when
                  they hold less than half their room (default: on); same
                  results, less column memory (--stats: label_column_bytes)
  --no-shrink-label-columns  Keep the columns' room instead; the last of the
                  two given wins
  --release-parents  With --release-dominated, also give back a dominated
                  label that was extended once it has no child left in a
                  bucket, and its parents in turn (default: on); same
                  results, fewer label slots. Ignored with
                  --no-release-dominated
  --no-release-parents  Keep extended dominated labels in the pool instead;
                  the last of the two given wins
  --grow-label-blocks  Give a bucket's first label block room for 8 labels
                  and double each next one up to 64 (default: on); same
                  results, usually smaller label pools (--stats:
                  label_pool_bytes)
  --no-grow-label-blocks  Give every label block room for 64 labels instead;
                  the last of the two given wins
  --concurrent-setup  Compute the fw and bw SCCs and completion bounds at
                  once (default: on); same results. No effect with --mono,
                  --no-parallel or --symmetric
  --no-concurrent-setup  Compute them one after the other instead; the last
                  of the two given wins
  --arc-costs-at-build  Lay the bucket arcs at the current costs, so the
                  first solve does not rewrite them (default: off); same
                  results
  --no-arc-costs-at-build  Lay them at the base costs instead, for the first
                  solve to rewrite; the last of the two given wins
  --scc-c-best    After each SCC, update the dominance bounds of its own
                  buckets only (default: on); same results
  --no-scc-c-best  Walk every bucket of its vertices instead, slow with many
                  buckets a vertex; the last of the two given wins
  --skip-batch-sorts  Sort the labels one extension makes only where their order
                  matters (default: on); same results but for the order of
                  ties. No effect with a heuristic --stage or in enumeration
  --no-skip-batch-sorts  Always sort them, by bucket and by cost within one;
                  the last of the two given wins
  --fix G         After the solve, fix buckets at gap G, then solve again at
                  the same costs and theta, and print the times, the fixed
                  buckets (count and share, and those closed to forward and
                  to backward labels), the jump arcs (always 0: fixing adds
                  none) and the second solve's cost and labels (default:
                  off). G is the cutoff on a path's reduced cost,
                  UB - LB + min(0, z) (Sadykov et al. (2021), eq. 16);
                  exact stage only.
                  check=ok says both best costs agree, none that neither
                  solve found a path: give --theta above the optimum to
                  compare them
  --eliminate G   Likewise, but eliminate bucket arcs at gap G, and print the
                  eliminated arcs and the jump arcs added, as counts and as
                  shares of the bucket arcs before. With --fix too, at the
                  same G, it fixes first, then eliminates, then solves again
  --eliminate-label-based  With --eliminate, eliminate arcs from the labels
                  rather than from the completion bounds
  --enumerate     With --fix or --eliminate and --max-paths 0, then enumerate
                  the paths below G, under the label caps
  --stats         Print solve statistics after each instance
  --csv           Machine-readable CSV output: a header, then a row per
                  instance; ms times the construction, build and solve,
                  solve_ms the solve alone
  --timing        Print phase timing breakdown (ignored with --csv): the
                  solver's construction, steps and build, then the solve's
                  phases, whose sum counts parallel fw and bw labeling twice.
                  setup holds the completion bounds, completion what follows
                  labeling before the join
  --parallel      Use the parallel executor (the default)
  --no-parallel   Use the sequential executor
  --no-parallel-bidir  Label fw and bw in turn (default: at once)
  --threads N     Use at most N threads, the calling one included (default:
                  one per CPU); N = 1 is --no-parallel, and N >= 2 runs
                  on a pool of N - 1 workers, where parallel bidir compacts
                  labels on at most 2
  --write-sppg DIR  Write each instance to DIR/<stem>.sppg instead of solving
  --write-ng DIR    With --ng K: write each .sppcc/.vrp's ng sets to
                    DIR/<stem>.ng<K>.csv (PathWyse's form) instead of solving
  --write-path DIR  Also write each solve's best path to DIR/<stem>.path: a
                    comment on whether a vertex repeats and whether the solve
                    was exact, its cost, and its vertices as the instance file
                    numbers them (the sink of a .sppcc or .vrp is its depot).
                    No path found writes nothing; a file is never overwritten)";

/// What --help adds in a build that reads pricing files.
static constexpr std::string_view kPricingUsage = R"(
This build also reads .json, VRPSolver's pricing problems (vrpsolver-pricing-2),
with the ng sets and the rank-1 cuts of the file (not with --ng), and takes:
  --write-routes DIR  Also write the routes each solve returned (--max-paths)
                  to DIR/<stem>.routes.json, a JSON list of vertex lists
  --bucket-arcs   Keep only the bucket arcs the file lists (VRPSolver's after
                  its fixing): a bucket keeps an arc when it meets one of the
                  arc's load ranges, backward through the mirrored arc's.
                  Without it the list is read and checked only
  --file-step     Take the file's bucket width as the first step
  --symmetric     Takes a .json too, and refuses one with an arc without an
                  arc back at exactly its reduced cost, or a cut's arc memory
                  without the arc back of one in it)";

static void print_usage(std::FILE* out) {
    std::println(out, "{}", kUsage);
    if constexpr (kPricing) {
        std::println(out, "{}", kPricingUsage);
    }
}

static Stage parse_stage(const char* s) {
    if (std::strcmp(s, "heuristic1") == 0) {
        return Stage::Heuristic1;
    }
    if (std::strcmp(s, "heuristic2") == 0) {
        return Stage::Heuristic2;
    }
    if (std::strcmp(s, "exact") == 0) {
        return Stage::Exact;
    }
    std::println(stderr, "Unknown stage: {} (using exact)", s);
    return Stage::Exact;
}

/// Whether all of s is one number of out's type, read into out. Unlike atoi
/// and atof, a malformed or out-of-range value is reported, not read as 0.
template <typename T>
static bool parse_number(std::string_view s, T& out) {
    const auto [end, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && end == s.data() + s.size();
}

static void parse_steps(const char* s, double& s1, double& s2) {
    const std::string_view v(s);
    const std::size_t comma = v.find(',');
    if (comma == std::string_view::npos || !parse_number(v.substr(0, comma), s1) ||
        !parse_number(v.substr(comma + 1), s2)) {
        std::println(stderr, "Invalid steps: {} (expected S1,S2)", s);
        s1 = s2 = 0;
    }
}

static int run_main(int argc, char** argv) {
    Options opts;
    std::vector<std::string> paths;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--version") == 0) {
            std::println("{}", version_line());
            return 0;
        }
        if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            print_usage(stdout);
            return 0;
        }
        if (std::strcmp(argv[i], "--mono") == 0) {
            opts.bidir = false;
        } else if (std::strcmp(argv[i], "--stage") == 0 && i + 1 < argc) {
            opts.stage = parse_stage(argv[++i]);
        } else if (std::strcmp(argv[i], "--ng") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.ng)) {
                std::println(stderr, "Invalid ng: {} (expected an integer)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--dynamic-ng") == 0) {
            opts.dynamic_ng = true;
        } else if (std::strcmp(argv[i], "--dynamic-ng-cutoff") == 0) {
            opts.dynamic_ng_cutoff = true;
        } else if (std::strcmp(argv[i], "--dynamic-ng-paths") == 0 && i + 1 < argc) {
            int n = 0;
            if (!parse_number(argv[++i], n) || n < 0) {
                std::println(stderr, "Invalid dynamic-ng-paths: {} (expected an integer >= 0)",
                             argv[i]);
                return 1;
            }
            opts.dynamic_ng_paths = n;
        } else if (std::strcmp(argv[i], "--dynamic-ng-rounds") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.dynamic_ng_rounds) || opts.dynamic_ng_rounds <= 0) {
                std::println(stderr, "Invalid dynamic-ng-rounds: {} (expected a positive integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--dynamic-ng-seconds") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.dynamic_ng_seconds) ||
                !(opts.dynamic_ng_seconds > 0) || !std::isfinite(opts.dynamic_ng_seconds)) {
                std::println(stderr, "Invalid dynamic-ng-seconds: {} (expected a positive number)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--ng-metric") == 0 && i + 1 < argc) {
            ++i;
            if (std::strcmp(argv[i], "distance") == 0) {
                opts.ng_metric = 1;
            } else if (std::strcmp(argv[i], "cost") == 0) {
                opts.ng_metric = 0;
            } else {
                std::println(stderr, "Unknown ng-metric: {} (use distance|cost)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--steps") == 0 && i + 1 < argc) {
            parse_steps(argv[++i], opts.step1, opts.step2);
        } else if (std::strcmp(argv[i], "--first-resource") == 0 && i + 1 < argc) {
            const std::string_view first = argv[++i];
            if (first != "time" && first != "capacity") {
                std::println(stderr, "Unknown first-resource: {} (use time|capacity)", first);
                return 1;
            }
            opts.capacity_first = first == "capacity";
        } else if (std::strcmp(argv[i], "--xi") == 0 && i + 1 < argc) {
            char* end = nullptr;
            opts.xi = std::strtod(argv[++i], &end);
            if (end == argv[i] || *end != '\0' || !(opts.xi > 0) || !std::isfinite(opts.xi)) {
                std::println(stderr, "Invalid xi: {} (expected a positive number)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--auto-steps") == 0) {
            opts.auto_steps = true;
        } else if (std::strcmp(argv[i], "--acyclic-steps") == 0) {
            opts.acyclic_steps = true;
        } else if (std::strcmp(argv[i], "--no-jump-arcs") == 0) {
            opts.no_jump_arcs = true;
        } else if (std::strcmp(argv[i], "--theta") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.theta)) {
                std::println(stderr, "Invalid theta: {} (expected a number)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--max-paths") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.max_paths)) {
                std::println(stderr, "Invalid max-paths: {} (expected an integer)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--max-scc-labels") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.max_scc_labels) || opts.max_scc_labels <= 0) {
                std::println(stderr, "Invalid max-scc-labels: {} (expected a positive integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--max-label-mib") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.max_label_mib) || opts.max_label_mib <= 0) {
                std::println(stderr, "Invalid max-label-mib: {} (expected a positive integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--max-built-paths") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.max_built_paths) || opts.max_built_paths < 0) {
                std::println(stderr,
                             "Invalid max-built-paths: {} (expected a non-negative integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--max-join-candidates") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.max_join_candidates) ||
                opts.max_join_candidates < 0) {
                std::println(stderr,
                             "Invalid max-join-candidates: {} (expected a non-negative integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--prune-to-built-paths") == 0) {
            opts.prune_to_built_paths = true;
        } else if (std::strcmp(argv[i], "--no-prune-to-built-paths") == 0) {
            opts.prune_to_built_paths = false;
        } else if (std::strcmp(argv[i], "--shared-join-bound") == 0) {
            opts.shared_join_bound = true;
        } else if (std::strcmp(argv[i], "--side-join-bound") == 0) {
            opts.side_join_bound = true;
        } else if (std::strcmp(argv[i], "--no-side-join-bound") == 0) {
            opts.side_join_bound = false;
        } else if (std::strcmp(argv[i], "--arrival-prune") == 0) {
            opts.arrival_prune = true;
        } else if (std::strcmp(argv[i], "--join-skip-extended") == 0) {
            opts.join_skip_extended = true;
        } else if (std::strcmp(argv[i], "--eager-dominance") == 0) {
            opts.eager_dominance = true;
        } else if (std::strcmp(argv[i], "--no-eager-dominance") == 0) {
            opts.eager_dominance = false;
        } else if (std::strcmp(argv[i], "--release-dominated") == 0) {
            opts.release_dominated = true;
        } else if (std::strcmp(argv[i], "--no-release-dominated") == 0) {
            opts.release_dominated = false;
        } else if (std::strcmp(argv[i], "--shrink-label-columns") == 0) {
            opts.shrink_label_columns = true;
        } else if (std::strcmp(argv[i], "--no-shrink-label-columns") == 0) {
            opts.shrink_label_columns = false;
        } else if (std::strcmp(argv[i], "--release-parents") == 0) {
            opts.release_parents = true;
        } else if (std::strcmp(argv[i], "--no-release-parents") == 0) {
            opts.release_parents = false;
        } else if (std::strcmp(argv[i], "--grow-label-blocks") == 0) {
            opts.grow_label_blocks = true;
        } else if (std::strcmp(argv[i], "--no-grow-label-blocks") == 0) {
            opts.grow_label_blocks = false;
        } else if (std::strcmp(argv[i], "--join-dominance") == 0) {
            opts.join_dominance = true;
        } else if (std::strcmp(argv[i], "--balance-midpoint") == 0) {
            opts.balance_midpoint = true;
        } else if (std::strcmp(argv[i], "--completion-prune") == 0) {
            opts.completion_prune = true;
        } else if (std::strcmp(argv[i], "--no-completion-prune") == 0) {
            opts.completion_prune = false;
        } else if (std::strcmp(argv[i], "--early-completion-prune") == 0) {
            opts.early_completion_prune = true;
        } else if (std::strcmp(argv[i], "--no-early-completion-prune") == 0) {
            opts.early_completion_prune = false;
        } else if (std::strcmp(argv[i], "--completion-from-backward") == 0) {
            opts.completion_from_backward = true;
        } else if (std::strcmp(argv[i], "--no-completion-from-backward") == 0) {
            opts.completion_from_backward = false;
        } else if (std::strcmp(argv[i], "--scan-index-from") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.scan_index_from) || opts.scan_index_from < 0) {
                std::println(stderr,
                             "Invalid scan-index-from: {} (expected 0 or a positive integer)",
                             argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--drop-below-midpoint") == 0) {
            opts.drop_below_midpoint = true;
        } else if (std::strcmp(argv[i], "--no-drop-below-midpoint") == 0) {
            opts.drop_below_midpoint = false;
        } else if (std::strcmp(argv[i], "--ng-reachability") == 0) {
            opts.ng_reachability = true;
        } else if (std::strcmp(argv[i], "--concurrent-setup") == 0) {
            opts.concurrent_setup = true;
        } else if (std::strcmp(argv[i], "--no-concurrent-setup") == 0) {
            opts.concurrent_setup = false;
        } else if (std::strcmp(argv[i], "--arc-costs-at-build") == 0) {
            opts.arc_costs_at_build = true;
        } else if (std::strcmp(argv[i], "--no-arc-costs-at-build") == 0) {
            opts.arc_costs_at_build = false;
        } else if (std::strcmp(argv[i], "--scc-c-best") == 0) {
            opts.scc_c_best = true;
        } else if (std::strcmp(argv[i], "--no-scc-c-best") == 0) {
            opts.scc_c_best = false;
        } else if (std::strcmp(argv[i], "--skip-batch-sorts") == 0) {
            opts.skip_batch_sorts = true;
        } else if (std::strcmp(argv[i], "--no-skip-batch-sorts") == 0) {
            opts.skip_batch_sorts = false;
        } else if (std::strcmp(argv[i], "--mid-frac") == 0 && i + 1 < argc) {
            double frac = 0;
            if (!parse_number(argv[++i], frac) || !(frac >= 0) || !(frac < 1)) {
                std::println(stderr, "Invalid mid-frac: {} (expected 0 or a number in (0, 1))",
                             argv[i]);
                return 1;
            }
            opts.mid_frac = frac;
        } else if ((std::strcmp(argv[i], "--fix") == 0 ||
                    std::strcmp(argv[i], "--eliminate") == 0) &&
                   i + 1 < argc) {
            auto& step = std::strcmp(argv[i], "--fix") == 0 ? opts.fix : opts.eliminate;
            double gap = 0;
            if (!parse_number(argv[++i], gap) || !std::isfinite(gap)) {
                std::println(stderr, "Invalid gap: {} (expected a finite number)", argv[i]);
                return 1;
            }
            step = gap;
        } else if (std::strcmp(argv[i], "--eliminate-label-based") == 0) {
            opts.eliminate_label_based = true;
        } else if (std::strcmp(argv[i], "--enumerate") == 0) {
            opts.enumerate = true;
        } else if (std::strcmp(argv[i], "--stats") == 0) {
            opts.stats = true;
        } else if (std::strcmp(argv[i], "--csv") == 0) {
            opts.csv = true;
        } else if (std::strcmp(argv[i], "--timing") == 0) {
            opts.timing = true;
        } else if (std::strcmp(argv[i], "--parallel") == 0) {
            opts.parallel = true;
        } else if (std::strcmp(argv[i], "--no-parallel") == 0) {
            opts.parallel = false;
        } else if (std::strcmp(argv[i], "--no-parallel-bidir") == 0) {
            opts.parallel_bidir = false;
        } else if (std::strcmp(argv[i], "--threads") == 0 && i + 1 < argc) {
            if (!parse_number(argv[++i], opts.threads) || opts.threads <= 0) {
                std::println(stderr, "Invalid threads: {} (expected a positive integer)", argv[i]);
                return 1;
            }
        } else if (std::strcmp(argv[i], "--write-sppg") == 0 && i + 1 < argc) {
            opts.write_sppg_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--write-ng") == 0 && i + 1 < argc) {
            opts.write_ng_dir = argv[++i];
        } else if (std::strcmp(argv[i], "--write-path") == 0 && i + 1 < argc) {
            opts.write_path_dir = argv[++i];
        } else if (kPricing && std::strcmp(argv[i], "--write-routes") == 0 && i + 1 < argc) {
            opts.write_routes_dir = argv[++i];
        } else if (kPricing && std::strcmp(argv[i], "--bucket-arcs") == 0) {
            opts.bucket_arcs = true;
        } else if (kPricing && std::strcmp(argv[i], "--file-step") == 0) {
            opts.file_step = true;
        } else if (std::strcmp(argv[i], "--symmetric") == 0) {
            opts.symmetric = true;
        } else if (std::strcmp(argv[i], "--arrival-join-bound") == 0) {
            opts.arrival_join_bound = true;
        } else if (std::strcmp(argv[i], "--no-arrival-join-bound") == 0) {
            opts.arrival_join_bound = false;
        } else if (std::strcmp(argv[i], "--cross-join") == 0) {
            opts.cross_join = true;
        } else if (std::strcmp(argv[i], "--no-cross-join") == 0) {
            opts.cross_join = false;
        } else if (argv[i][0] == '-') {
            std::println(stderr, "Unknown option: {}", argv[i]);
            return 1;
        } else {
            paths.emplace_back(argv[i]);
        }
    }

    if (opts.xi > 0 && (opts.step1 > 0 || opts.step2 > 0 || opts.auto_steps)) {
        std::println(stderr, "--xi derives the steps: drop --steps and --auto-steps");
        return 1;
    }

    if (opts.file_step &&
        (opts.step1 > 0 || opts.xi > 0 || opts.auto_steps || opts.acyclic_steps)) {
        std::println(stderr,
                     "--file-step sets the first step: give --steps 0,S2 or none, and drop --xi, "
                     "--auto-steps and --acyclic-steps");
        return 1;
    }

    if (opts.acyclic_steps && (opts.step1 > 0 || opts.auto_steps)) {
        std::println(stderr,
                     "--acyclic-steps sets the first step: give --steps 0,S2 or none, and drop "
                     "--auto-steps");
        return 1;
    }

    if (opts.mid_frac.value_or(0) > 0 && !opts.bidir) {
        std::println(stderr, "--mid-frac sets the bidir midpoint: drop --mono");
        return 1;
    }

    if (opts.balance_midpoint && !opts.bidir) {
        std::println(stderr, "--balance-midpoint chooses the bidir midpoint: drop --mono");
        return 1;
    }

    if (opts.symmetric) {
        const double mid = opts.mid_frac.value_or(0.5);
        if (!opts.bidir || opts.acyclic_steps || opts.eliminate_label_based ||
            opts.balance_midpoint || (mid != 0.0 && mid != 0.5)) {
            std::println(stderr,
                         "--symmetric joins forward labels at the middle: drop --mono, "
                         "--acyclic-steps, --eliminate-label-based, --balance-midpoint and a "
                         "--mid-frac other than 0 and 0.5");
            return 1;
        }
    }

    if (opts.cross_join.value_or(false) &&
        (!opts.bidir || opts.join_dominance || opts.balance_midpoint)) {
        std::println(stderr,
                     "--cross-join joins across a fixed midpoint: drop --mono, --join-dominance "
                     "and --balance-midpoint");
        return 1;
    }

    if (opts.eliminate_label_based && !opts.eliminate) {
        std::println(stderr, "--eliminate-label-based says how --eliminate G does: give it");
        return 1;
    }
    if (opts.enumerate && !opts.gap()) {
        std::println(stderr, "--enumerate acts after --fix G or --eliminate G: give one");
        return 1;
    }
    if (opts.fix && opts.eliminate && *opts.fix != *opts.eliminate) {
        std::println(stderr, "--fix and --eliminate act at one gap: give both the same G");
        return 1;
    }
    if (opts.gap() && opts.stage != Stage::Exact) {
        std::println(stderr, "--fix and --eliminate act after an exact solve: drop --stage");
        return 1;
    }
    if ((opts.dynamic_ng_rounds > 0 || opts.dynamic_ng_seconds > 0) && !opts.dynamic_ng) {
        std::println(stderr,
                     "--dynamic-ng-rounds and --dynamic-ng-seconds limit --dynamic-ng: give it");
        return 1;
    }
    if (opts.dynamic_ng_cutoff && !opts.dynamic_ng) {
        std::println(stderr, "--dynamic-ng-cutoff bounds --dynamic-ng's rounds: give it");
        return 1;
    }
    if (opts.dynamic_ng_paths && !opts.dynamic_ng) {
        std::println(stderr, "--dynamic-ng-paths grows --dynamic-ng's sets: give it");
        return 1;
    }
    if (opts.dynamic_ng && opts.stage != Stage::Exact) {
        std::println(stderr, "--dynamic-ng proves its bound by exact solves: drop --stage");
        return 1;
    }
    if (opts.dynamic_ng && opts.ng == 0) {
        std::println(stderr, "--dynamic-ng grows the ng sets: drop --ng 0");
        return 1;
    }
    if (opts.enumerate && opts.max_paths != 0) {
        std::println(stderr, "--enumerate lists every path below the gap: give --max-paths 0");
        return 1;
    }
    if (opts.enumerate && opts.max_built_paths != 0) {
        std::println(stderr, "--enumerate ignores --max-built-paths: leave it out");
        return 1;
    }

    if (paths.empty()) {
        print_usage(stderr);
        return 1;
    }

    std::println(stderr, "{}", version_line());

    if (opts.threads > 1 && !opts.parallel) {
        std::println(stderr, "--threads {} runs in parallel: drop --no-parallel", opts.threads);
        return 1;
    }
    if (opts.threads == 1) {  // one thread is the sequential executor
        opts.parallel = false;
        opts.parallel_bidir = false;
    }

    // Validate: parallel_bidir without parallel executor is meaningless.
    if (!opts.parallel && opts.parallel_bidir) {
        std::println(stderr,
                     "bgspprc: warning: parallel_bidir has no effect without --parallel, "
                     "falling back to sequential");
        opts.parallel_bidir = false;
    }

    // The --threads N pool, for every solve of the run. Its workers start here,
    // so a thread that cannot start fails the run before any solve.
    std::optional<ThreadPool> pool;
    if (opts.threads > 1) {
        pool.emplace(opts.threads);
    }

    // Log effective configuration when --stats is set.
    if (opts.stats) {
        const char* exec_name = "Sequential";
        int n_threads = 1;
        if (pool) {
            exec_name = "ThreadPool";
            n_threads = pool->n_threads();
        } else if (opts.parallel) {
            exec_name = "StdThread";
            n_threads = StdThreadExecutor{}.n_threads();
        }
        const char* bidir_mode = "off";
        if (opts.symmetric) {
            bidir_mode = "symmetric";
        } else if (opts.bidir) {
            bidir_mode = opts.parallel && opts.parallel_bidir ? "parallel" : "sequential";
        }
        std::println(stderr, "bgspprc: executor={}  threads={}  bidir={}", exec_name, n_threads,
                     bidir_mode);
    }

    if (!opts.write_sppg_dir.empty() && !fs::is_directory(opts.write_sppg_dir)) {
        std::println(stderr, "--write-sppg: {} is not a directory", opts.write_sppg_dir);
        return 1;
    }

    if (!opts.write_ng_dir.empty()) {
        if (!opts.write_sppg_dir.empty()) {
            std::println(stderr, "--write-ng and --write-sppg are one conversion each: pick one");
            return 1;
        }
        if (opts.ng <= 0) {
            std::println(stderr, "--write-ng needs --ng K with K > 0");
            return 1;
        }
        if (!fs::is_directory(opts.write_ng_dir)) {
            std::println(stderr, "--write-ng: {} is not a directory", opts.write_ng_dir);
            return 1;
        }
    }

    if (!opts.write_routes_dir.empty() && !fs::is_directory(opts.write_routes_dir)) {
        std::println(stderr, "--write-routes: {} is not a directory", opts.write_routes_dir);
        return 1;
    }

    if (!opts.write_path_dir.empty()) {
        if (!opts.write_sppg_dir.empty() || !opts.write_ng_dir.empty()) {
            std::println(stderr,
                         "--write-path writes a solve's path, and --write-sppg and --write-ng do "
                         "not solve: drop one");
            return 1;
        }
        if (!fs::is_directory(opts.write_path_dir)) {
            std::println(stderr, "--write-path: {} is not a directory", opts.write_path_dir);
            return 1;
        }
    }

    if (opts.csv && opts.write_sppg_dir.empty() && opts.write_ng_dir.empty()) {
        print_csv_header(opts);
    }
    int failed = 0;
    for (auto& p : paths) {
        failed += run_path(p, opts, pool ? &*pool : nullptr);
    }
    return failed > 0 ? 1 : 0;
}

/// f's status. Whatever escapes it (an allocation failure, a reader's or the
/// solver's std::invalid_argument) is reported and is status 1, rather than
/// terminating.
template <typename F>
static int guarded(F f) {
    try {
        return f();
    } catch (const std::exception& e) {
        // Not std::println: it may throw, and nothing may escape main.
        std::fputs("error: ", stderr);
        std::fputs(e.what(), stderr);
        std::fputc('\n', stderr);
    } catch (...) {
        std::fputs("error: unknown exception\n", stderr);
    }
    return 1;
}

// Results stdout did not take are a failure, however the run ended: exit would
// flush them unchecked (#180).
int main(int argc, char** argv) {
    const int status = guarded([&] { return run_main(argc, argv); });
    const int flushed = guarded([] {
        flush_stdout();
        return 0;
    });
    return status != 0 ? status : flushed;
}
