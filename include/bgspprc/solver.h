#pragma once

#include "bucket_graph.h"
#include "executor.h"
#include "path_bounds.h"
#include "problem_view.h"
#include "resource.h"
#include "types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

namespace bgspprc {

/// Top-level solver wrapping BucketGraph with multi-stage control.
template <typename Pack, Executor Exec = SequentialExecutor>
class Solver {
public:
    using Path = BucketGraph<Pack, Exec>::Path;
    using WalkCost = BucketGraph<Pack, Exec>::WalkCost;

    struct Options {
        /// Bucket widths of the one or two main resources; a step <= 0 is
        /// derived from xi (BG2021 §6.3).
        std::array<double, 2> bucket_steps = {0.0, 0.0};
        /// BG2021 §6.3: initial maximum number of buckets per vertex (25 up
        /// to v0.2.0, #224). On a 2D grid, about √ξ per main resource.
        double xi = 100.0;
        /// Label forward and backward and join, rather than forward only. A
        /// problem where an arc consumes a negative amount of the first main
        /// resource, however small, is labelled forward only all the same,
        /// in symmetric mode too (#271): the join needs that resource never
        /// to fall along a path. Put a non-negative resource first to keep
        /// the bidirectional search. Solver::bidirectional() gives the mode
        /// in force.
        bool bidirectional = true;
        /// Use the forward labels as the backward ones; needs source == sink.
        /// A tour and its reverse are one path, returned once in the
        /// orientation whose vertex sequence is lexicographically smaller (#268).
        bool symmetric = false;
        /// Disable jump arcs (for ablation studies).
        bool no_jump_arcs = false;
        /// Concurrent forward and backward labeling (requires a parallel executor).
        bool parallel_bidir = true;
        /// Most paths a solve returns; 0 = unlimited. The initial count:
        /// set_max_paths() changes it between solves (#364).
        int max_paths = 0;
        /// Most paths a solve builds and returns, from all those it found in
        /// cost order; 0 = all (#324). The paths returned are the K cheapest
        /// of those returned without it, in the same order. With max_paths
        /// set too the smaller holds. A tour and its reverse in symmetric
        /// mode count once. Ignored by enumeration (enumerate() or
        /// Stage::Enumerate), whose paths are all wanted. Off by default; a
        /// negative value throws std::invalid_argument. The initial count:
        /// set_max_built_paths() changes it between solves (#327).
        int max_built_paths = 0;
        /// With max_built_paths = K, also prunes the join and the sort to the
        /// K cheapest paths, as max_paths = K does (#332;
        /// BucketGraph::Options::prune_to_built_paths), so a caller that keeps
        /// few of many does not pay for gathering and sorting them all. The
        /// same labelling and the same paths in the same order as without, at
        /// any thread count (#361); path_candidates() counts no more. Unlike
        /// max_paths it leaves enumeration alone, and set_max_built_paths()
        /// changes K. No effect without max_built_paths. On by default (#361).
        bool prune_to_built_paths = true;
        /// Joins a solve gathers before it keeps only the cheapest, 0 = no
        /// bound (#383): it bounds the memory of a join that keeps every path
        /// below theta. Up to it nothing changes. Past it a solve with
        /// max_paths or max_built_paths returns the same paths as without the
        /// bound, and one with neither only the cheapest, 65,536 of them (or
        /// the bound, if smaller; in symmetric mode up to twice as many), with
        /// paths_cut() true if that may leave any out. On a 2D
        /// grid that may find one path many times it may return fewer, and
        /// paths_cut() says so. The same at any thread count. A join takes 40
        /// bytes, a path built from it some 250 more: see
        /// BucketGraph::Options::max_join_candidates. Enumeration does not
        /// read it (max_enum_paths).
        std::size_t max_join_candidates = std::size_t{1} << 24U;
        /// Only paths of reduced cost below theta are returned. The initial
        /// cutoff: set_theta() moves it between solves (#228).
        double theta = -1e-6;
        /// Cap on an enumeration's total labels, per direction
        /// (enumeration_complete()).
        int max_enum_labels = 5000000;
        /// Most paths an enumeration may find, 0 = no cap (#381); solves of
        /// the other stages do not read it. For a caller that wants every path
        /// within the gap or none: with it set, an enumeration that finds more,
        /// or is cut or interrupted in any other way, returns no path and
        /// enumeration_complete() is false. It stops at the cap, in labelling
        /// or in the join, whose memory over all threads the cap then bounds,
        /// and does not join at all once labelling was cut. Exactly this
        /// many paths are still complete. With max_paths set too the smaller is
        /// the cap. A tour and its reverse in symmetric mode count once;
        /// see BucketGraph::Options::max_enum_paths for the paths that may
        /// count twice. A negative value throws std::invalid_argument. The
        /// initial cap: set_max_enum_paths() changes it between solves.
        int max_enum_paths = 0;
        /// Labels one SCC may hold outside enumeration. A solve that reaches it
        /// stops extending there and is no longer exact (exact_complete()).
        int max_scc_labels = 500000;
        /// Bytes the label pools may hold in one solve, 0 = no cap (#230). A
        /// solve that reaches it stops labelling and returns the paths it
        /// has, with memory_cap_hit() and label_cap_hit() set and
        /// exact_complete() false. The grid, the bucket label vectors and
        /// the join come on top: see BucketGraph::Options::max_label_bytes.
        std::size_t max_label_bytes = 0;
        /// With max_paths set (or max_built_paths and
        /// prune_to_built_paths), the join's arc chunks prune by one shared
        /// bound rather than each by its own (#210). The same paths in the
        /// same order; path_candidates() may differ from run to run. No effect in
        /// mono mode, in enumeration (enumerate() or Stage::Enumerate), with a one-thread executor
        /// (the default SequentialExecutor), or where a 2D grid's join keeps every join.
        bool shared_join_bound = false;
        /// Before the join tests a backward bucket's labels, ask the pack's
        /// SideResources and StandardResource whether any of them can join
        /// (#336); same paths. For a pack resource that refuses most joins,
        /// see BucketGraph::Options::side_join_bound. Left unset, on in
        /// bidirectional mode and off in symmetric mode (#347).
        std::optional<bool> side_join_bound = std::nullopt;
        /// Drop a forward label past the midpoint by the backward labels it
        /// could join at the load it arrives with, not by the cheapest at
        /// the vertex (#351): fewer labels, same best cost. Sequential
        /// bidirectional solves only; see BucketGraph::Options::arrival_prune.
        /// In such a solve an unset cross_join is off with it.
        bool arrival_prune = false;
        /// In symmetric mode, skip a label's join across an arc at once when
        /// the cheapest label it could join there is too costly (#349); same
        /// paths. On by default (#367). See
        /// BucketGraph::Options::arrival_join_bound.
        bool arrival_join_bound = true;
        /// The join passes over the extended labels at the head of a forward
        /// bucket once, not once for each arc out of the vertex (#349); same
        /// paths at the same cross_join. No effect in mono mode, or with
        /// cross_join in an exact or enumerating solve: an unset cross_join is
        /// off with it, which may change the paths beside the best one. See
        /// BucketGraph::Options::join_skip_extended.
        bool join_skip_extended = false;
        /// Bidirectional midpoint on the first main resource (#209). A value
        /// in (0, 1) fixes it at min lb + mid_frac * (max ub - min lb) for
        /// every solve; the default 0.5 is the middle of the range (#224).
        /// 0, the default up to v0.2.0, starts it in the middle and moves it
        /// between exact solves to balance the forward and backward labels
        /// (not with balance_midpoint).
        /// Mono ignores it (the CLI refuses --mid-frac with --mono instead),
        /// as does a problem labelled forward only (see bidirectional), and
        /// symmetric mode always takes the middle. Anything else, or a
        /// value but 0 and 0.5 in symmetric mode, throws std::invalid_argument.
        double mid_frac = 0.5;
        /// An exact bidirectional solve chooses its own midpoint while it
        /// labels (#328; BucketGraph::Options::balance_midpoint): the two
        /// directions advance towards each other in steps, the one with less
        /// work first, so neither takes a whole label explosion alone. Same
        /// best cost; mid_frac then sets only the heuristic stages' and
        /// enumeration's midpoint, which with 0 a balanced solve does not
        /// move. No effect in mono or symmetric mode; in bidirectional mode an
        /// unset cross_join is off with it. Off by default.
        bool balance_midpoint = false;
        /// Main resource 0's step a hair under the least consumption of an
        /// arc off the source and sink (#221): the bucket graph then has no
        /// cycle, so labelling sweeps each bucket once (once a step with
        /// balance_midpoint) and no label is dominated after it was
        /// extended. Off by default. Needs
        /// bucket_steps[0] left at 0 and no symmetric mode, and throws
        /// std::invalid_argument where such an arc consumes none; see
        /// BucketGraph::acyclic_step(). Per-vertex steps replace it.
        bool acyclic_steps = false;
        /// Node-wide dominance at insertion (#222): a new label is checked
        /// against every bucket of its vertex that may hold a dominator, and
        /// takes out the labels it dominates in the others, so labels past
        /// the bidirectional midpoint reach the join filtered. Same optimal
        /// costs; the label and dominance counts change, and the paths
        /// returned beside the best one may, usually to fewer. No effect in
        /// enumeration or the first heuristic stage. Left unset it follows
        /// the grid (#226): off with one main resource, and with two
        /// kEagerDominanceOn2d, on since #294; a value set here always wins.
        /// eager_dominance() gives the setting in force.
        std::optional<bool> eager_dominance = std::nullopt;
        /// Without eager dominance, an exact bidirectional or symmetric solve
        /// checks the forward labels past the midpoint against their vertex's
        /// other buckets before the join, which skips the dominated ones
        /// (#321; BucketGraph::Options::join_dominance). Same labelling and
        /// best cost; among equal-cost optima another path may come back, and
        /// the paths beside the best one may be fewer. Off by default.
        bool join_dominance = false;
        /// An exact bidirectional (#357) or symmetric (#333) solve joins across
        /// the arc that crosses the midpoint rather than make the forward
        /// label past it (BucketGraph::Options::cross_join): fewer labels,
        /// same best cost. With max_paths other than 1 the other paths
        /// returned may differ, in symmetric mode usually for the worse; a
        /// complete enumerate() returns the same paths, and one a cap cut
        /// while labelling may return fewer. Turned on, it refuses mono mode,
        /// join_dominance and, in bidirectional mode, balance_midpoint
        /// (std::invalid_argument). Left
        /// unset, on in bidirectional and symmetric mode (#347), but off with
        /// join_dominance or join_skip_extended, and in bidirectional mode
        /// with balance_midpoint, or with arrival_prune unless the two
        /// directions are labelled in parallel; all this in every stage.
        std::optional<bool> cross_join = std::nullopt;
        /// A solve drops each label whose completion bound shows that it
        /// reaches no path below theta, in every mode, at any thread count and
        /// in the heuristic stages too (#318, #371;
        /// BucketGraph::Options::completion_prune). Same best cost in an exact
        /// solve (with a bucket arc filter, see BucketGraph's), fewer labels
        /// when theta is close to it. Elimination and fixing at a gap
        /// over theta then label once more at the gap first. On by default.
        bool completion_prune = true;
        /// Tests completion_prune's bound before a label is built too, from its
        /// parent's cost and the arc's (#374;
        /// BucketGraph::Options::early_completion_prune): fewer labels built
        /// only to be dropped at once, so labels_created() falls. The same
        /// paths from an exact solve, but others beside the best where the
        /// midpoint moves otherwise (balance_midpoint, or a later solve with
        /// mid_frac 0) or the grid is refined at another solve, and with a
        /// bucket arc filter what
        /// completion_prune keeps; a heuristic stage may return others. No
        /// effect without completion_prune, but in label_path_bounds(). On by
        /// default.
        bool early_completion_prune = true;
        /// A bidirectional solve that labels backward first, so on one thread,
        /// holds its forward labels against what the backward labels it then
        /// has leave possible, a tighter bound than completion_prune's from the
        /// arcs alone (#376; BucketGraph::Options::completion_from_backward):
        /// fewer forward labels. The same paths from an exact solve, but for
        /// what early_completion_prune says; a solve a label cap cuts, or a
        /// heuristic stage, may return others. No effect without
        /// completion_prune, in enumeration, in mono or symmetric mode, with
        /// the directions labelled at once or with balance_midpoint, or once a
        /// cap cut the backward side. On by default.
        bool completion_from_backward = true;
        /// The least labels of a bucket that an exact solve keeps a second
        /// time by the size of the ng set, while no rank-1 cut is active: the
        /// test whether a new label is dominated then reads fewer of them
        /// (#369; BucketGraph::Options::scan_index_from). Same labels and
        /// paths, but for the exceptions named there; about twice the memory
        /// for those buckets' label columns, up to about 24% on the peak of the
        /// process where it was measured. 0 turns it off.
        std::size_t scan_index_from = 64;
        /// An exact bidirectional solve drops each backward label below the
        /// midpoint (by more than the join's tolerance) when it is made, as no
        /// join, elimination or fixing needs it (#350; BucketGraph::Options::drop_below_midpoint).
        /// Same best cost, fewer dominance checks; a solve a label cap cuts may return fewer paths
        /// or a costlier best one. No effect in mono or symmetric mode, with mid_frac 0 or with
        /// balance_midpoint. Left unset, on in bidirectional mode with two main
        /// resources and off with one (#347).
        std::optional<bool> drop_below_midpoint = std::nullopt;
        /// In an exact solve, dominance counts a customer the dominated label
        /// can no longer reach within the main resources' windows as visited
        /// by it (#338; BucketGraph::Options::ng_reachability). Fewer labels
        /// where the windows bind, same best cost; among equal-cost optima
        /// another path may come back, and the paths beside the best one may
        /// be fewer. Needs an ng resource. Off by default.
        bool ng_reachability = false;
        /// Gives a label dominance takes out of its bucket before it was
        /// extended back to the label pool (#231), whose next label in that
        /// bucket reuses it. On by default (#242). The same paths, costs and
        /// label counts; the pool holds fewer labels (label_slots()). A solve
        /// max_label_bytes cuts may get further with it, so there they differ.
        bool release_dominated = true;
        /// Compaction gives back a bucket column's spare room when it holds
        /// less than half its capacity (#234;
        /// BucketGraph::Options::shrink_label_columns). On by default (#249).
        /// The same paths, costs and label counts; label_column_bytes()
        /// usually falls.
        bool shrink_label_columns = true;
        /// With release_dominated, also gives back a label out of its bucket
        /// that was extended but has no live child (#240), through a count of
        /// each label's children; freeing a label may free its parent in
        /// turn. The same paths, costs and label counts as release_dominated
        /// alone; fewer label slots. A solve max_label_bytes cuts may get
        /// further with it, so there they differ. Nothing in
        /// Stage::Enumerate, and nothing without release_dominated. On by
        /// default (#248).
        bool release_parents = true;
        /// A bucket's label blocks grow from 8 labels to 64 (#235;
        /// BucketGraph::Options::grow_label_blocks), so a bucket that holds
        /// few labels takes a small block. On by default (#250). The same
        /// paths, costs and label counts; label_pool_bytes() usually falls. A
        /// solve max_label_bytes cuts stops at another point with it, so there
        /// they differ.
        bool grow_label_blocks = true;
        /// Computes the forward and backward SCCs and completion bounds at
        /// once rather than one after the other (#257;
        /// BucketGraph::Options::concurrent_setup). On by default (#367). The
        /// same SCCs, bounds and paths. No effect in mono mode or with the
        /// default SequentialExecutor, and in symmetric mode only on
        /// label_path_bounds() (#372).
        bool concurrent_setup = true;
        /// Lays the bucket arcs at the current costs rather than the base
        /// costs, so the first solve after a build does not rewrite them
        /// (#258; BucketGraph::Options::arc_costs_at_build). Off by default:
        /// it made no measurable difference (#379). The same costs and paths.
        /// Off, build(), adapt_bucket_steps() and reset_elimination() read
        /// only the base costs. On, the reduced costs passed to
        /// update_arc_costs() must be alive there too, and a change made to
        /// them in place after a build is seen only through
        /// update_arc_costs(), not by the next solve.
        bool arc_costs_at_build = false;
        /// Updates the bounds dominance and the join prune by from each SCC's
        /// own buckets rather than from every bucket of its vertices (#339;
        /// BucketGraph::Options::scc_c_best): less work on a grid with many
        /// buckets per vertex. The same labels and paths. Left unset, on (#347).
        std::optional<bool> scc_c_best = std::nullopt;
        /// Sorts the labels made in one extension step only where their order
        /// matters (#352; BucketGraph::Options::skip_batch_sorts). The same
        /// labels and paths, but for the order of ties. Left unset, on (#347).
        std::optional<bool> skip_batch_sorts = std::nullopt;
    };

    /// Standalone: the bucket graph builds and owns the CSR adjacency. The
    /// solver keeps a reference to `problem`, which must outlive it like the
    /// arrays it views: never pass a temporary.
    Solver(const ProblemView& problem, Pack resources, Options opts = {}, Exec executor = {})
        : pv_(problem),
          pack_(std::move(resources)),
          opts_(opts),
          bg_(pv_, pack_, graph_options(opts_), std::move(executor)) {}

    /// Borrows `adjacency`, the CSR adjacency of `problem`'s arcs, and builds
    /// none (#133): it must outlive the solver, unchanged, and so must
    /// `problem` itself, to which the solver keeps a reference. Throws
    /// std::invalid_argument when its vertex or arc count differs from the view's.
    Solver(const ProblemView& problem, AdjacencyView adjacency, Pack resources, Options opts = {},
           Exec executor = {})
        : pv_(problem),
          pack_(std::move(resources)),
          opts_(opts),
          bg_(pv_, adjacency, pack_, graph_options(opts_), std::move(executor)) {}

    /// Whether the bucket graph built its own adjacency rather than borrowing one.
    [[nodiscard]] bool owns_adjacency() const noexcept { return bg_.owns_adjacency(); }

    /// Whether solves label in both directions and join: asked for by
    /// Options::bidirectional or symmetric, and no arc consumes a negative
    /// amount of the first main resource, as the last build() found them
    /// (#271, #277; BucketGraph::bidirectional()).
    [[nodiscard]] bool bidirectional() const noexcept { return bg_.bidirectional(); }

    /// Whether eager dominance is on: Options::eager_dominance when set, else
    /// the grid's default (#226; BucketGraph::eager_dominance()). The
    /// Heuristic1 and Enumerate stages still skip it.
    [[nodiscard]] bool eager_dominance() const noexcept { return bg_.eager_dominance(); }

    /// The settings in force of cross_join, side_join_bound,
    /// drop_below_midpoint, scc_c_best and skip_batch_sorts: as set, else the
    /// default for the mode bidirectional() gives and the number of main
    /// resources (#347; BucketGraph::mode_options()).
    [[nodiscard]] const detail::ModeOptions& mode_options() const noexcept {
        return bg_.mode_options();
    }

    /// Build bucket graph. Call it once, and again after step size changes
    /// or after changing consumptions, windows, arc_base_cost or
    /// resource_nondisposable in the borrowed view, in place or as other
    /// arrays (#277). Other counts, arc ends or terminals need a new Solver;
    /// BucketGraph::build() has the whole contract. Throws
    /// std::invalid_argument for a grid it cannot index, as
    /// BucketGraph::build() does (#161), keeping the grid and what the last
    /// solve proved. Any other throw (std::bad_alloc) leaves exact_complete()
    /// false (#190), and the next solve() builds first when the grid was left
    /// half built. With arc_costs_at_build it reads the costs last passed to
    /// update_arc_costs().
    void build() { rebuild(); }

    /// Fast cost update — O(1), just stores the pointer, which every solve,
    /// elimination and fixing reads, and with Options::arc_costs_at_build
    /// build(), adapt_bucket_steps() and reset_elimination() too: keep the
    /// costs alive for them. Like BucketGraph::update_arc_costs(), it drops
    /// the last solve as proof (#160): exact_complete() is false, and
    /// elimination and fixing do nothing, until the next solve().
    void update_arc_costs(std::span<const double> reduced_costs) {
        bg_.update_arc_costs(reduced_costs.data());
        invalidate_proof();
    }

    /// Keep only the bucket arcs a caller allows, VRPSolver's after its own
    /// fixing for one (#288); std::nullopt keeps them all. Borrowed, and in
    /// force from the next build(), which the next solve() makes first:
    /// BucketGraph::set_bucket_arc_filter() has the whole contract.
    void set_bucket_arc_filter(std::optional<BucketArcFilter> filter) {
        bg_.set_bucket_arc_filter(filter);
        invalidate_proof();
    }
    [[nodiscard]] const std::optional<BucketArcFilter>& bucket_arc_filter() const {
        return bg_.bucket_arc_filter();
    }

    /// The reduced-cost cutoff of the next solve() (#228): it returns the
    /// paths costing below `theta`, and its prunes drop only labels that
    /// cannot reach one. Options::theta is the value a new solver starts
    /// with. Takes effect at the next solve(), without a rebuild, and keeps
    /// what the last solve proved: exact_complete() still describes it, at
    /// the theta it ran with, and so do the bounds elimination and fixing
    /// read. Every gap argument (eliminate_arcs, eliminate_arcs_label_based,
    /// fix_buckets, enumerate) is a cutoff on the same sum of arc costs,
    /// independent of theta: a caller whose path cost is that sum less a
    /// constant (a column generation subproblem's dual) adds the constant to
    /// theta and to each gap alike, and subtracts it from a returned Path's
    /// reduced_cost and from cost_of(), which are the arc sum. A gap above
    /// the theta the last solve pruned at is labelled again first, as before
    /// (BucketGraph::bounds_cover_gap, #116). enumerate() leaves theta as
    /// set. Throws std::invalid_argument for a NaN theta, under which every
    /// solve would return nothing and still be exact_complete().
    void set_theta(double theta) {
        if (std::isnan(theta)) {
            throw std::invalid_argument("Solver::set_theta: theta is NaN");
        }
        opts_.theta = theta;
        bg_.set_theta(theta);
    }

    /// The cutoff the next solve() prices at: Options::theta, or the last set_theta().
    [[nodiscard]] double theta() const noexcept { return opts_.theta; }

    /// Options::max_built_paths of the next solve() (#327), for a caller that
    /// learns how many paths it can use from one solve to the next; 0 = all.
    /// Takes effect at the next solve(), without a rebuild: that returns what
    /// it would had the solver been constructed with `k`. The search does not
    /// read it, so what the last solve proved stays, and enumerate() still
    /// returns every path. A negative value throws std::invalid_argument and
    /// leaves the count as it was.
    void set_max_built_paths(int k) {
        bg_.set_max_built_paths(k);
        opts_.max_built_paths = k;
    }

    /// The count in force: Options::max_built_paths, or the last set_max_built_paths().
    [[nodiscard]] int max_built_paths() const noexcept { return opts_.max_built_paths; }

    /// Options::max_paths of the next solve() or enumerate(), 0 = unlimited
    /// (#364). Takes effect there, without a rebuild: that returns what it
    /// would had the solver been constructed with `k`. What the last solve
    /// proved stays.
    void set_max_paths(int k) {
        bg_.set_max_paths(k);
        opts_.max_paths = k;
    }

    /// The count in force: Options::max_paths, or the last set_max_paths().
    [[nodiscard]] int max_paths() const noexcept { return opts_.max_paths; }

    /// Options::max_enum_paths of the next enumerate(), or solve() in
    /// Stage::Enumerate; 0 = no cap (#381). Takes effect there, without a
    /// rebuild: that returns what it would had the solver been constructed
    /// with `k`. No other solve reads it, and what the last one proved stays.
    /// A negative value throws std::invalid_argument and leaves the cap as it
    /// was.
    void set_max_enum_paths(int k) {
        bg_.set_max_enum_paths(k);
        opts_.max_enum_paths = k;
    }

    /// The cap in force: Options::max_enum_paths, or the last set_max_enum_paths().
    [[nodiscard]] int max_enum_paths() const noexcept { return opts_.max_enum_paths; }

    /// The stop request every labelling polls from now on (#325), e.g. for a
    /// time limit: solve(), enumerate(), label_path_bounds(), and the
    /// labelling elimination and fixing may need first. None unless set, and
    /// none again after set_interrupt({}); kept through every solve and
    /// build(). `Interrupt` (executor.h) has the contract: what its `context`
    /// points to must live as long as a call may poll it, and `poll` may be
    /// called from several of the executor's threads at once.
    ///
    /// The first true stops the whole solve, which returns paths it has, each
    /// as valid as any. interrupted() then says so, exact_complete() is false
    /// and an empty result proves nothing. The next solve is as if the stopped
    /// one had not run: the stage does not advance, none of its bounds or
    /// labels are kept, and its counts do not enter the A+ criterion, while
    /// elimination and fixing done before stay. Its time is in
    /// solve_timings(). One more thing is kept: when an exact solve found no path,
    /// refined the grid and was stopped solving again on it (see solve()),
    /// the finer grid stays, and that call proves nothing either.
    /// label_path_bounds() returns std::nullopt, and an
    /// elimination or fixing whose labelling is stopped does nothing. An
    /// exception from `poll` leaves the call as one from a resource does.
    /// BucketGraph::set_interrupt() says how often it is polled, once in
    /// `poll_every`, and where not.
    void set_interrupt(Interrupt interrupt, std::chrono::steady_clock::duration poll_every =
                                                BucketGraph<Pack, Exec>::kPollInterval) {
        bg_.set_interrupt(interrupt, poll_every);
    }

    /// Solve SPPRC — returns paths of reduced cost below theta().
    /// Runs one stage, current_stage(), and may advance it for the next call:
    /// a new solver starts at Heuristic1, moves to Heuristic2 after a solve
    /// without paths or the 4th one, and then to Exact after a solve without
    /// paths or the 11th one. It never moves to Enumerate by itself. An empty
    /// result of a heuristic stage proves nothing: set_stage(Stage::Exact),
    /// and see exact_complete(). In Exact stage, accumulates dominance stats for BG2021 §6.3 A+
    /// ξ-doubling: on CG convergence (empty exact pricing), checks if finer
    /// buckets would help and retries if so. A finer grid past INT_MAX
    /// buckets is refused (BucketGraph::build(), #161): then there is no
    /// refinement, and the old grid, ξ and steps stay. Nor is there one
    /// while any bucket is fixed or bucket arc eliminated, which a rebuild
    /// would undo (#267): reset_elimination() first allows it again.
    std::vector<Path> solve() {
        forget_last_solve();
        accumulated_timings_.reset();
        bg_.set_stage(stage_);
        auto paths = bg_.solve();
        accumulated_timings_ += bg_.solve_timings();

        // Accumulate stats for A+ criterion during exact pricing, but not of
        // a solve the interrupt stopped, which leaves nothing behind (#325).
        if (stage_ == Stage::Exact && !bg_.interrupted()) {
            total_dom_checks_ += bg_.dominance_checks();
            total_nondom_labels_ += bg_.non_dominated_labels();
            ++exact_pricing_calls_;

            // BG2021 §6.3 A+: on CG convergence (empty exact pricing),
            // check if finer buckets would help. A capped solve proves no
            // convergence.
            if (paths.empty() && bg_.exact_complete() && try_refine_buckets()) {
                bg_.set_stage(stage_);
                paths = bg_.solve();
                accumulated_timings_ += bg_.solve_timings();
                if (!bg_.interrupted()) {
                    total_dom_checks_ += bg_.dominance_checks();
                    total_nondom_labels_ += bg_.non_dominated_labels();
                    ++exact_pricing_calls_;
                }
            }
        }

        exact_complete_ = bg_.exact_complete();
        label_cap_hit_ = bg_.label_cap_hit();
        memory_cap_hit_ = bg_.memory_cap_hit();
        interrupted_ = bg_.interrupted();
        paths_cut_ = bg_.paths_cut();
        if (!interrupted_) {
            update_stage(paths);
        }
        return paths;
    }

    // Elimination and fixing need an exact prior solve at the current costs:
    // an update_arc_costs() since, even passing the same costs, leaves them
    // doing nothing until the next solve (#160). When it pruned below
    // the gap (BucketGraph::bounds_cover_gap), they first label again at the
    // gap (BucketGraph::label_bounds, #116): the per-solve statistics then
    // describe that labelling, save_warm_labels() keeps its labels, and the
    // reduced costs passed to update_arc_costs() must still be alive. A gap
    // labelling that hits max_scc_labels leaves them doing nothing, and is
    // not run again at that gap before the next solve.
    //
    // An elimination or reset_elimination() that throws partway leaves
    // exact_complete() false, and the next solve() first drops all
    // elimination and fixing (#186). A throw in the labelling at the gap
    // leaves the last solve standing.

    /// Arc elimination using optimality gap (bound-based).
    void eliminate_arcs(double theta) {
        cover_gap(theta, false);
        forget_proof_on_throw([&] { bg_.eliminate_arcs(theta); });
    }

    /// Label-based arc elimination (Section 4.2). Tighter but requires prior
    /// solve.
    void eliminate_arcs_label_based(double theta) {
        cover_gap(theta, true);
        forget_proof_on_throw([&] { bg_.eliminate_arcs_label_based(theta); });
    }

    /// Bucket fixing using optimality gap. Returns number of newly fixed buckets.
    int fix_buckets(double theta) {
        cover_gap(theta, false);
        return bg_.fix_buckets(theta);
    }

    /// The bounds elimination and fixing work with, as the last solve or
    /// labelling left them, without labelling (BucketGraph::path_bounds,
    /// #302); std::nullopt when they prove nothing.
    [[nodiscard]] std::optional<PathBounds> path_bounds() { return bg_.path_bounds(); }

    /// Labels both directions over the whole window at `gap` and returns the
    /// least costs per vertex and arc (BucketGraph::label_path_bounds, #302).
    /// Needs no solve before it. The per-solve statistics then describe that
    /// labelling, and the reduced costs passed to update_arc_costs() must
    /// still be alive. exact_complete() stays the last solve's.
    [[nodiscard]] std::optional<PathBounds> label_path_bounds(double gap) {
        // It replaces what cover_gap labelled, at a gap that may be smaller.
        labelled_gap_ = NEG_INF;
        return bg_.label_path_bounds(gap);
    }

    /// Number of fixed buckets.
    [[nodiscard]] int n_fixed_buckets() const { return bg_.n_fixed_buckets(); }

    /// Number of fixed buckets closed to labels of direction dir (#273).
    [[nodiscard]] int n_closed_buckets(Direction dir) const { return bg_.n_closed_buckets(dir); }

    // ── Solve statistics ──

    /// Total bucket count.
    [[nodiscard]] int n_buckets() const { return bg_.n_buckets(); }

    /// Labels allocated by the pool during the last solve.
    [[nodiscard]] int64_t labels_created() const { return bg_.labels_created(); }

    /// Label slots the pools carved during the last solve, summed over the
    /// buckets' arenas (BucketGraph::label_slots()).
    [[nodiscard]] int64_t label_slots() const { return bg_.label_slots(); }

    /// Heap bytes the buckets' label columns hold now, by capacity
    /// (BucketGraph::label_column_bytes()).
    [[nodiscard]] int64_t label_column_bytes() const { return bg_.label_column_bytes(); }

    /// Bytes the label pools hold, from the last solve until the next
    /// (BucketGraph::label_pool_bytes()).
    [[nodiscard]] int64_t label_pool_bytes() const {
        return static_cast<int64_t>(bg_.label_pool_bytes());
    }

    /// Labels the pools were given back during the last solve
    /// (BucketGraph::labels_released()).
    [[nodiscard]] int64_t labels_released() const { return bg_.labels_released(); }

    /// Dominance comparisons performed in the last solve.
    [[nodiscard]] int64_t dominance_checks() const { return bg_.dominance_checks(); }
    [[nodiscard]] int64_t dominance_checks(Direction d) const { return bg_.dominance_checks(d); }

    /// Labels surviving dominance in the last solve.
    [[nodiscard]] int64_t non_dominated_labels() const { return bg_.non_dominated_labels(); }
    [[nodiscard]] int64_t non_dominated_labels(Direction d) const {
        return bg_.non_dominated_labels(d);
    }

    /// Passes over d's SCCs in the last solve's labelling (#221).
    [[nodiscard]] int64_t scc_passes(Direction d) const { return bg_.scc_passes(d); }

    /// Forward labels join_dominance kept out of the last solve's join (#321).
    [[nodiscard]] int64_t join_dominated_labels() const { return bg_.join_dominated_labels(); }

    /// Candidate paths the last solve gathered to sort and build from (#332;
    /// BucketGraph::path_candidates()).
    [[nodiscard]] int64_t path_candidates() const { return bg_.path_candidates(); }

    /// Labels of d dominated after they were extended, in the last solve (#221).
    [[nodiscard]] int64_t dominated_after_extension(Direction d) const {
        return bg_.dominated_after_extension(d);
    }

    /// SCCs of d's bucket graph with more than one bucket, as last built (#221).
    [[nodiscard]] int n_cyclic_sccs(Direction d) const { return bg_.n_cyclic_sccs(d); }

    /// Bucket arcs eliminated since last build.
    [[nodiscard]] int64_t eliminated_bucket_arcs() const { return bg_.eliminated_bucket_arcs(); }

    /// Bucket arcs left (BucketGraph::n_bucket_arcs()).
    [[nodiscard]] int64_t n_bucket_arcs() const { return bg_.n_bucket_arcs(); }

    /// Jump arcs the last elimination made (BucketGraph::n_jump_arcs()).
    [[nodiscard]] int64_t n_jump_arcs() const { return bg_.n_jump_arcs(); }

    /// Size of the compile-time resource state tuple in bytes.
    static constexpr std::size_t label_state_size() { return Pack::label_state_size(); }

    /// Reset all elimination/fixing. With arc_costs_at_build it reads the
    /// costs last passed to update_arc_costs(), as build() does.
    void reset_elimination() {
        forget_proof_on_throw([&] { bg_.reset_elimination(); });
        labelled_gap_ = NEG_INF;
    }

    /// Midpoint control for bidirectional labeling (adaptive with mid_frac 0).
    void reset_midpoint() { bg_.reset_midpoint(); }
    [[nodiscard]] double midpoint() const { return bg_.midpoint(); }
    /// The midpoint the last bidirectional solve labelled with, also one
    /// balance_midpoint chose.
    [[nodiscard]] double labelled_midpoint() const noexcept { return bg_.labelled_midpoint(); }

    /// Access a resource in the pack (for runtime reconfiguration). Call
    /// update_arc_costs() or resources_changed() after reconfiguring it, so
    /// the last solve no longer counts as proof; see BucketGraph::resource().
    template <typename R>
    R& resource() {
        return bg_.template resource<R>();
    }

    /// The pack's resources were reconfigured at the same arc costs (#310):
    /// as update_arc_costs() does, this drops the last solve as proof, so
    /// elimination and fixing do nothing until the next solve(), but it keeps
    /// the costs in force. The grid stays; no build() is needed. Buckets
    /// already fixed and arcs already eliminated stay too, which is sound only
    /// when the change removes paths and admits none (ng sets that grow);
    /// otherwise call reset_elimination() as well.
    void resources_changed() {
        bg_.resources_changed();
        invalidate_proof();
    }

    /// The borrowed view the solver was made over.
    [[nodiscard]] const ProblemView& view() const noexcept { return pv_; }

    /// Reduced and original cost of a source-to-sink walk of arc ids, or
    /// nullopt when infeasible; see BucketGraph::cost_of().
    [[nodiscard]] std::optional<WalkCost> cost_of(std::span<const int> arcs) const {
        return bg_.cost_of(arcs);
    }

    /// False when the last solve() or enumerate() was an enumeration that
    /// threw, was interrupted() or was cut by one of its caps; true otherwise, which says something
    /// only after an enumeration (enumerate(gap), or solve() in Stage::Enumerate): then it returned
    /// every path costing below its bound (the gap, or the theta() in force when it ran: a later
    /// set_theta() changes theta() but not this bound), over the arcs and buckets not eliminated or
    /// fixed. See BucketGraph::enumeration_complete().
    [[nodiscard]] bool enumeration_complete() const { return bg_.enumeration_complete(); }

    /// Whether the last solve() or enumerate() was exact, hit no label
    /// cap and was not interrupted(). Its bound is the theta() in force when it ran (a later
    /// set_theta() changes theta() but not this bound), or `gap` for
    /// enumerate(gap). Exact pricing returns the paths below it that survive dominance (at most
    /// max_paths), not all of them, so an empty result proves no path costs
    /// below it up to the dominance drift (rounding scale since #247; see
    /// BucketGraph::exact_complete(), also for #245), over the arcs and buckets not
    /// eliminated or fixed; only an enumeration lists them all. False after
    /// one that threw (#183), and after build() or update_arc_costs(), until
    /// the next solve. See
    /// BucketGraph::exact_complete().
    [[nodiscard]] bool exact_complete() const { return exact_complete_; }

    /// Whether the last solve() stopped labelling an SCC at
    /// Options::max_scc_labels, or the last enumerate() at
    /// BucketGraph::kEnumSccLabelCap, or reached Options::max_label_bytes
    /// (memory_cap_hit()), with labels left to extend; false after build().
    /// See BucketGraph::label_cap_hit().
    [[nodiscard]] bool label_cap_hit() const { return label_cap_hit_; }

    /// Whether Options::max_label_bytes cut the last solve() or enumerate()
    /// (label_cap_hit() is then true too); false after build(). See
    /// BucketGraph::memory_cap_hit().
    [[nodiscard]] bool memory_cap_hit() const { return memory_cap_hit_; }

    /// Whether the interrupt (set_interrupt) stopped the last solve() or
    /// enumerate(): its paths may miss the best one, and an empty result
    /// proves nothing. False after build(), and after one that threw.
    [[nodiscard]] bool interrupted() const { return interrupted_; }

    /// Whether the last solve() passed Options::max_join_candidates and may
    /// have left out paths below theta that max_paths and max_built_paths ask
    /// for, all of them if neither is set (#383). Those returned are still the
    /// cheapest, and exact_complete() does not go by it. False after build(),
    /// after an enumeration, and after a solve that threw. See
    /// BucketGraph::paths_cut().
    [[nodiscard]] bool paths_cut() const { return paths_cut_; }

    /// Phase timing breakdown accumulated across all solve iterations
    /// (including A+ refinement retries).
    [[nodiscard]] const SolveTimings& solve_timings() const { return accumulated_timings_; }
    /// Phase timing breakdown of the bucket graph's last build (#255), one in
    /// solve() included: an A+ refinement's, or one after a build that threw.
    [[nodiscard]] const BuildTimings& build_timings() const { return bg_.build_timings(); }

    /// Stage management.
    void set_stage(Stage stage) { stage_ = stage; }
    [[nodiscard]] Stage current_stage() const { return stage_; }

    /// Path enumeration within gap; the next solve() prices at theta() again.
    /// With max_enum_paths() set it returns every such path or none
    /// (enumeration_complete()).
    std::vector<Path> enumerate(double gap) {
        // Restores even when solve() throws, or every later solve would price
        // up to the gap (#183).
        struct Restore {
            Solver& solver;
            ~Restore() {
                solver.bg_.set_theta(solver.opts_.theta);
                solver.bg_.set_stage(solver.stage_);
            }
        } restore{*this};
        forget_last_solve();
        bg_.set_stage(Stage::Enumerate);
        bg_.set_theta(gap);
        auto paths = bg_.solve();
        exact_complete_ = bg_.exact_complete();
        label_cap_hit_ = bg_.label_cap_hit();
        memory_cap_hit_ = bg_.memory_cap_hit();
        interrupted_ = bg_.interrupted();
        paths_cut_ = bg_.paths_cut();
        return paths;
    }

    /// Save warm labels for next solve (top fraction by cost). A build() or
    /// an adapt_bucket_steps() that rebuilt since the last solve drops its
    /// labels (#236), and then none are saved: save before those.
    void save_warm_labels(double fraction = 0.7) { bg_.save_warm_labels(fraction); }

    /// Adaptive bucket step sizes. Returns true if steps changed and the grid
    /// was rebuilt; the rebuild throws as build() does (#161, #190): a
    /// refusal, or a std::bad_alloc before the old grid is cleared, keeps
    /// that grid and puts the steps back (#192). With arc_costs_at_build the
    /// rebuild reads the costs last passed to update_arc_costs(), as build()
    /// does.
    bool adapt_bucket_steps(double threshold = 20.0) {
        bool changed = bg_.adapt_bucket_steps(threshold);
        if (changed) {
            rebuild();
        }
        return changed;
    }

    /// Get current bucket steps.
    [[nodiscard]] const std::array<double, 2>& bucket_steps() const { return bg_.bucket_steps(); }

    /// Current ξ (BG2021 §6.3), the nominal bucket count per vertex; see BucketGraph::xi().
    [[nodiscard]] double xi() const { return bg_.xi(); }

    /// Set per-vertex bucket step sizes: one pair per vertex, or none for the
    /// uniform steps (std::invalid_argument otherwise).
    void set_vertex_bucket_steps(std::vector<std::array<double, 2>> steps) {
        bg_.set_vertex_bucket_steps(std::move(steps));
    }

    /// Compute per-vertex steps from minimum inbound arc resource consumption.
    [[nodiscard]] std::vector<std::array<double, 2>> compute_min_inbound_arc_resource(
        int max_buckets = 200) const {
        return bg_.compute_min_inbound_arc_resource(max_buckets);
    }

private:
    /// The last solve was for other costs: cover_gap must not label at the
    /// gap on its say-so.
    void invalidate_proof() {
        exact_complete_ = false;
        labelled_gap_ = NEG_INF;
    }

    /// bg_.build(), with the claims a new grid starts with. A refusal (#161)
    /// keeps bg_'s grid and proof, and so these claims; any other throw has
    /// dropped bg_'s proof, so they go too (#190). Every rebuild outside
    /// solve() goes through here; solve() has dropped the claims before its
    /// refinement calls bg_.build() itself (try_refine_buckets).
    void rebuild() {
        try {
            bg_.build();
        } catch (const std::invalid_argument&) {
            throw;
        } catch (...) {
            invalidate_proof();
            label_cap_hit_ = false;  // reports the last solve, which the grid no longer has
            memory_cap_hit_ = false;
            interrupted_ = false;
            paths_cut_ = false;
            throw;
        }
        exact_complete_ = false;
        label_cap_hit_ = false;
        memory_cap_hit_ = false;
        interrupted_ = false;
        paths_cut_ = false;
        labelled_gap_ = NEG_INF;
    }

    /// Runs a change to bg_'s arcs; one that throws has dropped bg_'s proof (#186).
    template <typename F>
    void forget_proof_on_throw(F change) {
        try {
            change();
        } catch (...) {
            invalidate_proof();
            throw;
        }
    }

    /// Before a new solve, so that one that throws leaves no claim of the
    /// solve before it (#183).
    void forget_last_solve() {
        invalidate_proof();
        label_cap_hit_ = false;
        memory_cap_hit_ = false;
        interrupted_ = false;
        paths_cut_ = false;
    }

    /// Label at `gap` when the last solve was exact but its bounds do not
    /// cover the gap, so elimination and fixing there keep every path below it.
    void cover_gap(double gap, bool label_based) {
        if (exact_complete_ && gap > labelled_gap_ && !bg_.bounds_cover_gap(gap, label_based)) {
            labelled_gap_ = NEG_INF;  // a throw takes an earlier labelling's bounds with it
            bg_.label_bounds(gap);
            if (!bg_.interrupted()) {  // else the next call labels again (#325)
                labelled_gap_ = gap;
            }
        }
    }

    /// BG2021 §6.3 A+: check if ξ should be doubled.
    /// Returns true if bucket graph was rebuilt with finer steps.
    bool try_refine_buckets() {
        if (exact_pricing_calls_ == 0) {
            return false;
        }

        double avg_ratio =
            static_cast<double>(total_dom_checks_) / std::max(total_nondom_labels_, int64_t{1});

        // Reset accumulators for next convergence cycle
        total_dom_checks_ = 0;
        total_nondom_labels_ = 0;
        exact_pricing_calls_ = 0;

        // A rebuild would drop the fixing and elimination in force, and the
        // solve again would then run on the whole graph (#267). Refining
        // only speeds up later rounds, so it waits for reset_elimination().
        if (bg_.n_fixed_buckets() > 0 || bg_.eliminated_bucket_arcs() > 0) {
            return false;
        }

        // The arcs are counted last: in symmetric mode that takes a pass, and
        // with a caller's filter lays the backward side, whose jump arcs
        // count too (#372).
        const auto arcs_per_vertex = [this] {
            bg_.lay_filtered_backward();
            return static_cast<double>(bg_.non_fixed_arc_count()) / pv_.n_vertices;
        };
        if (avg_ratio > 500.0 && arcs_per_vertex() < 10000.0) {
            bg_.double_xi();
            try {
                bg_.build();
            } catch (const std::invalid_argument&) {
                // The finer grid exceeds INT_MAX buckets (#161): the build
                // kept the grid and put ξ and the steps back, so there is no
                // refinement and this convergence stands.
                return false;
            }
            return true;
        }
        return false;
    }

    static BucketGraph<Pack, Exec>::Options graph_options(const Options& o) {
        return {
            .bucket_steps = o.bucket_steps,
            .xi = o.xi,
            .max_paths = o.max_paths,
            .max_built_paths = o.max_built_paths,
            .prune_to_built_paths = o.prune_to_built_paths,
            .max_join_candidates = o.max_join_candidates,
            .theta = o.theta,
            .bidirectional = o.bidirectional,
            .symmetric = o.symmetric,
            .no_jump_arcs = o.no_jump_arcs,
            .parallel_bidir = o.parallel_bidir,
            .stage = Stage::Exact,
            .max_enum_labels = o.max_enum_labels,
            .max_enum_paths = o.max_enum_paths,
            .max_scc_labels = o.max_scc_labels,
            .max_label_bytes = o.max_label_bytes,
            .shared_join_bound = o.shared_join_bound,
            .side_join_bound = o.side_join_bound,
            .arrival_prune = o.arrival_prune,
            .arrival_join_bound = o.arrival_join_bound,
            .join_skip_extended = o.join_skip_extended,
            .mid_frac = o.mid_frac,
            .balance_midpoint = o.balance_midpoint,
            .acyclic_steps = o.acyclic_steps,
            .eager_dominance = o.eager_dominance,
            .join_dominance = o.join_dominance,
            .cross_join = o.cross_join,
            .completion_prune = o.completion_prune,
            .early_completion_prune = o.early_completion_prune,
            .completion_from_backward = o.completion_from_backward,
            .scan_index_from = o.scan_index_from,
            .drop_below_midpoint = o.drop_below_midpoint,
            .ng_reachability = o.ng_reachability,
            .release_dominated = o.release_dominated,
            .shrink_label_columns = o.shrink_label_columns,
            .release_parents = o.release_parents,
            .grow_label_blocks = o.grow_label_blocks,
            .concurrent_setup = o.concurrent_setup,
            .arc_costs_at_build = o.arc_costs_at_build,
            .scc_c_best = o.scc_c_best,
            .skip_batch_sorts = o.skip_batch_sorts,
        };
    }

    void update_stage(const std::vector<Path>& paths) {
        ++iteration_;

        if (stage_ == Stage::Heuristic1) {
            // Move to Heuristic2 if no neg-cost paths found or after 3 iters
            if (paths.empty() || iteration_ > 3) {
                stage_ = Stage::Heuristic2;
                iteration_ = 0;
            }
        } else if (stage_ == Stage::Heuristic2) {
            // Move to Exact if no neg-cost paths found or after 10 iters
            if (paths.empty() || iteration_ > 10) {
                stage_ = Stage::Exact;
            }
        }
    }

    const ProblemView& pv_;
    Pack pack_;
    Options opts_;
    BucketGraph<Pack, Exec> bg_;
    Stage stage_ = Stage::Heuristic1;
    int iteration_ = 0;

    // BG2021 §6.3 A+: accumulated stats across exact pricing calls
    int64_t total_dom_checks_ = 0;
    int64_t total_nondom_labels_ = 0;
    int exact_pricing_calls_ = 0;

    // exact_complete() and label_cap_hit() of the last solve() or enumerate(),
    // which the labelling behind elimination and fixing (cover_gap) leaves as
    // they were; update_arc_costs() clears exact_complete_ (#160).
    bool exact_complete_ = false;
    bool label_cap_hit_ = false;
    bool memory_cap_hit_ = false;
    bool paths_cut_ = false;
    bool interrupted_ = false;
    // Largest gap cover_gap labelled at since the last solve, enumerate,
    // build, reset_elimination or update_arc_costs; NEG_INF when none.
    double labelled_gap_ = NEG_INF;

    // Accumulated timings across solve iterations (including A+ retries)
    SolveTimings accumulated_timings_;
};

}  // namespace bgspprc
