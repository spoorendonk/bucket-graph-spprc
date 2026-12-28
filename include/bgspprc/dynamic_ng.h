#pragma once

#include "executor.h"
#include "problem_view.h"
#include "resource.h"
#include "resources/ng_path.h"
#include "resources/ng_set.h"
#include "solver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

namespace bgspprc {

/// Growing ng sets: the dynamic ng-path relaxation of Roberti and Mingozzi
/// (2014, "Dynamic ng-path relaxation for the delivery man problem",
/// Transportation Science 48(3)), #310. An ng-path optimum is a lower bound
/// on the elementary one, and an optimum that is elementary is the
/// elementary optimum. So solve, and while the best path has a cycle
/// v … v, add v to the ng set of every vertex strictly inside it, which
/// forbids that cycle, and solve again.

/// The entries of one ng set an ng resource keeps: NgPathResource the first
/// kMaxNgNeighbors, NgSetResource<W> all of them (a view has at most
/// 64·W vertices). 0 for any other type: no ng resource the loop can grow.
template <typename R>
inline constexpr int kNgSetCapacity = 0;
template <>
inline constexpr int kNgSetCapacity<NgPathResource> = kMaxNgNeighbors;
template <std::size_t W>
inline constexpr int kNgSetCapacity<NgSetResource<W>> = NgSetData<W>::kMaxVertices;

namespace detail {

template <typename... Rs>
struct FirstGrowableNg {
    using type = void;
};

template <typename R, typename... Rs>
struct FirstGrowableNg<R, Rs...> {
    using type =
        std::conditional_t<(kNgSetCapacity<R> > 0), R, typename FirstGrowableNg<Rs...>::type>;
};

template <typename Pack>
struct GrowableNg {
    using type = void;
};

template <typename... Rs>
struct GrowableNg<ResourcePack<Rs...>> {
    using type = FirstGrowableNg<Rs...>::type;
};

}  // namespace detail

/// The pack's first owning ng resource (NgPathResource or NgSetResource<W>),
/// or void when it has none. A borrowing view (NgPathView, NgSetView) is not
/// one: its data is the caller's to change.
template <typename Pack>
using growable_ng_t = detail::GrowableNg<Pack>::type;

/// Calls f(v, inner) for each cycle of a walk's vertices: each two visits of
/// one vertex v with no visit of v between, `inner` the vertices strictly
/// between them (empty for a loop v v). A tour's return to its first vertex
/// (symmetric mode's depot, front == back) closes no cycle. Negative ids are
/// skipped.
template <typename F>
void for_each_ng_cycle(std::span<const int> vertices, F&& f) {
    std::size_t end = vertices.size();
    if (end >= 2 && vertices.front() == vertices.back()) {
        --end;
    }
    int max_v = -1;
    for (std::size_t i = 0; i < end; ++i) {
        max_v = std::max(max_v, vertices[i]);
    }
    std::vector<std::ptrdiff_t> last(static_cast<std::size_t>(max_v + 1), -1);
    for (std::size_t i = 0; i < end; ++i) {
        const int v = vertices[i];
        if (v < 0) {
            continue;
        }
        const std::ptrdiff_t prev = last[static_cast<std::size_t>(v)];
        if (prev >= 0) {
            const auto first = static_cast<std::size_t>(prev) + 1;
            f(v, vertices.subspan(first, i - first));
        }
        last[static_cast<std::size_t>(v)] = static_cast<std::ptrdiff_t>(i);
    }
}

/// Whether a walk visits no vertex twice, a tour's return to its first
/// vertex aside (for_each_ng_cycle).
[[nodiscard]] inline bool is_elementary(std::span<const int> vertices) {
    bool elementary = true;
    for_each_ng_cycle(vertices,
                      [&](int /*v*/, std::span<const int> /*inner*/) { elementary = false; });
    return elementary;
}

/// What grow_ng_sets did with a walk's cycles.
struct NgGrowth {
    int added = 0;          // entries added to the sets
    int unforbiddable = 0;  // cycles no room in a set could forbid
};

/// For each cycle v … v of the walk (for_each_ng_cycle), adds v to the ng
/// set of every vertex strictly inside it, or to v's own set for a loop
/// v v, so that an ng resource over the sets refuses the cycle: v then
/// stays in the memory along the cycle and is refused on its return. Only a
/// set's first `capacity` entries (kNgSetCapacity) count, as NgPathResource
/// ignores the rest, so a cycle that needs v in a set holding `capacity`
/// entries without it is left as it is and counted unforbiddable. The sets
/// are grown to cover the walk's vertices; a negative id has no set.
inline NgGrowth grow_ng_sets(std::vector<std::vector<int>>& sets, std::span<const int> vertices,
                             int capacity) {
    NgGrowth g;
    const auto holds = [&](int u, int v) {
        const auto& set = sets[static_cast<std::size_t>(u)];
        const auto n = std::min(set.size(), static_cast<std::size_t>(std::max(capacity, 0)));
        return std::ranges::find(set.begin(), set.begin() + static_cast<std::ptrdiff_t>(n), v) !=
               set.begin() + static_cast<std::ptrdiff_t>(n);
    };
    for_each_ng_cycle(vertices, [&](int v, std::span<const int> inner) {
        const std::span<const int> keep = inner.empty() ? std::span<const int>(&v, 1) : inner;
        for (int u : keep) {
            if (u >= 0 && static_cast<std::size_t>(u) >= sets.size()) {
                sets.resize(static_cast<std::size_t>(u) + 1);
            }
        }
        const bool room = std::ranges::all_of(keep, [&](int u) {
            return u < 0 || holds(u, v) ||
                   std::cmp_less(sets[static_cast<std::size_t>(u)].size(), capacity);
        });
        if (!room) {
            ++g.unforbiddable;
            return;
        }
        for (int u : keep) {
            if (u >= 0 && !holds(u, v)) {
                sets[static_cast<std::size_t>(u)].push_back(v);
                ++g.added;
            }
        }
    });
    return g;
}

/// Why solve_dynamic_ng stopped.
enum class DynamicNgStatus : std::uint8_t {
    Elementary,    // the best path is elementary: the elementary optimum
    NoPath,        // no path below theta, so no elementary one either
    CannotForbid,  // no cycle of the best (cyclic) path has room in its sets
    RoundLimit,    // DynamicNgOptions::max_rounds solves, the best still cyclic
    TimeLimit,     // DynamicNgOptions::time_limit_seconds passed, the best still cyclic
    Interrupted,   // Solver::set_interrupt()'s interrupt stopped a solve: proves nothing
};

struct DynamicNgOptions {
    int max_rounds = 0;               // > 0: at most this many solves; else no limit
    double time_limit_seconds = 0.0;  // > 0: no new round after this long; else no limit
    /// Solve each round at theta just above the cheapest elementary path known
    /// so far (#337), never above the solver's own theta. That path comes from
    /// a Heuristic1 solve before the first round, over ng sets filled up to
    /// their capacity, and from each round: an elementary path it returned, or
    /// its best path with the repeated vertices cut out, repriced. A round that
    /// proves nothing is cheaper ends the loop with that path (Elementary).
    /// Same optimum, fewer labels a round, as the completion bounds prune at
    /// theta (Solver::Options::completion_prune, on by default). It gives up
    /// every path costing more than that bound, so with max_paths other than 1 fewer paths come
    /// back, the best among them. Stage::Exact only; at another stage it does nothing.
    bool elementary_cutoff = false;
    /// > 0: each round asks the solver for this many paths and grows the sets
    /// by the cycles of them all, though the caller gets no more than the
    /// solver's max_paths and max_built_paths allow (#364). 0 turns it off: a
    /// round then learns from the paths the caller would get alone, the best
    /// one at max_paths = 1. Fewer rounds over larger sets, same optimum;
    /// which of equal-cost paths come back may differ. No effect where the
    /// solver returns as many paths anyway, nor at Stage::Enumerate, whose
    /// max_paths cuts the labelling. Sets that fill up sooner
    /// (kNgSetCapacity) may end in CannotForbid where fewer would not.
    int grow_paths = 100;
};

template <typename Path>
struct DynamicNgResult {
    std::vector<Path> paths;  // the last solve's, or the elementary path that bounded it
    DynamicNgStatus status = DynamicNgStatus::NoPath;
    int rounds = 0;         // solves run, elementary_cutoff's heuristic one aside
    int entries_added = 0;  // entries the rounds added to the sets
    double theta = 0.0;     // the cutoff the last solve ran at
};

/// Replaces the pack's ng resource (growable_ng_t) with one over `sets` on
/// the solver's view, keeping the grid, and drops the last solve as proof.
/// Fixed buckets and eliminated arcs stay (Solver::resources_changed()), so
/// each new set must hold the one it replaces; otherwise call
/// reset_elimination() as well.
template <typename Pack, Executor Exec>
void set_ng_sets(Solver<Pack, Exec>& solver, const std::vector<std::vector<int>>& sets) {
    using R = growable_ng_t<Pack>;
    static_assert(!std::is_void_v<R>,
                  "set_ng_sets: the pack has no NgPathResource or NgSetResource");
    const ProblemView& pv = solver.view();
    solver.template resource<R>() = R(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets);
    solver.resources_changed();
}

namespace detail {

/// Each set, then every other vertex up to the capacity: the strongest sets
/// an ng resource takes. When the capacity covers the view, all its paths are
/// elementary.
inline std::vector<std::vector<int>> fill_ng_sets(std::vector<std::vector<int>> sets,
                                                  int n_vertices, int capacity) {
    const auto cap = static_cast<std::size_t>(std::min(n_vertices, capacity));
    std::vector<char> in(static_cast<std::size_t>(n_vertices));
    for (auto& set : sets) {
        std::ranges::fill(in, 0);
        for (const int v : set) {
            if (v >= 0 && v < n_vertices) {
                in[static_cast<std::size_t>(v)] = 1;
            }
        }
        for (int v = 0; v < n_vertices && set.size() < cap; ++v) {
            if (in[static_cast<std::size_t>(v)] == 0) {
                set.push_back(v);
            }
        }
    }
    return sets;
}

/// The path with one visit kept of each vertex between its ends, the first or
/// the last, and none of the ends' own vertices there, repriced by cost_of(); nullopt when an arc
/// it then needs is missing or the walk is infeasible (a cut may break a window without the
/// triangle inequality). Of parallel arcs over a cut it takes the one of least
/// base cost, which need not be the cheapest at the reduced costs: the walk is
/// a bound either way.
template <typename Pack, Executor Exec>
std::optional<typename Solver<Pack, Exec>::Path> cut_cycles(
    const Solver<Pack, Exec>& solver, const typename Solver<Pack, Exec>::Path& path,
    bool keep_first) {
    const ProblemView& pv = solver.view();
    const std::size_t last = path.arcs.size();  // vertices[last] is the path's end
    if (last == 0 || path.vertices.size() != last + 1) {
        return std::nullopt;
    }
    std::vector<char> seen(static_cast<std::size_t>(pv.n_vertices), 0);
    seen[static_cast<std::size_t>(path.vertices[0])] = 1;
    seen[static_cast<std::size_t>(path.vertices[last])] = 1;
    std::vector<std::size_t> keep;  // positions between the ends
    for (std::size_t k = 1; k < last; ++k) {
        const std::size_t i = keep_first ? k : last - k;
        char& on = seen[static_cast<std::size_t>(path.vertices[i])];
        if (on == 0) {
            on = 1;
            keep.push_back(i);
        }
    }
    if (!keep_first) {
        std::ranges::reverse(keep);
    }
    keep.push_back(last);

    typename Solver<Pack, Exec>::Path out{};
    out.vertices.push_back(path.vertices[0]);
    std::size_t prev = 0;
    for (const std::size_t i : keep) {
        int arc = path.arcs[i - 1];
        if (i != prev + 1) {
            arc = -1;
            for (int a = 0; a < pv.n_arcs; ++a) {
                if (pv.arc_from[a] == path.vertices[prev] && pv.arc_to[a] == path.vertices[i] &&
                    (arc < 0 || pv.arc_base_cost[a] < pv.arc_base_cost[arc])) {
                    arc = a;
                }
            }
            if (arc < 0) {
                return std::nullopt;
            }
        }
        out.arcs.push_back(arc);
        out.vertices.push_back(path.vertices[i]);
        prev = i;
    }
    const auto cost = solver.cost_of(out.arcs);
    if (!cost) {
        return std::nullopt;
    }
    out.reduced_cost = cost->reduced_cost;
    out.original_cost = cost->original_cost;
    return out;
}

/// The cheapest elementary path solve_dynamic_ng has seen below theta
/// (DynamicNgOptions::elementary_cutoff), and the cutoff it gives.
template <typename Pack, Executor Exec>
class ElementaryBound {
public:
    using Path = Solver<Pack, Exec>::Path;

    explicit ElementaryBound(double theta) : theta_(theta) {}

    /// Takes what a solve returned, cheapest first.
    void offer(const Solver<Pack, Exec>& solver, const std::vector<Path>& paths) {
        const auto it =
            std::ranges::find_if(paths, [](const Path& p) { return is_elementary(p.vertices); });
        if (it != paths.end()) {
            take(*it);
        }
        // A cut path may use bucket arcs the caller's filter leaves out.
        if (!paths.empty() && it != paths.begin() && !solver.bucket_arc_filter()) {
            for (const bool keep_first : {true, false}) {
                if (auto cut = cut_cycles(solver, paths[0], keep_first)) {
                    take(*cut);
                }
            }
        }
    }

    [[nodiscard]] const std::optional<Path>& path() const { return path_; }

    /// Just above the path's cost, by more than the rounding two directions'
    /// sums differ by, so that a solve returns a path of that cost.
    [[nodiscard]] double cutoff() const {
        if (!path_) {
            return theta_;
        }
        const double c = path_->reduced_cost;
        return std::min(theta_, c + 1e-9 * std::max(1.0, std::abs(c)));
    }

private:
    void take(const Path& p) {
        if (p.reduced_cost < (path_ ? path_->reduced_cost : theta_)) {
            path_ = p;
        }
    }

    double theta_;
    std::optional<Path> path_;
};

/// `own` paths at most, 0 (or less) all of them, raised to `wanted`.
[[nodiscard]] constexpr int raised_limit(int own, int wanted) {
    return own > 0 ? std::max(own, wanted) : own;
}

/// One solve that returns up to `wanted` paths where max_paths or
/// max_built_paths allows fewer (DynamicNgOptions::grow_paths), both put back
/// after it, a throw included.
template <typename Pack, Executor Exec>
std::vector<typename Solver<Pack, Exec>::Path> solve_for(Solver<Pack, Exec>& solver, int wanted) {
    if (solver.current_stage() == Stage::Enumerate) {
        return solver.solve();
    }
    const int own = solver.max_paths();
    const int own_built = solver.max_built_paths();
    const auto put_back = [&] {
        solver.set_max_paths(own);
        solver.set_max_built_paths(own_built);
    };
    solver.set_max_paths(raised_limit(own, wanted));
    solver.set_max_built_paths(raised_limit(own_built, wanted));
    try {
        auto paths = solver.solve();
        put_back();
        return paths;
    } catch (...) {
        put_back();
        throw;
    }
}

/// Drops the paths past those the solver's own max_paths and max_built_paths
/// allow, which solve_for() may have added at the end.
template <typename Pack, Executor Exec>
void keep_own_count(const Solver<Pack, Exec>& solver,
                    std::vector<typename Solver<Pack, Exec>::Path>& paths) {
    if (solver.current_stage() == Stage::Enumerate) {
        return;
    }
    for (const int own : {solver.max_paths(), solver.max_built_paths()}) {
        if (own > 0 && std::cmp_greater(paths.size(), own)) {
            paths.resize(static_cast<std::size_t>(own));
        }
    }
}

/// Whether a cheapest path of a solve's (cheapest first, not empty) is
/// elementary: the first of those is moved to the front, past the cyclic ones
/// it ties with, whose cost it proves the elementary optimum.
template <typename Path>
bool elementary_first(std::vector<Path>& paths) {
    const double best = paths[0].reduced_cost;
    const auto it = std::ranges::find_if(paths, [best](const Path& p) {
        return p.reduced_cost <= best && is_elementary(p.vertices);
    });
    if (it == paths.end()) {
        return false;
    }
    std::rotate(paths.begin(), it, it + 1);
    return true;
}

/// One solve_for() at `theta`, the solver's own put back after it, a throw included.
template <typename Pack, Executor Exec>
std::vector<typename Solver<Pack, Exec>::Path> solve_below(Solver<Pack, Exec>& solver, double theta,
                                                           int wanted) {
    const double own = solver.theta();
    solver.set_theta(theta);
    try {
        auto paths = solve_for(solver, wanted);
        solver.set_theta(own);
        return paths;
    } catch (...) {
        solver.set_theta(own);
        throw;
    }
}

/// One Heuristic1 solve_for() over `sets` filled up to the capacity (fill_ng_sets),
/// the solver's stage and ng resource put back after it, a throw included.
template <typename Pack, Executor Exec>
std::vector<typename Solver<Pack, Exec>::Path> solve_filled(
    Solver<Pack, Exec>& solver, const std::vector<std::vector<int>>& sets, int wanted) {
    using R = growable_ng_t<Pack>;
    const ProblemView& pv = solver.view();
    const Stage own = solver.current_stage();
    R ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to,
         fill_ng_sets(sets, pv.n_vertices, kNgSetCapacity<R>));
    const auto exchange = [&](Stage stage) {
        std::swap(solver.template resource<R>(), ng);
        solver.resources_changed();
        solver.set_stage(stage);
    };
    exchange(Stage::Heuristic1);
    try {
        auto paths = solve_for(solver, wanted);
        exchange(own);
        return paths;
    } catch (...) {
        exchange(own);
        throw;
    }
}

}  // namespace detail

/// Solve with growing ng sets (#310). Puts `sets` in the pack's ng resource
/// (set_ng_sets), then solves, at the stage the solver is at, until the best
/// path returned is elementary: after a solve whose best path has a cycle,
/// grow_ng_sets adds the entries that forbid the cycles of every path
/// that solve found, DynamicNgOptions::grow_paths of them where the solver
/// returns fewer, and solves again, with no rebuild of the grid. `sets` is
/// left as the last solve used them.
///
/// It stops on the first of: an elementary best path (Elementary; one that
/// ties with a cyclic best path counts, and comes back first), none (NoPath), a best path none of
/// whose cycles a set has room to forbid (CannotForbid: NgPathResource keeps kMaxNgNeighbors
/// entries a set, so the same path would come back; one forbidden cycle refuses the path), and a
/// round or time limit (DynamicNgOptions);
/// a round, once started, runs to its end, unless the solver's interrupt stops
/// it (Interrupted: the paths are the stopped solve's, or the elementary path
/// known before it when it found none). Only Elementary and NoPath are
/// the elementary answer, and only when the last solve was exact
/// (Solver::exact_complete()); otherwise the best cost is a lower bound on
/// the elementary optimum, if that solve was exact, and no bound if not.
/// Every round runs at the stage the solver was at, which it is left at.
///
/// With DynamicNgOptions::elementary_cutoff the rounds run at a lower theta,
/// DynamicNgResult::theta the last one's, which is what exact_complete() then
/// speaks for; the solver keeps its own theta. Elimination or fixing at a gap
/// above it labels again first, as after any such solve (Solver::set_theta()).
/// After a throw the solver is at its own theta, stage and path limits, and
/// the pack holds `sets`.
template <typename Pack, Executor Exec>
DynamicNgResult<typename Solver<Pack, Exec>::Path> solve_dynamic_ng(
    Solver<Pack, Exec>& solver, std::vector<std::vector<int>>& sets,
    const DynamicNgOptions& opts = {}) {
    using R = growable_ng_t<Pack>;
    static_assert(!std::is_void_v<R>,
                  "solve_dynamic_ng: the pack has no NgPathResource or NgSetResource");
    constexpr int kCapacity = kNgSetCapacity<R>;
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const Stage stage = solver.current_stage();

    if (std::cmp_less(sets.size(), solver.view().n_vertices)) {
        sets.resize(static_cast<std::size_t>(solver.view().n_vertices));
    }

    const bool cutoff = opts.elementary_cutoff && stage == Stage::Exact;
    detail::ElementaryBound<Pack, Exec> bound(solver.theta());
    set_ng_sets(solver, sets);
    if (cutoff) {
        bound.offer(solver, detail::solve_filled(solver, sets, opts.grow_paths));
    }

    DynamicNgResult<typename Solver<Pack, Exec>::Path> res;
    // A stop is final, whatever the interrupt would say to the next solve.
    const auto stopped = [&] {
        if (!solver.interrupted()) {
            return false;
        }
        if (res.paths.empty() && bound.path()) {
            res.paths.assign(1, *bound.path());
        }
        res.status = DynamicNgStatus::Interrupted;
        return true;
    };
    if (cutoff && stopped()) {
        res.theta = bound.cutoff();
        return res;
    }
    for (;;) {
        solver.set_stage(stage);
        res.theta = bound.cutoff();
        res.paths = bound.path() ? detail::solve_below(solver, res.theta, opts.grow_paths)
                                 : detail::solve_for(solver, opts.grow_paths);
        ++res.rounds;
        if (stopped()) {
            break;
        }
        // The ng optimum is a lower bound: one that is no less than the
        // elementary path at hand proves that path optimal.
        if (bound.path() && (res.paths.empty() ||
                             (solver.exact_complete() && !is_elementary(res.paths[0].vertices) &&
                              res.paths[0].reduced_cost >= bound.path()->reduced_cost))) {
            res.paths.assign(1, *bound.path());
            res.status = DynamicNgStatus::Elementary;
            break;
        }
        if (res.paths.empty()) {
            res.status = DynamicNgStatus::NoPath;
            break;
        }
        if (detail::elementary_first(res.paths)) {
            res.status = DynamicNgStatus::Elementary;
            break;
        }
        auto grown = sets;
        NgGrowth g = grow_ng_sets(grown, res.paths[0].vertices, kCapacity);
        if (g.added == 0) {
            res.status = DynamicNgStatus::CannotForbid;
            break;
        }
        for (std::size_t k = 1; k < res.paths.size(); ++k) {
            g.added += grow_ng_sets(grown, res.paths[k].vertices, kCapacity).added;
        }
        if (opts.max_rounds > 0 && res.rounds >= opts.max_rounds) {
            res.status = DynamicNgStatus::RoundLimit;
            break;
        }
        if (opts.time_limit_seconds > 0 &&
            std::chrono::duration<double>(Clock::now() - start).count() >=
                opts.time_limit_seconds) {
            res.status = DynamicNgStatus::TimeLimit;
            break;
        }
        if (cutoff) {
            bound.offer(solver, res.paths);
        }
        sets = std::move(grown);
        res.entries_added += g.added;
        set_ng_sets(solver, sets);
    }
    solver.set_stage(stage);
    detail::keep_own_count(solver, res.paths);
    return res;
}

}  // namespace bgspprc
