#pragma once

#include "executor.h"
#include "problem_view.h"
#include "resource.h"
#include "resources/ng_path.h"
#include "resources/ng_set.h"
#include "solver.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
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
};

struct DynamicNgOptions {
    int max_rounds = 0;               // > 0: at most this many solves; else no limit
    double time_limit_seconds = 0.0;  // > 0: no new round after this long; else no limit
};

template <typename Path>
struct DynamicNgResult {
    std::vector<Path> paths;  // the last solve's
    DynamicNgStatus status = DynamicNgStatus::NoPath;
    int rounds = 0;         // solves run
    int entries_added = 0;  // entries the rounds added to the sets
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

/// Solve with growing ng sets (#310). Puts `sets` in the pack's ng resource
/// (set_ng_sets), then solves, at the stage the solver is at, until the best
/// path returned is elementary: after a solve whose best path has a cycle,
/// grow_ng_sets adds the entries that forbid the cycles of every path
/// returned and solves again, with no rebuild of the grid. `sets` is left as
/// the last solve used them.
///
/// It stops on the first of: an elementary best path (Elementary), none
/// (NoPath), a best path none of whose cycles a set has room to forbid
/// (CannotForbid: NgPathResource keeps kMaxNgNeighbors entries a set, so the
/// same path would come back; one forbidden cycle refuses the path), and a
/// round or time limit (DynamicNgOptions);
/// a round, once started, runs to its end. Only Elementary and NoPath are
/// the elementary answer, and only when the last solve was exact
/// (Solver::exact_complete()); otherwise the best cost is a lower bound on
/// the elementary optimum, if that solve was exact, and no bound if not.
/// Every round runs at the stage the solver was at, which it is left at.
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
    set_ng_sets(solver, sets);

    DynamicNgResult<typename Solver<Pack, Exec>::Path> res;
    for (;;) {
        solver.set_stage(stage);
        res.paths = solver.solve();
        ++res.rounds;
        if (res.paths.empty()) {
            res.status = DynamicNgStatus::NoPath;
            break;
        }
        if (is_elementary(res.paths[0].vertices)) {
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
        sets = std::move(grown);
        res.entries_added += g.added;
        set_ng_sets(solver, sets);
    }
    solver.set_stage(stage);
    return res;
}

}  // namespace bgspprc
