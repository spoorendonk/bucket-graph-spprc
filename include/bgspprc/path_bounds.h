#pragma once

#include "types.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <iterator>
#include <map>
#include <span>
#include <utility>
#include <vector>

namespace bgspprc {

/// Lower bounds on path costs, per vertex and per arc (#302), as
/// BucketGraph::path_bounds() and label_path_bounds() return them. A copy: it
/// describes the costs, arcs and buckets it was read at, whatever changes
/// later.
///
/// They hold for every source-sink path that costs less than valid_below, over
/// the bucket arcs and buckets not eliminated or fixed: the part up to a
/// vertex v costs at least prefix(v, q) at the loads q the path has at v, the
/// part from v on at least suffix(v, q), and the whole path at least
/// through[a] for each of its arcs a. All up to the rounding of the cost sums.
/// A value of valid_below or more says only that no such path is there, so a
/// caller rules arc a out at a gap up to valid_below by through[a] >= gap.
///
/// What a pack charges only where two halves meet (concatenation_cost) is in
/// through, but in neither vertex value.
struct PathBounds {
    /// One step of a vertex's bound: `cost` holds from the loads `load` on,
    /// upwards for a prefix and downwards for a suffix. With one main resource
    /// load[1] is 0.
    struct Step {
        std::array<double, 2> load{};
        double cost = INF;
    };

    /// The steps of every vertex, one vertex after the other.
    struct Steps {
        std::vector<std::size_t> begin;  // n_vertices + 1 offsets into steps
        std::vector<Step> steps;

        [[nodiscard]] std::span<const Step> at(int v) const {
            const auto i = static_cast<std::size_t>(v);
            return std::span(steps).subspan(begin[i], begin[i + 1] - begin[i]);
        }
    };

    int n_main = 1;
    /// The cutoff the values hold up to; INF when no label was pruned.
    double valid_below = INF;
    /// True when the values come from labels of both directions over the whole
    /// window (label_path_bounds): then they are the least costs themselves,
    /// below valid_below.
    bool from_labels = false;

    /// By vertex, steps in increasing load[0], each cheaper than every one at
    /// no larger loads.
    Steps prefixes;
    /// By vertex, steps in decreasing load[0], each cheaper than every one at
    /// no smaller loads.
    Steps suffixes;
    /// By arc, a lower bound on every path through it. With from_labels an arc
    /// that no path below valid_below takes has valid_below; without, it may
    /// have any value, so a finite one does not say that a path takes it.
    std::vector<double> through;

    /// A lower bound on the part up to v of every path below valid_below that
    /// reaches v with at most the loads q (one per main resource). INF says no
    /// such path is there; a finite value says that a partial path of that
    /// cost is, only with from_labels. Loads compare within EPS, as in the
    /// engine's join, to the looser side.
    [[nodiscard]] double prefix(int v, std::span<const double> q) const {
        return least(prefixes.at(v), q, 1.0);
    }

    /// A lower bound on the part from v to the sink of every path below
    /// valid_below that has the loads q at v. INF, finite values and loads
    /// read as in prefix().
    [[nodiscard]] double suffix(int v, std::span<const double> q) const {
        return least(suffixes.at(v), q, -1.0);
    }

    /// The same whatever the loads.
    [[nodiscard]] double prefix(int v) const { return least(prefixes.at(v)); }
    [[nodiscard]] double suffix(int v) const { return least(suffixes.at(v)); }

private:
    static double least(std::span<const Step> steps) {
        double best = INF;
        for (const Step& s : steps) {
            best = std::min(best, s.cost);
        }
        return best;
    }

    /// `sign` is 1 where a step holds from its loads upwards, else -1.
    [[nodiscard]] double least(std::span<const Step> steps, std::span<const double> q,
                               double sign) const {
        const std::array<double, 2> at{q[0], q.size() > 1 ? q[1] : 0.0};
        const auto holds = [&](const Step& s, std::size_t r) {
            return sign * s.load[r] <= (sign * at[r]) + EPS;
        };
        const auto end =
            std::ranges::partition_point(steps, [&](const Step& s) { return holds(s, 0); });
        if (n_main == 1) {
            return end == steps.begin() ? INF : std::prev(end)->cost;  // the cheapest so far
        }
        double best = INF;
        for (auto it = steps.begin(); it != end; ++it) {
            if (holds(*it, 1)) {
                best = std::min(best, it->cost);
            }
        }
        return best;
    }
};

namespace detail {

/// Appends one vertex's points to `out` as its steps, less those another point
/// makes redundant: one that holds wherever it does and costs no more. `sign`
/// as in PathBounds::least. Reorders `points`.
inline void append_steps(std::vector<PathBounds::Step>& points, double sign,
                         PathBounds::Steps& out) {
    if (out.begin.empty()) {
        out.begin.push_back(0);
    }
    std::ranges::sort(points, {}, [&](const PathBounds::Step& s) {
        return std::array{sign * s.load[0], sign * s.load[1], s.cost};
    });
    // The cheapest cost so far by second load: costs fall as the key rises.
    std::map<double, double> stairs;
    for (const PathBounds::Step& s : points) {
        const double key = sign * s.load[1];
        auto next = stairs.upper_bound(key);
        if (s.cost >= INF || (next != stairs.begin() && std::prev(next)->second <= s.cost)) {
            continue;
        }
        while (next != stairs.end() && next->second >= s.cost) {
            next = stairs.erase(next);
        }
        stairs.insert_or_assign(key, s.cost);
        out.steps.push_back(s);
    }
    out.begin.push_back(out.steps.size());
}

}  // namespace detail

}  // namespace bgspprc
