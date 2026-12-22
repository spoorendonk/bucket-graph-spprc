#pragma once

#include "ng_graph.h"

#include <algorithm>
#include <array>
#include <bgspprc/problem_view.h>
#include <bgspprc/types.h>
#include <cmath>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <vector>

namespace ng_test {

/// Exact least costs over the ng-paths of a small graph (#302), by a DP over
/// (vertex, loads, ng memory). It calls no engine code, labels in one
/// direction only and never tests two halves for compatibility, so the bounds
/// of a bidirectional search can be held against it.
///
/// Takes one or two main resources with whole numbers, the first consumed by
/// every arc (which is what ends the DP), and at most 32 vertices. With
/// source == sink the paths are single depot tours; otherwise a path leaves the
/// source once and ends where it first reaches the sink.
class NgOracle {
public:
    using Load = std::array<int, 2>;

    NgOracle(const ProblemView& pv, const Sets& sets)
        : pv_(pv), sets_(static_cast<std::size_t>(pv.n_vertices), 0), out_(sets_.size()) {
        if (pv.n_vertices > 32) {
            throw std::invalid_argument("NgOracle: more than 32 vertices");
        }
        for (std::size_t v = 0; v < sets_.size(); ++v) {
            for (const int w : sets[v]) {
                sets_[v] |= bit(w);
            }
        }
        for (int a = 0; a < pv.n_arcs; ++a) {
            if (whole(pv.arc_resource[0][a]) < 1) {
                throw std::invalid_argument("NgOracle: an arc consumes nothing");
            }
            out_[static_cast<std::size_t>(pv.arc_from[a])].push_back(a);
        }
        reach_all();
    }

    /// The least cost of an ng-path from the source that arrives at v with at
    /// most the loads q; INF without one.
    [[nodiscard]] double prefix(int v, Load q) const {
        double best = bgspprc::INF;
        for (const auto& [s, cost] : reached_) {
            if (s.v == v && s.q[0] <= q[0] && s.q[1] <= q[1]) {
                best = std::min(best, cost);
            }
        }
        return best;
    }

    /// The least cost of an ng-path to the sink that leaves v with the loads
    /// q, whatever came before v; INF without one.
    [[nodiscard]] double suffix(int v, Load q) { return to_go(start_at(v, q, true)); }

    /// The least cost of a source-sink ng-path over the arc; INF without one.
    [[nodiscard]] double through(int arc) {
        double best = bgspprc::INF;
        State next;
        for (const auto& [s, cost] : reached_) {
            if (s.v == pv_.arc_from[arc] && extend(s, arc, next)) {
                best = std::min(best, cost + pv_.arc_base_cost[arc] + to_go(next));
            }
        }
        return best;
    }

    /// The least cost of a source-sink ng-path; INF without one.
    [[nodiscard]] double best() { return to_go(source_state()); }

private:
    /// Ordered by the first load, which every arc raises.
    struct State {
        Load q{};
        int v = 0;
        std::uint32_t memory = 0;  // the vertices of N(v) an extension may not visit
        bool left = false;         // past the start, so that the sink ends the path
        auto operator<=>(const State&) const = default;
    };

    static std::uint32_t bit(int v) { return std::uint32_t{1} << static_cast<unsigned>(v); }

    static int whole(double x) {
        if (x != std::floor(x) || std::abs(x) > 1e6) {
            throw std::invalid_argument("NgOracle: a load is not a whole number");
        }
        return static_cast<int>(x);
    }

    [[nodiscard]] State start_at(int v, Load q, bool left) const {
        return {
            .q = q, .v = v, .memory = sets_[static_cast<std::size_t>(v)] & bit(v), .left = left};
    }

    [[nodiscard]] State source_state() const {
        Load q{};
        for (int r = 0; r < pv_.n_main_resources; ++r) {
            q[static_cast<std::size_t>(r)] = whole(pv_.vertex_lb[r][pv_.source]);
        }
        return start_at(pv_.source, q, false);
    }

    [[nodiscard]] bool ended(const State& s) const { return s.v == pv_.sink && s.left; }

    /// Moves s along the arc into `next`; false when the walk may not go on so.
    bool extend(const State& s, int arc, State& next) const {
        const int j = pv_.arc_to[arc];
        if (ended(s) || (j == pv_.source && j != pv_.sink) || (s.memory & bit(j)) != 0) {
            return false;
        }
        next = {.v = j, .left = true};
        for (int r = 0; r < pv_.n_main_resources; ++r) {
            const auto i = static_cast<std::size_t>(r);
            next.q[i] =
                std::max(s.q[i] + whole(pv_.arc_resource[r][arc]), whole(pv_.vertex_lb[r][j]));
            if (next.q[i] > whole(pv_.vertex_ub[r][j])) {
                return false;
            }
        }
        next.memory = (s.memory | bit(s.v) | bit(j)) & sets_[static_cast<std::size_t>(j)];
        return true;
    }

    /// The least cost of each state a path from the source reaches. The map
    /// grows only past the entry being read, whose cost is final by then.
    void reach_all() {
        reached_.emplace(source_state(), 0.0);
        State next;
        for (const auto& [s, cost] : reached_) {
            for (const int a : out_[static_cast<std::size_t>(s.v)]) {
                if (extend(s, a, next)) {
                    const double c = cost + pv_.arc_base_cost[a];
                    const auto [it, fresh] = reached_.emplace(next, c);
                    it->second = std::min(it->second, c);
                }
            }
        }
    }

    /// The least cost from s to the sink, kept for each state asked for.
    double to_go(const State& s) {  // NOLINT(misc-no-recursion): as deep as a path has arcs
        if (ended(s)) {
            return 0.0;
        }
        if (const auto it = to_go_.find(s); it != to_go_.end()) {
            return it->second;
        }
        double best = bgspprc::INF;
        State next;
        for (const int a : out_[static_cast<std::size_t>(s.v)]) {
            if (extend(s, a, next)) {
                best = std::min(best, pv_.arc_base_cost[a] + to_go(next));
            }
        }
        to_go_.emplace(s, best);
        return best;
    }

    const ProblemView& pv_;
    std::vector<std::uint32_t> sets_;    // N(v) as bits
    std::vector<std::vector<int>> out_;  // each vertex's outgoing arcs
    std::map<State, double> reached_;
    std::map<State, double> to_go_;
};

}  // namespace ng_test
