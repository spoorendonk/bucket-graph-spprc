#pragma once

#include "types.h"

#include <concepts>
#include <tuple>
#include <utility>

namespace bgspprc {

/// Concept for a Meta-Solver resource type (§4.1 functions 1-6).
///
/// Each resource carries per-label state and defines:
///  - symmetric: whether this resource supports symmetric labeling (§4.1)
///  - extend_along_arc: how state changes along an arc
///  - extend_to_vertex: how state changes at a vertex (destination marking)
///  - domination_cost: extra cost penalty when L1's state is "worse" than L2's
///  - concatenation_cost: cost adjustment when joining fw/bw labels at a vertex
///
/// No resource may lower a label's cost: the second value of extend_along_arc
/// and of extend_to_vertex is never negative (INF refuses the extension), in
/// either direction. The completion bounds count the arcs' costs alone, so
/// completion_prune, elimination and bucket fixing would otherwise lose paths
/// below the cutoff. A gain belongs in the arcs' reduced costs. Rank-1 cuts
/// keep to it, as their duals are at most 0. Nothing checks it.
template <typename R>
concept Resource = requires(const R& r, Direction dir, Symmetry sym, R::State s, R::State s2,
                            int arc_id, int vertex) {
    typename R::State;
    { r.symmetric() } -> std::same_as<bool>;
    { r.init_state(dir) } -> std::same_as<typename R::State>;
    { r.extend_along_arc(dir, s, arc_id) } -> std::same_as<std::pair<typename R::State, double>>;
    { r.extend_to_vertex(dir, s, vertex) } -> std::same_as<std::pair<typename R::State, double>>;
    { r.domination_cost(dir, vertex, s, s2) } -> std::same_as<double>;
    { r.concatenation_cost(sym, vertex, s, s2) } -> std::same_as<double>;
    { r.min_domination_cost() } -> std::same_as<double>;
};

/// A resource whose join states can be merged into one that stands for them
/// all (optional, #336). relax_for_join(sym, acc, s) widens acc so that it
/// refuses a join only where both did: when concatenation_cost(sym, v, s_fw,
/// acc) is INF, so is that of every state merged into acc, at any v and s_fw.
/// The states are backward ones, or in symmetric mode the forward ones joined
/// in their place. A type derived from one that has it, with another
/// concatenation_cost, must keep this or hide it.
template <typename R>
concept RelaxesForJoin =
    Resource<R> && requires(const R& r, Symmetry sym, R::State& acc, const R::State& s) {
        { r.relax_for_join(sym, acc, s) } -> std::same_as<void>;
    };

/// A resource whose domination cost is a sum it can stop adding up (optional,
/// #373). domination_cost(dir, v, s1, s2, c, limit) is d = domination_cost(dir,
/// v, s1, s2) where c + d <= limit; else it may be any d' <= d with
/// c + d' > limit. An overload, so that a type derived from one that has it,
/// with a domination_cost of its own, hides it.
template <typename R>
concept LimitsDomination =
    Resource<R> && requires(const R& r, Direction dir, int vertex, const R::State& s1,
                            const R::State& s2, double c, double limit) {
        { r.domination_cost(dir, vertex, s1, s2, c, limit) } -> std::same_as<double>;
    };

/// Compile-time pack of resources. Labels carry a tuple of all states.
template <Resource... Rs>
struct ResourcePack {
    std::tuple<Rs...> resources;
    using StatesTuple = std::tuple<typename Rs::State...>;

    static constexpr std::size_t size = sizeof...(Rs);

    explicit ResourcePack(Rs... rs) : resources(std::move(rs)...) {}

    /// True if all resources in the pack support symmetric labeling.
    [[nodiscard]] bool symmetric() const {
        return std::apply([](const auto&... rs) { return (rs.symmetric() && ...); }, resources);
    }

    [[nodiscard]] StatesTuple init_states(Direction dir) const {
        return std::apply([dir](const auto&... rs) { return StatesTuple{rs.init_state(dir)...}; },
                          resources);
    }

    /// Extend all resources along an arc (extendAlongArc). Returns (new_states,
    /// total_extra_cost). If any resource returns INF cost, the extension is
    /// infeasible.
    [[nodiscard]] std::pair<StatesTuple, double> extend_along_arc(Direction dir,
                                                                  const StatesTuple& states,
                                                                  int arc_id) const {
        StatesTuple new_states;
        double total_cost = 0.0;
        bool feasible = true;

        auto do_extend = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (([&] {
                 if (!feasible) {
                     return;
                 }
                 auto [s, c] =
                     std::get<Is>(resources).extend_along_arc(dir, std::get<Is>(states), arc_id);
                 if (c >= INF) {
                     feasible = false;
                     return;
                 }
                 std::get<Is>(new_states) = s;
                 total_cost += c;
             }()),
             ...);
        };
        do_extend(std::index_sequence_for<Rs...>{});

        if (!feasible) {
            return {StatesTuple{}, INF};
        }
        return {new_states, total_cost};
    }

    /// Extend all resources to a vertex (extendToVertex). Returns (new_states,
    /// total_extra_cost).
    [[nodiscard]] std::pair<StatesTuple, double> extend_to_vertex(Direction dir,
                                                                  const StatesTuple& states,
                                                                  int vertex) const {
        StatesTuple new_states;
        double total_cost = 0.0;
        bool feasible = true;

        auto do_ext = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (([&] {
                 if (!feasible) {
                     return;
                 }
                 auto [s, c] =
                     std::get<Is>(resources).extend_to_vertex(dir, std::get<Is>(states), vertex);
                 if (c >= INF) {
                     feasible = false;
                     return;
                 }
                 std::get<Is>(new_states) = s;
                 total_cost += c;
             }()),
             ...);
        };
        do_ext(std::index_sequence_for<Rs...>{});

        if (!feasible) {
            return {StatesTuple{}, INF};
        }
        return {new_states, total_cost};
    }

    /// Whether a resource can stop adding up its domination cost at a limit.
    static constexpr bool limits_domination = (LimitsDomination<Rs> || ...);

    /// Compute domination cost: how much extra cost L1 pays vs L2 due to resource
    /// states. For a dominator of cost c the sum may stop once c + it is over
    /// limit: c + the whole sum is over it too, as every cost added is at least
    /// 0 and rounding keeps order (#373). Give a limit below INF only where
    /// domination_costs_only_add(): a resource that stops sees its own sum
    /// alone, which a credit before it or after it in the pack brings down.
    [[nodiscard]] double domination_cost(Direction dir, int vertex, const StatesTuple& s1,
                                         const StatesTuple& s2, double c = 0.0,
                                         double limit = INF) const {
        return domination_cost_without<size>(dir, vertex, s1, s2, c, limit);
    }

    /// domination_cost() of the resources but the one at index Skip, which
    /// the caller has compared itself (BucketGraph's ng_reachability, #338).
    template <std::size_t Skip>
    [[nodiscard]] double domination_cost_without(Direction dir, int vertex, const StatesTuple& s1,
                                                 const StatesTuple& s2, double c = 0.0,
                                                 double limit = INF) const {
        double total = 0.0;
        // Returns whether to go on. A pack with no long sum to stop never asks.
        auto add = [&]<std::size_t I>(std::integral_constant<std::size_t, I>) {
            if constexpr (I != Skip) {
                const auto& r = std::get<I>(resources);
                if constexpr (LimitsDomination<std::tuple_element_t<I, std::tuple<Rs...>>>) {
                    total +=
                        r.domination_cost(dir, vertex, std::get<I>(s1), std::get<I>(s2), c, limit);
                } else {
                    total += r.domination_cost(dir, vertex, std::get<I>(s1), std::get<I>(s2));
                }
            }
            if constexpr (limits_domination) {
                return c + total <= limit;
            } else {
                return true;
            }
        };
        [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            static_cast<void>((add(std::integral_constant<std::size_t, Is>{}) && ...));
        }(std::index_sequence_for<Rs...>{});
        return total;
    }

    /// Whether no resource's domination cost can be negative, by its own
    /// min_domination_cost(): then a partial sum is never over the whole one.
    /// A pack's least sum of 0 does not say so, as one resource's credit may
    /// offset another's charge in it.
    [[nodiscard]] bool domination_costs_only_add() const {
        return std::apply(
            [](const auto&... rs) { return ((rs.min_domination_cost() >= 0.0) && ...); },
            resources);
    }

    /// Size of the compile-time resource state tuple in bytes.
    static constexpr std::size_t label_state_size() { return sizeof(StatesTuple); }

    /// Lower bound on domination_cost across all possible state pairs.
    /// Used for c_best pruning: if c_best + min_dom_cost > L->cost, skip bucket.
    [[nodiscard]] double min_domination_cost() const {
        double total = 0.0;
        auto do_min = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            ((total += std::get<Is>(resources).min_domination_cost()), ...);
        };
        do_min(std::index_sequence_for<Rs...>{});
        return total;
    }

    /// Compute concatenation cost adjustment for joining forward/backward labels.
    /// If any resource returns INF, the concatenation is infeasible.
    [[nodiscard]] double concatenation_cost(Symmetry sym, int vertex, const StatesTuple& s_fw,
                                            const StatesTuple& s_bw) const {
        double total = 0.0;
        bool feasible = true;
        auto do_cat = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (([&] {
                 if (!feasible) {
                     return;
                 }
                 double c = std::get<Is>(resources).concatenation_cost(
                     sym, vertex, std::get<Is>(s_fw), std::get<Is>(s_bw));
                 if (c >= INF) {
                     feasible = false;
                     return;
                 }
                 total += c;
             }()),
             ...);
        };
        do_cat(std::index_sequence_for<Rs...>{});
        if (!feasible) {
            return INF;
        }
        return total;
    }

    /// Whether any resource can refuse a set of join states at once.
    static constexpr bool relaxes_for_join = (RelaxesForJoin<Rs> || ...);

    /// Merges s into acc for the resources that can (RelaxesForJoin); the
    /// others' states in acc stay and mean nothing.
    void relax_for_join(Symmetry sym, StatesTuple& acc, const StatesTuple& s) const {
        auto do_relax = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (([&] {
                 if constexpr (RelaxesForJoin<Rs>) {
                     std::get<Is>(resources).relax_for_join(sym, std::get<Is>(acc),
                                                            std::get<Is>(s));
                 }
             }()),
             ...);
        };
        do_relax(std::index_sequence_for<Rs...>{});
    }

    /// Whether a resource refuses s_fw against every state merged into
    /// relaxed (relax_for_join): concatenation_cost is INF for each of them.
    [[nodiscard]] bool refuses_relaxed(Symmetry sym, int vertex, const StatesTuple& s_fw,
                                       const StatesTuple& relaxed) const {
        bool refused = false;
        auto do_ask = [&]<std::size_t... Is>(std::index_sequence<Is...>) {
            (([&] {
                 if constexpr (RelaxesForJoin<Rs>) {
                     refused = refused ||
                               std::get<Is>(resources).concatenation_cost(
                                   sym, vertex, std::get<Is>(s_fw), std::get<Is>(relaxed)) >= INF;
                 }
             }()),
             ...);
        };
        do_ask(std::index_sequence_for<Rs...>{});
        return refused;
    }
};

template <Resource... Rs>
auto make_resource_pack(Rs... rs) {
    return ResourcePack<Rs...>(std::move(rs)...);
}

/// Empty resource pack (no extra resources beyond main).
using EmptyPack = ResourcePack<>;

}  // namespace bgspprc
