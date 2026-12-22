#pragma once

#include <cstdint>
#include <limits>

// Prefetch hint for read-only data with low temporal locality (L2 cache).
// Used in dominance and concatenation loops to hide pointer-chase latency.
#if defined(__GNUC__) || defined(__clang__)
#define BGSPPRC_PREFETCH_R(addr) __builtin_prefetch(addr, 0, 1)
#else
#define BGSPPRC_PREFETCH_R(addr) ((void)0)
#endif

namespace bgspprc {

enum class Direction : uint8_t { Forward, Backward };

enum class Symmetry : uint8_t { Asymmetric, Symmetric };

enum class Stage : uint8_t {
    Heuristic1,  ///< one label per bucket, the cheapest
    Heuristic2,  ///< dominance on cost and main resources only, pack ignored
    Exact,       ///< full exact labeling
    Enumerate    ///< find all paths within gap
};

enum class Status : uint8_t { Optimal, Infeasible, TimeLimit, IterationLimit };

inline constexpr double INF = std::numeric_limits<double>::infinity();
inline constexpr double NEG_INF = -std::numeric_limits<double>::infinity();
inline constexpr double EPS = 1e-9;

/// The one rule for a load at a window's bound (#348): it may pass the bound
/// by EPS, as a join lets a forward load pass the backward one. Loads that
/// are inexact in binary (tenths) round apart forward and backward, so with
/// strict windows one direction refused a path the other took: 0.5 - 0.2 - 0.3
/// is under 0. Labels, bucket arcs, elimination and cost_of all ask these two;
/// a new window check must too.
constexpr bool over_window(double q, double ub) {
    return q > ub + EPS;
}
constexpr bool under_window(double q, double lb) {
    return q < lb - EPS;
}

}  // namespace bgspprc
