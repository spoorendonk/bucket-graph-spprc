#pragma once

// A resource that keeps every label, for the tests that compare the paths of a
// solve, all of them, with a brute force's.
#include <bgspprc/resource.h>
#include <utility>

namespace keep_all {

/// No label dominates another, so a solve keeps every one.
struct NeverDominates {
    struct State {};
    [[nodiscard]] bool symmetric() const { return true; }
    [[nodiscard]] State init_state(bgspprc::Direction /*dir*/) const { return {}; }
    [[nodiscard]] std::pair<State, double> extend_along_arc(bgspprc::Direction /*dir*/, State s,
                                                            int /*arc*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] std::pair<State, double> extend_to_vertex(bgspprc::Direction /*dir*/, State s,
                                                            int /*v*/) const {
        return {s, 0.0};
    }
    [[nodiscard]] double domination_cost(bgspprc::Direction /*dir*/, int /*v*/, State /*a*/,
                                         State /*b*/) const {
        return bgspprc::INF;
    }
    [[nodiscard]] double concatenation_cost(bgspprc::Symmetry /*sym*/, int /*v*/, State /*a*/,
                                            State /*b*/) const {
        return 0.0;
    }
    [[nodiscard]] double min_domination_cost() const { return 0.0; }
};

}  // namespace keep_all
