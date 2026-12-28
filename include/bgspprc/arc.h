#pragma once

#include <cstdint>
#include <span>

namespace bgspprc {

/// An arc as one bucket has it. The graph stores none: it holds a vertex's
/// arcs once for all its buckets (detail::BucketArcTable, #368) and makes
/// these from them, one bucket at a time. Labelling reads the arc's head, base
/// cost and main resource consumption from the ProblemView by arc_id.
struct BucketArc {
    int to_bucket;  // 4B
    int arc_id;     // 4B — pack_.extend_along_arc(), path reconstruction and the view's fields
    double cost;    // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
};
static_assert(sizeof(BucketArc) == 16);

/// Jump arc with inlined hot fields: few enough that they cost the build
/// little, and each one read at its extension.
struct JumpArc {
    int jump_bucket;     // 4B
    int arc_id;          // 4B — kept for pack_.extend_along_arc() and path reconstruction
    int to_vertex;       // 4B — pv_.arc_to[arc_id] (fw) / pv_.arc_from[arc_id] (bw)
    int to_bucket;       // 4B — jump_bucket's bucket arc's: the label lands there or past it
    double cost;         // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
    double real_cost;    // 8B — always pv_.arc_base_cost[arc_id]
    double resource[2];  // 16B — pv_.arc_resource[0][arc_id], pv_.arc_resource[1][arc_id]
};
static_assert(sizeof(JumpArc) == 48);

/// Per arc, closed intervals [lo[k], hi[k]] of the first main resource, for
/// k in [begin[a], begin[a + 1]): arc a's. Borrowed, like the ProblemView.
struct ArcIntervals {
    std::span<const int> begin;  // n_arcs + 1 entries, from 0, never decreasing
    std::span<const double> lo;  // begin[n_arcs] entries each, lo[k] <= hi[k]
    std::span<const double> hi;
};

/// The bucket arcs a caller allows (#288; VRPSolver's after its own fixing):
/// a label takes arc a only from a bucket whose range of the first main
/// resource meets one of a's intervals. Forward, they hold q[0] of a label at
/// the arc's tail; backward, q[0] of a label at its head. A bucket met in part
/// keeps the arc. In symmetric mode each direction also takes the other's,
/// mirrored, over an arc's arcs back (#317). See
/// BucketGraph::set_bucket_arc_filter.
struct BucketArcFilter {
    ArcIntervals forward;
    ArcIntervals backward;
};

}  // namespace bgspprc
