#pragma once

#include <cstdint>

namespace bgspprc {

/// Bucket arc (#259, the only layout since #260): the build, setup and
/// elimination passes stream 16 B an arc; labelling reads the arc's head,
/// base cost and main resource consumption from the ProblemView by arc_id.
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
    double cost;         // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
    double real_cost;    // 8B — always pv_.arc_base_cost[arc_id]
    double resource[2];  // 16B — pv_.arc_resource[0][arc_id], pv_.arc_resource[1][arc_id]
};

}  // namespace bgspprc
