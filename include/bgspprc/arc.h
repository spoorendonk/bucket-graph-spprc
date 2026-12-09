#pragma once

#include <cstdint>

/// Opt-in slim bucket arc (#259): 1 keeps only to_bucket, arc_id and cost
/// (16 B) and reads the rest from the ProblemView by arc_id. It changes a
/// public type's layout, so every translation unit of a program must see
/// the same value. Default 0, the 48 B arc with every field inline.
#ifndef BGSPPRC_SLIM_BUCKET_ARC
#define BGSPPRC_SLIM_BUCKET_ARC 0
#endif

namespace bgspprc {

/// True in a BGSPPRC_SLIM_BUCKET_ARC build (#259).
inline constexpr bool kSlimBucketArc = BGSPPRC_SLIM_BUCKET_ARC != 0;

#if BGSPPRC_SLIM_BUCKET_ARC
/// Slim bucket arc (#259): the build, setup and elimination passes stream a
/// third of the default arc's bytes; labelling reads the arc's head, base
/// cost and resource consumption from the ProblemView by arc_id.
struct BucketArc {
    int to_bucket;  // 4B
    int arc_id;     // 4B — pack_.extend_along_arc(), path reconstruction and the view's fields
    double cost;    // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
};
static_assert(sizeof(BucketArc) == 16);
#else
/// Bucket arc with inlined hot fields to avoid cache misses on extend_label.
/// ~48 bytes — fits one 64B cache line.
struct BucketArc {
    int to_bucket;       // 4B
    int arc_id;          // 4B — kept for pack_.extend_along_arc() and path reconstruction
    int to_vertex;       // 4B — pv_.arc_to[arc_id] (fw) / pv_.arc_from[arc_id] (bw)
    double cost;         // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
    double real_cost;    // 8B — always pv_.arc_base_cost[arc_id]
    double resource[2];  // 16B — pv_.arc_resource[0][arc_id], pv_.arc_resource[1][arc_id]
};
#endif

/// Jump arc with inlined hot fields — the default BucketArc's layout for
/// shared fields; the slim build (#259) keeps every field here.
struct JumpArc {
    int jump_bucket;     // 4B
    int arc_id;          // 4B — kept for pack_.extend_along_arc() and path reconstruction
    int to_vertex;       // 4B — pv_.arc_to[arc_id] (fw) / pv_.arc_from[arc_id] (bw)
    double cost;         // 8B — reduced_costs_[arc_id] or arc_base_cost[arc_id]
    double real_cost;    // 8B — always pv_.arc_base_cost[arc_id]
    double resource[2];  // 16B — pv_.arc_resource[0][arc_id], pv_.arc_resource[1][arc_id]
};

}  // namespace bgspprc
