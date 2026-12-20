#pragma once

/// Reader for the `vrpsolver-pricing-2` JSON (#281): one pricing problem of a
/// VRPSolver column generation, a capacity-constrained ng-route problem over
/// given arcs with limited-memory rank-1 cuts. Its grammar is in
/// dev/formats.md. What a solve of it needs besides the Instance are the
/// cuts, for a rank-1 cut resource.
///
/// The file's own rule for a cut adds nothing to the library's: a move that
/// leaves the memory resets the cut's sum, then the head's multiplier is
/// added, and a full denominator costs the penalty. With vertex memory the
/// file looks at the head alone and the library at both ends, which is the
/// same while a cut's customers are in its memory, so that is required.

#include "instance_io.h"
#include "json_reader.h"

#include <algorithm>
#include <bgspprc/problem_view.h>
#include <bgspprc/r1c.h>
#include <bgspprc/resources/ng_path.h>
#include <cmath>
#include <cstddef>
#include <istream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace bgspprc::io {

/// Per arc, closed intervals of the load at which a label may take it: arc
/// a's are [lo[k], hi[k]] for k in [begin[a], begin[a + 1]).
struct ArcLoadIntervals {
    std::vector<int> begin;
    std::vector<double> lo;
    std::vector<double> hi;
};

/// A pricing problem and its cuts, which are all of one memory type: at most
/// one of the two lists has any. The file's bucket arcs (#288), when it has
/// them, are VRPSolver's step and, per arc, the loads at which a forward and
/// a backward label may take it.
struct PricingInstance {
    Instance inst;
    std::vector<R1VertexCut> vertex_cuts;
    std::vector<R1Cut> arc_cuts;
    bool has_bucket_arcs = false;
    double bucket_step = 0;
    ArcLoadIntervals forward_loads;
    ArcLoadIntervals backward_loads;

    [[nodiscard]] std::size_t n_cuts() const { return vertex_cuts.size() + arc_cuts.size(); }
};

namespace pricing_detail {

inline constexpr std::string_view kKind = "vrpsolver-pricing";

/// The fields of a file as they stand in it.
struct RawCut {
    std::vector<int> customers;
    std::vector<int> multipliers;
    int denominator = 0;
    double penalty = 0;
    std::string memory_type;
    std::vector<int> memory;
};

/// The file's bucket_arcs (#288): per arc, the buckets of its tail where
/// VRPSolver still had it, as inclusive ranges [first, last, first, last, ...].
struct RawBucketArcs {
    double step = 0;
    std::vector<int> num_buckets;
    std::vector<std::vector<int>> buckets;
};

struct Raw {
    std::string format;
    int num_customers = 0;
    int source = 0;
    int sink = 0;
    int capacity = 0;
    std::vector<int> demand;
    std::vector<std::vector<int>> ng;
    double route_fixed_cost = 0;
    std::vector<int> tail;
    std::vector<int> head;
    std::vector<double> reduced_cost;
    std::vector<RawCut> cuts;
    std::optional<RawBucketArcs> bucket_arcs;  // a file may leave it out
};

inline std::vector<int> read_integers(JsonReader& in) {
    std::vector<int> out;
    in.array([&] { out.push_back(in.integer()); });
    return out;
}

inline RawCut read_cut(JsonReader& in) {
    RawCut cut;
    in.object(
        [&](std::string_view key) {
            if (key == "customers") {
                cut.customers = read_integers(in);
            } else if (key == "multipliers") {
                cut.multipliers = read_integers(in);
            } else if (key == "denominator") {
                cut.denominator = in.integer();
            } else if (key == "penalty") {
                cut.penalty = in.number();
            } else if (key == "memory_type") {
                cut.memory_type = in.string();
            } else if (key == "memory") {
                cut.memory = read_integers(in);
            } else {
                in.skip();
            }
        },
        {"customers", "multipliers", "denominator", "penalty", "memory_type", "memory"});
    return cut;
}

inline void read_arcs(JsonReader& in, Raw& raw) {
    in.object(
        [&](std::string_view key) {
            if (key == "tail") {
                raw.tail = read_integers(in);
            } else if (key == "head") {
                raw.head = read_integers(in);
            } else if (key == "reduced_cost") {
                in.array([&] { raw.reduced_cost.push_back(in.number()); });
            } else {
                in.skip();  // cost, the original one
            }
        },
        {"tail", "head", "reduced_cost"});
}

inline void read_bucket_arcs(JsonReader& in, RawBucketArcs& out) {
    in.object(
        [&](std::string_view key) {
            if (key == "step") {
                out.step = in.number();
            } else if (key == "num_buckets") {
                out.num_buckets = read_integers(in);
            } else if (key == "buckets") {
                in.array([&] { out.buckets.push_back(read_integers(in)); });
            } else {
                in.skip();
            }
        },
        {"step", "num_buckets", "buckets"});
}

inline Raw read_raw(std::string_view text) {
    Raw raw;
    JsonReader in(text, kKind);
    in.object(
        [&](std::string_view key) {
            if (key == "format") {
                raw.format = in.string();
            } else if (key == "num_customers") {
                raw.num_customers = in.integer();
            } else if (key == "source") {
                raw.source = in.integer();
            } else if (key == "sink") {
                raw.sink = in.integer();
            } else if (key == "capacity") {
                raw.capacity = in.integer();
            } else if (key == "demand") {
                raw.demand = read_integers(in);
            } else if (key == "ng") {
                in.array([&] { raw.ng.push_back(read_integers(in)); });
            } else if (key == "route_fixed_cost") {
                raw.route_fixed_cost = in.number();
            } else if (key == "arcs") {
                read_arcs(in, raw);
            } else if (key == "cuts") {
                in.array([&] { raw.cuts.push_back(read_cut(in)); });
            } else if (key == "bucket_arcs") {
                read_bucket_arcs(in, raw.bucket_arcs.emplace());
            } else {
                in.skip();  // name, origin, coordinates, reference
            }
        },
        {"format", "num_customers", "source", "sink", "capacity", "demand", "ng",
         "route_fixed_cost", "arcs", "cuts"});
    in.end();
    return raw;
}

inline void require(bool ok, std::string_view what) {
    if (!ok) {
        detail::invalid(kKind, what);
    }
}

/// Whether ids are all in [first, last] and none is given twice.
inline bool distinct_ids(std::vector<int> ids, int first, int last) {
    std::ranges::sort(ids);
    return std::ranges::adjacent_find(ids) == ids.end() &&
           (ids.empty() || (ids.front() >= first && ids.back() <= last));
}

inline void check_vertices(const Raw& raw) {
    require(raw.format == "vrpsolver-pricing-2", "format is not vrpsolver-pricing-2");
    const int n = raw.num_customers;
    require(n >= 1 && raw.demand.size() == static_cast<std::size_t>(n) + 2,
            "demand does not have num_customers + 2 entries");
    require(raw.source == 0 && raw.sink == n + 1,
            "the source is not 0 or the sink not num_customers + 1");
    require(raw.capacity > 0, "the capacity is not positive");
    require(std::ranges::all_of(raw.demand, [](int d) { return d >= 0; }), "a negative demand");
    require(raw.demand.front() == 0 && raw.demand.back() == 0, "the source or sink has a demand");

    require(raw.ng.size() == raw.demand.size(), "ng does not have num_customers + 2 sets");
    require(raw.ng.front().empty() && raw.ng.back().empty(), "the source or sink has an ng set");
    for (int v = 1; v <= n; ++v) {
        const auto& ng = raw.ng[static_cast<std::size_t>(v)];
        const std::string of = " ng set of customer " + std::to_string(v);
        require(distinct_ids(ng, 1, n), "a vertex out of range or given twice in the" + of);
        require(std::ranges::contains(ng, v), "the customer is not in the" + of);
        // NgPathData would drop the entries past them.
        require(ng.size() <= static_cast<std::size_t>(kMaxNgNeighbors),
                "more than " + std::to_string(kMaxNgNeighbors) + " entries in the" + of);
    }
}

inline void check_arcs(const Raw& raw) {
    const int n = raw.num_customers;
    require(raw.tail.size() == raw.head.size() && raw.tail.size() == raw.reduced_cost.size(),
            "arcs.tail, head and reduced_cost differ in length");
    std::vector<std::pair<int, int>> ends;
    ends.reserve(raw.tail.size());
    for (std::size_t a = 0; a < raw.tail.size(); ++a) {
        const int i = raw.tail[a];
        const int j = raw.head[a];
        std::string_view bad;
        if (i < 0 || i > n + 1 || j < 0 || j > n + 1) {
            bad = " has a vertex out of range";
        } else if (i == n + 1 || j == 0) {
            bad = " leaves the sink or enters the source";
        } else if (i == 0 && j == n + 1) {
            bad = " is a route without a customer";
        }
        if (!bad.empty()) {
            detail::invalid(kKind, "arc " + std::to_string(a) + std::string(bad));
        }
        ends.emplace_back(i, j);
    }
    std::ranges::sort(ends);
    require(std::ranges::adjacent_find(ends) == ends.end(), "two arcs join the same vertices");
}

inline void check_cut(const Raw& raw, const RawCut& cut, const std::string& name) {
    const int n = raw.num_customers;
    require(!cut.customers.empty() && cut.customers.size() == cut.multipliers.size(),
            name + " has no customer, or not one multiplier for each");
    require(distinct_ids(cut.customers, 1, n), name + " has a customer out of range or twice");
    const int d = cut.denominator;
    require(d >= 2 && d <= kR1CMaxDenominator,
            name + " has a denominator outside [2, " + std::to_string(kR1CMaxDenominator) + "]");
    require(std::ranges::all_of(cut.multipliers, [d](int k) { return k >= 1 && k < d; }),
            name + " has a multiplier outside (0, 1)");
    // Not 0 either: the format has active cuts only.
    require(cut.penalty > 0, name + " has a penalty that is not positive");

    const bool by_vertex = cut.memory_type == "vertex";
    require(by_vertex || cut.memory_type == "arc", name + " has an unknown memory_type");
    require(cut.memory_type == raw.cuts.front().memory_type, name + " changes the memory_type");
    const int last = by_vertex ? n + 1 : static_cast<int>(raw.tail.size()) - 1;
    require(std::ranges::all_of(cut.memory, [last](int id) { return id >= 0 && id <= last; }),
            name + " has a memory entry out of range");
    require(!by_vertex ||
                std::ranges::all_of(cut.customers,
                                    [&cut](int v) { return std::ranges::contains(cut.memory, v); }),
            name + " has a customer outside its vertex memory");
}

/// Checks the file's bucket_arcs `b` against the rest of `raw`.
inline void check_bucket_arcs(const Raw& raw, const RawBucketArcs& b) {
    require(b.step > 0 && std::isfinite(b.step), "bucket_arcs.step is not positive and finite");
    require(b.num_buckets.size() == raw.demand.size(),
            "bucket_arcs.num_buckets does not have num_customers + 2 entries");
    require(std::ranges::all_of(b.num_buckets, [](int k) { return k >= 1; }),
            "bucket_arcs.num_buckets has an entry below 1");
    require(b.buckets.size() == raw.tail.size(),
            "bucket_arcs.buckets does not have one list for each arc");
    for (std::size_t a = 0; a < b.buckets.size(); ++a) {
        const auto& ranges = b.buckets[a];
        const int n_tail = b.num_buckets[static_cast<std::size_t>(raw.tail[a])];
        bool ok = ranges.size() % 2 == 0;
        for (std::size_t k = 0; ok && k < ranges.size(); k += 2) {
            ok = ranges[k] >= 0 && ranges[k] <= ranges[k + 1] && ranges[k + 1] < n_tail;
        }
        if (!ok) {
            detail::invalid(kKind, "bucket_arcs.buckets of arc " + std::to_string(a) +
                                       " is not a list of ranges of its tail's buckets");
        }
    }
}

/// VRPSolver's bucket of a load r (FORMAT §6).
inline double vrpsolver_bucket(double r, double step) {
    return std::floor((r + 1e-6) / step);
}

/// The least and the most load VRPSolver puts in buckets [first, last] of a
/// vertex, among the loads a route can have there: multiples of 1/2 in
/// [0, Q], as demands are integers and arc (i, j) consumes (d_i + d_j) / 2.
/// Found with VRPSolver's own formula, so its 1e-6 and rounding at a bucket's
/// edge move no load across it. None when no such load lies in them.
inline std::optional<std::pair<double, double>> load_range(int first, int last, double step,
                                                           int capacity) {
    const auto bucket = [step](double r) { return vrpsolver_bucket(r, step); };
    // In half units: r = h / 2. The first guesses are off by one at most.
    const double q2 = 2.0 * capacity;
    double lo = std::clamp(std::ceil(2.0 * first * step) - 1.0, 0.0, q2 + 1.0);
    while (lo > 0 && bucket((lo - 1) / 2) >= first) {
        --lo;
    }
    while (lo <= q2 && bucket(lo / 2) < first) {
        ++lo;
    }
    double hi = std::clamp(std::floor(2.0 * (last + 1.0) * step), -1.0, q2);
    while (hi < q2 && bucket((hi + 1) / 2) <= last) {
        ++hi;
    }
    while (hi >= 0 && bucket(hi / 2) > last) {
        --hi;
    }
    if (lo > hi) {
        return std::nullopt;
    }
    return std::pair{lo / 2, hi / 2};
}

/// The file's bucket arcs as intervals of the library's first main resource
/// (#288). Forward, a label's load at arc (i, j)'s tail is VRPSolver's,
/// so its ranges convert as they are. Backward, VRPSolver reads the mirrored
/// route (source, v_k, ..., v_1, sink), where arc (i, j) is the arc
/// (m(j), m(i)), m swapping the source and the sink, and the load is counted
/// from the route's end; a backward label of the library starts at Q at the
/// sink and holds Q less that load. No mirrored arc, no interval. A range
/// that ends at its tail's last bucket reaches Q: FORMAT §6 does not say that
/// num_buckets covers every load, and a load past it is taken to be in the
/// last bucket, so the intervals never refuse an arc VRPSolver kept.
inline std::pair<ArcLoadIntervals, ArcLoadIntervals> bucket_arc_intervals(const Raw& raw,
                                                                          const RawBucketArcs& b) {
    const int n_arcs = static_cast<int>(raw.tail.size());
    std::vector<std::vector<std::pair<double, double>>> loads(raw.tail.size());
    for (int a = 0; a < n_arcs; ++a) {
        const auto& ranges = b.buckets[static_cast<std::size_t>(a)];
        const int n_tail = b.num_buckets[static_cast<std::size_t>(raw.tail[a])];
        for (std::size_t k = 0; k < ranges.size(); k += 2) {
            const int last =
                ranges[k + 1] == n_tail - 1 ? std::numeric_limits<int>::max() : ranges[k + 1];
            if (const auto r = load_range(ranges[k], last, b.step, raw.capacity)) {
                loads[static_cast<std::size_t>(a)].push_back(*r);
            }
        }
    }
    std::map<std::pair<int, int>, int> arc_of;
    for (int a = 0; a < n_arcs; ++a) {
        arc_of.emplace(std::pair{raw.tail[a], raw.head[a]}, a);
    }
    const auto mirror = [&](int v) {
        if (v == raw.source) {
            return raw.sink;
        }
        if (v == raw.sink) {
            return raw.source;
        }
        return v;
    };
    std::pair<ArcLoadIntervals, ArcLoadIntervals> out;
    auto& [fw, bw] = out;
    fw.begin.push_back(0);
    bw.begin.push_back(0);
    for (int a = 0; a < n_arcs; ++a) {
        for (const auto& [lo, hi] : loads[static_cast<std::size_t>(a)]) {
            fw.lo.push_back(lo);
            fw.hi.push_back(hi);
        }
        fw.begin.push_back(static_cast<int>(fw.lo.size()));
        const auto it = arc_of.find({mirror(raw.head[a]), mirror(raw.tail[a])});
        if (it != arc_of.end()) {
            for (const auto& [lo, hi] : loads[static_cast<std::size_t>(it->second)]) {
                bw.lo.push_back(raw.capacity - hi);
                bw.hi.push_back(raw.capacity - lo);
            }
        }
        bw.begin.push_back(static_cast<int>(bw.lo.size()));
    }
    return out;
}

inline R1VertexCut to_vertex_cut(const RawCut& cut) {
    R1VertexCut out;
    for (std::size_t k = 0; k < cut.customers.size(); ++k) {
        out.coefficients.emplace_back(cut.customers[k], cut.multipliers[k]);
    }
    out.denominator = cut.denominator;
    out.memory = cut.memory;
    out.dual = -cut.penalty;
    return out;
}

inline R1Cut to_arc_cut(const RawCut& cut, const Raw& raw) {
    R1Cut out;
    out.base_set = cut.customers;
    for (const int k : cut.multipliers) {
        out.multipliers.push_back(static_cast<double>(k) / cut.denominator);
    }
    for (const int a : cut.memory) {
        out.memory_arcs.emplace_back(a, raw.head[static_cast<std::size_t>(a)]);
    }
    out.dual_value = -cut.penalty;
    return out;
}

/// Per arc (i, j), the arc back over it once the source and the sink are one
/// depot: (j, i), with the source and the sink swapped. Refuses a file that
/// symmetric mode (#317) would misprice: an arc without one, or the two at
/// costs not exactly equal. They consume alike, (d_i + d_j) / 2.
inline std::vector<int> arcs_back(const Raw& raw) {
    std::map<std::pair<int, int>, int> arc_of;
    for (std::size_t a = 0; a < raw.tail.size(); ++a) {
        arc_of.emplace(std::pair{raw.tail[a], raw.head[a]}, static_cast<int>(a));
    }
    const auto mirror = [&raw](int v) {
        if (v == raw.source) {
            return raw.sink;
        }
        return v == raw.sink ? raw.source : v;
    };
    std::vector<int> back;
    back.reserve(raw.tail.size());
    for (std::size_t a = 0; a < raw.tail.size(); ++a) {
        const auto it = arc_of.find({mirror(raw.head[a]), mirror(raw.tail[a])});
        require(it != arc_of.end(), "not symmetric: arc " + std::to_string(a) + " has no arc back");
        require(raw.reduced_cost[a] == raw.reduced_cost[static_cast<std::size_t>(it->second)],
                "not symmetric: arc " + std::to_string(a) + " and its arc back, " +
                    std::to_string(it->second) + ", differ in reduced_cost");
        back.push_back(it->second);
    }
    return back;
}

/// The cut's memory for one depot: without the depot (its vertices, or the
/// arcs at it), since a cut's sum is 0 at the source and not read at the
/// sink. Refuses an arc memory with an arc whose arc back is not in it.
inline void to_one_depot_memory(const Raw& raw, const std::vector<int>& back, RawCut& cut,
                                const std::string& name) {
    const auto depot = [&raw](int v) { return v == raw.source || v == raw.sink; };
    if (cut.memory_type == "vertex") {
        std::erase_if(cut.memory, depot);
        return;
    }
    std::erase_if(cut.memory, [&](int a) {
        const auto i = static_cast<std::size_t>(a);
        return depot(raw.tail[i]) || depot(raw.head[i]);
    });
    std::vector<int> sorted = cut.memory;
    std::ranges::sort(sorted);
    for (const int a : cut.memory) {
        require(std::ranges::binary_search(sorted, back[static_cast<std::size_t>(a)]),
                "not symmetric: " + name + " has arc " + std::to_string(a) +
                    " in its memory and not its arc back");
    }
}

/// Makes the sink of a problem the source: the arcs, their ids and so their
/// load intervals stay.
inline void join_depots(Instance& inst) {
    std::ranges::replace(inst.arc_to, inst.sink, inst.source);
    inst.n_vertices = inst.sink;  // the last vertex goes
    inst.sink = inst.source;
    const auto n = static_cast<std::size_t>(inst.n_vertices);
    inst.cap_lb.resize(n);
    inst.cap_ub.resize(n);
    inst.ng_neighbors.resize(n);
}

/// The problem of a file's fields, checked. Every route leaves the source
/// once, so the arcs out of it carry the route's constant cost; arc (i, j)
/// consumes half the demand of both ends, and the load lies in [0, Q] at every
/// vertex. With one_depot (#317), for symmetric mode: the sink is the source,
/// and a route's first and last arc carry half the constant each, so an arc
/// and its arc back stay alike.
inline PricingInstance to_pricing(Raw raw, bool one_depot = false) {
    check_vertices(raw);
    check_arcs(raw);

    PricingInstance out;
    std::vector<int> back;
    if (one_depot) {
        back = arcs_back(raw);
    }
    if (raw.bucket_arcs.has_value()) {
        const RawBucketArcs& b = *raw.bucket_arcs;
        check_bucket_arcs(raw, b);
        out.has_bucket_arcs = true;
        out.bucket_step = b.step;
        std::tie(out.forward_loads, out.backward_loads) = bucket_arc_intervals(raw, b);
    }
    Instance& inst = out.inst;
    inst.n_vertices = raw.num_customers + 2;
    inst.source = raw.source;
    inst.sink = raw.sink;
    inst.n_main_resources = 1;
    inst.cap_lb.assign(raw.demand.size(), 0.0);
    inst.cap_ub.assign(raw.demand.size(), raw.capacity);
    inst.arc_demand.reserve(raw.tail.size());
    for (std::size_t a = 0; a < raw.tail.size(); ++a) {
        const double ends = static_cast<double>(raw.demand[static_cast<std::size_t>(raw.tail[a])]) +
                            raw.demand[static_cast<std::size_t>(raw.head[a])];
        inst.arc_demand.push_back(ends / 2);
        if (one_depot && (raw.tail[a] == inst.source || raw.head[a] == inst.sink)) {
            raw.reduced_cost[a] += raw.route_fixed_cost / 2;
        } else if (raw.tail[a] == inst.source) {
            raw.reduced_cost[a] += raw.route_fixed_cost;
        }
    }
    detail::require_finite_costs(kKind, raw.reduced_cost);

    for (std::size_t c = 0; c < raw.cuts.size(); ++c) {
        RawCut& cut = raw.cuts[c];
        const std::string name = "cut " + std::to_string(c);
        check_cut(raw, cut, name);
        if (one_depot) {
            to_one_depot_memory(raw, back, cut, name);
        }
        if (cut.memory_type == "vertex") {
            out.vertex_cuts.push_back(to_vertex_cut(cut));
        } else {
            out.arc_cuts.push_back(to_arc_cut(cut, raw));
        }
    }

    inst.arc_from = std::move(raw.tail);
    inst.arc_to = std::move(raw.head);
    inst.arc_cost = std::move(raw.reduced_cost);
    inst.ng_neighbors = std::move(raw.ng);
    for (const auto& ng : inst.ng_neighbors) {
        inst.ng_size = std::max(inst.ng_size, static_cast<int>(ng.size()));
    }
    if (one_depot) {
        join_depots(inst);
    }
    return out;
}

}  // namespace pricing_detail

/// Read a pricing problem. Throws std::runtime_error for text that is not
/// JSON, a missing field, and data outside the format or past what the ng and
/// cut states can hold. With one_depot the sink is the source, for symmetric
/// mode (#317), and a file that is not symmetric is refused too: an arc
/// without an arc back (j, i) at exactly its reduced cost, the source and the
/// sink swapped, or an arc memory without an arc's arc back.
inline PricingInstance read_pricing(std::istream& in, bool one_depot = false) {
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    return pricing_detail::to_pricing(pricing_detail::read_raw(text), one_depot);
}

inline PricingInstance load_pricing(const std::string& path, bool one_depot = false) {
    auto file = detail::open_input(path, pricing_detail::kKind);
    return read_pricing(file, one_depot);
}

}  // namespace bgspprc::io
