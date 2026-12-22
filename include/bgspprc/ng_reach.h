#pragma once

#include "problem_view.h"
#include "types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <queue>
#include <utility>
#include <vector>

namespace bgspprc::detail {

/// How an ng key, the SoA form of an ng state, splits into machine words
/// (bucket_graph.h).
template <typename Key>
struct NgKeyTraits;

/// Stands in for the callback of for_each_ng_member in the concept below.
template <typename Key>
struct NgMemberSink {
    void operator()(int /*vertex*/, const Key& /*bit*/) const {}
};

/// An ng resource that lists a vertex's ng set as key bits: f(w, bit) for
/// each w in N(v) other than v, `bit` the key holding w's bit alone. By
/// listing them it also states that its domination_cost is 0 where s1's key
/// is a subset of s2's and INF elsewhere, which Options::ng_reachability
/// then decides in its place (#338).
template <typename R, typename Key>
concept ListsNgMembers =
    requires(const R& r, int v) { r.for_each_ng_member(v, NgMemberSink<Key>{}); };

/// The customers a label can no longer reach, as ng key bits (#338): for each
/// vertex v and w in N(v), the main resource value past which no path from v
/// comes to w within w's window. That is w's bound less the least consumption
/// of a path from v to w, not of the arc (v, w), since consumptions need not
/// satisfy the triangle inequality. Resource values never fall by waiting, so
/// a label past the limit has no completion through w, and dominance may
/// count w as visited by it.
///
/// Conservative: a limit is widened by a margin over the join's EPS and the
/// rounding of a path's sum, and a main resource some arc consumes a negative
/// (or NaN) amount of rules out no customer.
template <typename Key>
class NgReachability {
    using Traits = NgKeyTraits<Key>;

public:
    /// What build() reads beside the ng sets.
    struct Problem {
        const ProblemView& pv;
        AdjacencyView adj;
        int n_main;
        bool symmetric;  // forward labels also stand for their mirrored paths
        bool backward;   // whether there are backward labels
    };

    /// The numbers of the view changed: the next prepare() builds again.
    void invalidate() noexcept { built_ = false; }

    /// Takes the ng sets of `ng` and, when they or the view changed since the
    /// last call, builds the limits. never_taken(a) names the arcs no label
    /// takes.
    template <typename Ng, typename NeverTaken>
    void prepare(const Ng& ng, const Problem& p, const NeverTaken& never_taken) {
        next_begin_.assign(1, 0);
        next_members_.clear();
        for (int v = 0; v < p.pv.n_vertices; ++v) {
            ng.for_each_ng_member(
                v, [&](int w, const Key& bit) { next_members_.push_back({w, bit}); });
            next_begin_.push_back(next_members_.size());
        }
        if (built_ && next_begin_ == begin_ && next_members_ == members_) {
            return;
        }
        built_ = false;  // a throw below leaves it so
        std::swap(begin_, next_begin_);
        std::swap(members_, next_members_);
        build(Direction::Forward, p, never_taken);
        if (p.backward) {
            build(Direction::Backward, p, never_taken);
        }
        n_main_ = p.n_main;
        built_ = true;
    }

    /// `key` with the bits of the members of N(v) that a label at v with main
    /// resources q cannot reach. Grows with q (backward: as q falls), so of
    /// two labels where one's q dominates, the dominator's bits are among the
    /// other's, and keys compare as subsets whichever side they are taken on.
    [[nodiscard]] Key with_unreachable(Key key, int v, Direction dir,
                                       const std::array<double, 2>& q) const {
        const std::size_t begin = begin_[static_cast<std::size_t>(v)];
        const std::size_t end = begin_[static_cast<std::size_t>(v) + 1];
        for (int r = 0; r < n_main_; ++r) {
            const auto ur = static_cast<std::size_t>(r);
            const double x = dir == Direction::Forward ? q[ur] : -q[ur];
            const Limit* limits = limits_[index(dir)][ur].data();
            std::size_t i = begin;
            while (i < end && limits[i].at < x) {
                ++i;
            }
            if (i > begin) {
                add(key, limits[i - 1].bits);
            }
        }
        return key;
    }

private:
    struct Member {
        int vertex;
        Key bit;
        bool operator==(const Member&) const = default;
    };

    /// One member's limit, on q (backward: on -q): it is out of reach above
    /// it. A vertex's limits are sorted, and `bits` holds the member's bit and
    /// those of the limits before it.
    struct Limit {
        double at;
        Key bits;
    };

    static constexpr std::size_t index(Direction dir) { return dir == Direction::Forward ? 0 : 1; }

    static void add(Key& key, const Key& bits) {
        for (std::size_t w = 0; w < Traits::kWords; ++w) {
            Traits::set_word(key, w, Traits::word(key, w) | Traits::word(bits, w));
        }
    }

    template <typename NeverTaken>
    void build(Direction dir, const Problem& p, const NeverTaken& never_taken) {
        for (int r = 0; r < p.n_main; ++r) {
            build_resource(dir, r, p, never_taken);
        }
    }

    template <typename NeverTaken>
    void build_resource(Direction dir, int r, const Problem& p, const NeverTaken& never_taken) {
        const ProblemView& pv = p.pv;
        const bool fw = dir == Direction::Forward;
        const auto n = static_cast<std::size_t>(pv.n_vertices);
        auto& limits = limits_[index(dir)][static_cast<std::size_t>(r)];
        limits.assign(members_.size(), {INF, Key{}});

        // The least consumption of the last arc of a path to each vertex.
        const double* consumption = pv.arc_resource[r];
        last_arc_.assign(n, INF);
        for (int a = 0; a < pv.n_arcs; ++a) {
            if (never_taken(a)) {
                continue;
            }
            if (!(consumption[a] >= 0.0)) {
                return;  // every limit is INF: out of nobody's reach
            }
            double& least = last_arc_[static_cast<std::size_t>(fw ? pv.arc_to[a] : pv.arc_from[a])];
            least = std::min(least, consumption[a]);
        }

        // A symmetric join takes the mirrored half at lb_j + ub_j less its
        // load, so there w may be met up to max_j(lb_j + ub_j) - lb_w, which
        // is ub_w when the windows are alike.
        double least_lb = INF;
        double most_ub = -INF;
        double most_sum = -INF;
        double scale = 0.0;
        for (int v = 0; v < pv.n_vertices; ++v) {
            const double lb = pv.vertex_lb[r][v];
            const double ub = pv.vertex_ub[r][v];
            least_lb = std::min(least_lb, lb);
            most_ub = std::max(most_ub, ub);
            most_sum = std::max(most_sum, lb + ub);
            scale = std::max({scale, std::abs(lb), std::abs(ub)});
        }
        const double margin = (4.0 * EPS) + (kRoundingMargin * scale);
        if (p.symmetric) {
            most_ub = std::max(most_ub, most_sum - least_lb);
        }
        const double span = (most_ub - least_lb) + (2.0 * margin);

        for (int v = 0; v < pv.n_vertices; ++v) {
            const std::size_t begin = begin_[static_cast<std::size_t>(v)];
            const std::size_t end = begin_[static_cast<std::size_t>(v) + 1];
            if (begin == end) {
                continue;
            }
            least_consumption(v, dir, r, begin, end, span, p, never_taken);
            for (std::size_t i = begin; i < end; ++i) {
                const int w = members_[i].vertex;
                const double lb = pv.vertex_lb[r][w];
                const double ub = pv.vertex_ub[r][w];
                // Backward, w is out of reach when q - d < lb_w: -q > -lb_w - d.
                double bound = fw ? ub : -lb;
                if (p.symmetric) {
                    bound = std::max(bound, most_sum - lb);
                }
                limits[i] = {bound + margin - dist_[static_cast<std::size_t>(w)], members_[i].bit};
            }
            std::sort(limits.begin() + static_cast<std::ptrdiff_t>(begin),
                      limits.begin() + static_cast<std::ptrdiff_t>(end),
                      [](const Limit& a, const Limit& b) { return a.at < b.at; });
            for (std::size_t i = begin + 1; i < end; ++i) {
                add(limits[i].bits, limits[i - 1].bits);
            }
        }
    }

    /// Dijkstra from root along dir: leaves in dist_ the least consumption of
    /// main resource r on a path from root to each of members_[begin, end)
    /// (backward: from it to root), INF without one. Above `span`, which no
    /// window leaves room for, a value need only be above it. Stops once they
    /// are known, which for ng sets of near vertices is after a few steps.
    template <typename NeverTaken>
    void least_consumption(int root, Direction dir, int r, std::size_t begin, std::size_t end,
                           double span, const Problem& p, const NeverTaken& never_taken) {
        const ProblemView& pv = p.pv;
        const bool fw = dir == Direction::Forward;
        const double* consumption = pv.arc_resource[r];
        dist_.assign(static_cast<std::size_t>(pv.n_vertices), INF);
        dist_[static_cast<std::size_t>(root)] = 0.0;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
        open.emplace(0.0, root);
        while (!open.empty()) {
            const auto [d, u] = open.top();
            open.pop();
            if (d > dist_[static_cast<std::size_t>(u)]) {
                continue;  // reached by a shorter path since
            }
            if (d > span) {
                return;
            }
            // A shorter path to w would leave a vertex at d or more, and
            // still take an arc into w.
            const bool known = std::all_of(members_.begin() + static_cast<std::ptrdiff_t>(begin),
                                           members_.begin() + static_cast<std::ptrdiff_t>(end),
                                           [&](const Member& m) {
                                               const auto w = static_cast<std::size_t>(m.vertex);
                                               return dist_[w] <= d + last_arc_[w];
                                           });
            if (known) {
                return;
            }
            // A symmetric tour ends back at the depot.
            if (u != root && u == pv.source && u == pv.sink) {
                continue;
            }
            for (const int a : fw ? p.adj.outgoing(u) : p.adj.incoming(u)) {
                if (never_taken(a)) {
                    continue;
                }
                const int w = fw ? pv.arc_to[a] : pv.arc_from[a];
                const double via = d + consumption[a];
                if (via < dist_[static_cast<std::size_t>(w)]) {
                    dist_[static_cast<std::size_t>(w)] = via;
                    open.emplace(via, w);
                }
            }
        }
    }

    using Entry = std::pair<double, int>;

    /// Room for the rounding of a path's sum of consumptions against dist_'s,
    /// relative to the largest window bound: some 10^6 additions' worth.
    static constexpr double kRoundingMargin = 1e-10;

    bool built_ = false;
    int n_main_ = 0;
    /// members_[begin_[v], begin_[v + 1]) is N(v) but v; limits_ likewise.
    std::vector<std::size_t> begin_, next_begin_;
    std::vector<Member> members_, next_members_;
    std::array<std::array<std::vector<Limit>, 2>, 2> limits_;  // [direction][main resource]
    std::vector<double> last_arc_;                             // scratch, by vertex
    std::vector<double> dist_;                                 // scratch, by vertex
};

}  // namespace bgspprc::detail
