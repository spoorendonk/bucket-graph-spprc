#pragma once

// Small graphs with ng sets for the tests that compare solves with a reference
// on many random instances.
#include <algorithm>
#include <array>
#include <bgspprc/problem_view.h>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

namespace ng_test {

using bgspprc::ProblemView;

using Sets = std::vector<std::vector<int>>;

/// A graph and the arrays a ProblemView borrows. The view points into them, so
/// the graph stays where it is.
struct Graph {
    int n;
    int n_main;
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> use, lb, ub;  // by main resource
    std::array<const double*, 2> arc_res{}, v_lb{}, v_ub{};
    ProblemView pv;

    /// Every window starts as [0, horizon].
    Graph(int n_vertices, int main_resources, double horizon)
        : n(n_vertices), n_main(main_resources) {
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(static_cast<std::size_t>(n), 0.0);
            ub[r].assign(static_cast<std::size_t>(n), horizon);
        }
    }
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;

    void add(int i, int j, double c, double use0, double use1 = 0.0) {
        from.push_back(i);
        to.push_back(j);
        cost.push_back(c);
        use[0].push_back(use0);
        use[1].push_back(use1);
    }

    /// Fills the view; call once every arc is added.
    void finish(int sink) {
        for (std::size_t r = 0; r < 2; ++r) {
            arc_res[r] = use[r].data();
            v_lb[r] = lb[r].data();
            v_ub[r] = ub[r].data();
        }
        pv.n_vertices = n;
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.arc_resource = arc_res.data();
        pv.vertex_lb = v_lb.data();
        pv.vertex_ub = v_ub.data();
        pv.n_main_resources = n_main;
    }

    template <typename Ng>
    [[nodiscard]] Ng ng(const Sets& sets) const {
        return Ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, sets);
    }
};

enum class Mode : std::uint8_t { Mono, Bidir, Symmetric };

/// Random costs in [-10, 10] and integer consumptions that need not satisfy
/// the triangle inequality. Symmetric mode has one depot, one window per
/// resource and the same numbers on an arc and its mirror. Each pair of
/// customers is joined with probability `density`.
inline void fill_random(Graph& g, unsigned seed, Mode mode, double density = 1.0) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> cost(-10.0, 10.0);
    std::uniform_int_distribution<int> time(1, 9);
    std::uniform_int_distribution<int> load(1, 4);
    std::uniform_int_distribution<int> open(0, 12);
    std::uniform_int_distribution<int> width(4, 14);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    const bool symmetric = mode == Mode::Symmetric;
    const int customers_end = symmetric ? g.n : g.n - 1;
    const int sink = symmetric ? 0 : g.n - 1;
    if (!symmetric) {
        for (int v = 1; v < customers_end; ++v) {
            g.lb[0][static_cast<std::size_t>(v)] = open(rng);
            g.ub[0][static_cast<std::size_t>(v)] =
                g.lb[0][static_cast<std::size_t>(v)] + width(rng);
        }
    }
    std::ranges::fill(g.ub[1], 12.0);
    for (int i = 1; i < customers_end; ++i) {
        for (int j = i + 1; j < customers_end; ++j) {
            if (density < 1.0 && unit(rng) >= density) {
                continue;
            }
            const double c = cost(rng);
            const double t = time(rng);
            const double d = load(rng);
            g.add(i, j, c, t, d);
            // Two draws in one argument list come in the compiler's order, so
            // GCC and Clang would test different instances.
            const double back_d = symmetric ? d : load(rng);
            const double back_t = symmetric ? t : time(rng);
            const double back_c = symmetric ? c : cost(rng);
            g.add(j, i, back_c, back_t, back_d);
        }
        const double c = cost(rng);
        const double t = time(rng);
        g.add(0, i, c, t, 1.0);
        const double sink_t = symmetric ? t : time(rng);
        const double sink_c = symmetric ? c : cost(rng);
        g.add(i, sink, sink_c, sink_t, 1.0);
    }
    g.finish(sink);
}

/// N(v) = every vertex when `size` is 0, else v and the `size` - 1 after it,
/// less the depot, which a symmetric tour comes back to.
inline Sets make_sets(int n, int size) {
    Sets sets(static_cast<std::size_t>(n));
    for (int v = 0; v < n; ++v) {
        auto& s = sets[static_cast<std::size_t>(v)];
        const int k = size == 0 ? n : size;
        for (int i = 0; i < k; ++i) {
            if (const int w = (v + i) % n; w != 0) {
                s.push_back(w);
            }
        }
    }
    return sets;
}

}  // namespace ng_test
