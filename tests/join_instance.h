#pragma once

// Small instances with thousands of joins, for the tests of what a join keeps.
#include <algorithm>
#include <array>
#include <bgspprc/problem_view.h>
#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

namespace join_instance {

enum class Mode : std::uint8_t { Mono, Bidirectional, Symmetric };

/// A complete graph, both ways at one cost and load, with a depot at vertex 0
/// and, outside symmetric mode, a sink of its own. Costs are whole numbers from
/// -2 to 2, so that many paths cost the same, and loads are whole too.
struct Graph {
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> load;
    std::vector<double> lb, ub;
    std::array<const double*, 2> res{}, vlb{}, vub{};
    bgspprc::ProblemView pv;

    Graph(int n_customers, double capacity, int n_main, Mode mode, unsigned seed) {
        std::mt19937 rng(seed);
        std::uniform_int_distribution<int> price(-2, 2);
        std::uniform_int_distribution<int> demand(1, 3);
        const int sink = mode == Mode::Symmetric ? 0 : n_customers + 1;
        for (int i = 0; i <= n_customers; ++i) {
            for (int j = i + 1; j <= n_customers; ++j) {
                const double c = price(rng);
                const std::array<double, 2> d = {static_cast<double>(demand(rng)),
                                                 static_cast<double>(demand(rng))};
                for (const auto& [u, v] : {std::pair(i, j), std::pair(j, i)}) {
                    from.push_back(u);
                    to.push_back(v == 0 ? sink : v);
                    cost.push_back(c);
                    load[0].push_back(d[0]);
                    load[1].push_back(d[1]);
                }
            }
        }
        const auto n = static_cast<std::size_t>(std::max(n_customers, sink)) + 1;
        lb.assign(n, 0.0);
        ub.assign(n, capacity);
        for (std::size_t r = 0; r < 2; ++r) {
            res[r] = load[r].data();
            vlb[r] = lb.data();
            vub[r] = ub.data();
        }
        pv.n_vertices = static_cast<int>(n);
        pv.source = 0;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.n_main_resources = n_main;
        pv.arc_resource = res.data();
        pv.vertex_lb = vlb.data();
        pv.vertex_ub = vub.data();
    }
    ~Graph() = default;
    Graph(const Graph&) = delete;
    Graph& operator=(const Graph&) = delete;
    Graph(Graph&&) = delete;
    Graph& operator=(Graph&&) = delete;
};

}  // namespace join_instance
