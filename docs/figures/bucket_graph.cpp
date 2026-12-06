// Writes the bucket graph of a small SPPRC, and its optimal path, as JSON:
// what docs/figures/make_bucket_graph.py draws the documentation's figure from.

#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/resource.h>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <print>
#include <string_view>

namespace {

using bgspprc::BucketGraph;
using bgspprc::EmptyPack;
using bgspprc::ProblemView;

// Seven vertices on one time resource, the source 0 and the sink 6. The costs
// are reduced costs, as in pricing: the best path's is negative.
constexpr int kVertices = 7;
constexpr int kArcs = 11;
constexpr std::array<int, kArcs> kFrom = {0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5};
constexpr std::array<int, kArcs> kTo = {1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6};
constexpr std::array<double, kArcs> kCost = {5, 4, -6, -1, -2, -5, -4, -12, -7, 2, 3};
constexpr std::array<double, kArcs> kTime = {12, 25, 12, 24, 23, 21, 12, 12, 11, 25, 14};
constexpr std::array<double, kVertices> kLb = {0, 10, 20, 30, 60, 50, 70};
constexpr std::array<double, kVertices> kUb = {0, 40, 50, 60, 80, 80, 100};
constexpr double kStep = 10;

}  // namespace

int main() try {
    const std::array<const double*, 1> arc_resource = {kTime.data()};
    const std::array<const double*, 1> vertex_lb = {kLb.data()};
    const std::array<const double*, 1> vertex_ub = {kUb.data()};
    ProblemView pv;
    pv.n_vertices = kVertices;
    pv.source = 0;
    pv.sink = kVertices - 1;
    pv.n_arcs = kArcs;
    pv.arc_from = kFrom.data();
    pv.arc_to = kTo.data();
    pv.arc_base_cost = kCost.data();
    pv.n_resources = 1;
    pv.arc_resource = arc_resource.data();
    pv.vertex_lb = vertex_lb.data();
    pv.vertex_ub = vertex_ub.data();
    pv.n_main_resources = 1;

    BucketGraph<EmptyPack> graph(
        pv, EmptyPack{},
        {.bucket_steps = {kStep, 1.0}, .theta = 1e9, .stage = bgspprc::Stage::Exact});
    graph.build();
    const auto paths = graph.solve();
    if (paths.empty()) {
        std::println(stderr, "no path");
        return EXIT_FAILURE;
    }

    std::print("{{\"source\": {}, \"sink\": {}, \"step\": {},\n \"arcs\": [", pv.source, pv.sink,
               kStep);
    std::string_view sep;
    for (int a = 0; a < pv.n_arcs; ++a) {
        std::print("{}\n  {{\"from\": {}, \"to\": {}, \"cost\": {}, \"time\": {}}}", sep,
                   pv.arc_from[a], pv.arc_to[a], pv.arc_base_cost[a], pv.arc_resource[0][a]);
        sep = ",";
    }
    std::print("],\n \"windows\": [");
    sep = "";
    for (int v = 0; v < pv.n_vertices; ++v) {
        std::print("{}[{}, {}]", sep, pv.vertex_lb[0][v], pv.vertex_ub[0][v]);
        sep = ", ";
    }
    std::print("],\n \"buckets\": [");
    sep = "";
    for (int bi = 0; bi < graph.n_buckets(); ++bi) {
        const auto& b = graph.bucket(bi);
        std::print("{}\n  {{\"vertex\": {}, \"lb\": {}, \"ub\": {}, \"arcs\": [", sep, b.vertex,
                   b.lb[0], b.ub[0]);
        std::string_view arc_sep;
        for (const auto& ba : graph.bucket_arcs(bi, bgspprc::Direction::Forward)) {
            std::print("{}[{}, {}]", arc_sep, ba.arc_id, ba.to_bucket);
            arc_sep = ", ";
        }
        std::print("]}}");
        sep = ",";
    }
    std::print("],\n \"path\": [");
    sep = "";
    for (const int a : paths.front().arcs) {
        std::print("{}{}", sep, a);
        sep = ", ";
    }
    std::println("], \"cost\": {}}}", paths.front().reduced_cost);
    return EXIT_SUCCESS;
} catch (const std::exception& e) {
    // Not std::println: it may throw, and nothing may escape this handler.
    std::fputs("error: ", stderr);
    std::fputs(e.what(), stderr);
    std::fputc('\n', stderr);
    return EXIT_FAILURE;
}
