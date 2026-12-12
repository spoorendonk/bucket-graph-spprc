// Bucket grid sizing (#161): counts are checked in their wider types before
// any conversion to int or allocation. Also built with the float-cast and
// signed-overflow sanitizers (test_grid_ubsan), where the compiler has them.
#include <array>
#include <bgspprc/bucket_graph.h>
#include <cmath>
#include <cstddef>
#include <doctest/doctest.h>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

using namespace bgspprc;

TEST_CASE("Grid axis count is checked in double before conversion (#161)") {
    constexpr int kMax = std::numeric_limits<int>::max();
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(detail::grid_axis_count(10.0, 3.0) == 4);
    CHECK(detail::grid_axis_count(0.0, 1.0) == 1);
    CHECK(detail::grid_axis_count(-5.0, 1.0) == 1);
    CHECK(detail::grid_axis_count(static_cast<double>(kMax), 1.0) == kMax);
    CHECK_FALSE(detail::grid_axis_count(1.0, inf));  // lb + 0 · inf is NaN
    CHECK_FALSE(detail::grid_axis_count(-inf, 1.0));
    CHECK_FALSE(detail::grid_axis_count(static_cast<double>(kMax) + 0.5, 1.0));
    CHECK_FALSE(detail::grid_axis_count(static_cast<double>(kMax) + 1.0, 1.0));
    CHECK_FALSE(detail::grid_axis_count(1.0, 1e-12));
    CHECK_FALSE(detail::grid_axis_count(inf, 1.0));
    CHECK_FALSE(detail::grid_axis_count(nan, 1.0));
    CHECK_FALSE(detail::grid_axis_count(1.0, 0.0));
    CHECK_FALSE(detail::grid_axis_count(1.0, -1.0));
    CHECK_FALSE(detail::grid_axis_count(1.0, nan));
}

TEST_CASE("Grid vertex and total bucket counts are checked in int64 (#161)") {
    constexpr int kMax = std::numeric_limits<int>::max();
    CHECK(detail::grid_add_vertex(0, {kMax, 1}) == kMax);
    CHECK(detail::grid_add_vertex(kMax - 1, {1, 1}) == kMax);
    CHECK_FALSE(detail::grid_add_vertex(1, {kMax, 1}));
    CHECK_FALSE(detail::grid_add_vertex(kMax, {1, 1}));
    CHECK(detail::grid_add_vertex(0, {46341, 46340}) == 46341 * 46340);  // just under 2^31
    CHECK_FALSE(detail::grid_add_vertex(0, {46341, 46341}));
    CHECK_FALSE(detail::grid_add_vertex(0, {kMax, kMax}));
    CHECK_FALSE(detail::grid_add_vertex(kMax, {kMax, kMax}));
}

namespace {
// Two vertices, window [0, 1] on the one main resource.
struct UnitWindowGraph {
    int from[1] = {0};
    int to[1] = {1};
    double cost[1] = {-1.0};
    double time_d[1] = {0.5};
    double tw_lb[2] = {0.0, 0.0};
    double tw_ub[2] = {1.0, 1.0};
    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};
    ProblemView pv;

    UnitWindowGraph() {
        pv.n_vertices = 2;
        pv.source = 0;
        pv.sink = 1;
        pv.n_arcs = 1;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};
}  // namespace

namespace {
// 0 → 1 → 2 on windows [0, 1], consuming 0.25 then 0.5: the label at vertex 1
// (q = 0.25) reaches the sink only from the bucket it belongs in, since
// 0.75 + 0.5 > 1.
struct UnitWindowChain {
    int from[2] = {0, 1};
    int to[2] = {1, 2};
    double cost[2] = {-1.0, -1.0};
    double time_d[2] = {0.25, 0.5};
    double tw_lb[3] = {0.0, 0.0, 0.0};
    double tw_ub[3] = {1.0, 1.0, 1.0};
    const double* arc_res[1] = {time_d};
    const double* v_lb[1] = {tw_lb};
    const double* v_ub[1] = {tw_ub};
    ProblemView pv;

    UnitWindowChain() {
        pv.n_vertices = 3;
        pv.source = 0;
        pv.sink = 2;
        pv.n_arcs = 2;
        pv.arc_from = from;
        pv.arc_to = to;
        pv.arc_base_cost = cost;
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;
    }
};
}  // namespace

TEST_CASE("A step too fine for its window is refused, the grid kept (#161)") {
    UnitWindowChain g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {0.25, 0.0}, .theta = 1e9});
    bg.build();
    REQUIRE(bg.n_buckets() == 12);

    // 1 / 1e-12 buckets per vertex do not fit an int: refused before the cast.
    bg.set_vertex_bucket_steps({{1e-12, 0.0}, {1e-12, 0.0}, {1e-12, 0.0}});
    CHECK_THROWS_AS(bg.build(), std::invalid_argument);
    CHECK(bg.n_buckets() == 12);  // the old grid is untouched

    // Three vertices of 2^30 buckets each fit an axis but not the total.
    bg.set_vertex_bucket_steps({{0x1p-30, 0.0}, {0x1p-30, 0.0}, {0x1p-30, 0.0}});
    CHECK_THROWS_AS(bg.build(), std::invalid_argument);
    CHECK(bg.n_buckets() == 12);

    // The kept grid still places labels by its own steps, not the refused
    // ones: by 2^-30 the vertex-1 label would land in [0.75, 1] and miss
    // the sink.
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == doctest::Approx(-2.0));

    // The refusal put the request back to the kept grid's (uniform 0.25, no
    // per-vertex steps), so the next rebuild is that grid again.
    CHECK(bg.bucket_steps()[0] == 0.25);
    bg.build();
    CHECK(bg.n_buckets() == 12);

    // One step pair per vertex, or none for the uniform steps.
    CHECK_THROWS_AS(bg.set_vertex_bucket_steps({{0.25, 0.0}}), std::invalid_argument);
    bg.set_vertex_bucket_steps({{0.5, 0.0}, {0.5, 0.0}, {0.5, 0.0}});
    bg.build();
    CHECK(bg.n_buckets() == 6);
    // Refused per-vertex steps give way to the kept grid's per-vertex ones.
    bg.set_vertex_bucket_steps({{1e-12, 0.0}, {1e-12, 0.0}, {1e-12, 0.0}});
    CHECK_THROWS_AS(bg.build(), std::invalid_argument);
    bg.build();
    CHECK(bg.n_buckets() == 6);
    bg.set_vertex_bucket_steps({});
    bg.build();
    CHECK(bg.n_buckets() == 12);

    // A refused build puts ξ back too (with the uniform steps it halved), so
    // the next doubling starts from the kept grid's ξ, not the refused one.
    const double xi0 = bg.xi();
    bg.double_xi();
    REQUIRE(bg.xi() == 2.0 * xi0);
    REQUIRE(bg.bucket_steps()[0] == 0.125);
    bg.set_vertex_bucket_steps({{1e-12, 0.0}, {1e-12, 0.0}, {1e-12, 0.0}});
    CHECK_THROWS_AS(bg.build(), std::invalid_argument);
    CHECK(bg.xi() == xi0);
    CHECK(bg.bucket_steps()[0] == 0.25);
    bg.build();
    CHECK(bg.n_buckets() == 12);

    // The issue's input: an explicit uniform step of 1e-12 on [0, 1].
    BucketGraph<EmptyPack> fine(g.pv, EmptyPack{}, {.bucket_steps = {1e-12, 0.0}});
    CHECK_THROWS_AS(fine.build(), std::invalid_argument);
}

TEST_CASE("A refused rebuild puts back which steps follow xi (#192)") {
    UnitWindowChain g;
    // ξ = 3 on [0, 1]: the derived step is 1/3 rounded, 0.3.
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {0.0, 0.0}, .xi = 3.0});
    bg.build();
    REQUIRE(bg.bucket_steps()[0] == 0.3);
    const int kept = bg.n_buckets();

    // Halving makes the step explicit; the refused build puts it back derived.
    REQUIRE(bg.adapt_bucket_steps(2.0));
    REQUIRE(bg.bucket_steps()[0] == 0.15);
    bg.set_vertex_bucket_steps({{1e-12, 0.0}, {1e-12, 0.0}, {1e-12, 0.0}});
    CHECK_THROWS_AS(bg.build(), std::invalid_argument);
    CHECK(bg.bucket_steps()[0] == 0.3);
    CHECK(bg.xi() == 3.0);
    CHECK(bg.n_buckets() == kept);

    // So doubling ξ derives the step from ξ = 6 again (1/6 rounds to 0.2),
    // rather than halving 0.3 as an explicit step.
    bg.double_xi();
    CHECK(bg.xi() == 6.0);
    CHECK(bg.bucket_steps()[0] == 0.2);
}

TEST_CASE("Boundary q values keep their buckets after the #161 checks") {
    UnitWindowGraph g;
    BucketGraph<EmptyPack> bg(g.pv, EmptyPack{}, {.bucket_steps = {0.25, 0.0}, .theta = 1e9});
    bg.build();
    REQUIRE(bg.n_buckets() == 8);
    // Each vertex's four buckets tile [0, 1] in order, the last ending at ub.
    for (int v = 0; v < 2; ++v) {
        for (int k = 0; k < 4; ++k) {
            const Bucket& b = bg.bucket((v * 4) + k);
            CHECK(b.vertex == v);
            CHECK(b.lb[0] == doctest::Approx(0.25 * k));
            CHECK(b.ub[0] == doctest::Approx(0.25 * (k + 1)));
        }
    }
    // The arc 0 → 1 consumes 0.5, so source bucket k arrives at q = 0.25k + 0.5:
    // on an edge (0.5, 0.75), at the window's ub (1.0), or past it (no arc).
    const std::array<int, 4> expected = {4 + 2, 4 + 3, 4 + 3, -1};
    for (int k = 0; k < 4; ++k) {
        const auto& arcs = bg.bucket_arcs(k, Direction::Forward);
        if (expected[k] < 0) {
            CHECK(arcs.empty());
            continue;
        }
        REQUIRE(arcs.size() == 1);
        CHECK(arcs[0].to_bucket == expected[k]);
    }
    auto paths = bg.solve();
    REQUIRE(paths.size() == 1);
    CHECK(paths[0].reduced_cost == doctest::Approx(-1.0));
}

TEST_CASE("Buckets tile their window with no rounding gap, and labels land in theirs (#269)") {
    // Steps and windows inexact in binary. The source is at 0 and has one arc
    // per probed value of vertex 1's window, so an arc's to_bucket is where
    // the grid places that value.
    struct Axis {
        double lb;
        double ub;
        double step;
    };
    for (const Axis& a :
         {Axis{.lb = 0.0, .ub = 3.0, .step = 0.3}, Axis{.lb = 0.0, .ub = 7.0, .step = 0.7},
          Axis{.lb = 0.1, .ub = 4.0, .step = 0.1}, Axis{.lb = 0.7, .ub = 207.0, .step = 1.1},
          Axis{.lb = 1.3, .ub = 9.7, .step = 0.6}}) {
        CAPTURE(a.lb);
        CAPTURE(a.ub);
        CAPTURE(a.step);
        std::vector<double> probes = {a.lb, a.ub};
        for (int k = 1; a.lb + k * a.step < a.ub; ++k) {
            const double edge = a.lb + k * a.step;
            for (const double q : {std::nextafter(edge, a.lb), edge, std::nextafter(edge, a.ub)}) {
                probes.push_back(q);
            }
        }
        const auto n_arcs = static_cast<int>(probes.size());
        const std::vector<int> from(probes.size(), 0);
        const std::vector<int> to(probes.size(), 1);
        const std::vector<double> cost(probes.size(), 1.0);
        const std::array<double, 2> lb = {0.0, a.lb};
        const std::array<double, 2> ub = {0.0, a.ub};
        const double* arc_res[] = {probes.data()};
        const double* v_lb[] = {lb.data()};
        const double* v_ub[] = {ub.data()};
        ProblemView pv;
        pv.n_vertices = 2;
        pv.source = 0;
        pv.sink = 1;
        pv.n_arcs = n_arcs;
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = 1;
        pv.arc_resource = arc_res;
        pv.vertex_lb = v_lb;
        pv.vertex_ub = v_ub;
        pv.n_main_resources = 1;

        BucketGraph<EmptyPack> bg(pv, EmptyPack{}, {.bucket_steps = {a.step, 0.0}});
        bg.build();
        const int n = bg.n_buckets();
        REQUIRE(n > 2);
        CHECK(bg.bucket(1).lb[0] == a.lb);
        for (int bi = 1; bi + 1 < n; ++bi) {
            CHECK(bg.bucket(bi).ub[0] == bg.bucket(bi + 1).lb[0]);
        }
        CHECK(bg.bucket(n - 1).ub[0] == a.ub);

        const auto& arcs = bg.bucket_arcs(0, Direction::Forward);
        REQUIRE(arcs.size() == probes.size());
        for (const auto& arc : arcs) {
            const double q = probes[static_cast<std::size_t>(arc.arc_id)];
            CAPTURE(q);
            const Bucket& b = bg.bucket(arc.to_bucket);
            CHECK(b.lb[0] <= q);
            CHECK((q < b.ub[0] || (arc.to_bucket == n - 1 && q == b.ub[0])));
        }
    }
}

TEST_CASE("Label-based elimination's B-bar sets are sized in size_t (#190)") {
    constexpr int kMax = std::numeric_limits<int>::max();
    constexpr std::size_t kSizeMax = std::numeric_limits<std::size_t>::max();
    // 100 arcs at a vertex of 1000 buckets, of 1.4M buckets in all: past INT_MAX
    // words, which an int count wrapped below what the elimination reads.
    const int n_words = (1400 * 1000 + 63) / 64;
    const std::optional<std::size_t> words = detail::b_bar_words(100, 1000, n_words);
    REQUIRE(words.has_value());
    const std::size_t n = words.value_or(0);
    CHECK(n == std::size_t{100} * 1000 * static_cast<std::size_t>(n_words));
    CHECK(n > static_cast<std::size_t>(kMax));

    CHECK(detail::b_bar_words(0, kMax, kMax) == std::size_t{0});
    CHECK(detail::b_bar_words(kMax, 0, kMax) == std::size_t{0});
    CHECK(detail::b_bar_words(kMax, kMax, 0) == std::size_t{0});
    CHECK(detail::b_bar_words(1, 1, 1) == std::size_t{1});
    // Every arc of a vertex holding a whole grid near INT_MAX buckets.
    const auto big = static_cast<std::size_t>(kMax);
    const std::optional<std::size_t> most = detail::b_bar_words(kMax, kMax, 1);
    if (big * big / big == big) {  // size_t of 64 bits
        CHECK(most == big * big);
    } else {
        CHECK_FALSE(most);
    }
    CHECK_FALSE(detail::b_bar_words(kMax, kMax, (kMax / 64) + 1));
    CHECK(kSizeMax / big / big < static_cast<std::size_t>((kMax / 64) + 1));
}
