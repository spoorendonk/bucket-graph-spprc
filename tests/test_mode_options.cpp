// The options whose default goes by the mode and the number of main resources
// (#347): cross_join, side_join_bound, drop_below_midpoint, scc_c_best and
// skip_batch_sorts. What is on by default, that a value set always wins, and
// that a default neither makes the constructor refuse options nor takes the
// effect from one the caller turned on.

#include <array>
#include <bgspprc/bucket_graph.h>
#include <bgspprc/executor.h>
#include <bgspprc/problem_view.h>
#include <bgspprc/resource.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace bgspprc;

namespace {

using BG = BucketGraph<EmptyPack>;
using S = Solver<EmptyPack>;

enum class Mode : std::uint8_t { Mono, Bidirectional, Symmetric };
constexpr std::array kModes = {Mode::Mono, Mode::Bidirectional, Mode::Symmetric};

template <typename Options>
void set_mode(Options& o, Mode mode) {
    o.bidirectional = mode == Mode::Bidirectional;
    o.symmetric = mode == Mode::Symmetric;
}

/// Six vertices and an arc between any two, the costs and loads symmetric. The
/// source is vertex 0 and the sink the last one, or in symmetric mode 0 too.
struct Fixture {
    static constexpr int kVertices = 6;
    std::vector<int> from, to;
    std::vector<double> cost;
    std::array<std::vector<double>, 2> use, lb, ub;
    std::array<const double*, 2> use_ptr{}, lb_ptr{}, ub_ptr{};
    ProblemView pv;

    Fixture(int n_main, bool one_depot) {
        for (int i = 0; i < kVertices; ++i) {
            for (int j = 0; j < kVertices; ++j) {
                if (i == j) {
                    continue;
                }
                from.push_back(i);
                to.push_back(j);
                cost.push_back(((i * j) % 5) - 3.0);
                use[0].push_back(1.0 + ((i + j) % 3));
                use[1].push_back(1.0 + ((i * j) % 2));
            }
        }
        for (std::size_t r = 0; r < 2; ++r) {
            lb[r].assign(kVertices, 0.0);
            ub[r].assign(kVertices, 12.0);
            use_ptr[r] = use[r].data();
            lb_ptr[r] = lb[r].data();
            ub_ptr[r] = ub[r].data();
        }
        pv.n_vertices = kVertices;
        pv.source = 0;
        pv.sink = one_depot ? 0 : kVertices - 1;
        pv.n_arcs = static_cast<int>(from.size());
        pv.arc_from = from.data();
        pv.arc_to = to.data();
        pv.arc_base_cost = cost.data();
        pv.n_resources = n_main;
        pv.n_main_resources = n_main;
        pv.arc_resource = use_ptr.data();
        pv.vertex_lb = lb_ptr.data();
        pv.vertex_ub = ub_ptr.data();
    }
    Fixture(const Fixture&) = delete;
    Fixture& operator=(const Fixture&) = delete;
};

BG::Options base_options(Mode mode) {
    BG::Options o;
    o.bucket_steps = {2.0, 4.0};
    set_mode(o, mode);
    return o;
}

bool same(const detail::ModeOptions& a, const detail::ModeOptions& b) {
    return a.cross_join == b.cross_join && a.side_join_bound == b.side_join_bound &&
           a.drop_below_midpoint == b.drop_below_midpoint && a.scc_c_best == b.scc_c_best &&
           a.skip_batch_sorts == b.skip_batch_sorts;
}

/// The defaults of #347's runs, spelled out rather than computed.
detail::ModeOptions expected(Mode mode, int n_main) {
    switch (mode) {
        case Mode::Bidirectional:
            return {.cross_join = true,
                    .side_join_bound = true,
                    .drop_below_midpoint = n_main == 2,
                    .scc_c_best = true,
                    .skip_batch_sorts = true};
        case Mode::Symmetric:
            return {.cross_join = true, .scc_c_best = true, .skip_batch_sorts = true};
        case Mode::Mono:
            break;
    }
    return {.scc_c_best = true, .skip_batch_sorts = true};
}

struct Field {
    const char* name;
    std::optional<bool> BG::Options::* graph;
    std::optional<bool> S::Options::* solver;
    bool detail::ModeOptions::* in_force;
};
const std::array kFields = {
    Field{.name = "cross_join",
          .graph = &BG::Options::cross_join,
          .solver = &S::Options::cross_join,
          .in_force = &detail::ModeOptions::cross_join},
    Field{.name = "side_join_bound",
          .graph = &BG::Options::side_join_bound,
          .solver = &S::Options::side_join_bound,
          .in_force = &detail::ModeOptions::side_join_bound},
    Field{.name = "drop_below_midpoint",
          .graph = &BG::Options::drop_below_midpoint,
          .solver = &S::Options::drop_below_midpoint,
          .in_force = &detail::ModeOptions::drop_below_midpoint},
    Field{.name = "scc_c_best",
          .graph = &BG::Options::scc_c_best,
          .solver = &S::Options::scc_c_best,
          .in_force = &detail::ModeOptions::scc_c_best},
    Field{.name = "skip_batch_sorts",
          .graph = &BG::Options::skip_batch_sorts,
          .solver = &S::Options::skip_batch_sorts,
          .in_force = &detail::ModeOptions::skip_batch_sorts},
};

}  // namespace

TEST_CASE("Mode defaults: what is on by mode and main resources (#347)") {
    for (const Mode mode : kModes) {
        for (const int n_main : {1, 2}) {
            CAPTURE(static_cast<int>(mode), n_main);
            const Fixture f(n_main, mode == Mode::Symmetric);
            const BG bg(f.pv, EmptyPack{}, base_options(mode));
            CHECK(same(bg.mode_options(), expected(mode, n_main)));

            S::Options so;
            set_mode(so, mode);
            const S solver(f.pv, EmptyPack{}, so);
            CHECK(same(solver.mode_options(), expected(mode, n_main)));
        }
    }
}

TEST_CASE("Mode defaults: a value set wins, alone (#347)") {
    for (const Mode mode : kModes) {
        for (const int n_main : {1, 2}) {
            const Fixture f(n_main, mode == Mode::Symmetric);
            for (const Field& field : kFields) {
                for (const bool value : {false, true}) {
                    CAPTURE(static_cast<int>(mode), n_main, field.name, value);
                    auto o = base_options(mode);
                    o.*field.graph = value;
                    S::Options so;
                    set_mode(so, mode);
                    so.*field.solver = value;
                    // Asked for in mono mode, cross_join is an error still.
                    if (mode == Mode::Mono && value && field.graph == &BG::Options::cross_join) {
                        CHECK_THROWS_AS(BG(f.pv, EmptyPack{}, o), std::invalid_argument);
                        CHECK_THROWS_AS(S(f.pv, EmptyPack{}, so), std::invalid_argument);
                        continue;
                    }
                    auto want = expected(mode, n_main);
                    want.*field.in_force = value;
                    CHECK(same(BG(f.pv, EmptyPack{}, o).mode_options(), want));
                    CHECK(same(S(f.pv, EmptyPack{}, so).mode_options(), want));
                }
            }
        }
    }
}

TEST_CASE("Mode defaults: cross_join gives way to what excludes it (#347)") {
    struct Excluder {
        const char* name;
        bool BG::Options::* graph;
        bool S::Options::* solver;
        bool refused;       // with cross_join asked for: an error, else no effect
        bool in_symmetric;  // both hold there too, else in bidirectional mode only
    };
    const std::array excluders = {
        Excluder{.name = "join_dominance",
                 .graph = &BG::Options::join_dominance,
                 .solver = &S::Options::join_dominance,
                 .refused = true,
                 .in_symmetric = true},
        Excluder{.name = "balance_midpoint",
                 .graph = &BG::Options::balance_midpoint,
                 .solver = &S::Options::balance_midpoint,
                 .refused = true,
                 .in_symmetric = false},
        Excluder{.name = "join_skip_extended",
                 .graph = &BG::Options::join_skip_extended,
                 .solver = &S::Options::join_skip_extended,
                 .refused = false,
                 .in_symmetric = true},
        Excluder{.name = "arrival_prune",
                 .graph = &BG::Options::arrival_prune,
                 .solver = &S::Options::arrival_prune,
                 .refused = false,
                 .in_symmetric = false},
    };
    for (const Mode mode : kModes) {
        for (const int n_main : {1, 2}) {
            const Fixture f(n_main, mode == Mode::Symmetric);
            for (const Excluder& ex : excluders) {
                CAPTURE(static_cast<int>(mode), n_main, ex.name);
                auto o = base_options(mode);
                o.*ex.graph = true;
                S::Options so;
                set_mode(so, mode);
                so.*ex.solver = true;

                // Unset: no error, and off, the other defaults as they were.
                auto want = expected(mode, n_main);
                want.cross_join = want.cross_join && mode == Mode::Symmetric && !ex.in_symmetric;
                CHECK(same(BG(f.pv, EmptyPack{}, o).mode_options(), want));
                CHECK(same(S(f.pv, EmptyPack{}, so).mode_options(), want));

                // It solves as with that setting given by hand.
                BG unset(f.pv, EmptyPack{}, o);
                unset.build();
                const auto paths = unset.solve();
                CHECK(unset.cross_join_active() == want.cross_join);
                auto given = o;
                given.cross_join = want.cross_join;
                BG by_hand(f.pv, EmptyPack{}, given);
                by_hand.build();
                CHECK(by_hand.solve().size() == paths.size());
                CHECK(by_hand.labels_created() == unset.labels_created());

                // Both turned on: an error where they exclude one another.
                if (mode == Mode::Mono) {
                    continue;
                }
                o.cross_join = true;
                so.cross_join = true;
                if (ex.refused && (ex.in_symmetric || mode == Mode::Bidirectional)) {
                    CHECK_THROWS_AS(BG(f.pv, EmptyPack{}, o), std::invalid_argument);
                    CHECK_THROWS_AS(S(f.pv, EmptyPack{}, so), std::invalid_argument);
                } else {
                    CHECK(BG(f.pv, EmptyPack{}, o).mode_options().cross_join);
                    CHECK(S(f.pv, EmptyPack{}, so).mode_options().cross_join);
                }
            }
        }
    }
}

TEST_CASE("Mode defaults: arrival_prune turns cross_join off only where it acts (#347)") {
    ThreadPool pool(2);
    const ThreadPoolExecutor exec(pool);
    using Parallel = BucketGraph<EmptyPack, ThreadPoolExecutor>;
    const Fixture f(2, false);
    const auto solve = [&](bool arrival_prune, bool parallel_bidir) {
        Parallel::Options o;
        o.bucket_steps = {2.0, 4.0};
        o.bidirectional = true;
        o.parallel_bidir = parallel_bidir;
        o.arrival_prune = arrival_prune;
        Parallel bg(f.pv, EmptyPack{}, o, exec);
        bg.build();
        CHECK_FALSE(bg.solve().empty());
        return std::pair(bg.mode_options().cross_join, bg.labels_created());
    };
    // Both directions at once: the option has no effect, so it changes nothing.
    CHECK(solve(true, true) == solve(false, true));
    CHECK(solve(true, true).first);
    // One after the other on the same executor: it acts, and cross_join gives way.
    CHECK_FALSE(solve(true, false).first);
    CHECK(solve(false, false).first);
}

TEST_CASE("Mode defaults: an unset solve is the one with the set turned on by hand (#347)") {
    for (const Mode mode : kModes) {
        for (const int n_main : {1, 2}) {
            CAPTURE(static_cast<int>(mode), n_main);
            const Fixture f(n_main, mode == Mode::Symmetric);
            BG unset(f.pv, EmptyPack{}, base_options(mode));
            auto o = base_options(mode);
            const auto want = expected(mode, n_main);
            for (const Field& field : kFields) {
                o.*field.graph = want.*field.in_force;
            }
            BG set(f.pv, EmptyPack{}, o);
            unset.build();
            set.build();
            const auto a = unset.solve();
            const auto b = set.solve();
            REQUIRE_FALSE(a.empty());
            REQUIRE(a.size() == b.size());
            CHECK(a.front().vertices == b.front().vertices);
            CHECK(a.front().reduced_cost == b.front().reduced_cost);
            CHECK(unset.labels_created() == set.labels_created());

            // And finds what a solve with all of them off does.
            for (const Field& field : kFields) {
                o.*field.graph = false;
            }
            BG none(f.pv, EmptyPack{}, o);
            none.build();
            const auto c = none.solve();
            REQUIRE_FALSE(c.empty());
            CHECK(std::abs(a.front().reduced_cost - c.front().reduced_cost) < 1e-9);
        }
    }
}

TEST_CASE("Mode defaults: they follow a view labelled forward only (#347, #271, #277)") {
    for (const Mode mode : {Mode::Bidirectional, Mode::Symmetric}) {
        for (const int n_main : {1, 2}) {
            CAPTURE(static_cast<int>(mode), n_main);
            Fixture f(n_main, mode == Mode::Symmetric);
            BG bg(f.pv, EmptyPack{}, base_options(mode));
            bg.build();
            CHECK(same(bg.mode_options(), expected(mode, n_main)));

            // Changed in place: the next build() finds the mode anew. An arc
            // between two customers, which any mode may take.
            std::size_t a = 0;
            while (f.from[a] != 1 || f.to[a] != 2) {
                ++a;
            }
            const double was = std::exchange(f.use[0][a], -1.0);
            bg.build();
            CHECK_FALSE(bg.bidirectional());
            CHECK(same(bg.mode_options(), expected(Mode::Mono, n_main)));
            CHECK_FALSE(bg.cross_join_active());

            // From the constructor on: no error either, asked for or not.
            CHECK(same(BG(f.pv, EmptyPack{}, base_options(mode)).mode_options(),
                       expected(Mode::Mono, n_main)));
            auto o = base_options(mode);
            o.cross_join = true;
            CHECK_FALSE(BG(f.pv, EmptyPack{}, o).cross_join_active());

            f.use[0][a] = was;
            bg.build();
            CHECK(bg.bidirectional());
            CHECK(same(bg.mode_options(), expected(mode, n_main)));
        }
    }
}
