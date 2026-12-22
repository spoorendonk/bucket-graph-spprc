/// VRPSolver pricing problems (#281): the JSON reader, the checks of a file,
/// and the problems solved with their cuts against a brute force.

#include "approx.h"
#include "instance_io.h"
#include "json_reader.h"
#include "pricing_io.h"

#include <algorithm>
#include <array>
#include <bgspprc/r1c.h>
#include <bgspprc/resource.h>
#include <bgspprc/resources/ng_path.h>
#include <bgspprc/solver.h>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_exception.hpp>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <random>
#include <ranges>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace bgspprc;

static std::string pricing_text(const std::string& name) {
    std::ifstream file(std::string(FIXTURE_DIR) + "/pricing/" + name);
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

// ── JSON ──

// The error of reading all of text as one value, or empty.
static std::string json_error(const std::string& text) {
    io::JsonReader in(text, "json");
    try {
        in.skip();
        in.end();
    } catch (const std::runtime_error& e) {
        return e.what();
    }
    return {};
}

TEST_CASE("JsonReader: reads what JSON allows") {
    for (const char* text :
         {"0", "-0", "-0.5e-3", "1E+2", "\"\"", R"("a\"\\\/\b\f\n\r\t\u00e9")", "true", "false",
          "null", "[]", "{}", " [ 1 , [ ] , { } ] ", "{\"a\": 1, \"b\": {\"a\": [2, null]}}\r\n"}) {
        CAPTURE(text);
        CHECK(json_error(text).empty());
    }
    io::JsonReader in(R"( {"s": "a\n\u0041", "x": -2.5e1, "k": [3, -4]} )", "json");
    std::string s;
    double x = 0;
    std::vector<int> k;
    in.object([&](std::string_view key) {
        if (key == "s") {
            s = in.string();
        } else if (key == "x") {
            x = in.number();
        } else {
            in.array([&] { k.push_back(in.integer()); });
        }
    });
    in.end();
    CHECK(s == "a\n\\u0041");
    CHECK(x == -25.0);
    CHECK(k == std::vector<int>{3, -4});
}

TEST_CASE("JsonReader: refuses what JSON does not allow") {
    for (const char* text : {"",          " ",          "nan",         "inf",
                             "+1",        "01",         ".5",          "1.",
                             "1e",        "-",          "0x1",         "tru",
                             "nulls",     "[1,]",       "[,1]",        "[1 2]",
                             "[1",        R"({"a" 1})", R"({"a":1,})", "{a:1}",
                             R"({"a":1)", R"("a)",      R"("\x")",     R"("\u12g4")",
                             "\"a\nb\"",  "1 2",        "'a'",         R"({"a":1,"a":2})",
                             "[}"}) {
        CAPTURE(text);
        CHECK_FALSE(json_error(text).empty());
    }
    CHECK(json_error(std::string(64, '[') + std::string(64, ']')).empty());
    CHECK(json_error(std::string(100000, '[')).contains("nested too deep"));
    // The field and the byte, not the text there.
    CHECK(json_error(R"({"a": {"b": [1, secret]}})") == "json: a.b: expected a number (byte 16)");
}

TEST_CASE("JsonReader: numbers keep to their type") {
    const auto integer = [](std::string_view text) {
        return io::JsonReader(text, "json").integer();
    };
    const auto number = [](std::string_view text) { return io::JsonReader(text, "json").number(); };
    CHECK(integer("2147483647") == std::numeric_limits<int>::max());
    CHECK_THROWS_MATCHES(integer("2147483648"), std::runtime_error,
                         Catch::Matchers::Message("json: number out of range (byte 10)"));
    CHECK_THROWS_MATCHES(integer("1.0"), std::runtime_error,
                         Catch::Matchers::Message("json: expected an integer (byte 3)"));
    CHECK_THROWS_MATCHES(integer("1e2"), std::runtime_error,
                         Catch::Matchers::Message("json: expected an integer (byte 3)"));
    CHECK(number("0.1") == 0.1);
    CHECK_THROWS_MATCHES(number("1e999"), std::runtime_error,
                         Catch::Matchers::Message("json: number out of range (byte 5)"));
}

// ── The file ──

TEST_CASE("read_pricing: the problem of a file") {
    std::istringstream in(pricing_text("tiny_arc.json"));
    const auto p = io::read_pricing(in);
    const io::Instance& inst = p.inst;
    CHECK(inst.n_vertices == 8);
    CHECK(inst.source == 0);
    CHECK(inst.sink == 7);
    CHECK(inst.n_main_resources == 1);
    CHECK(inst.cap_ub == std::vector<double>(8, 10.0));
    REQUIRE(inst.arc_cost.size() == 42);
    // Arc 0 leaves the source, so it has the fixed cost; arc 7 is (1, 3).
    CHECK(inst.arc_cost[0] == -2.75 + 23.5);
    CHECK(inst.arc_demand[0] == 1.5);
    CHECK(inst.arc_cost[7] == -16.75);
    CHECK(inst.arc_demand[7] == 2.0);
    CHECK(inst.ng_neighbors[4] == std::vector<int>{3, 4, 5});
    CHECK(p.vertex_cuts.empty());
    REQUIRE(p.n_cuts() == 5);
    CHECK(p.arc_cuts[1].base_set == std::vector<int>{3, 4, 5});
    CHECK(p.arc_cuts[1].dual_value == -6.0);
    CHECK(p.arc_cuts[1].memory_arcs.front() == std::pair{14, 4});

    std::istringstream by_vertex(pricing_text("tiny_vertex.json"));
    const auto q = io::read_pricing(by_vertex);
    CHECK(q.arc_cuts.empty());
    CHECK(q.vertex_cuts.size() == 5);
}

struct PricingEdit {
    std::string from;
    std::string to;
    std::string error;  // a part of the message
};

// Every edit of the fixture, at the first place it has `from`, must throw
// std::runtime_error with its message.
static void check_pricing_edits(const char* name, const std::vector<PricingEdit>& edits) {
    for (const PricingEdit& edit : edits) {
        CAPTURE(edit.from);
        CAPTURE(edit.to);
        std::string text = pricing_text(name);
        const auto pos = text.find(edit.from);
        REQUIRE(pos != std::string::npos);
        text.replace(pos, edit.from.size(), edit.to);
        std::istringstream in(text);
        std::string error;
        try {
            io::read_pricing(in);
        } catch (const std::runtime_error& e) {
            error = e.what();
        }
        CAPTURE(error);
        CHECK(error.contains(edit.error));
    }
}

TEST_CASE("read_pricing: data outside the format throws") {
    check_pricing_edits(
        "tiny_arc.json",
        {
            {.from = "pricing-2", .to = "pricing-3", .error = "format is not"},
            {.from = R"("capacity": 10,)", .to = "", .error = "capacity is missing"},
            {.from = R"("capacity": 10)", .to = R"("capacity": 0)", .error = "not positive"},
            {.from = R"("capacity": 10)",
             .to = R"("capacity": 10.5)",
             .error = "capacity: expected"},
            {.from = R"("capacity": 10,)",
             .to = R"("capacity": 10, "capacity": 9,)",
             .error = "capacity: given twice"},
            {.from = R"("sink": 7)", .to = R"("sink": 6)", .error = "the sink not"},
            {.from = R"("num_customers": 6)",
             .to = R"("num_customers": 7)",
             .error = "demand does"},
            {.from = R"("num_customers": 6)",
             .to = R"("num_customers": 2147483647)",
             .error = "demand does"},
            {.from = "[0, 3, 3, 1", .to = "[0, 3, -3, 1", .error = "a negative demand"},
            {.from = "[0, 3, 3, 1", .to = "[1, 3, 3, 1", .error = "source or sink has a demand"},
            {.from = "[[], [1, 3, 5], ", .to = "[[], ", .error = "ng does not have"},
            {.from = "[[], [1", .to = "[[1], [1", .error = "source or sink has an ng set"},
            {.from = "[[], [1, 3, 5]", .to = "[[], [1, 3, 3]", .error = "ng set of customer 1"},
            {.from = "[[], [1, 3, 5]", .to = "[[], [1, 3, 7]", .error = "ng set of customer 1"},
            {.from = "[[], [1, 3, 5]", .to = "[[], [3, 5]", .error = "customer is not in the ng"},
            {.from = R"("tail": [0, )", .to = R"("tail": [)", .error = "differ in length"},
            {.from = R"("tail": [0, )", .to = R"("tail": [8, )", .error = "arc 0 has a vertex"},
            {.from = R"("tail": [0, )", .to = R"("tail": [7, )", .error = "arc 0 leaves the sink"},
            {.from = R"("head": [1, )", .to = R"("head": [0, )", .error = "enters the source"},
            {.from = R"("head": [1, )",
             .to = R"("head": [7, )",
             .error = "arc 0 is a route without"},
            {.from = R"("head": [1, )", .to = R"("head": [2, )", .error = "two arcs join"},
            {.from = "[-2.75, ", .to = "[NaN, ", .error = "arcs.reduced_cost: expected a number"},
            {.from = R"("cuts": [)", .to = R"("cutz": [)", .error = "cuts is missing"},
            {.from = R"("denominator": 2, )", .to = "", .error = "cuts: denominator is missing"},
            {.from = R"("denominator": 2)", .to = R"("denominator": 9)", .error = "outside [2, 8]"},
            {.from = R"("denominator": 2)", .to = R"("denominator": 1)", .error = "outside [2, 8]"},
            {.from = "[1, 1, 1]", .to = "[1, 1]", .error = "not one multiplier for each"},
            {.from = "[1, 1, 1]", .to = "[1, 0, 1]", .error = "multiplier outside (0, 1)"},
            {.from = "[1, 1, 1]", .to = "[1, 2, 1]", .error = "multiplier outside (0, 1)"},
            {.from = R"("customers": [2, 3, 5])",
             .to = R"("customers": [2, 3, 3])",
             .error = "customer out of range or twice"},
            {.from = R"("customers": [2, 3, 5])",
             .to = R"("customers": [2, 3, 7])",
             .error = "customer out of range or twice"},
            {.from = R"("penalty": 4.0)", .to = R"("penalty": 0)", .error = "not positive"},
            {.from = R"("memory_type": "arc")",
             .to = R"("memory_type": "node")",
             .error = "unknown memory_type"},
            {.from = "[7, 8, 10, 18, 20,", .to = "[42, 8, 10, 18, 20,", .error = "cut 0 has a mem"},
            {.from = R"("buckets": [[)", .to = R"("buckets": [[x)", .error = "bucket_arcs.buckets"},
        });
    check_pricing_edits(
        "tiny_vertex.json",
        {
            {.from = R"("memory_type": "vertex")",
             .to = R"("memory_type": "arc")",
             .error = "cut 1 changes the memory_type"},
            {.from = "[2, 3, 4, 5]}",
             .to = "[2, 3, 5]}",
             .error = "cut 0 has a customer outside its vertex memory"},
            {.from = "[2, 3, 4, 5]}", .to = "[2, 3, 4, 8]}", .error = "cut 0 has a memory entry"},
        });
}

TEST_CASE("read_pricing: an ng set keeps every entry, past the local remap's 31 (#314)") {
    constexpr int kCustomers = 40;
    std::string all;
    std::string demand = "0";
    std::string ng = "[]";
    for (int v = 1; v <= kCustomers; ++v) {
        all += (v > 1 ? ", " : "") + std::to_string(v);
    }
    for (int v = 1; v <= kCustomers; ++v) {
        demand += ", 1";
        ng += ", [" + all + "]";
    }
    std::istringstream in(R"({"format": "vrpsolver-pricing-2", "num_customers": 40, "source": 0,
        "sink": 41, "capacity": 10, "route_fixed_cost": 0, "cuts": [], "demand": [)" +
                          demand + ", 0], \"ng\": [" + ng + R"(, []],
        "arcs": {"tail": [0, 1], "head": [1, 41], "reduced_cost": [-1, 0]}})");
    const auto p = io::read_pricing(in);
    REQUIRE(p.inst.ng_neighbors.size() == 42);
    CHECK(p.inst.ng_neighbors[1].size() == 40);
    CHECK(p.inst.ng_neighbors[40].back() == 40);
}

TEST_CASE("read_pricing: a file cut short throws") {
    std::string text = pricing_text("tiny_vertex.json");
    text.resize(text.rfind('}'));
    for (std::size_t end = 0; end <= text.size(); ++end) {
        std::istringstream in(text.substr(0, end));
        CAPTURE(end);
        CHECK_THROWS_AS(io::read_pricing(in), std::runtime_error);
    }
}

// ── Against a brute force ──

// The format's rules for a route, as they are written there: the arcs in
// order, the load and the ng memory at each customer, and each cut's state.
class BruteForce {
public:
    explicit BruteForce(const io::pricing_detail::Raw& raw) : raw_(raw) {
        extend(0, 0, {}, raw.route_fixed_cost, std::vector<int>(raw.cuts.size(), 0));
    }
    double best = std::numeric_limits<double>::infinity();
    std::vector<std::pair<double, std::vector<int>>> routes;  // each one's cost and arcs

private:
    void extend(int i, int load, const std::vector<int>& memory, double cost,
                const std::vector<int>& states) {
        for (std::size_t a = 0; a < raw_.tail.size(); ++a) {
            if (raw_.tail[a] != i) {
                continue;
            }
            const int j = raw_.head[a];
            double next_cost = cost + raw_.reduced_cost[a];
            std::vector<int> next_states = states;
            for (std::size_t c = 0; c < states.size(); ++c) {
                next_cost += move(static_cast<int>(a), j, raw_.cuts[c], next_states[c]);
            }
            arcs_.push_back(static_cast<int>(a));
            if (j == raw_.sink) {
                best = std::min(best, next_cost);
                routes.emplace_back(next_cost, arcs_);
                arcs_.pop_back();
                continue;
            }
            const int next_load = load + raw_.demand[static_cast<std::size_t>(j)];
            if (next_load <= raw_.capacity && !std::ranges::contains(memory, j)) {
                std::vector<int> next_memory{j};
                std::ranges::copy_if(memory, std::back_inserter(next_memory), [&](int v) {
                    return std::ranges::contains(raw_.ng[static_cast<std::size_t>(j)], v);
                });
                extend(j, next_load, next_memory, next_cost, next_states);
            }
            arcs_.pop_back();
        }
    }

    std::vector<int> arcs_;  // the route so far

    // A cut's penalty on arc a into j, and its state after it.
    static double move(int a, int j, const io::pricing_detail::RawCut& cut, int& state) {
        if (!std::ranges::contains(cut.memory, cut.memory_type == "vertex" ? j : a)) {
            state = 0;
        }
        if (const auto it = std::ranges::find(cut.customers, j); it != cut.customers.end()) {
            state += cut.multipliers[static_cast<std::size_t>(it - cut.customers.begin())];
        }
        if (state < cut.denominator) {
            return 0;
        }
        state -= cut.denominator;
        return cut.penalty;
    }

    const io::pricing_detail::Raw& raw_;
};

using PricingSolver = Solver<ResourcePack<NgPathResource, R1CResource>>;

// The best path over the problem's arcs, or nothing.
static std::optional<PricingSolver::Path> solve_pricing_path(io::PricingInstance& p, bool bidir,
                                                             bool bucket_arcs, double step,
                                                             bool no_jump_arcs = false) {
    const auto pv = p.inst.problem_view();
    NgPathResource ng(pv.n_vertices, pv.n_arcs, pv.arc_from, pv.arc_to, p.inst.ng_neighbors);
    R1CResource r1c;
    if (p.arc_cuts.empty()) {
        r1c.set_cuts(p.vertex_cuts, pv);
    } else {
        r1c.set_cuts(p.arc_cuts, pv);
    }
    // A problem read for one depot (#317) is symmetric mode's.
    PricingSolver solver(pv, make_resource_pack(std::move(ng), std::move(r1c)),
                         {.bucket_steps = {step, 0.0},
                          .bidirectional = bidir,
                          .symmetric = p.inst.source == p.inst.sink,
                          .no_jump_arcs = no_jump_arcs,
                          .theta = 1e9});
    if (bucket_arcs) {
        const auto view = [](const io::ArcLoadIntervals& iv) {
            return ArcIntervals{.begin = iv.begin, .lo = iv.lo, .hi = iv.hi};
        };
        solver.set_bucket_arc_filter(
            BucketArcFilter{.forward = view(p.forward_loads), .backward = view(p.backward_loads)});
    }
    solver.build();
    solver.set_stage(Stage::Exact);
    auto paths = solver.solve();
    if (paths.empty()) {
        return std::nullopt;
    }
    return std::move(paths[0]);
}

static double solve_pricing(io::PricingInstance& p, bool bidir, bool bucket_arcs = false,
                            double step = 0) {
    const auto path = solve_pricing_path(p, bidir, bucket_arcs, step);
    return path ? path->reduced_cost : std::numeric_limits<double>::infinity();
}

// Other numbers on the fixture's arcs, so that the two fixtures stand for
// many: costs, capacity, ng sets, and cuts of every denominator.
static void perturb(io::pricing_detail::Raw& raw, std::mt19937& rng) {
    const auto below = [&rng](int n) { return static_cast<int>(rng() % static_cast<unsigned>(n)); };
    const int n = raw.num_customers;
    raw.capacity = 4 + below(5);
    for (double& c : raw.reduced_cost) {
        c += (below(33) - 16) / 4.0;
    }
    const auto with_others = [&](std::vector<int> ids) {
        for (int v = 1; v <= n; ++v) {
            if (below(2) == 0 && !std::ranges::contains(ids, v)) {
                ids.push_back(v);
            }
        }
        return ids;
    };
    for (int v = 1; v <= n; ++v) {
        raw.ng[static_cast<std::size_t>(v)] = with_others({v});
    }
    for (auto& cut : raw.cuts) {
        const int d = 2 + below(kR1CMaxDenominator - 1);
        cut.denominator = d;
        for (int& k : cut.multipliers) {
            k = 1 + below(d - 1);
        }
        cut.penalty = (1 + below(32)) / 4.0;
        if (cut.memory_type == "vertex") {
            cut.memory = with_others(cut.customers);
            continue;
        }
        cut.memory.clear();
        for (int a = 0; a < static_cast<int>(raw.tail.size()); ++a) {
            if (below(2) == 0) {
                cut.memory.push_back(a);
            }
        }
    }
}

TEST_CASE("Solve through parser: pricing problems against a brute force") {
    const std::pair<const char*, double> fixtures[] = {{"tiny_vertex.json", -63.25},
                                                       {"tiny_arc.json", -27.0}};
    for (const auto& [name, optimum] : fixtures) {
        CAPTURE(name);
        const auto file = io::pricing_detail::read_raw(pricing_text(name));
        CHECK(BruteForce(file).best == optimum);
        auto pricing = io::pricing_detail::to_pricing(file);
        for (const bool bidir : {false, true}) {
            CAPTURE(bidir);
            CHECK(solve_pricing(pricing, bidir) == approx(optimum));
        }
        for (unsigned seed = 0; seed < 40; ++seed) {
            CAPTURE(seed);
            std::mt19937 rng(seed);
            auto raw = file;
            perturb(raw, rng);
            if (seed % 8 == 0 && raw.cuts.back().memory_type == "arc") {
                raw.cuts.back().memory.clear();  // no arc keeps its sum
            }
            const double best = BruteForce(raw).best;
            auto other = io::pricing_detail::to_pricing(raw);
            CHECK(solve_pricing(other, false) == approx(best));
            CHECK(solve_pricing(other, true) == approx(best));
        }
    }
}

// ── Bucket arcs (#288) ──

TEST_CASE("read_pricing: malformed bucket arcs throw") {
    check_pricing_edits(
        "tiny_arc.json",
        {
            {.from = R"("step": 2.5)", .to = R"("step": 0)", .error = "step is not positive"},
            {.from = R"("step": 2.5,)", .to = "", .error = "step is missing"},
            {.from = "[1, 5, 5, 5, 5, 5, 5, 1]",
             .to = "[1, 5, 5, 5, 5, 5, 1]",
             .error = "num_buckets does not have"},
            {.from = "[1, 5, 5, 5, 5, 5, 5, 1]",
             .to = "[0, 5, 5, 5, 5, 5, 5, 1]",
             .error = "num_buckets has an entry below 1"},
            {.from = R"("buckets": [[0, 0], )",
             .to = R"("buckets": [)",
             .error = "one list for each arc"},
            {.from = R"("buckets": [[0, 0], )",
             .to = R"("buckets": [[0], )",
             .error = "of arc 0 is not"},
            {.from = R"("buckets": [[0, 0], )",
             .to = R"("buckets": [[0, 1], )",
             .error = "of arc 0 is not"},  // the source has one bucket
            {.from = "[0, 4], [0, 4]]", .to = "[0, 4], [2, 1]]", .error = "is not a list"},
            {.from = "[0, 4], [0, 4]]", .to = "[0, 4], [-1, 1]]", .error = "is not a list"},
        });
}

TEST_CASE("read_pricing: bucket ranges snap to the loads VRPSolver puts in them") {
    using io::pricing_detail::load_range;
    using Range = std::optional<std::pair<double, double>>;
    CHECK(load_range(1, 1, 2.0, 10) == Range{{2.0, 3.5}});
    CHECK(load_range(0, 0, 2.0, 10) == Range{{0.0, 1.5}});
    CHECK(load_range(4, 5, 2.0, 10) == Range{{8.0, 10.0}});  // up to the capacity
    CHECK(load_range(1, 1, 1.5, 10) == Range{{1.5, 2.5}});
    CHECK(load_range(1, 1, 0.3, 10) == Range{{0.5, 0.5}});
    CHECK(load_range(2, 2, 0.3, 10) == std::nullopt);  // [0.6, 0.9) holds no half
    CHECK(load_range(5, 5, 0.1, 10) == Range{{0.5, 0.5}});
    CHECK(load_range(0, 0, 2.5, 10) == Range{{0.0, 2.0}});
    CHECK(load_range(1, 3, 2.5, 10) == Range{{2.5, 9.5}});
}

TEST_CASE("read_pricing: bucket arcs are optional, and a tail's last bucket reaches Q") {
    auto raw = io::pricing_detail::read_raw(pricing_text("tiny_arc.json"));
    REQUIRE(raw.bucket_arcs.has_value());
    CHECK(io::pricing_detail::to_pricing(raw).has_bucket_arcs);

    // Two buckets of width 1 at every vertex, fewer than the loads need: a
    // load past them is in the last one, so a range ending there reaches Q.
    auto& b = raw.bucket_arcs.emplace();
    b.step = 1.0;
    b.num_buckets.assign(raw.demand.size(), 2);
    b.buckets.assign(raw.tail.size(), {});
    b.buckets[0] = {0, 0};
    b.buckets[1] = {1, 1};
    const double Q = raw.capacity;
    REQUIRE(Q > 2);
    const auto p = io::pricing_detail::to_pricing(raw);
    REQUIRE(p.forward_loads.begin.size() == raw.tail.size() + 1);
    CHECK(p.forward_loads.begin[1] == 1);
    CHECK(p.forward_loads.begin[2] == 2);
    CHECK(p.forward_loads.lo == std::vector<double>{0.0, 1.0});
    CHECK(p.forward_loads.hi == std::vector<double>{0.5, Q});

    raw.bucket_arcs.reset();
    const auto without = io::pricing_detail::to_pricing(raw);
    CHECK_FALSE(without.has_bucket_arcs);
    CHECK(without.forward_loads.begin.empty());
    CHECK(without.inst.arc_from == p.inst.arc_from);
}

// Whether a route keeps to the file's bucket arcs as the format has it:
// forward, each arc listed at its tail's bucket of the load there; backward,
// the mirrored route so, its load counted from the route's end.
// The vertex v stands for on the mirrored route: the source and the sink swap.
static int mirror(const io::pricing_detail::Raw& raw, int v) {
    if (v == raw.source) {
        return raw.sink;
    }
    if (v == raw.sink) {
        return raw.source;
    }
    return v;
}

static bool keeps_bucket_arcs(const io::pricing_detail::Raw& raw,
                              const io::pricing_detail::RawBucketArcs& b,
                              const std::vector<int>& route, bool backward) {
    const auto listed = [&](int a, double r) {
        const int k = static_cast<int>(std::floor((r + 1e-6) / b.step));
        const auto& ranges = b.buckets[static_cast<std::size_t>(a)];
        for (std::size_t i = 0; i < ranges.size(); i += 2) {
            if (ranges[i] <= k && k <= ranges[i + 1]) {
                return true;
            }
        }
        return false;
    };
    const auto use = [&](int a) {
        return (raw.demand[static_cast<std::size_t>(raw.tail[a])] +
                raw.demand[static_cast<std::size_t>(raw.head[a])]) /
               2.0;
    };
    double r = 0;
    for (const int a : route) {
        if (!listed(a, r)) {
            return false;
        }
        r += use(a);
    }
    if (!backward) {
        return true;
    }
    r = 0;
    for (const int a : std::views::reverse(route)) {
        int mirrored = -1;
        for (std::size_t e = 0; e < raw.tail.size(); ++e) {
            if (raw.tail[e] == mirror(raw, raw.head[a]) &&
                raw.head[e] == mirror(raw, raw.tail[a])) {
                mirrored = static_cast<int>(e);
            }
        }
        if (mirrored < 0 || !listed(mirrored, r)) {
            return false;
        }
        r += use(a);
    }
    return true;
}

// Random bucket arcs of width step: up to two ranges per arc.
static io::pricing_detail::RawBucketArcs& random_bucket_arcs(io::pricing_detail::Raw& raw,
                                                             double step, std::mt19937& rng) {
    auto& b = raw.bucket_arcs.emplace();
    b.step = step;
    const int n = static_cast<int>(std::floor(raw.capacity / step)) + 1;
    b.num_buckets.assign(raw.demand.size(), n);
    b.buckets.assign(raw.tail.size(), {});
    for (auto& ranges : b.buckets) {
        for (int k = static_cast<int>(rng() % 3); k > 0; --k) {
            int first = static_cast<int>(rng() % static_cast<unsigned>(n));
            int last = static_cast<int>(rng() % static_cast<unsigned>(n));
            ranges.push_back(std::min(first, last));
            ranges.push_back(std::max(first, last));
        }
    }
    return b;
}

// Adds the buckets at which route takes each arc, forward and backward.
static void admit_route(const io::pricing_detail::Raw& raw, io::pricing_detail::RawBucketArcs& b,
                        const std::vector<int>& route) {
    const auto use = [&](int a) {
        return (raw.demand[static_cast<std::size_t>(raw.tail[a])] +
                raw.demand[static_cast<std::size_t>(raw.head[a])]) /
               2.0;
    };
    const auto add = [&](int a, double r) {
        const int k = static_cast<int>(std::floor((r + 1e-6) / b.step));
        b.buckets[static_cast<std::size_t>(a)].push_back(k);
        b.buckets[static_cast<std::size_t>(a)].push_back(k);
    };
    double r = 0;
    for (const int a : route) {
        add(a, r);
        r += use(a);
    }
    r = 0;
    for (const int a : std::views::reverse(route)) {
        for (std::size_t e = 0; e < raw.tail.size(); ++e) {
            if (raw.tail[e] == mirror(raw, raw.head[a]) &&
                raw.head[e] == mirror(raw, raw.tail[a])) {
                add(static_cast<int>(e), r);
            }
        }
        r += use(a);
    }
}

TEST_CASE("Solve through parser: bucket arcs between whole arcs and the file's lists") {
    int checked = 0;
    for (const char* name : {"tiny_vertex.json", "tiny_arc.json"}) {
        const auto file = io::pricing_detail::read_raw(pricing_text(name));
        for (unsigned seed = 0; seed < 40; ++seed) {
            CAPTURE(name);
            CAPTURE(seed);
            std::mt19937 rng(seed + 288);
            auto raw = file;
            perturb(raw, rng);
            if (seed % 4 == 1) {
                raw.cuts.clear();
            }
            const double step = std::array{1.0, 1.5, 2.5, 3.0}[seed % 4];
            auto& b = random_bucket_arcs(raw, step, rng);
            BruteForce whole(raw);
            if (whole.routes.empty()) {
                continue;
            }
            if (seed % 2 == 0) {
                // Lists that admit a route attaining the optimum.
                const auto best = std::ranges::min_element(
                    whole.routes, {}, [](const auto& route) { return route.first; });
                admit_route(raw, b, best->second);
            }
            double strict_fw = std::numeric_limits<double>::infinity();
            double strict_both = strict_fw;
            for (const auto& [cost, route] : whole.routes) {
                if (keeps_bucket_arcs(raw, b, route, false)) {
                    strict_fw = std::min(strict_fw, cost);
                    if (keeps_bucket_arcs(raw, b, route, true)) {
                        strict_both = std::min(strict_both, cost);
                    }
                }
            }
            auto pricing = io::pricing_detail::to_pricing(raw);
            for (const double our_step : {step, 0.0}) {  // the file's width and ξ's
                CAPTURE(our_step);
                const double mono = solve_pricing(pricing, false, true, our_step);
                const double bidir = solve_pricing(pricing, true, true, our_step);
                CHECK(mono >= whole.best - 1e-9);
                CHECK(mono <= strict_fw + 1e-9);
                CHECK(bidir >= whole.best - 1e-9);
                CHECK(bidir <= strict_both + 1e-9);
                if (strict_both == whole.best) {
                    CHECK(mono == approx(whole.best));
                    CHECK(bidir == approx(whole.best));
                }
                ++checked;
            }
            // Without the option the lists change nothing.
            CHECK(solve_pricing(pricing, true) == approx(whole.best));
        }
    }
    CHECK(checked > 100);
}

// ── One depot, for symmetric mode (#317) ──

// The arc over a's vertices the other way on the mirrored route, or -1.
static int arc_back(const io::pricing_detail::Raw& raw, std::size_t a) {
    for (std::size_t e = 0; e < raw.tail.size(); ++e) {
        if (raw.tail[e] == mirror(raw, raw.head[a]) && raw.head[e] == mirror(raw, raw.tail[a])) {
            return static_cast<int>(e);
        }
    }
    return -1;
}

// Gives each arc the cost of its arc back when that has the lower id, and puts
// an arc in a cut's arc memory exactly when the lower id of the two is in it.
// The depot's arcs stay in a memory as they are: they do not count.
static void symmetrize(io::pricing_detail::Raw& raw) {
    for (std::size_t a = 0; a < raw.tail.size(); ++a) {
        const int b = arc_back(raw, a);
        REQUIRE(b >= 0);
        raw.reduced_cost[a] = raw.reduced_cost[std::min(a, static_cast<std::size_t>(b))];
    }
    for (auto& cut : raw.cuts) {
        if (cut.memory_type == "vertex") {
            continue;
        }
        std::vector<int> memory;
        for (std::size_t a = 0; a < raw.tail.size(); ++a) {
            const bool depot = raw.tail[a] == raw.source || raw.head[a] == raw.sink;
            const int low =
                depot ? static_cast<int>(a) : std::min(static_cast<int>(a), arc_back(raw, a));
            if (std::ranges::contains(cut.memory, low)) {
                memory.push_back(static_cast<int>(a));
            }
        }
        cut.memory = memory;
    }
}

// The path is one of the routes by its arcs, which keep their ids in the
// one-depot form, and at that route's cost.
static void check_route(const BruteForce& whole, const PricingSolver::Path& path) {
    const auto route = std::ranges::find(whole.routes, path.arcs,
                                         [](const auto& costed) { return costed.second; });
    REQUIRE(route != whole.routes.end());
    CHECK(path.reduced_cost == approx(route->first));
}

TEST_CASE("read_pricing: one depot joins the sink to the source") {
    auto raw = io::pricing_detail::read_raw(pricing_text("tiny_arc.json"));
    symmetrize(raw);
    raw.cuts[0].memory.push_back(0);  // a depot arc, without its arc back
    const auto two = io::pricing_detail::to_pricing(raw);
    const auto one = io::pricing_detail::to_pricing(raw, true);
    CHECK(one.inst.n_vertices == 7);
    CHECK(one.inst.source == 0);
    CHECK(one.inst.sink == 0);
    CHECK(one.inst.cap_ub.size() == 7);
    CHECK(one.inst.ng_neighbors.size() == 7);
    CHECK(one.inst.arc_from == two.inst.arc_from);
    CHECK(one.inst.arc_demand == two.inst.arc_demand);
    CHECK(one.forward_loads.lo == two.forward_loads.lo);
    // Arc 0 is (0, 1) and arc 11 is (1, 7), now (1, 0): half the fixed cost
    // each, and arc 7, (1, 3), has none of it.
    CHECK(one.inst.arc_to[11] == 0);
    CHECK(one.inst.arc_cost[0] == -2.75 + (23.5 / 2));
    CHECK(one.inst.arc_cost[11] == one.inst.arc_cost[0]);
    CHECK(one.inst.arc_cost[7] == two.inst.arc_cost[7]);
    CHECK(two.arc_cuts[0].memory_arcs.back().first == 0);
    for (const auto& [a, head] : one.arc_cuts[0].memory_arcs) {
        CHECK(one.inst.arc_from[static_cast<std::size_t>(a)] != 0);
        CHECK(head != 0);
    }

    auto by_vertex = io::pricing_detail::read_raw(pricing_text("tiny_vertex.json"));
    symmetrize(by_vertex);
    by_vertex.cuts[0].memory = {0, 2, 3, 4, 7};
    CHECK(io::pricing_detail::to_pricing(by_vertex, true).vertex_cuts[0].memory ==
          std::vector<int>{2, 3, 4});
}

TEST_CASE("read_pricing: one depot refuses a file that is not symmetric") {
    const auto error = [](io::pricing_detail::Raw raw) -> std::string {
        CHECK_NOTHROW(io::pricing_detail::to_pricing(raw));  // whole otherwise
        try {
            io::pricing_detail::to_pricing(std::move(raw), true);
        } catch (const std::runtime_error& e) {
            return e.what();
        }
        return {};
    };
    auto raw = io::pricing_detail::read_raw(pricing_text("tiny_arc.json"));
    CHECK(error(raw).contains("differ in reduced_cost"));
    symmetrize(raw);
    raw.bucket_arcs.reset();
    REQUIRE(error(raw).empty());

    SECTION("a cost off by rounding") {
        raw.reduced_cost[7] = std::nextafter(raw.reduced_cost[7], 0.0);
        CHECK(error(raw).contains("arc 7 and its arc back, 18, differ in reduced_cost"));
    }
    SECTION("a depot arc's cost") {
        raw.reduced_cost[11] += 1;
        CHECK(error(raw).contains("arc 0 and its arc back, 11, differ in reduced_cost"));
    }
    SECTION("an arc memory") {
        raw.cuts[0].memory = {7, 18, 8};
        CHECK(error(raw).contains("cut 0 has arc 8 in its memory and not its arc back"));
    }
    SECTION("an arc without an arc back") {
        for (auto& cut : raw.cuts) {
            cut.memory.clear();
        }
        raw.tail.pop_back();  // (6, 7), the arc back over (0, 6)
        raw.head.pop_back();
        raw.reduced_cost.pop_back();
        CHECK(error(raw).contains("arc 5 has no arc back"));
    }
}

// The fixtures test_cli_pricing.sh solves. Their lists leave out enough that an
// arc taken below its last listed bucket (a jump arc) or one unchecked arc (the
// join) finds nothing better than the best route kept whole, so every mode and
// step has one optimum with them.
TEST_CASE("Solve through parser: the symmetric pricing fixtures") {
    struct Fixture {
        const char* name;
        double whole;
        double kept;
    };
    for (const auto& [name, optimum, kept] :
         {Fixture{.name = "sym_vertex.json", .whole = -64.25, .kept = -58.0},
          Fixture{.name = "sym_arc.json", .whole = -24.75, .kept = -15.75}}) {
        CAPTURE(name);
        const auto raw = io::pricing_detail::read_raw(pricing_text(name));
        const BruteForce whole(raw);
        CHECK(whole.best == optimum);
        if (!raw.bucket_arcs) {
            FAIL_CHECK("no bucket_arcs");
            continue;
        }
        const auto& lists = *raw.bucket_arcs;
        double strict = std::numeric_limits<double>::infinity();
        for (const auto& [cost, route] : whole.routes) {
            if (keeps_bucket_arcs(raw, lists, route, false) &&
                keeps_bucket_arcs(raw, lists, route, true)) {
                strict = std::min(strict, cost);
            }
        }
        CHECK(strict == kept);
        for (const bool one_depot : {false, true}) {
            CAPTURE(one_depot);
            auto pricing = io::pricing_detail::to_pricing(raw, one_depot);
            for (const double step : {lists.step, 0.0}) {
                CAPTURE(step);
                CHECK(solve_pricing(pricing, true, false, step) == approx(optimum));
                CHECK(solve_pricing(pricing, true, true, step) == approx(kept));
            }
        }
    }
}

TEST_CASE("Solve through parser: symmetric mode against a brute force") {
    int checked = 0;
    int filtered = 0;
    for (const char* name : {"tiny_vertex.json", "tiny_arc.json"}) {
        const auto file = io::pricing_detail::read_raw(pricing_text(name));
        for (unsigned seed = 0; seed < 60; ++seed) {
            CAPTURE(name);
            CAPTURE(seed);
            std::mt19937 rng(seed + 317);
            auto raw = file;
            perturb(raw, rng);
            symmetrize(raw);
            if (seed % 4 == 1) {
                raw.cuts.clear();
            }
            const double step = std::array{1.0, 1.5, 2.5, 3.0}[seed % 4];
            auto& b = random_bucket_arcs(raw, step, rng);
            const BruteForce whole(raw);
            if (whole.routes.empty()) {
                continue;
            }
            if (seed % 2 == 0) {
                const auto best = std::ranges::min_element(
                    whole.routes, {}, [](const auto& route) { return route.first; });
                admit_route(raw, b, best->second);
            }
            double strict = std::numeric_limits<double>::infinity();
            for (const auto& [cost, route] : whole.routes) {
                if (keeps_bucket_arcs(raw, b, route, false) &&
                    keeps_bucket_arcs(raw, b, route, true)) {
                    strict = std::min(strict, cost);
                }
            }
            auto pricing = io::pricing_detail::to_pricing(raw, true);
            for (const double our_step : {step, 0.0}) {
                CAPTURE(our_step);
                const auto path = solve_pricing_path(pricing, true, false, our_step);
                if (!path) {
                    FAIL_CHECK("no path");
                    continue;
                }
                CHECK(path->reduced_cost == approx(whole.best));
                check_route(whole, *path);
                for (const bool no_jump : {false, true}) {
                    CAPTURE(no_jump);
                    const auto kept = solve_pricing_path(pricing, true, true, our_step, no_jump);
                    const double cost =
                        kept ? kept->reduced_cost : std::numeric_limits<double>::infinity();
                    CHECK(cost >= whole.best - 1e-9);
                    CHECK(cost <= strict + 1e-9);
                    if (kept) {
                        check_route(whole, *kept);
                    }
                    filtered += static_cast<int>(cost > whole.best + 1e-9);
                    ++checked;
                }
            }
        }
    }
    CHECK(checked > 200);
    CHECK(filtered > 0);  // some lists cut the optimum
}
