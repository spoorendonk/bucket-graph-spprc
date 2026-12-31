#pragma once

/// Parsers for benchmark instance formats:
///   - SPPCC (spprclib): TSPLIB-like, complete graph, capacity + demands
///   - RCSPP (.graph):   DIMACS-like, sparse arcs, time windows + capacity
///   - sppg (.sppg):     spp-graph's general format, in sppg_io.h

#include <algorithm>
#include <array>
#include <bgspprc/problem_view.h>
#include <bgspprc/resources/ng_path.h>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <format>
#include <istream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <streambuf>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

namespace bgspprc::io {

namespace detail {

/// Read one token of line, from pos, into out: a number by std::from_chars,
/// which must take the whole token and fit the type, or a std::string as it
/// is. One leading '+', which from_chars does not know, is dropped. A
/// floating-point one must be finite: nan and inf are numbers to from_chars,
/// and no data of these formats. Whitespace separates tokens; so
/// does ':' (as in "DIMENSION : 101"), except inside a std::string, so a name
/// such as "R101:a" stays whole.
template <typename T>
bool scan_token(std::string_view line, std::size_t& pos, T& out, bool colon_sep = true) {
    const auto sep = [colon_sep](char c) {
        return c == ' ' || c == '\t' || c == '\r' || (colon_sep && c == ':');
    };
    while (pos < line.size() && (sep(line[pos]) || line[pos] == ':')) {
        ++pos;
    }
    const std::size_t begin = pos;
    while (pos < line.size() && !sep(line[pos])) {
        ++pos;
    }
    if (pos == begin) {
        return false;
    }
    std::string_view tok = line.substr(begin, pos - begin);
    if constexpr (std::is_same_v<T, std::string>) {
        out = tok;
        return true;
    } else {
        if (tok.size() > 1 && tok[0] == '+' && tok[1] != '-' && tok[1] != '+') {
            tok.remove_prefix(1);
        }
        const auto [end, ec] = std::from_chars(tok.data(), tok.data() + tok.size(), out);
        if constexpr (std::is_floating_point_v<T>) {
            if (ec == std::errc{} && !std::isfinite(out)) {
                return false;
            }
        }
        return ec == std::errc{} && end == tok.data() + tok.size();
    }
}

/// Skip the first `skip` tokens of line (keywords such as "DIMENSION" or the
/// record tag "v"), then read one token into each of out, in order. True
/// when all of them were read and the line ends there: a token too many is
/// two lines run together, or a format read as another (MULTICAP's several
/// capacities). Unlike sscanf, a number that is malformed or out of range is
/// reported.
template <typename... Ts>
bool scan_fields(std::string_view line, int skip, Ts&... out) {
    std::size_t pos = 0;
    std::string ignored;
    for (int k = 0; k < skip; ++k) {
        if (!scan_token(line, pos, ignored, true)) {
            return false;
        }
    }
    return (scan_token(line, pos, out, !std::is_same_v<Ts, std::string>) && ...) &&
           !scan_token(line, pos, ignored, true);
}

/// Throw for a line whose fields could not be read, so nothing is left
/// uninitialised.
[[noreturn]] inline void malformed(std::string_view kind, std::string_view line) {
    throw std::runtime_error(std::string(kind) + ": malformed line: " + std::string(line));
}

/// Throw for a file whose lines are well formed, but not together.
[[noreturn]] inline void invalid(std::string_view kind, std::string_view what) {
    throw std::runtime_error(std::string(kind) + ": " + std::string(what));
}

inline std::string_view trim(std::string_view s) {
    constexpr std::string_view kSpace = " \t\r\n\v\f";
    const std::size_t begin = s.find_first_not_of(kSpace);
    if (begin == std::string_view::npos) {
        return {};
    }
    return s.substr(begin, s.find_last_not_of(kSpace) - begin + 1);
}

/// Whether a trimmed line of a TSPLIB-like file is a keyword's, which ends the
/// section before it, rather than data.
inline bool is_keyword(std::string_view line) {
    return !line.empty() && std::isalpha(static_cast<unsigned char>(line.front())) != 0;
}

/// The keyword of a trimmed line: its first token, up to whitespace or a ':'.
inline std::string_view keyword_of(std::string_view line) {
    return line.substr(0, line.find_first_of(" \t\r\v\f:"));
}

/// Throw unless a section's keyword line holds nothing else (but a ':').
inline void require_bare(std::string_view kind, std::string_view line, std::string_view keyword) {
    if (line.substr(keyword.size()).find_first_not_of(" \t\r\v\f:") != std::string_view::npos) {
        malformed(kind, line);
    }
}

/// Throw unless the rest of the current line of file, which a section's last
/// value is on, is blank.
inline void require_line_end(std::istream& file, std::string_view kind) {
    std::string rest;
    std::getline(file, rest);
    if (const std::string_view left = trim(rest); !left.empty()) {
        malformed(kind, left);
    }
}

/// The value of a "NAME : value" line.
inline std::string name_of(std::string_view line) {
    const std::size_t colon = line.find(':');
    return colon == std::string_view::npos ? std::string{}
                                           : std::string(trim(line.substr(colon + 1)));
}

/// Read a "DIMENSION : n" line, once per file: the sections are sized by it.
/// The loaders build n (n - 1) arcs, numbered by int.
inline void read_dimension(std::string_view kind, std::string_view line, int& dimension) {
    if (dimension != 0) {
        invalid(kind, "a second DIMENSION");
    }
    if (!scan_fields(line, 1, dimension) || dimension < 1 ||
        std::int64_t{dimension} * (dimension - 1) > std::numeric_limits<int>::max()) {
        malformed(kind, line);
    }
}

/// Read a "CAPACITY : Q" line, once per file; capacity is -1 until then.
inline void read_capacity(std::string_view kind, std::string_view line, double& capacity) {
    if (capacity >= 0) {
        invalid(kind, "a second CAPACITY");
    }
    if (!scan_fields(line, 1, capacity) || capacity < 0) {
        malformed(kind, line);
    }
}

/// Read the next whitespace-separated token of file, a number, as scan_token
/// would: `>>` would take the 2 of a "2.5" meant as an id, and leave ".5".
template <typename T>
T next_number(std::istream& file, std::string_view kind, std::string_view section) {
    std::string token;
    if (!(file >> token)) {
        invalid(kind, std::string(section) + " ends early");
    }
    T value{};
    std::size_t pos = 0;
    if (token.contains(':') || !scan_token(token, pos, value) || pos != token.size()) {
        invalid(kind, std::string(section) + ": bad number " + token);
    }
    return value;
}

/// The 1-based ids a section has listed: each of 1..n is to be there once.
class SeenIds {
public:
    /// Whether id is in 1..n and new.
    bool insert(int id, int n) {
        if (id < 1 || id > n) {
            return false;
        }
        seen_.resize(static_cast<std::size_t>(n));
        if (seen_[static_cast<std::size_t>(id) - 1]) {
            return false;
        }
        seen_[static_cast<std::size_t>(id) - 1] = true;
        ++count_;
        return true;
    }

    void require_all(std::string_view kind, std::string_view section, int n) const {
        if (count_ != n) {
            invalid(kind, std::string(section) + " lists " + std::to_string(count_) + " of " +
                              std::to_string(n) + " ids");
        }
    }

private:
    std::vector<bool> seen_;
    int count_ = 0;
};

/// Throw for arc costs that overflowed: the data they come from is finite.
inline void require_finite_costs(std::string_view kind, const std::vector<double>& costs) {
    if (!std::ranges::all_of(costs, [](double c) { return std::isfinite(c); })) {
        invalid(kind, "an arc cost is outside double's range");
    }
}

struct FileCloser {
    void operator()(std::FILE* file) const { std::fclose(file); }
};

using UniqueFile = std::unique_ptr<std::FILE, FileCloser>;

/// Open path for reading: null when that fails.
inline UniqueFile open_file(const std::string& path) {
    return UniqueFile(std::fopen(path.c_str(), "r"));
}

/// The bytes of a file, read with stdio. A read error is thrown, naming kind:
/// libc++'s filebuf takes one for the end of the file (#182), and the lines
/// not read would be missing unnoticed.
class FileBuf : public std::streambuf {
public:
    FileBuf(UniqueFile file, std::string_view kind) : file_(std::move(file)), kind_(kind) {}

protected:
    int_type underflow() override {
        // A line at most: fread would wait for a whole chunk of a pipe. Not
        // reading on after an error: the bytes before it are served first.
        std::size_t n = 0;
        while (n < chunk_.size() && std::ferror(file_.get()) == 0) {
            const int c = std::getc(file_.get());
            if (c == EOF) {
                break;
            }
            chunk_[n++] = static_cast<char>(c);
            if (c == '\n') {
                break;
            }
        }
        if (n == 0 && std::ferror(file_.get()) != 0) {
            invalid(kind_, "read error");
        }
        setg(chunk_.data(), chunk_.data(), chunk_.data() + n);
        return n == 0 ? traits_type::eof() : traits_type::to_int_type(chunk_[0]);
    }

private:
    UniqueFile file_;
    std::string kind_;
    std::array<char, std::size_t{1} << 14> chunk_{};
};

/// A file to read_sppcc and the like. Passes on what reading it throws, a
/// FileBuf's read error or a bad_alloc: a stream keeps that to itself by
/// default, and a loop over its lines would end as at the end of the file.
class InputFile : public std::istream {
public:
    /// Takes an open file.
    InputFile(UniqueFile file, std::string_view kind)
        : std::istream(nullptr), buf_(std::move(file), kind) {
        rdbuf(&buf_);
        exceptions(std::ios::badbit);
    }

private:
    FileBuf buf_;
};

/// Open path for reading, or throw.
inline InputFile open_input(const std::string& path, std::string_view kind) {
    UniqueFile file = open_file(path);
    if (file == nullptr) {
        throw std::runtime_error("cannot open " + path);
    }
    return {std::move(file), kind};
}

}  // namespace detail

/// Fully-owned instance data (parsers fill this, then we build a ProblemView).
struct Instance {
    int n_vertices = 0;  // includes source and sink
    int source = 0;
    int sink = 0;

    std::vector<int> arc_from;
    std::vector<int> arc_to;
    std::vector<double> arc_cost;    // reduced cost (with duals baked in)
    std::vector<double> arc_time;    // time consumption
    std::vector<double> arc_demand;  // demand consumption

    // Per-vertex bounds
    std::vector<double> tw_lb;   // time window lower bound
    std::vector<double> tw_ub;   // time window upper bound
    std::vector<double> cap_lb;  // capacity lower bound (always 0)
    std::vector<double> cap_ub;  // capacity upper bound

    int n_main_resources = 0;  // 1 (capacity) or 2 (time and capacity)
    // With both, time is the first resource and capacity the second, or the
    // other way round: the file ranks neither (#290).
    bool capacity_first = false;
    int ng_size = 0;  // ng-neighborhood size (from file or default)
    // The ng sets are the file's own n lines, not compute_ng_neighbors' (graph).
    bool ng_sets_from_file = false;

    // Ng-neighborhood: ng_neighbors[v] = list of neighbor vertex IDs
    std::vector<std::vector<int>> ng_neighbors;

    // Pairwise ng-neighbor cost: ng_cost[i*n_orig + j] = cost for ranking j
    // as neighbor of i.  Populated by loaders for complete-graph instances.
    // Empty for sparse instances (ng-neighbors computed from arcs instead).
    std::vector<double> ng_cost;
    // Pairwise Euclidean distance (no duals): ng_dist[i*n_orig + j].
    // For fair comparison with solvers using distance-based ng neighborhoods.
    std::vector<double> ng_dist;
    int n_orig = 0;  // original node count (before source/sink split)

    // General resources, read from .sppg: when set, they replace the
    // capacity/time pair above, in file order (main resources first).
    bool general_resources = false;
    std::vector<std::vector<double>> res_arc;   // [resource][arc]
    std::vector<std::vector<double>> res_lb;    // [resource][vertex]
    std::vector<std::vector<double>> res_ub;    // [resource][vertex]
    std::unique_ptr<bool[]> res_nondisposable;  // null = all disposable

    // Owning storage for ProblemView pointers
    std::vector<const double*> arc_res_ptrs;
    std::vector<const double*> v_lb_ptrs;
    std::vector<const double*> v_ub_ptrs;

    std::string name;

    ProblemView problem_view() {
        arc_res_ptrs.clear();
        v_lb_ptrs.clear();
        v_ub_ptrs.clear();

        if (general_resources) {
            for (std::size_t r = 0; r < res_arc.size(); ++r) {
                arc_res_ptrs.push_back(res_arc[r].data());
                v_lb_ptrs.push_back(res_lb[r].data());
                v_ub_ptrs.push_back(res_ub[r].data());
            }
        } else {
            arc_res_ptrs.push_back(arc_demand.data());
            v_lb_ptrs.push_back(cap_lb.data());
            v_ub_ptrs.push_back(cap_ub.data());
            if (!tw_lb.empty()) {
                const auto time_at = capacity_first ? 1 : 0;
                arc_res_ptrs.insert(arc_res_ptrs.begin() + time_at, arc_time.data());
                v_lb_ptrs.insert(v_lb_ptrs.begin() + time_at, tw_lb.data());
                v_ub_ptrs.insert(v_ub_ptrs.begin() + time_at, tw_ub.data());
            }
        }

        ProblemView pv;
        pv.n_vertices = n_vertices;
        pv.source = source;
        pv.sink = sink;
        pv.n_arcs = static_cast<int>(arc_from.size());
        pv.arc_from = arc_from.data();
        pv.arc_to = arc_to.data();
        pv.arc_base_cost = arc_cost.data();
        pv.n_resources = static_cast<int>(arc_res_ptrs.size());
        pv.arc_resource = arc_res_ptrs.data();
        pv.vertex_lb = v_lb_ptrs.data();
        pv.vertex_ub = v_ub_ptrs.data();
        pv.n_main_resources = n_main_resources;
        pv.resource_nondisposable = res_nondisposable.get();
        return pv;
    }
};

/// Parse SPPCC file (spprclib format).
///
/// Tour-based: depot is both source and sink.
/// We model this with source=0 and sink=N (a copy of depot with zero demand).
/// Arc cost for (i,j) = distance[i][j] + node_weight[j]
///   (node_weight is negative for customers = profit subtracted)
///
/// The depot's node_weight is the vehicle dual — applied as initial label cost.
///
/// Throws std::runtime_error for malformed data: a number that is not one, a
/// section that is missing or incomplete, data no section takes; and for a read
/// error.
inline Instance read_sppcc(detail::InputFile& file) {
    Instance inst;

    int dimension = 0;
    double capacity = -1;
    std::vector<std::vector<double>> dist_matrix;
    std::vector<double> node_weights;
    std::vector<double> demands;
    detail::SeenIds demand_ids;

    // A section's own data is read with it. What is left is data too many,
    // unless it belongs to a section that is not read.
    bool skipping = false;
    const auto start_section = [&](std::string_view line, bool read_before) {
        const std::string_view keyword = detail::keyword_of(line);
        detail::require_bare("sppcc", line, keyword);
        if (read_before) {
            detail::invalid("sppcc", "a second " + std::string(keyword));
        }
        if (dimension == 0) {
            detail::invalid("sppcc", std::string(keyword) + " before DIMENSION");
        }
    };

    std::string raw;
    while (std::getline(file, raw)) {
        const std::string_view line = detail::trim(raw);
        if (!detail::is_keyword(line)) {
            if (!line.empty() && !skipping) {
                detail::malformed("sppcc", line);
            }
            continue;
        }
        skipping = false;
        const std::string_view keyword = detail::keyword_of(line);
        if (keyword == "NAME") {
            inst.name = detail::name_of(line);
        } else if (keyword == "DIMENSION") {
            detail::read_dimension("sppcc", line, dimension);
        } else if (keyword == "CAPACITY") {
            detail::read_capacity("sppcc", line, capacity);
        } else if (keyword == "EDGE_WEIGHT_SECTION") {
            start_section(line, !dist_matrix.empty());
            for (int i = 0; i < dimension; ++i) {
                auto& row = dist_matrix.emplace_back();
                for (int j = 0; j < dimension; ++j) {
                    row.push_back(
                        detail::next_number<double>(file, "sppcc", "EDGE_WEIGHT_SECTION"));
                }
            }
            detail::require_line_end(file, "sppcc");
        } else if (keyword == "NODE_WEIGHT_SECTION") {
            start_section(line, !node_weights.empty());
            for (int i = 0; i < dimension; ++i) {
                node_weights.push_back(
                    detail::next_number<double>(file, "sppcc", "NODE_WEIGHT_SECTION"));
            }
            detail::require_line_end(file, "sppcc");
        } else if (keyword == "DEMAND_SECTION") {
            start_section(line, !demands.empty());
            demands.resize(dimension);
            for (int i = 0; i < dimension; ++i) {
                const int id = detail::next_number<int>(file, "sppcc", "DEMAND_SECTION");
                const auto d = detail::next_number<double>(file, "sppcc", "DEMAND_SECTION");
                if (!demand_ids.insert(id, dimension)) {
                    detail::invalid("sppcc",
                                    "DEMAND_SECTION: bad or repeated id " + std::to_string(id));
                }
                demands[id - 1] = d;  // 1-indexed → 0-indexed
            }
            detail::require_line_end(file, "sppcc");
        } else if (keyword == "EOF") {
            break;
        } else {
            skipping = true;
        }
    }
    if (dimension == 0 || capacity < 0 || dist_matrix.empty() || node_weights.empty() ||
        demands.empty()) {
        detail::invalid("sppcc",
                        "needs DIMENSION, CAPACITY, EDGE_WEIGHT_SECTION, NODE_WEIGHT_SECTION "
                        "and DEMAND_SECTION");
    }

    // Build instance: source=0 (depot), sink=dimension (copy of depot)
    // Vertices: 0..dimension-1 are original, dimension is the sink (depot copy)
    int N = dimension;
    inst.n_vertices = N + 1;
    inst.source = 0;
    inst.sink = N;

    // Profits: profit[i] = -node_weight[i]
    // Arc cost for (i,j) customer: distance[i][j] + node_weight[j]
    //                              = distance[i][j] - profit[j]

    // Build arcs: source→customers, customer→customer, customer→sink
    for (int i = 0; i < N; ++i) {
        for (int j = 1; j < N; ++j) {
            if (i == j) {
                continue;
            }
            inst.arc_from.push_back(i);
            inst.arc_to.push_back(j);
            inst.arc_cost.push_back(dist_matrix[i][j] + node_weights[j]);
            inst.arc_demand.push_back(demands[j]);
        }
        // Arc from customer i to sink (= return to depot)
        if (i > 0) {  // not from depot to itself
            inst.arc_from.push_back(i);
            inst.arc_to.push_back(N);                    // sink
            inst.arc_cost.push_back(dist_matrix[i][0]);  // distance back to depot
            inst.arc_demand.push_back(0);                // sink has no demand
        }
    }

    // Capacity bounds per vertex
    inst.cap_lb.assign(inst.n_vertices, 0.0);
    inst.cap_ub.assign(inst.n_vertices, capacity);

    // No time windows in SPPCC — use capacity as the only main resource
    inst.n_main_resources = 1;

    // Pairwise ng-cost: dist(i,j) + node_weight[j] for all i,j in 0..N-1
    inst.n_orig = N;
    inst.ng_cost.resize(static_cast<size_t>(N) * N);
    inst.ng_dist.resize(static_cast<size_t>(N) * N);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            inst.ng_cost[i * N + j] = dist_matrix[i][j] + node_weights[j];
            inst.ng_dist[i * N + j] = dist_matrix[i][j];
        }
    }

    // Initial cost from depot node weight (vehicle dual)
    // We bake this into arcs leaving source:
    // Actually it should be a constant added once. Since it's the same for all
    // paths, we add it to all arcs leaving the source.
    // Wait: node_weight[0] is already large positive (vehicle dual). The optimal
    // path cost = sum of (distance + node_weight_target) + initial depot weight.
    // For the depot: we don't visit it as a "target" (we leave from it), so
    // depot node weight = vehicle dual added once to the path cost.
    // Model: source label starts with cost = node_weight[0] (depot dual).
    // Since our solver starts labels at cost=0, bake it into one dummy arc:
    // Add node_weight[0] to cost of all arcs from source.
    double depot_dual = node_weights[0];
    int n_arcs = static_cast<int>(inst.arc_from.size());
    for (int a = 0; a < n_arcs; ++a) {
        if (inst.arc_from[a] == 0) {
            inst.arc_cost[a] += depot_dual;
        }
    }
    detail::require_finite_costs("sppcc", inst.arc_cost);

    return inst;
}

inline Instance load_sppcc(const std::string& path) {
    detail::InputFile file = detail::open_input(path, "sppcc");
    return read_sppcc(file);
}

namespace detail {

/// TSPLIB's EUC_2D: the Euclidean distance rounded to the nearest integer, half
/// away from zero, in plain double arithmetic on every build. The products are
/// volatile so that the compiler cannot fuse one into the sum (GCC's default on
/// an FMA target, whatever the statement; Clang's within an expression), which
/// takes exact halves down: 14.5 became 14.499999999999998 (#316).
inline double euc_2d(double dx, double dy) {
    const volatile double dx2 = dx * dx;
    const volatile double dy2 = dy * dy;
    return std::round(std::sqrt(dx2 + dy2));
}

}  // namespace detail

/// Parse Roberti VRP file (ESPPRC pricing instances).
///
/// Format: CVRP with EUC_2D coordinates, demands, profits (duals).
/// Arc cost = round(euclidean_distance(i,j)) - profit[j], the distance rounded
/// to the nearest integer (half away from zero) as EUC_2D is. No lower bound on
/// the load is imposed.
/// Depot = DEPOT_SECTION's vertex d (1-indexed), becomes source=d-1, sink=N.
///
/// Throws std::runtime_error for malformed data or a read error, as read_sppcc does.
inline Instance read_roberti_vrp(detail::InputFile& file) {
    Instance inst;

    int dimension = 0;
    double capacity = -1;
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> demands;
    std::vector<double> profits;
    detail::SeenIds coord_ids;
    detail::SeenIds demand_ids;
    detail::SeenIds profit_ids;
    int depot = 0;

    std::string raw;
    // NONE takes no data, SKIP (a keyword that is not read) takes any.
    enum Section : std::uint8_t { NONE, SKIP, COORDS, DEMANDS, DEPOT, PROFIT } section = NONE;

    while (std::getline(file, raw)) {
        const std::string_view line = detail::trim(raw);
        if (line.empty()) {
            continue;
        }
        const std::string_view keyword = detail::keyword_of(line);
        if (keyword == "NAME") {
            inst.name = detail::name_of(line);
            section = NONE;
        } else if (keyword == "DIMENSION") {
            detail::read_dimension("vrp", line, dimension);
            section = NONE;
            x.resize(dimension);
            y.resize(dimension);
            demands.resize(dimension);
            profits.resize(dimension);
        } else if (keyword == "CAPACITY") {
            detail::read_capacity("vrp", line, capacity);
            section = NONE;
        } else if (keyword == "NODE_COORD_SECTION") {
            detail::require_bare("vrp", line, keyword);
            section = COORDS;
        } else if (keyword == "DEMAND_SECTION") {
            detail::require_bare("vrp", line, keyword);
            section = DEMANDS;
        } else if (keyword == "DEPOT_SECTION") {
            detail::require_bare("vrp", line, keyword);
            section = DEPOT;
        } else if (keyword == "PROFIT_SECTION") {
            detail::require_bare("vrp", line, keyword);
            section = PROFIT;
        } else if (keyword == "EOF") {
            break;
        } else if (detail::is_keyword(line)) {
            section = SKIP;
        } else if (section == COORDS) {
            int id;
            double cx;
            double cy;
            if (!detail::scan_fields(line, 0, id, cx, cy) || !coord_ids.insert(id, dimension)) {
                detail::malformed("vrp", line);
            }
            x[id - 1] = cx;
            y[id - 1] = cy;
        } else if (section == DEMANDS) {
            int id;
            double d;
            if (!detail::scan_fields(line, 0, id, d) || !demand_ids.insert(id, dimension)) {
                detail::malformed("vrp", line);
            }
            demands[id - 1] = d;
        } else if (section == DEPOT) {
            int d;
            if (!detail::scan_fields(line, 0, d)) {
                detail::malformed("vrp", line);
            }
            if (d == -1) {
                section = NONE;
            } else if (depot != 0 || d < 1 || d > dimension) {  // one depot, a node
                detail::malformed("vrp", line);
            } else {
                depot = d;
            }
        } else if (section == PROFIT) {
            int id;
            double p;
            if (!detail::scan_fields(line, 0, id, p) || !profit_ids.insert(id, dimension)) {
                detail::malformed("vrp", line);
            }
            profits[id - 1] = p;
        } else if (section == NONE) {
            detail::malformed("vrp", line);
        }
    }
    if (dimension == 0 || capacity < 0 || depot == 0) {
        detail::invalid("vrp", "needs DIMENSION, CAPACITY and DEPOT_SECTION");
    }
    coord_ids.require_all("vrp", "NODE_COORD_SECTION", dimension);
    demand_ids.require_all("vrp", "DEMAND_SECTION", dimension);
    profit_ids.require_all("vrp", "PROFIT_SECTION", dimension);

    // EUC_2D: the Euclidean distance rounded to the nearest integer, as TSPLIB
    // defines it and cptp reads it (#303). Every cost below comes from it.
    auto dist = [&](int i, int j) -> double { return detail::euc_2d(x[i] - x[j], y[i] - y[j]); };

    // Build instance: source = depot (0-indexed), sink = N (copy of depot)
    int dep0 = depot - 1;  // 0-indexed depot
    int N = dimension;
    inst.n_vertices = N + 1;
    inst.source = dep0;
    inst.sink = N;

    // Arc cost: distance(i,j) - profit[j]
    // For arcs to sink (returning to depot): distance(i, depot) - profit[depot]
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            if (i == j) {
                continue;
            }
            if (j == dep0) {
                continue;  // use sink instead
            }
            if (i == dep0 && j == dep0) {
                continue;
            }

            inst.arc_from.push_back(i);
            inst.arc_to.push_back(j);
            inst.arc_cost.push_back(dist(i, j) - profits[j]);
            inst.arc_demand.push_back(demands[j]);
        }
        // Arc to sink (return to depot)
        if (i != dep0) {
            inst.arc_from.push_back(i);
            inst.arc_to.push_back(N);
            inst.arc_cost.push_back(dist(i, dep0) - profits[dep0]);
            inst.arc_demand.push_back(0);
        }
    }

    detail::require_finite_costs("vrp", inst.arc_cost);

    // Capacity bounds
    inst.cap_lb.assign(inst.n_vertices, 0.0);
    inst.cap_ub.assign(inst.n_vertices, capacity);

    // No time windows — capacity only
    inst.n_main_resources = 1;

    // Pairwise ng-cost: dist(i,j) - profit[j] for all i,j in 0..N-1
    inst.n_orig = N;
    inst.ng_cost.resize(static_cast<size_t>(N) * N);
    inst.ng_dist.resize(static_cast<size_t>(N) * N);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) {
            inst.ng_cost[i * N + j] = dist(i, j) - profits[j];
            inst.ng_dist[i * N + j] = dist(i, j);
        }
    }

    return inst;
}

inline Instance load_roberti_vrp(const std::string& path) {
    detail::InputFile file = detail::open_input(path, "vrp");
    return read_roberti_vrp(file);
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

/// Puts a .sppcc or .vrp instance in the form symmetric mode solves (#391),
/// its ng sets, if any, already computed. As read, an arc carries its head's
/// dual and demand; here an arc and its arc back both take the mean of their
/// two costs and of their two demands, and the sink becomes the depot. Where
/// the distances are symmetric every route keeps its cost and its load, and its
/// reverse has the same. Throws std::runtime_error, with the file's ids, where
/// they are not.
inline void to_symmetric_form(Instance& inst) {
    const auto n = static_cast<std::size_t>(inst.n_orig);
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1; j < n; ++j) {
            const double out = inst.ng_dist[(i * n) + j];
            const double back = inst.ng_dist[(j * n) + i];
            if (out != back) {
                throw std::runtime_error(
                    std::format("not symmetric: the distance from {} to {} is {}, and back {}",
                                i + 1, j + 1, out, back));
            }
        }
    }
    join_depots(inst);
    constexpr auto kNone = static_cast<std::size_t>(-1);
    std::vector<std::size_t> arc_of(n * n, kNone);  // by (tail, head)
    const auto ends = [&inst, n](std::size_t a) {
        return std::pair{static_cast<std::size_t>(inst.arc_from[a]),
                         static_cast<std::size_t>(inst.arc_to[a])};
    };
    for (std::size_t a = 0; a < inst.arc_from.size(); ++a) {
        const auto [i, j] = ends(a);
        arc_of[(i * n) + j] = a;
    }
    for (std::size_t a = 0; a < inst.arc_from.size(); ++a) {
        const auto [i, j] = ends(a);
        const std::size_t back = arc_of[(j * n) + i];
        if (back == kNone) {
            throw std::runtime_error(
                std::format("not symmetric: no arc from {} back to {}", j + 1, i + 1));
        }
        if (a < back) {  // each pair once
            const double cost = (inst.arc_cost[a] + inst.arc_cost[back]) / 2;
            const double demand = (inst.arc_demand[a] + inst.arc_demand[back]) / 2;
            inst.arc_cost[a] = inst.arc_cost[back] = cost;
            inst.arc_demand[a] = inst.arc_demand[back] = demand;
        }
    }
}

/// Sets x[a], the cost or a consumption of arc a, and x[back_of[a]] to their
/// mean. Throws unless the two differ by node potentials p, x(i, j) - x(j, i) =
/// p_j - p_i up to rounding: then every closed route keeps its sum, and its
/// reverse has the same. what names x in the error, which gives an arc into
/// the depot the file's sink, n_vertices, as its head.
inline void average_arc_pairs(const Instance& inst, const std::vector<std::size_t>& back_of,
                              std::vector<double>& x, const std::string& what) {
    const auto n = static_cast<std::size_t>(inst.n_vertices);
    std::vector<std::vector<std::size_t>> out(n);
    for (std::size_t a = 0; a < x.size(); ++a) {
        out[static_cast<std::size_t>(inst.arc_from[a])].push_back(a);
    }
    std::vector<double> p(n, 0.0);
    std::vector<bool> seen(n, false);
    std::vector<std::size_t> open;
    for (std::size_t root = 0; root < n; ++root) {
        if (seen[root]) {
            continue;
        }
        seen[root] = true;
        open.push_back(root);
        while (!open.empty()) {
            const std::size_t i = open.back();
            open.pop_back();
            for (const std::size_t a : out[i]) {
                const auto j = static_cast<std::size_t>(inst.arc_to[a]);
                const double there = x[a];
                const double back = x[back_of[a]];
                if (!seen[j]) {
                    seen[j] = true;
                    p[j] = p[i] + there - back;
                    open.push_back(j);
                }
                const double scale = std::max(
                    {1.0, std::abs(there), std::abs(back), std::abs(p[i]), std::abs(p[j])});
                if (std::abs((there - back) - (p[j] - p[i])) > 1e-9 * scale) {
                    throw std::runtime_error(std::format(
                        "not symmetric: the {} from {} to {} is {}, and back {}", what, i,
                        inst.arc_to[a] == inst.source ? inst.n_vertices : inst.arc_to[a], there,
                        back));
                }
            }
        }
    }
    for (std::size_t a = 0; a < x.size(); ++a) {
        if (a < back_of[a]) {
            x[a] = x[back_of[a]] = (x[a] + x[back_of[a]]) / 2;
        }
    }
}

/// Puts an .sppg instance in the form symmetric mode solves (#393), its ng
/// sets, if any, already computed: the sink becomes the source, every window
/// [0, ub], and an arc equal to its arc back in cost and consumption. Throws
/// std::runtime_error where a route and its reverse can differ, or where one
/// depot would allow routes the file does not.
inline void general_to_symmetric_form(Instance& inst) {
    if (inst.source == inst.sink || inst.sink != inst.n_vertices - 1) {
        throw std::runtime_error(
            "--symmetric needs a sink that is the last vertex, not the source");
    }
    const auto depot = static_cast<std::size_t>(inst.source);
    for (std::size_t r = 0; r < inst.res_arc.size(); ++r) {
        auto& lb = inst.res_lb[r];
        auto& ub = inst.res_ub[r];
        const double start = lb[depot];
        const double most = ub[depot];
        if (inst.res_nondisposable != nullptr && inst.res_nondisposable[r]) {
            throw std::runtime_error(
                std::format("not symmetric: resource {} is not disposable", r));
        }
        if (!std::isfinite(start) ||
            std::ranges::any_of(inst.res_arc[r], [](double q) { return q < 0.0; })) {
            throw std::runtime_error(std::format(
                "--symmetric needs a finite start and no negative consumption of resource {}", r));
        }
        for (std::size_t v = 0; v < ub.size(); ++v) {
            if (ub[v] != most || lb[v] > start) {
                throw std::runtime_error(std::format(
                    "not symmetric: resource {} has another window at vertex {} than at the source",
                    r, v));
            }
        }
        // The join adds the two halves, so what a route starts with leaves the
        // windows: it would count twice.
        std::ranges::fill(lb, 0.0);
        std::ranges::fill(ub, most - start);
        lb.pop_back();
        ub.pop_back();
    }
    std::map<std::pair<int, int>, std::size_t> arc_of;  // by (tail, head)
    for (std::size_t a = 0; a < inst.arc_from.size(); ++a) {
        if (inst.arc_to[a] == inst.source || inst.arc_from[a] == inst.sink) {
            throw std::runtime_error("--symmetric needs no arc into the source or out of the sink");
        }
        if (inst.arc_from[a] == inst.source && inst.arc_to[a] == inst.sink) {
            // It would become a loop at the depot, which a route may take again
            // and again before it leaves (#388).
            throw std::runtime_error("--symmetric needs no arc from the source to the sink");
        }
        if (inst.arc_to[a] == inst.sink) {
            inst.arc_to[a] = inst.source;
        }
        if (!arc_of.emplace(std::pair{inst.arc_from[a], inst.arc_to[a]}, a).second) {
            throw std::runtime_error("--symmetric needs at most one arc from a vertex to another");
        }
    }
    inst.n_vertices = inst.sink;
    inst.sink = inst.source;
    if (!inst.ng_neighbors.empty()) {
        inst.ng_neighbors.pop_back();
    }
    std::vector<std::size_t> back_of;
    back_of.reserve(inst.arc_from.size());
    for (std::size_t a = 0; a < inst.arc_from.size(); ++a) {
        const auto back = arc_of.find({inst.arc_to[a], inst.arc_from[a]});
        if (back == arc_of.end()) {
            // In the file's ids: an arc back to the depot enters its sink.
            const int head = inst.arc_from[a] == inst.source ? inst.n_vertices : inst.arc_from[a];
            throw std::runtime_error(
                std::format("not symmetric: no arc from {} back to {}", inst.arc_to[a], head));
        }
        back_of.push_back(back->second);
    }
    average_arc_pairs(inst, back_of, inst.arc_cost, "cost");
    for (std::size_t r = 0; r < inst.res_arc.size(); ++r) {
        average_arc_pairs(inst, back_of, inst.res_arc[r],
                          std::format("consumption of resource {}", r));
    }
}

/// The size of the ng sets of a .graph file that gives neither sets nor a size.
inline constexpr int kDefaultNgSize = 8;

/// Compute ng-neighborhoods from pairwise metrics or outgoing arc costs.
/// For each vertex v, finds the k nearest neighbors.
/// When use_distance=true and ng_dist is populated, ranks by Euclidean
/// distance (standard for Baldacci et al. 2011, matches Pathwyse).
/// Otherwise ranks by reduced cost (ng_cost or arc cost).
///
/// Source and sink are always excluded from the customer ng-sets (the depot
/// is never a real revisit candidate, and the sink is terminal) — applied in
/// both the dense (sppcc/vrp pairwise-metric) and sparse (graph outgoing-arc)
/// branches. The sink's own ng-set is left as {sink}.
///
/// The sets are the ones a solve uses: k is cut to max_entries, by default
/// kMaxNgNeighbors, which is what an ng-path state holds; the global ng set
/// keeps any number (#310). Throws std::invalid_argument for a distance
/// metric on an instance without distances.
inline void compute_ng_neighbors(Instance& inst, int k = kDefaultNgSize, bool use_distance = false,
                                 int max_entries = kMaxNgNeighbors) {
    if (use_distance && inst.ng_dist.empty()) {
        throw std::invalid_argument(
            "--ng-metric distance needs distances, which only sppcc and vrp carry");
    }

    int nv = inst.n_vertices;
    inst.ng_neighbors.resize(nv);
    k = std::min(k, max_entries);

    // Pick the metric: distance if requested, else cost.
    const auto& metric = use_distance ? inst.ng_dist : inst.ng_cost;

    if (!metric.empty()) {
        // Complete-graph instances: use pairwise metric over original N nodes.
        // ng-sets are defined over original nodes 0..N-1.
        // The sink (a depot copy) is terminal — its ng-set is set to {sink}
        // after the loop.
        int N = inst.n_orig;

        for (int v = 0; v < N; ++v) {
            // Collect {metric_value, target} pairs for all j != v.
            // Skip the source: depot is the start/end of every route, not a real
            // intermediate-revisit candidate.
            std::vector<std::pair<double, int>> candidates;
            for (int j = 0; j < N; ++j) {
                if (j == v) {
                    continue;
                }
                if (j == inst.source) {
                    continue;
                }
                candidates.emplace_back(metric[v * N + j], j);
            }
            // Sort ascending, break ties by ascending node ID
            std::ranges::sort(candidates, [](auto& a, auto& b) {
                return a.first < b.first || (a.first == b.first && a.second < b.second);
            });

            inst.ng_neighbors[v].clear();
            inst.ng_neighbors[v].push_back(v);
            for (auto& [val, j] : candidates) {
                inst.ng_neighbors[v].push_back(j);
                if (static_cast<int>(inst.ng_neighbors[v].size()) >= k) {
                    break;
                }
            }
        }

        // Sink is terminal — leave its ng-set as {sink}.
        if (inst.sink < nv) {
            inst.ng_neighbors[inst.sink].clear();
            inst.ng_neighbors[inst.sink].push_back(inst.sink);
        }
        return;
    }

    // Sparse-graph fallback: use outgoing arc costs
    std::vector<std::vector<std::pair<int, double>>> adj(nv);
    int na = static_cast<int>(inst.arc_from.size());
    for (int a = 0; a < na; ++a) {
        int from = inst.arc_from[a];
        int to = inst.arc_to[a];
        adj[from].emplace_back(to, inst.arc_cost[a]);
    }

    for (int v = 0; v < nv; ++v) {
        auto& out = adj[v];
        std::ranges::sort(out, [](auto& a, auto& b) {
            return a.second < b.second || (a.second == b.second && a.first < b.first);
        });

        inst.ng_neighbors[v].clear();
        inst.ng_neighbors[v].push_back(v);
        for (auto& [to, cost] : out) {
            // Skip source/sink as ng-candidates (terminals are never real
            // intermediate-revisit targets) — keeps parity with the dense
            // branch and with patched Pathwyse buildNG.
            if (to == inst.source || to == inst.sink) {
                continue;
            }
            bool dup = false;
            for (int w : inst.ng_neighbors[v]) {
                if (w == to) {
                    dup = true;
                    break;
                }
            }
            if (dup) {
                continue;
            }
            inst.ng_neighbors[v].push_back(to);
            if (static_cast<int>(inst.ng_neighbors[v].size()) >= k) {
                break;
            }
        }
    }
    // Sink is terminal — its ng-set is {sink}.
    if (inst.sink >= 0 && inst.sink < nv) {
        inst.ng_neighbors[inst.sink].clear();
        inst.ng_neighbors[inst.sink].push_back(inst.sink);
    }
}

/// Parse .graph file (rcspp-dataset format).
///
/// Sparse graph with explicit arcs, time windows, capacity, neighborhoods.
/// Vertex 0 = source, last vertex = sink.
///
/// Throws std::runtime_error for malformed data: an unknown record, a bad or
/// missing field, an id out of range or given twice (a vertex has at most one
/// n line, which names a neighbor once), or records that are not as many as
/// the p line says (one v line per vertex, m e lines); and for a read error, as
/// read_sppcc does.
inline Instance read_rcspp_graph(detail::InputFile& file) {
    Instance inst;

    int n_vertices = 0;
    int n_edges = 0;
    int ng_size = 0;

    struct Vertex {
        int id;
        double a, b, d, Q;
    };
    struct NgSet {
        int v;
        std::vector<int> neighbors;
    };
    // As read: n_vertices sizes nothing until as many v lines have borne it out.
    std::vector<Vertex> vertex_lines;
    std::vector<int> edge_ids;
    std::vector<NgSet> ng_lines;
    const auto is_vertex = [&](int v) { return v >= 0 && v < n_vertices; };

    std::string raw;
    while (std::getline(file, raw)) {
        const std::string_view line = detail::trim(raw);
        if (line.empty() || line[0] == 'c') {
            continue;
        }
        if (line.size() > 1 && line[1] != ' ' && line[1] != '\t') {
            detail::malformed("graph", line);  // a tag is one letter
        }

        if (line[0] == 'p') {
            // p name n_vertices n_edges ng_size
            std::string name;
            if (n_vertices != 0 ||
                !detail::scan_fields(line, 1, name, n_vertices, n_edges, ng_size) ||
                n_vertices <= 0 || n_edges < 0 || ng_size < 0) {
                detail::malformed("graph", line);
            }
            inst.name = std::move(name);
        } else if (line[0] == 'v') {
            // v id a b d Q
            Vertex v;
            if (!detail::scan_fields(line, 1, v.id, v.a, v.b, v.d, v.Q) || !is_vertex(v.id)) {
                detail::malformed("graph", line);
            }
            vertex_lines.push_back(v);
        } else if (line[0] == 'e') {
            // e id source target cost time
            int eid;
            int src;
            int tgt;
            double cost;
            double time;
            if (!detail::scan_fields(line, 1, eid, src, tgt, cost, time) || eid < 0 ||
                eid >= n_edges || !is_vertex(src) || !is_vertex(tgt)) {
                detail::malformed("graph", line);
            }
            edge_ids.push_back(eid);
            inst.arc_from.push_back(src);
            inst.arc_to.push_back(tgt);
            inst.arc_cost.push_back(cost);
            inst.arc_time.push_back(time);
        } else if (line[0] == 'n') {
            // n vertex neighbor1 neighbor2 ...
            NgSet set{};
            std::size_t pos = 1;
            if (line.contains(':') || !detail::scan_token(line, pos, set.v) || !is_vertex(set.v)) {
                detail::malformed("graph", line);
            }
            while (pos < line.size()) {
                int w;
                if (!detail::scan_token(line, pos, w) || !is_vertex(w)) {
                    detail::malformed("graph", line);
                }
                set.neighbors.push_back(w);
            }
            std::vector<int> sorted = set.neighbors;
            std::ranges::sort(sorted);
            if (std::ranges::adjacent_find(sorted) != sorted.end()) {
                detail::malformed("graph", line);  // a neighbor twice
            }
            ng_lines.push_back(std::move(set));
        } else {
            detail::malformed("graph", line);
        }
    }

    if (n_vertices == 0) {
        detail::invalid("graph", "no p line");
    }
    if (std::ssize(inst.arc_from) != n_edges) {
        detail::invalid("graph", std::to_string(inst.arc_from.size()) +
                                     " e lines where the p line says " + std::to_string(n_edges));
    }
    if (std::ssize(vertex_lines) != n_vertices) {
        detail::invalid("graph", std::to_string(vertex_lines.size()) +
                                     " v lines where the p line says " +
                                     std::to_string(n_vertices));
    }
    std::vector<Vertex> vertices(n_vertices, Vertex{.id = -1, .a = 0, .b = 0, .d = 0, .Q = 0});
    for (const Vertex& v : vertex_lines) {
        if (vertices[v.id].id >= 0) {
            detail::invalid("graph", "two v lines for vertex " + std::to_string(v.id));
        }
        vertices[v.id] = v;
    }
    for (const int to : inst.arc_to) {
        inst.arc_demand.push_back(vertices[to].d);
    }
    detail::SeenIds seen_edges;
    for (const int eid : edge_ids) {
        if (!seen_edges.insert(eid + 1, n_edges)) {
            detail::invalid("graph", "two e lines with id " + std::to_string(eid));
        }
    }
    inst.ng_neighbors.resize(n_vertices);
    detail::SeenIds seen_sets;
    for (NgSet& set : ng_lines) {
        if (!seen_sets.insert(set.v + 1, n_vertices)) {
            detail::invalid("graph", "two n lines for vertex " + std::to_string(set.v));
        }
        inst.ng_neighbors[set.v] = std::move(set.neighbors);
    }

    inst.n_vertices = n_vertices;
    inst.source = 0;
    inst.sink = n_vertices - 1;

    // Build per-vertex bounds
    inst.tw_lb.resize(n_vertices);
    inst.tw_ub.resize(n_vertices);
    inst.cap_lb.assign(n_vertices, 0.0);
    inst.cap_ub.resize(n_vertices);

    for (int i = 0; i < n_vertices; ++i) {
        inst.tw_lb[i] = vertices[i].a;
        inst.tw_ub[i] = vertices[i].b;
        inst.cap_ub[i] = vertices[i].Q;
    }

    // Two main resources: time and capacity (Instance::capacity_first)
    inst.n_main_resources = 2;
    inst.ng_size = ng_size;

    // If no n line gives a neighbor, compute ng-neighbors from arc costs: of
    // the file's size, or of the default size where it gives none.
    if (std::ranges::all_of(inst.ng_neighbors, [](const auto& ng) { return ng.empty(); })) {
        compute_ng_neighbors(inst, ng_size > 0 ? ng_size : kDefaultNgSize);
    } else {
        inst.ng_sets_from_file = true;
    }

    return inst;
}

inline Instance load_rcspp_graph(const std::string& path) {
    detail::InputFile file = detail::open_input(path, "graph");
    return read_rcspp_graph(file);
}

}  // namespace bgspprc::io
