// Amer Karim - 2D truss solver. MIT License.
#include "truss.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace truss {

namespace {

constexpr double kEps = 1e-12;

bool near(double a, double b, double tol = 1e-9) { return std::fabs(a - b) <= tol; }

// Gauss-Jordan with partial pivoting on a square system. Returns false if the
// matrix is numerically singular (a mechanism, or a badly conditioned truss).
bool gauss_solve(std::vector<std::vector<double>> a, std::vector<double> b,
                 std::vector<double>& x) {
    const int n = static_cast<int>(b.size());
    for (int col = 0; col < n; ++col) {
        int pivot = col;
        double best = std::fabs(a[col][col]);
        for (int r = col + 1; r < n; ++r) {
            if (std::fabs(a[r][col]) > best) {
                best = std::fabs(a[r][col]);
                pivot = r;
            }
        }
        if (best < 1e-10) return false;
        if (pivot != col) {
            std::swap(a[pivot], a[col]);
            std::swap(b[pivot], b[col]);
        }
        const double d = a[col][col];
        for (int c = col; c < n; ++c) a[col][c] /= d;
        b[col] /= d;
        for (int r = 0; r < n; ++r) {
            if (r == col) continue;
            const double f = a[r][col];
            if (f == 0.0) continue;
            for (int c = col; c < n; ++c) a[r][c] -= f * a[col][c];
            b[r] -= f * b[col];
        }
    }
    x = b;
    for (double v : x) {
        if (!std::isfinite(v)) return false;
    }
    return true;
}

std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    const auto last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::string cur;
    std::istringstream ss(s);
    while (std::getline(ss, cur, sep)) out.push_back(trim(cur));
    return out;
}

bool parse_double(const std::string& s, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const double v = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || (end && *end != '\0')) return false;
    if (!std::isfinite(v)) return false;
    out = v;
    return true;
}

bool parse_int(const std::string& s, int& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const long v = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || (end && *end != '\0')) return false;
    if (v < 0 || v > 100000) return false;
    out = static_cast<int>(v);
    return true;
}

}  // namespace

const char* status_name(Status s) {
    switch (s) {
        case Status::Ok: return "ok";
        case Status::BadInput: return "bad_input";
        case Status::Unstable: return "unstable";
        case Status::Indeterminate: return "indeterminate";
        case Status::Singular: return "singular";
    }
    return "unknown";
}

const char* support_name(Support s) {
    switch (s) {
        case Support::Free: return "free";
        case Support::Pin: return "pin";
        case Support::RollerY: return "roller";
        case Support::RollerX: return "roller_x";
    }
    return "unknown";
}

int reaction_count(const Truss& t) {
    int r = 0;
    for (const auto& n : t.nodes) {
        if (n.support == Support::Pin) r += 2;
        else if (n.support == Support::RollerY || n.support == Support::RollerX) r += 1;
    }
    return r;
}

Result solve(const Truss& t) {
    Result res;
    const int n = static_cast<int>(t.nodes.size());
    const int m = static_cast<int>(t.members.size());
    res.equations = 2 * n;
    res.reactions = reaction_count(t);
    res.unknowns = m + res.reactions;

    if (n < 2 || m < 1) {
        res.status = Status::BadInput;
        res.message = "a truss needs at least two nodes and one member";
        return res;
    }
    if (res.reactions < 2) {
        res.status = Status::Unstable;
        res.message = "fewer than two reaction components: the truss can move";
        return res;
    }
    for (const auto& mem : t.members) {
        if (mem.a < 0 || mem.b < 0 || mem.a >= n || mem.b >= n || mem.a == mem.b) {
            res.status = Status::BadInput;
            res.message = "member index out of range or self-connected";
            return res;
        }
    }
    for (const auto& ld : t.loads) {
        if (ld.node < 0 || ld.node >= n) {
            res.status = Status::BadInput;
            res.message = "load node index out of range";
            return res;
        }
    }

    // Geometry first: a zero length member is bad input, not a mechanism.
    std::vector<double> cx(m), cy(m), len(m);
    for (int k = 0; k < m; ++k) {
        const Node& A = t.nodes[static_cast<size_t>(t.members[k].a)];
        const Node& B = t.nodes[static_cast<size_t>(t.members[k].b)];
        const double dx = B.x - A.x;
        const double dy = B.y - A.y;
        const double L = std::sqrt(dx * dx + dy * dy);
        if (L < 1e-9) {
            res.status = Status::BadInput;
            res.message = "zero length member";
            return res;
        }
        len[k] = L;
        cx[k] = dx / L;
        cy[k] = dy / L;
    }

    if (res.unknowns < res.equations) {
        res.status = Status::Unstable;
        res.message = "fewer unknowns than equilibrium equations: mechanism";
        return res;
    }
    if (res.unknowns > res.equations) {
        res.status = Status::Indeterminate;
        res.message = "more unknowns than equilibrium equations: statically indeterminate";
        return res;
    }

    const int ne = res.equations;
    std::vector<std::vector<double>> A(static_cast<size_t>(ne), std::vector<double>(static_cast<size_t>(ne), 0.0));
    std::vector<double> b(static_cast<size_t>(ne), 0.0);

    for (int k = 0; k < m; ++k) {
        const int a = t.members[k].a;
        const int bb = t.members[k].b;
        A[static_cast<size_t>(2 * a)][static_cast<size_t>(k)] += cx[k];
        A[static_cast<size_t>(2 * a + 1)][static_cast<size_t>(k)] += cy[k];
        A[static_cast<size_t>(2 * bb)][static_cast<size_t>(k)] -= cx[k];
        A[static_cast<size_t>(2 * bb + 1)][static_cast<size_t>(k)] -= cy[k];
    }

    int col = m;
    for (int i = 0; i < n; ++i) {
        const Support s = t.nodes[static_cast<size_t>(i)].support;
        if (s == Support::Pin) {
            A[static_cast<size_t>(2 * i)][static_cast<size_t>(col)] = 1.0;
            res.reaction_list.push_back({i, 'x', 0.0});
            ++col;
            A[static_cast<size_t>(2 * i + 1)][static_cast<size_t>(col)] = 1.0;
            res.reaction_list.push_back({i, 'y', 0.0});
            ++col;
        } else if (s == Support::RollerY) {
            A[static_cast<size_t>(2 * i + 1)][static_cast<size_t>(col)] = 1.0;
            res.reaction_list.push_back({i, 'y', 0.0});
            ++col;
        } else if (s == Support::RollerX) {
            A[static_cast<size_t>(2 * i)][static_cast<size_t>(col)] = 1.0;
            res.reaction_list.push_back({i, 'x', 0.0});
            ++col;
        }
    }

    for (const auto& ld : t.loads) {
        b[static_cast<size_t>(2 * ld.node)] -= ld.fx;
        b[static_cast<size_t>(2 * ld.node + 1)] -= ld.fy;
    }

    std::vector<double> x;
    if (!gauss_solve(A, b, x)) {
        res.status = Status::Singular;
        res.message = "equilibrium matrix is singular: the members cannot carry this load path";
        return res;
    }

    res.status = Status::Ok;
    res.members.reserve(static_cast<size_t>(m));
    for (int k = 0; k < m; ++k) {
        MemberResult mr;
        mr.a = t.members[k].a;
        mr.b = t.members[k].b;
        mr.length = len[k];
        mr.force = x[static_cast<size_t>(k)];
        res.members.push_back(mr);
    }
    for (size_t j = 0; j < res.reaction_list.size(); ++j) {
        res.reaction_list[j].value = x[static_cast<size_t>(m) + j];
    }

    // Residual of the original system, as an independent correctness signal.
    double worst = 0.0;
    for (int row = 0; row < ne; ++row) {
        double acc = 0.0;
        for (int c = 0; c < ne; ++c) acc += A[static_cast<size_t>(row)][static_cast<size_t>(c)] * x[static_cast<size_t>(c)];
        worst = std::max(worst, std::fabs(acc - b[static_cast<size_t>(row)]));
    }
    res.max_residual = worst;

    for (int k = 0; k < m; ++k) {
        const double f = res.members[static_cast<size_t>(k)].force;
        if (f > res.max_tension) {
            res.max_tension = f;
            res.max_tension_member = k;
        }
        if (f < res.max_compression) {
            res.max_compression = f;
            res.max_compression_member = k;
        }
    }
    (void)kEps;
    (void)near;
    return res;
}

bool parse_nodes(const std::string& text, std::vector<Node>& out, std::string& err) {
    out.clear();
    if (trim(text).empty()) {
        err = "no nodes given";
        return false;
    }
    for (const auto& chunk : split(text, ';')) {
        if (chunk.empty()) continue;
        const auto parts = split(chunk, ',');
        if (parts.size() != 3) {
            err = "node must be x,y,support: " + chunk;
            return false;
        }
        Node n;
        if (!parse_double(parts[0], n.x) || !parse_double(parts[1], n.y)) {
            err = "node coordinates are not numbers: " + chunk;
            return false;
        }
        const std::string s = parts[2];
        if (s == "free") n.support = Support::Free;
        else if (s == "pin") n.support = Support::Pin;
        else if (s == "roller" || s == "rollery") n.support = Support::RollerY;
        else if (s == "rollerx") n.support = Support::RollerX;
        else {
            err = "unknown support type '" + s + "' (free, pin, roller, rollerx)";
            return false;
        }
        out.push_back(n);
    }
    if (out.empty()) {
        err = "no nodes given";
        return false;
    }
    return true;
}

bool parse_members(const std::string& text, std::vector<Member>& out, std::string& err) {
    out.clear();
    if (trim(text).empty()) {
        err = "no members given";
        return false;
    }
    for (const auto& chunk : split(text, ';')) {
        if (chunk.empty()) continue;
        const auto dash = chunk.find('-');
        if (dash == std::string::npos) {
            err = "member must be a-b: " + chunk;
            return false;
        }
        Member mem;
        if (!parse_int(trim(chunk.substr(0, dash)), mem.a) ||
            !parse_int(trim(chunk.substr(dash + 1)), mem.b)) {
            err = "member indices are not integers: " + chunk;
            return false;
        }
        out.push_back(mem);
    }
    if (out.empty()) {
        err = "no members given";
        return false;
    }
    return true;
}

bool parse_loads(const std::string& text, std::vector<Load>& out, std::string& err) {
    out.clear();
    if (trim(text).empty()) return true;
    for (const auto& chunk : split(text, ';')) {
        if (chunk.empty()) continue;
        const auto colon = chunk.find(':');
        if (colon == std::string::npos) {
            err = "load must be node:fx,fy: " + chunk;
            return false;
        }
        Load ld;
        if (!parse_int(trim(chunk.substr(0, colon)), ld.node)) {
            err = "load node is not an integer: " + chunk;
            return false;
        }
        const auto comps = split(chunk.substr(colon + 1), ',');
        if (comps.size() != 2 || !parse_double(comps[0], ld.fx) || !parse_double(comps[1], ld.fy)) {
            err = "load components are not numbers: " + chunk;
            return false;
        }
        out.push_back(ld);
    }
    return true;
}

}  // namespace truss
