// Amer Karim - test suite for the truss solver.
#include "truss.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        ++g_checks;                                                          \
        if (!(cond)) {                                                       \
            ++g_fails;                                                       \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                    \
    } while (0)

static void check_near(double got, double want, double tol, const char* what, int line) {
    ++g_checks;
    if (!(std::fabs(got - want) <= tol)) {
        ++g_fails;
        std::printf("FAIL line %d  %s: got %.12g want %.12g (tol %g)\n", line, what, got, want, tol);
    }
}

#define CHECK_NEAR(got, want, tol) check_near((got), (want), (tol), #got, __LINE__)

static truss::Truss triangle() {
    truss::Truss t;
    t.nodes = {{0, 0, truss::Support::Pin}, {4, 0, truss::Support::RollerY}, {2, 3, truss::Support::Free}};
    t.members = {{0, 2}, {1, 2}, {0, 1}};
    t.loads = {{2, 0, -10}};
    return t;
}

// Warren truss: p panels, bottom chord at y=0, top chord at y=2, zig-zag diagonals.
static truss::Truss warren(int panels, double load_per_top) {
    truss::Truss t;
    for (int i = 0; i <= panels; ++i) {
        t.nodes.push_back({2.0 * i, 0.0, i == 0 ? truss::Support::Pin : truss::Support::Free});
    }
    t.nodes[static_cast<size_t>(panels)].support = truss::Support::RollerY;
    const int top_start = panels + 1;
    for (int i = 0; i < panels; ++i) t.nodes.push_back({2.0 * i + 1.0, 2.0, truss::Support::Free});
    for (int i = 0; i < panels; ++i) {
        t.members.push_back({i, i + 1});                       // bottom chord
        if (i + 1 < panels) t.members.push_back({top_start + i, top_start + i + 1});  // top chord
        t.members.push_back({i, top_start + i});               // rising diagonal
        t.members.push_back({i + 1, top_start + i});           // falling diagonal
        t.loads.push_back({top_start + i, 0.0, -load_per_top});
    }
    return t;
}

static void test_triangle() {
    const truss::Result r = truss::solve(triangle());
    CHECK(r.status == truss::Status::Ok);
    CHECK(r.equations == 6);
    CHECK(r.unknowns == 6);
    CHECK(r.reactions == 3);
    CHECK(r.members.size() == 3);
    // sin(theta) = 3/sqrt(13); each rafter carries P/(2 sin theta) in compression.
    const double want = -10.0 / (2.0 * 3.0 / std::sqrt(13.0));
    CHECK_NEAR(r.members[0].force, want, 1e-9);
    CHECK_NEAR(r.members[1].force, want, 1e-9);
    CHECK_NEAR(r.members[2].force, 10.0 / 3.0, 1e-9);  // tie: 3.3333 tension
    CHECK_NEAR(r.reaction_list[0].value, 0.0, 1e-9);   // node 0, x
    CHECK_NEAR(r.reaction_list[1].value, 5.0, 1e-9);   // node 0, y
    CHECK_NEAR(r.reaction_list[2].value, 5.0, 1e-9);   // node 1, y
    CHECK(r.max_residual < 1e-9);
    CHECK_NEAR(r.members[0].length, std::sqrt(13.0), 1e-12);
    CHECK(r.max_compression_member == 0 || r.max_compression_member == 1);
    CHECK_NEAR(r.max_compression, want, 1e-9);
    CHECK_NEAR(r.max_tension, 10.0 / 3.0, 1e-9);
}

static void test_two_bar_v() {
    truss::Truss t;
    t.nodes = {{0, 0, truss::Support::Pin}, {4, 0, truss::Support::Pin}, {2, -2, truss::Support::Free}};
    t.members = {{0, 2}, {1, 2}};
    t.loads = {{2, 0, -10}};
    const truss::Result r = truss::solve(t);
    CHECK(r.status == truss::Status::Ok);
    CHECK_NEAR(r.members[0].force, 10.0 / (2.0 * std::sqrt(2.0) / 2.0), 1e-9);  // 7.0711 tension
    CHECK_NEAR(r.members[1].force, 7.0710678118654755, 1e-9);
    CHECK(r.members[0].force > 0 && r.members[1].force > 0);  // hanging load puts both in tension
    CHECK_NEAR(r.reaction_list[0].value, -5.0, 1e-9);         // horizontal pull inward
    CHECK_NEAR(r.reaction_list[2].value, 5.0, 1e-9);
    CHECK(r.max_residual < 1e-9);
}

static void test_cantilever() {
    truss::Truss t;
    t.nodes = {{0, 0, truss::Support::Pin}, {0, -2, truss::Support::RollerX}, {2, -1, truss::Support::Free}};
    t.members = {{0, 1}, {0, 2}, {1, 2}};
    t.loads = {{2, 0, -10}};
    const truss::Result r = truss::solve(t);
    CHECK(r.status == truss::Status::Ok);
    const double s = std::sqrt(5.0);
    CHECK_NEAR(r.members[0].force, 5.0, 1e-9);            // vertical post in tension
    CHECK_NEAR(r.members[1].force, 5.0 * s, 1e-9);        // 11.1803 tension
    CHECK_NEAR(r.members[2].force, -5.0 * s, 1e-9);       // 11.1803 compression
    CHECK(r.max_residual < 1e-9);
}

static void test_superposition() {
    truss::Truss a = triangle();
    truss::Truss b = triangle();
    b.loads = {{0, 4, 0}, {2, 3, -6}};
    truss::Truss c = triangle();
    c.loads = {{2, 3, -16}, {0, 4, 0}};
    const truss::Result ra = truss::solve(a);
    const truss::Result rb = truss::solve(b);
    const truss::Result rc = truss::solve(c);
    CHECK(ra.status == truss::Status::Ok && rb.status == truss::Status::Ok && rc.status == truss::Status::Ok);
    for (size_t k = 0; k < ra.members.size(); ++k) {
        CHECK_NEAR(rc.members[k].force, ra.members[k].force + rb.members[k].force, 1e-9);
    }
    for (size_t j = 0; j < ra.reaction_list.size(); ++j) {
        CHECK_NEAR(rc.reaction_list[j].value, ra.reaction_list[j].value + rb.reaction_list[j].value, 1e-9);
    }
}

static void test_zero_load() {
    truss::Truss t = triangle();
    t.loads.clear();
    const truss::Result r = truss::solve(t);
    CHECK(r.status == truss::Status::Ok);
    for (const auto& m : r.members) CHECK_NEAR(m.force, 0.0, 1e-12);
    for (const auto& rr : r.reaction_list) CHECK_NEAR(rr.value, 0.0, 1e-12);
    CHECK(r.max_tension_member == -1);
    CHECK(r.max_compression_member == -1);
}

static void test_determinacy_errors() {
    truss::Truss unstable;
    unstable.nodes = {{0, 0, truss::Support::Pin}, {4, 0, truss::Support::Free}};
    unstable.members = {{0, 1}};
    unstable.loads = {{1, 0, -10}};
    const truss::Result ru = truss::solve(unstable);
    CHECK(ru.status == truss::Status::Unstable);   // 1 member + 2 reactions < 4 equations

    truss::Truss indeterminate;
    indeterminate.nodes = {{0, 0, truss::Support::Pin}, {4, 0, truss::Support::Pin}, {2, 3, truss::Support::Free}};
    indeterminate.members = {{0, 2}, {1, 2}, {0, 1}};
    indeterminate.loads = {{2, 0, -10}};
    const truss::Result ri = truss::solve(indeterminate);
    CHECK(ri.status == truss::Status::Indeterminate);  // 3 members + 4 reactions > 6

    truss::Truss one_reaction;
    one_reaction.nodes = {{0, 0, truss::Support::RollerY}, {2, 0, truss::Support::Free}, {1, 2, truss::Support::Free}};
    one_reaction.members = {{0, 1}, {1, 2}, {0, 2}};
    one_reaction.loads = {{1, 0, -1}};
    CHECK(truss::solve(one_reaction).status == truss::Status::Unstable);
}

static void test_mechanism() {
    // Two collinear members: the count alone already shows a mechanism.
    truss::Truss two;
    two.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::Free}, {2, 0, truss::Support::RollerY}};
    two.members = {{0, 1}, {1, 2}};
    two.loads = {{1, 0, -1}};
    CHECK(truss::solve(two).status == truss::Status::Unstable);

    // Counts match (3 members + 3 reactions = 6 equations) but every member is
    // on one line, so a transverse load has no load path: the matrix is singular.
    truss::Truss flat;
    flat.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::Free}, {2, 0, truss::Support::RollerY}};
    flat.members = {{0, 1}, {1, 2}, {0, 2}};
    flat.loads = {{1, 0, -1}};
    const truss::Result r = truss::solve(flat);
    CHECK(r.status == truss::Status::Singular);
    CHECK(!r.message.empty());
    CHECK(r.members.empty());

    // The flat geometry is singular whatever the load does: node 1 has no
    // vertical stiffness, so its equilibrium row is empty.
    truss::Truss axial = flat;
    axial.loads = {{1, 1, 0}};
    const truss::Result ra = truss::solve(axial);
    CHECK(ra.status == truss::Status::Singular);
}

static void test_bad_input() {
    truss::Truss zero_len;
    zero_len.nodes = {{0, 0, truss::Support::Pin}, {0, 0, truss::Support::RollerY}};
    zero_len.members = {{0, 1}};
    CHECK(truss::solve(zero_len).status == truss::Status::BadInput);

    truss::Truss self;
    self.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::RollerY}};
    self.members = {{1, 1}};
    CHECK(truss::solve(self).status == truss::Status::BadInput);

    truss::Truss oob;
    oob.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::RollerY}};
    oob.members = {{0, 5}};
    CHECK(truss::solve(oob).status == truss::Status::BadInput);

    truss::Truss bad_load;
    bad_load.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::RollerY}};
    bad_load.members = {{0, 1}};
    bad_load.loads = {{7, 0, -1}};
    CHECK(truss::solve(bad_load).status == truss::Status::BadInput);

    truss::Truss empty;
    CHECK(truss::solve(empty).status == truss::Status::BadInput);
}

static void test_warren_family() {
    for (int panels = 1; panels <= 8; ++panels) {
        const double p = 4.0 + panels;
        const truss::Truss t = warren(panels, p);
        const truss::Result r = truss::solve(t);
        CHECK(r.status == truss::Status::Ok);
        CHECK(r.unknowns == r.equations);
        CHECK(r.members.size() == static_cast<size_t>(4 * panels - 1));
        CHECK(r.max_residual < 1e-8);

        double sum_ry = 0.0, sum_rx = 0.0;
        for (const auto& rr : r.reaction_list) {
            CHECK(std::isfinite(rr.value));
            if (rr.axis == 'y') sum_ry += rr.value;
            else sum_rx += rr.value;
        }
        CHECK_NEAR(sum_ry, p * panels, 1e-8);   // reactions balance the total load
        CHECK_NEAR(sum_rx, 0.0, 1e-8);
        for (const auto& m : r.members) {
            CHECK(std::isfinite(m.force));
            CHECK(m.length > 0.0);
        }
        // Every node is in equilibrium: rebuild the node sums from the member forces.
        for (size_t i = 0; i < t.nodes.size(); ++i) {
            double fx = 0.0, fy = 0.0;
            for (size_t k = 0; k < t.members.size(); ++k) {
                const auto& mem = t.members[k];
                if (mem.a != static_cast<int>(i) && mem.b != static_cast<int>(i)) continue;
                const auto& A = t.nodes[static_cast<size_t>(mem.a)];
                const auto& B = t.nodes[static_cast<size_t>(mem.b)];
                const double L = std::hypot(B.x - A.x, B.y - A.y);
                const double cx = (B.x - A.x) / L;
                const double cy = (B.y - A.y) / L;
                const double sign = mem.a == static_cast<int>(i) ? 1.0 : -1.0;
                fx += sign * r.members[k].force * cx;
                fy += sign * r.members[k].force * cy;
            }
            for (const auto& ld : t.loads) {
                if (ld.node == static_cast<int>(i)) {
                    fx += ld.fx;
                    fy += ld.fy;
                }
            }
            for (const auto& rr : r.reaction_list) {
                if (rr.node != static_cast<int>(i)) continue;
                if (rr.axis == 'x') fx += rr.value;
                else fy += rr.value;
            }
            CHECK_NEAR(fx, 0.0, 1e-7);
            CHECK_NEAR(fy, 0.0, 1e-7);
        }
    }
}

static void test_parsers() {
    std::vector<truss::Node> nodes;
    std::string err;
    CHECK(truss::parse_nodes("0,0,pin;4,0,roller;2,3,free", nodes, err));
    CHECK(nodes.size() == 3);
    CHECK(nodes[0].support == truss::Support::Pin);
    CHECK(nodes[1].support == truss::Support::RollerY);
    CHECK(nodes[2].support == truss::Support::Free);
    CHECK_NEAR(nodes[2].x, 2.0, 0);
    CHECK_NEAR(nodes[2].y, 3.0, 0);

    CHECK(!truss::parse_nodes("0,0,pinned", nodes, err));
    CHECK(!truss::parse_nodes("0,0", nodes, err));
    CHECK(!truss::parse_nodes("a,b,free", nodes, err));
    CHECK(!truss::parse_nodes("", nodes, err));
    CHECK(!truss::parse_nodes("0,0,free;1,1,free;nan,0,free", nodes, err));

    std::vector<truss::Member> members;
    CHECK(truss::parse_members("0-2;1-2;0-1", members, err));
    CHECK(members.size() == 3);
    CHECK(members[1].a == 1 && members[1].b == 2);
    CHECK(!truss::parse_members("0:2", members, err));
    CHECK(!truss::parse_members("x-2", members, err));
    CHECK(!truss::parse_members("", members, err));

    std::vector<truss::Load> loads;
    CHECK(truss::parse_loads("2:0,-10;0:4,0", loads, err));
    CHECK(loads.size() == 2);
    CHECK_NEAR(loads[0].fy, -10.0, 0);
    CHECK_NEAR(loads[1].fx, 4.0, 0);
    CHECK(truss::parse_loads("", loads, err));
    CHECK(loads.empty());
    CHECK(!truss::parse_loads("2:0", loads, err));
    CHECK(!truss::parse_loads("two:0,0", loads, err));

    CHECK(std::string(truss::status_name(truss::Status::Singular)) == "singular");
    CHECK(std::string(truss::support_name(truss::Support::RollerX)) == "roller_x");
}

static void test_reaction_count() {
    truss::Truss t;
    t.nodes = {{0, 0, truss::Support::Pin}, {1, 0, truss::Support::RollerY},
               {2, 0, truss::Support::RollerX}, {3, 0, truss::Support::Free}};
    CHECK(truss::reaction_count(t) == 4);
    truss::Truss none;
    none.nodes = {{0, 0, truss::Support::Free}};
    CHECK(truss::reaction_count(none) == 0);
}

int main() {
    test_triangle();
    test_two_bar_v();
    test_cantilever();
    test_superposition();
    test_zero_load();
    test_determinacy_errors();
    test_mechanism();
    test_bad_input();
    test_warren_family();
    test_parsers();
    test_reaction_count();
    std::printf("%d checks, %d failures\n", g_checks, g_fails);
    return g_fails == 0 ? 0 : 1;
}
