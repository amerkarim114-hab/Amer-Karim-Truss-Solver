// Amer Karim - truss solver command line. MIT License.
#include "truss.hpp"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

void usage() {
    std::printf(
        "Amer Karim - 2D truss solver\n"
        "\n"
        "usage: truss --nodes LIST --members LIST [--loads LIST] [--json]\n"
        "\n"
        "  --nodes     x,y,support;x,y,support;...   support: free | pin | roller | rollerx\n"
        "  --members   a-b;a-b;...                   node indices, 0 based\n"
        "  --loads     node:fx,fy;...                forces in kN on the node\n"
        "  --json      machine readable result\n"
        "\n"
        "example:\n"
        "  truss --nodes \"0,0,pin;4,0,roller;2,3,free\" --members \"0-2;1-2;0-1\" \\\n"
        "        --loads \"2:0,-10\" --json\n");
}

int exit_code(truss::Status s) {
    switch (s) {
        case truss::Status::Ok: return 0;
        case truss::Status::BadInput: return 2;
        case truss::Status::Unstable: return 3;
        case truss::Status::Indeterminate: return 4;
        case truss::Status::Singular: return 5;
    }
    return 1;
}

std::string num(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.10g", v);
    return buf;
}

void print_json(const truss::Truss& t, const truss::Result& r) {
    std::printf("{\"status\":\"%s\",\"message\":\"%s\",\"equations\":%d,\"unknowns\":%d,"
                "\"reactions\":%d,\"max_residual\":%s,",
                truss::status_name(r.status), r.message.c_str(), r.equations, r.unknowns,
                r.reactions, num(r.max_residual).c_str());
    std::printf("\"nodes\":[");
    for (size_t i = 0; i < t.nodes.size(); ++i) {
        if (i) std::printf(",");
        std::printf("{\"x\":%s,\"y\":%s,\"support\":\"%s\"}", num(t.nodes[i].x).c_str(),
                    num(t.nodes[i].y).c_str(), truss::support_name(t.nodes[i].support));
    }
    std::printf("],\"members\":[");
    for (size_t k = 0; k < r.members.size(); ++k) {
        const auto& m = r.members[k];
        if (k) std::printf(",");
        const char* state = m.force > 1e-9 ? "tension" : (m.force < -1e-9 ? "compression" : "zero");
        std::printf("{\"a\":%d,\"b\":%d,\"length\":%s,\"force\":%s,\"state\":\"%s\"}", m.a, m.b,
                    num(m.length).c_str(), num(m.force).c_str(), state);
    }
    std::printf("],\"reaction_list\":[");
    for (size_t j = 0; j < r.reaction_list.size(); ++j) {
        const auto& rr = r.reaction_list[j];
        if (j) std::printf(",");
        std::printf("{\"node\":%d,\"axis\":\"%c\",\"value\":%s}", rr.node, rr.axis,
                    num(rr.value).c_str());
    }
    std::printf("],\"max_tension\":{\"member\":%d,\"force\":%s},\"max_compression\":{\"member\":%d,\"force\":%s}}\n",
                r.max_tension_member, num(r.max_tension).c_str(), r.max_compression_member,
                num(r.max_compression).c_str());
}

void print_text(const truss::Truss& t, const truss::Result& r) {
    std::printf("Amer Karim truss solver\n");
    std::printf("nodes %zu  members %zu  reactions %d  unknowns %d  equations %d\n",
                t.nodes.size(), t.members.size(), r.reactions, r.unknowns, r.equations);
    std::printf("status: %s%s%s\n", truss::status_name(r.status),
                r.message.empty() ? "" : " - ", r.message.c_str());
    if (r.status != truss::Status::Ok) return;
    std::printf("\nmember   nodes   length      force        state\n");
    for (size_t k = 0; k < r.members.size(); ++k) {
        const auto& m = r.members[k];
        const char* state = m.force > 1e-9 ? "tension" : (m.force < -1e-9 ? "compression" : "zero");
        std::printf("%6zu   %d-%d   %8.4f   %9.4f   %s\n", k, m.a, m.b, m.length, m.force, state);
    }
    std::printf("\nreactions\n");
    for (const auto& rr : r.reaction_list) {
        std::printf("  node %d  R%c = %8.4f kN\n", rr.node, rr.axis, rr.value);
    }
    std::printf("\nmax tension     %.4f kN (member %d)\n", r.max_tension, r.max_tension_member);
    std::printf("max compression %.4f kN (member %d)\n", r.max_compression, r.max_compression_member);
    std::printf("equilibrium residual %.3e\n", r.max_residual);
}

}  // namespace

int main(int argc, char** argv) {
    std::string nodes_text, members_text, loads_text;
    bool json = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s needs a value\n", flag);
                return nullptr;
            }
            return argv[++i];
        };
        if (a == "--nodes") {
            const char* v = need("--nodes");
            if (!v) return 2;
            nodes_text = v;
        } else if (a == "--members") {
            const char* v = need("--members");
            if (!v) return 2;
            members_text = v;
        } else if (a == "--loads") {
            const char* v = need("--loads");
            if (!v) return 2;
            loads_text = v;
        } else if (a == "--json") {
            json = true;
        } else if (a == "--help" || a == "-h") {
            usage();
            return 0;
        } else {
            std::fprintf(stderr, "unknown option %s\n", a.c_str());
            usage();
            return 2;
        }
    }
    if (nodes_text.empty() || members_text.empty()) {
        usage();
        return 2;
    }

    truss::Truss t;
    std::string err;
    if (!truss::parse_nodes(nodes_text, t.nodes, err) ||
        !truss::parse_members(members_text, t.members, err) ||
        !truss::parse_loads(loads_text, t.loads, err)) {
        std::fprintf(stderr, "bad input: %s\n", err.c_str());
        if (json) {
            std::printf("{\"status\":\"bad_input\",\"message\":\"%s\"}\n", err.c_str());
        }
        return 2;
    }

    const truss::Result r = truss::solve(t);
    if (json) print_json(t, r);
    else print_text(t, r);
    return exit_code(r.status);
}
