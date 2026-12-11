// Amer Karim - 2D truss solver (method of joints, matrix form).
// Copyright (c) 2026 Amer Karim. MIT License.
#ifndef TRUSS_HPP
#define TRUSS_HPP

#include <string>
#include <vector>

namespace truss {

enum class Support { Free, Pin, RollerY, RollerX };

struct Node {
    double x = 0.0;
    double y = 0.0;
    Support support = Support::Free;
};

struct Member {
    int a = 0;
    int b = 0;
};

struct Load {
    int node = 0;
    double fx = 0.0;
    double fy = 0.0;
};

struct Truss {
    std::vector<Node> nodes;
    std::vector<Member> members;
    std::vector<Load> loads;
};

enum class Status { Ok, BadInput, Unstable, Indeterminate, Singular };

struct MemberResult {
    int a = 0;
    int b = 0;
    double length = 0.0;
    double force = 0.0;   // tension positive, compression negative
};

struct ReactionResult {
    int node = 0;
    char axis = 'y';      // 'x' or 'y'
    double value = 0.0;
};

struct Result {
    Status status = Status::BadInput;
    std::string message;
    int equations = 0;
    int unknowns = 0;
    int reactions = 0;
    std::vector<MemberResult> members;
    std::vector<ReactionResult> reaction_list;
    double max_residual = 0.0;      // |A x - b|_inf
    int max_tension_member = -1;
    int max_compression_member = -1;
    double max_tension = 0.0;
    double max_compression = 0.0;
};

// Number of reaction components implied by the supports.
int reaction_count(const Truss& t);

// Solves the truss. Statically determinate trusses only.
Result solve(const Truss& t);

// Parsers for the command line format: "0,0,pin;4,0,roller;2,3,free",
// "0-2;1-2;0-1", "2:0,-10". Return false and set err on bad input.
bool parse_nodes(const std::string& text, std::vector<Node>& out, std::string& err);
bool parse_members(const std::string& text, std::vector<Member>& out, std::string& err);
bool parse_loads(const std::string& text, std::vector<Load>& out, std::string& err);

const char* status_name(Status s);
const char* support_name(Support s);

}  // namespace truss

#endif  // TRUSS_HPP
