#include "MeshTools.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <system_error>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <igl/collapse_least_cost_edge.h>
#include <igl/connect_boundary_to_infinity.h>
#include <igl/edge_flaps.h>
#include <igl/is_edge_manifold.h>
#include <igl/marching_cubes.h>
#include <igl/max_faces_stopping_condition.h>
#include <igl/min_heap.h>
#include <igl/per_vertex_point_to_plane_quadrics.h>
#include <igl/qslim_optimal_collapse_edge_callbacks.h>
#include <igl/remove_unreferenced.h>

#include "AssetPath.h"
#include "DeformableModel.h"
#include "ModelFactory.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
// About 10 ms per frame with the Eigen variant at 10 iterations (measured with --bench, see the README).
constexpr int kVertexBudget = 1500;

struct Mesh {
    Eigen::MatrixXd V;  // #V x 3 positions
    Eigen::MatrixXi F;  // #F x 3 vertex ids
};

// ---------------------------------------------------------------- what the solver sees

// The mesh as the solver sees it: render vertices at the same position joined (solver order).
bool loadSolverMesh(const std::string& path, Mesh& mesh, std::string& error) {
    std::unique_ptr<DeformableModel> model;
    try {
        model = CreateModelQuietly("eigen", path);
    } catch (const std::exception& e) {
        error = e.what();
        return false;
    }
    const std::vector<Vector>& rest = model->restPositions();
    if (rest.empty() || model->getTriangleCount() == 0) {
        error = "it holds no triangles";
        return false;
    }
    mesh.V.resize(static_cast<Eigen::Index>(rest.size()), 3);
    for (std::size_t i = 0; i < rest.size(); ++i)
        mesh.V.row(static_cast<Eigen::Index>(i)) << rest[i].X, rest[i].Y, rest[i].Z;
    mesh.F.resize(model->getTriangleCount(), 3);
    for (int t = 0; t < model->getTriangleCount(); ++t) {
        const DeformableModel::Triangle tri = model->getTriangle(t);
        mesh.F.row(t) << tri.x, tri.y, tri.z;
    }
    return true;
}

struct Topology {
    int vertices = 0;          // referenced by a triangle
    int unused = 0;            // referenced by none
    int triangles = 0;         // with three different corners
    int degenerate = 0;        // with a repeated corner
    int edges = 0;
    int boundaryEdges = 0;     // with a triangle on one side only
    int nonManifoldEdges = 0;  // shared by more than two triangles
    int flippedEdges = 0;      // two triangles that run along it the same way (inconsistent winding)
    int pieces = 0;
    int euler = 0;             // vertices - edges + triangles
    double volume = 0.0;       // signed: > 0 when the faces point outward
    double largestAngle = 0.0; // degrees, over all triangles
    int thinTriangles = 0;     // with an angle above kThinAngle
    Eigen::RowVector3d lo = Eigen::RowVector3d::Zero(), hi = Eigen::RowVector3d::Zero();

    bool closedManifold() const { return boundaryEdges == 0 && nonManifoldEdges == 0; }
};

// A triangle with an angle above this is thin. ARAP's cotangent weights get large and negative at thin
// triangles, and the solver then pushes vertices out in spikes.
constexpr double kThinAngle = 150.0;

bool isDegenerate(const Mesh& mesh, Eigen::Index f) {
    return mesh.F(f, 0) == mesh.F(f, 1) || mesh.F(f, 1) == mesh.F(f, 2) || mesh.F(f, 0) == mesh.F(f, 2);
}

// The angle at p between the directions to q and r, in radians.
double angleAt(const Eigen::Vector3d& p, const Eigen::Vector3d& q, const Eigen::Vector3d& r) {
    const Eigen::Vector3d u = q - p, v = r - p;
    return std::atan2(u.cross(v).norm(), u.dot(v));
}

Topology measure(const Mesh& mesh) {
    Topology t;
    const Eigen::Index n = mesh.V.rows();
    std::vector<char> used(static_cast<std::size_t>(n), 0);
    std::vector<int> parent(static_cast<std::size_t>(n));
    std::iota(parent.begin(), parent.end(), 0);
    auto find = [&parent](int x) {
        while (parent[x] != x) x = parent[x] = parent[parent[x]];
        return x;
    };
    std::map<std::pair<int, int>, std::pair<int, int>> edges;  // (lower id, higher id) -> (triangles, runs lower -> higher)
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
        if (isDegenerate(mesh, f)) {
            ++t.degenerate;
            continue;
        }
        ++t.triangles;
        for (int k = 0; k < 3; ++k) {
            const int a = mesh.F(f, k), b = mesh.F(f, (k + 1) % 3);
            used[a] = 1;
            std::pair<int, int>& e = edges[{std::min(a, b), std::max(a, b)}];
            ++e.first;
            if (a < b) ++e.second;
            parent[find(a)] = find(b);
        }
        const Eigen::Vector3d p = mesh.V.row(mesh.F(f, 0)), q = mesh.V.row(mesh.F(f, 1)), r = mesh.V.row(mesh.F(f, 2));
        t.volume += p.dot(q.cross(r)) / 6.0;
        const double largest = std::max({angleAt(p, q, r), angleAt(q, r, p), angleAt(r, p, q)}) * 180.0 / kPi;
        t.largestAngle = std::max(t.largestAngle, largest);
        if (largest > kThinAngle) ++t.thinTriangles;
    }
    std::vector<char> root(static_cast<std::size_t>(n), 0);
    for (int v = 0; v < n; ++v) {
        if (!used[v]) {
            ++t.unused;
            continue;
        }
        ++t.vertices;
        if (!root[find(v)]) {
            root[find(v)] = 1;
            ++t.pieces;
        }
    }
    t.edges = static_cast<int>(edges.size());
    for (const auto& [ids, e] : edges) {
        if (e.first == 1) ++t.boundaryEdges;
        if (e.first > 2) ++t.nonManifoldEdges;
        if (e.first == 2 && e.second != 1) ++t.flippedEdges;
    }
    t.euler = t.vertices - t.edges + t.triangles;
    bool first = true;
    for (int v = 0; v < n; ++v) {
        if (!used[v]) continue;
        if (first) t.lo = t.hi = mesh.V.row(v);
        t.lo = t.lo.cwiseMin(mesh.V.row(v));
        t.hi = t.hi.cwiseMax(mesh.V.row(v));
        first = false;
    }
    return t;
}

void report(const std::string& label, const Topology& t) {
    std::printf("%s: %d vertices, %d triangles\n", label.c_str(), t.vertices, t.triangles);
    const Eigen::RowVector3d size = t.hi - t.lo;
    std::printf("  size %.3f wide (x), %.3f high (y), %.3f deep (z); x %.3f to %.3f, y %.3f to %.3f, z %.3f to %.3f\n",
                size.x(), size.y(), size.z(), t.lo.x(), t.hi.x(), t.lo.y(), t.hi.y(), t.lo.z(), t.hi.z());
    const bool wholeSurface = (2 - t.euler) % 2 == 0 && t.euler <= 2;  // otherwise the surface touches itself at a vertex
    if (t.closedManifold() && t.pieces == 1 && !wholeSurface)
        std::printf("  Warning: the surface touches itself at a vertex (Euler characteristic %d).\n", t.euler);
    if (t.closedManifold() && t.pieces == 1 && t.flippedEdges == 0 && wholeSurface) {
        const int genus = (2 - t.euler) / 2;
        std::printf("  closed, in one piece, %s; the faces point %s\n",
                    genus == 0 ? "no hole through it" : (genus == 1 ? "one hole through it" : (std::to_string(genus) + " holes through it").c_str()),
                    t.volume >= 0.0 ? "outward" : "inward");
    }
    if (t.pieces != 1)
        std::printf("  Warning: it is in %d pieces. A piece without a locked or driven vertex drifts away.\n", t.pieces);
    if (t.boundaryEdges > 0)
        std::printf("  Warning: it is not closed: %d edges have a triangle on one side only.\n", t.boundaryEdges);
    if (t.nonManifoldEdges > 0)
        std::printf("  Warning: %d edges are shared by more than two triangles (it cannot be simplified).\n", t.nonManifoldEdges);
    if (t.flippedEdges > 0)
        std::printf("  Warning: %d edges join triangles that are wound the opposite way (the shading is wrong there).\n",
                    t.flippedEdges);
    if (t.degenerate > 0 || t.unused > 0)
        std::printf("  %d triangles with a repeated corner and %d vertices without a triangle are left out when it is saved.\n",
                    t.degenerate, t.unused);
    if (t.thinTriangles > 0)
        std::printf("  Warning: %d thin triangles (an angle above %.0f degrees, up to %.1f): ARAP can spike there. "
                    "--remesh %d makes even triangles.\n",
                    t.thinTriangles, kThinAngle, t.largestAngle, std::min(t.vertices, kVertexBudget));
    else if (t.triangles > 0)
        std::printf("  even triangles: the largest angle is %.1f degrees\n", t.largestAngle);
    if (t.vertices > kVertexBudget)
        std::printf("  Warning: more than %d vertices: too slow to drive in real time. --remesh %d simplifies it.\n",
                    kVertexBudget, kVertexBudget);
}

// ---------------------------------------------------------------- shape files

// A capsule whose radius changes linearly from one end to the other; a sphere has a == b.
struct Capsule {
    Eigen::Vector3d a = Eigen::Vector3d::Zero(), b = Eigen::Vector3d::Zero();
    double ra = 0.0, rb = 0.0;
};

struct Shape {
    std::vector<Capsule> parts;
    double smooth = 0.0;                                  // blend distance where parts meet
    double cell = 0.0;                                    // grid spacing; 0: 1/150 of the largest side
    Eigen::Vector3d stretch = Eigen::Vector3d::Ones();    // applied to the surface after meshing
};

bool readShape(const std::string& path, Shape& shape, std::string& error) {
    std::ifstream in(utf8ToPath(path));
    if (!in) {
        error = "cannot open it";
        return false;
    }
    std::string line;
    int number = 0;
    auto fail = [&](const std::string& what) {
        error = "line " + std::to_string(number) + ": " + what;
        return false;
    };
    while (std::getline(in, line)) {
        ++number;
        const std::size_t hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        std::istringstream words(line);
        std::string key;
        if (!(words >> key)) continue;
        if (key == "sphere") {
            Capsule c;
            if (!(words >> c.a.x() >> c.a.y() >> c.a.z() >> c.ra) || !(c.ra > 0.0)) return fail("expected sphere <x y z> <radius>");
            c.b = c.a;
            c.rb = c.ra;
            shape.parts.push_back(c);
        } else if (key == "capsule") {
            Capsule c;
            if (!(words >> c.a.x() >> c.a.y() >> c.a.z() >> c.ra >> c.b.x() >> c.b.y() >> c.b.z() >> c.rb) || !(c.ra > 0.0) ||
                !(c.rb > 0.0))
                return fail("expected capsule <x y z> <radius> <x y z> <radius>");
            shape.parts.push_back(c);
        } else if (key == "smooth") {
            if (!(words >> shape.smooth) || !(shape.smooth >= 0.0)) return fail("expected smooth <distance>");
        } else if (key == "cell") {
            if (!(words >> shape.cell) || !(shape.cell > 0.0)) return fail("expected cell <size>");
        } else if (key == "stretch") {
            if (!(words >> shape.stretch.x() >> shape.stretch.y() >> shape.stretch.z()) || !(shape.stretch.minCoeff() > 0.0))
                return fail("expected stretch <x y z>");
        } else {
            return fail("unknown word '" + key + "'");
        }
        std::string extra;
        if (words >> extra) return fail("unexpected '" + extra + "'");
    }
    if (shape.parts.empty()) {
        error = "it has no sphere or capsule";
        return false;
    }
    return true;
}

// Distance to the capsule's surface (negative inside). Exact for a constant radius; with a changing
// radius it measures to the sphere at the nearest point of the axis, which is close enough to mesh.
double capsuleDistance(const Capsule& c, const Eigen::Vector3d& p) {
    const Eigen::Vector3d ab = c.b - c.a;
    const double length2 = ab.squaredNorm();
    const double t = length2 > 0.0 ? std::clamp((p - c.a).dot(ab) / length2, 0.0, 1.0) : 0.0;
    return (p - (c.a + t * ab)).norm() - (c.ra + t * (c.rb - c.ra));
}

// The polynomial smooth minimum: like min(a, b), but rounded where a and b are within k of each other.
double smoothMin(double a, double b, double k) {
    if (k <= 0.0) return std::min(a, b);
    const double h = std::max(k - std::abs(a - b), 0.0) / k;
    return std::min(a, b) - 0.25 * h * h * k;
}

bool meshShape(const Shape& shape, Mesh& mesh, std::string& error) {
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(std::numeric_limits<double>::max()), hi = -lo;
    for (const Capsule& c : shape.parts) {
        lo = lo.cwiseMin(c.a - Eigen::Vector3d::Constant(c.ra)).cwiseMin(c.b - Eigen::Vector3d::Constant(c.rb));
        hi = hi.cwiseMax(c.a + Eigen::Vector3d::Constant(c.ra)).cwiseMax(c.b + Eigen::Vector3d::Constant(c.rb));
    }
    const double cell = shape.cell > 0.0 ? shape.cell : (hi - lo).maxCoeff() / 150.0;
    const double pad = 0.5 * shape.smooth + 2.0 * cell;  // the blend adds at most smooth / 4 outside the parts
    lo -= Eigen::Vector3d::Constant(pad);
    hi += Eigen::Vector3d::Constant(pad);
    const int nx = static_cast<int>(std::ceil((hi.x() - lo.x()) / cell)) + 1;
    const int ny = static_cast<int>(std::ceil((hi.y() - lo.y()) / cell)) + 1;
    const int nz = static_cast<int>(std::ceil((hi.z() - lo.z()) / cell)) + 1;
    const long long points = static_cast<long long>(nx) * ny * nz;
    if (points > 8'000'000) {
        error = "the grid would have " + std::to_string(points) + " points (" + std::to_string(nx) + " x " + std::to_string(ny) +
                " x " + std::to_string(nz) + "); make 'cell' larger";
        return false;
    }
    Eigen::VectorXd S(points);
    Eigen::MatrixXd GV(points, 3);
    for (int z = 0; z < nz; ++z)
        for (int y = 0; y < ny; ++y)
            for (int x = 0; x < nx; ++x) {
                const Eigen::Index i = x + static_cast<Eigen::Index>(nx) * (y + static_cast<Eigen::Index>(ny) * z);
                const Eigen::Vector3d p = lo + cell * Eigen::Vector3d(x, y, z);
                double d = std::numeric_limits<double>::max();
                for (const Capsule& c : shape.parts) d = smoothMin(d, capsuleDistance(c, p), shape.smooth);
                GV.row(i) = p.transpose();
                S(i) = d;
            }
    igl::marching_cubes(S, GV, nx, ny, nz, 0.0, mesh.V, mesh.F);
    if (mesh.F.rows() == 0) {
        error = "it encloses nothing";
        return false;
    }
    mesh.V = mesh.V * shape.stretch.asDiagonal();
    if (measure(mesh).volume < 0.0) mesh.F.col(1).swap(mesh.F.col(2));  // faces point outward
    std::printf("Meshed the shape on a %d x %d x %d grid (cell %.4f)\n", nx, ny, nz, cell);
    return true;
}

// ---------------------------------------------------------------- changes

void turnAboutUp(Mesh& mesh, double degrees) {
    const double angle = degrees * kPi / 180.0;
    double c = std::cos(angle), s = std::sin(angle);
    if (std::abs(c) < 1e-12) c = 0.0;  // quarter turns stay exact
    if (std::abs(s) < 1e-12) s = 0.0;
    for (Eigen::Index i = 0; i < mesh.V.rows(); ++i) {
        const double x = mesh.V(i, 0), z = mesh.V(i, 2);
        mesh.V(i, 0) = c * x + s * z;
        mesh.V(i, 2) = -s * x + c * z;
    }
}

void fitHeight(Mesh& mesh, double height) {
    const Eigen::RowVector3d lo = mesh.V.colwise().minCoeff(), hi = mesh.V.colwise().maxCoeff();
    if (!(hi.y() > lo.y())) return;
    const Eigen::RowVector3d shift(-0.5 * (lo.x() + hi.x()), -lo.y(), -0.5 * (lo.z() + hi.z()));
    mesh.V = (mesh.V.rowwise() + shift) * (height / (hi.y() - lo.y()));
}

// Quadric error simplification (Garland and Heckbert) with libigl's qslim cost and placement, until at
// most 'faces' triangles are left. igl::qslim itself cannot be used: in the header-only build its
// decimation pulls in ray-casting sources that vcpkg does not install. False if the mesh is not
// edge-manifold.
bool quadricDecimate(const Mesh& in, int faces, Mesh& out) {
    Eigen::MatrixXd V;
    Eigen::MatrixXi F;
    igl::connect_boundary_to_infinity(in.V, in.F, V, F);  // open edges get triangles to a point at infinity
    if (!igl::is_edge_manifold(F)) return false;
    Eigen::VectorXi EMAP;
    Eigen::MatrixXi E, EF, EI;
    igl::edge_flaps(F, E, EMAP, EF, EI);
    std::vector<std::tuple<Eigen::MatrixXd, Eigen::RowVectorXd, double>> quadrics;
    igl::per_vertex_point_to_plane_quadrics(V, F, EMAP, EF, EI, quadrics);
    int v1 = -1, v2 = -1;  // the edge being collapsed, shared by the callbacks
    igl::decimate_cost_and_placement_callback costAndPlacement;
    igl::decimate_pre_collapse_callback preCollapse;
    igl::decimate_post_collapse_callback postCollapse;
    igl::qslim_optimal_collapse_edge_callbacks(E, quadrics, v1, v2, costAndPlacement, preCollapse, postCollapse);
    const int original = static_cast<int>(in.F.rows());
    int remaining = original;  // counted by the stopping condition
    const igl::decimate_stopping_condition_callback stop = igl::max_faces_stopping_condition(remaining, original, faces);

    igl::min_heap<std::tuple<double, int, int>> queue;
    Eigen::VectorXi stamps = Eigen::VectorXi::Zero(E.rows());
    Eigen::MatrixXd placements(E.rows(), V.cols());
    for (int e = 0; e < E.rows(); ++e) {
        double cost = e;
        Eigen::RowVectorXd p(V.cols());
        costAndPlacement(e, V, F, E, EMAP, EF, EI, cost, p);
        placements.row(e) = p;
        queue.emplace(cost, e, 0);
    }
    int previous = -1;
    while (true) {
        int e = -1, e1 = -1, e2 = -1, f1 = -1, f2 = -1;
        if (igl::collapse_least_cost_edge(costAndPlacement, preCollapse, postCollapse, V, F, E, EMAP, EF, EI, queue, stamps,
                                          placements, e, e1, e2, f1, f2)) {
            if (stop(V, F, E, EMAP, EF, EI, queue, stamps, placements, e, e1, e2, f1, f2)) break;
        } else if (e == -1 || e == previous) {
            break;  // nothing left that can collapse
        }
        previous = e;
    }
    // the original triangles that are left (not those to the point at infinity), and their vertices
    std::vector<int> kept;
    for (int f = 0; f < original; ++f)
        if (F(f, 0) != IGL_COLLAPSE_EDGE_NULL || F(f, 1) != IGL_COLLAPSE_EDGE_NULL || F(f, 2) != IGL_COLLAPSE_EDGE_NULL)
            kept.push_back(f);
    Eigen::MatrixXi left(static_cast<Eigen::Index>(kept.size()), 3);
    for (std::size_t k = 0; k < kept.size(); ++k) left.row(static_cast<Eigen::Index>(k)) = F.row(kept[k]);
    Eigen::VectorXi oldToNew, newToOld;
    igl::remove_unreferenced(V, left, out.V, out.F, oldToNew, newToOld);
    return true;
}

bool simplify(Mesh& mesh, int vertices, std::string& error) {
    const Topology before = measure(mesh);
    if (before.vertices <= vertices) {
        std::printf("It has %d vertices already; not simplified.\n", before.vertices);
        return true;
    }
    if (before.nonManifoldEdges > 0) {
        error = "it has edges shared by more than two triangles";
        return false;
    }
    // A closed mesh has 2 (vertices - euler) triangles; with open edges a few less.
    int faces = std::max(4, 2 * (vertices - before.euler));
    Mesh result;
    for (int attempt = 0; attempt < 4; ++attempt) {
        if (!quadricDecimate(mesh, faces, result)) {
            error = "it is not edge-manifold";
            return false;
        }
        const int reached = measure(result).vertices;
        if (reached <= vertices) break;
        faces = std::max(4, faces - 2 * (reached - vertices));
    }
    const Topology after = measure(result);
    if (after.vertices > vertices) {
        error = "qslim stopped at " + std::to_string(after.vertices) + " vertices";
        return false;
    }
    std::printf("Simplified from %d to %d vertices (qslim)\n", before.vertices, after.vertices);
    mesh = std::move(result);
    return true;
}

// ---------------------------------------------------------------- remeshing

// The point of triangle abc closest to p (Ericson, Real-Time Collision Detection, 5.1.5). The triangle
// must have an area.
Eigen::Vector3d closestOnTriangle(const Eigen::Vector3d& p, const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                                  const Eigen::Vector3d& c) {
    const Eigen::Vector3d ab = b - a, ac = c - a, ap = p - a;
    const double d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const Eigen::Vector3d bp = p - b;
    const double d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) return a + (d1 / (d1 - d3)) * ab;
    const Eigen::Vector3d cp = p - c;
    const double d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) return a + (d2 / (d2 - d6)) * ac;
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    const double sum = va + vb + vc;
    return a + ab * (vb / sum) + ac * (vc / sum);
}

// Relative edge lengths for remeshing, per vertex: 1 where the surface is flat, shorter where it bends
// within 'radius' of the vertex (measured as the largest angle between the normals there), so that
// small round parts (a knob, the tip of an arm, a thin rim) keep their shape. At least 0.2.
std::vector<double> relativeEdgeLengths(const Mesh& mesh, double radius) {
    const auto n = static_cast<std::size_t>(mesh.V.rows());
    std::vector<Eigen::Vector3d> normals(n, Eigen::Vector3d::Zero());
    std::vector<std::vector<int>> adjacent(n);
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
        const Eigen::Vector3d a = mesh.V.row(mesh.F(f, 0)), b = mesh.V.row(mesh.F(f, 1)), c = mesh.V.row(mesh.F(f, 2));
        const Eigen::Vector3d normal = (b - a).cross(c - a);
        for (int k = 0; k < 3; ++k) {
            normals[mesh.F(f, k)] += normal;
            adjacent[mesh.F(f, k)].push_back(mesh.F(f, (k + 1) % 3));
        }
    }
    for (Eigen::Vector3d& normal : normals)
        if (normal.norm() > 0.0) normal.normalize();
    std::vector<double> lengths(n, 1.0);
    std::vector<int> seen(n, -1), queue;
    for (std::size_t v = 0; v < n; ++v) {  // the vertices around v, along the surface, within the radius
        double largest = 0.0;
        queue.assign(1, static_cast<int>(v));
        seen[v] = static_cast<int>(v);
        for (std::size_t k = 0; k < queue.size(); ++k) {
            const int w = queue[k];
            largest = std::max(largest, std::atan2(normals[v].cross(normals[w]).norm(), normals[v].dot(normals[w])));
            for (const int x : adjacent[w])
                if (seen[x] != static_cast<int>(v) && (mesh.V.row(x) - mesh.V.row(static_cast<Eigen::Index>(v))).norm() <= radius) {
                    seen[x] = static_cast<int>(v);
                    queue.push_back(x);
                }
        }
        // the normals turn by 'largest' over the radius: edges about 0.45 x the bending radius long
        lengths[v] = std::clamp(1.0 / (1.0 + largest / 0.45), 0.2, 1.0);
    }
    return lengths;
}

// Closest points on the surface as it was before remeshing, with the relative edge length there. The
// triangles sit in a grid of buckets.
class SurfaceProjector {
public:
    SurfaceProjector(const Mesh& mesh, const std::vector<double>& lengths, double cell) {
        for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
            const Eigen::Vector3d a = mesh.V.row(mesh.F(f, 0)), b = mesh.V.row(mesh.F(f, 1)), c = mesh.V.row(mesh.F(f, 2));
            const Eigen::Vector3d n = (b - a).cross(c - a);
            if (!(n.norm() > 0.0)) continue;  // no area: the triangles around it hold the surface
            m_Corners.push_back({a, b, c});
            m_Normals.push_back(n.normalized());
            m_Lengths.push_back((lengths[mesh.F(f, 0)] + lengths[mesh.F(f, 1)] + lengths[mesh.F(f, 2)]) / 3.0);
        }
        m_Lo = mesh.V.colwise().minCoeff().transpose();
        const Eigen::Vector3d extent = mesh.V.colwise().maxCoeff().transpose() - m_Lo;
        m_Diagonal = extent.norm();
        m_Cell = std::max(cell, extent.maxCoeff() / 100.0);
        for (int k = 0; k < 3; ++k) m_Size[k] = static_cast<int>(extent[k] / m_Cell) + 1;
        m_Buckets.resize(static_cast<std::size_t>(m_Size[0]) * m_Size[1] * m_Size[2]);
        for (std::size_t t = 0; t < m_Corners.size(); ++t) {
            const auto& [a, b, c] = m_Corners[t];
            const Eigen::Array3i from = cellOf(a.cwiseMin(b).cwiseMin(c)), to = cellOf(a.cwiseMax(b).cwiseMax(c));
            for (int z = from[2]; z <= to[2]; ++z)
                for (int y = from[1]; y <= to[1]; ++y)
                    for (int x = from[0]; x <= to[0]; ++x) m_Buckets[bucket(x, y, z)].push_back(static_cast<int>(t));
        }
        m_Seen.assign(m_Corners.size(), 0);
    }

    // The closest point to p on a triangle that faces the same way as 'normal' (within 90 degrees), so
    // that a vertex does not jump to the far side of a thin part; on any triangle if none does. 'length'
    // gets the relative edge length there.
    Eigen::Vector3d project(const Eigen::Vector3d& p, const Eigen::Vector3d& normal, double& length) {
        if (!p.allFinite()) return p;
        ++m_Stamp;
        const double none = std::numeric_limits<double>::max();
        double facingDistance = none, anyDistance = none;
        Eigen::Vector3d facing = p, any = p;
        double facingLength = length, anyLength = length;
        for (double radius = m_Cell;; radius *= 2.0) {
            const Eigen::Array3i from = cellOf(p - Eigen::Vector3d::Constant(radius)), to = cellOf(p + Eigen::Vector3d::Constant(radius));
            for (int z = from[2]; z <= to[2]; ++z)
                for (int y = from[1]; y <= to[1]; ++y)
                    for (int x = from[0]; x <= to[0]; ++x)
                        for (const int t : m_Buckets[bucket(x, y, z)]) {
                            if (m_Seen[t] == m_Stamp) continue;
                            m_Seen[t] = m_Stamp;
                            const auto& [a, b, c] = m_Corners[t];
                            const Eigen::Vector3d q = closestOnTriangle(p, a, b, c);
                            const double d = (q - p).squaredNorm();
                            if (d < anyDistance) {
                                anyDistance = d;
                                any = q;
                                anyLength = m_Lengths[t];
                            }
                            if (d < facingDistance && m_Normals[t].dot(normal) > 0.0) {
                                facingDistance = d;
                                facing = q;
                                facingLength = m_Lengths[t];
                            }
                        }
            // every triangle closer than 'radius' lies in the cells searched
            const bool found = facingDistance <= radius * radius;
            if (found || radius > 2.0 * m_Diagonal) {
                const bool facingFound = facingDistance < none;
                length = facingFound ? facingLength : anyLength;
                return facingFound ? facing : any;
            }
        }
    }

private:
    Eigen::Array3i cellOf(const Eigen::Vector3d& p) const {
        Eigen::Array3i c;
        for (int k = 0; k < 3; ++k)
            c[k] = static_cast<int>(std::clamp(std::floor((p[k] - m_Lo[k]) / m_Cell), 0.0, static_cast<double>(m_Size[k] - 1)));
        return c;
    }
    std::size_t bucket(int x, int y, int z) const {
        return static_cast<std::size_t>(x) + static_cast<std::size_t>(m_Size[0]) * (y + static_cast<std::size_t>(m_Size[1]) * z);
    }

    std::vector<std::array<Eigen::Vector3d, 3>> m_Corners;
    std::vector<Eigen::Vector3d> m_Normals;
    std::vector<double> m_Lengths;  // relative edge length on each triangle
    Eigen::Vector3d m_Lo = Eigen::Vector3d::Zero();
    double m_Cell = 1.0, m_Diagonal = 1.0;
    int m_Size[3] = {1, 1, 1};
    std::vector<std::vector<int>> m_Buckets;
    std::vector<unsigned> m_Seen;  // the query that last tested each triangle
    unsigned m_Stamp = 0;
};

// Isotropic remeshing (Botsch and Kobbelt 2004), with edge lengths that follow the bending of the
// surface (Dunyach et al. 2013): split long edges, collapse short ones, flip edges towards six edges
// per vertex, move each vertex to the middle of its neighbours along the surface, and put it back on
// the original surface. An edge's length is measured against scale x its relative length. Needs a
// closed surface wound one way; keeps its holes and pieces.
class Remesher {
public:
    Remesher(const Mesh& mesh, const std::vector<double>& lengths) : m_Length(lengths) {
        for (Eigen::Index i = 0; i < mesh.V.rows(); ++i) m_V.push_back(mesh.V.row(i).transpose());
        m_VertexAlive.assign(m_V.size(), 1);
        m_VF.resize(m_V.size());
        for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
            const int id = static_cast<int>(m_F.size());
            m_F.push_back({mesh.F(f, 0), mesh.F(f, 1), mesh.F(f, 2)});
            m_FaceAlive.push_back(1);
            for (const int v : m_F.back()) m_VF[v].push_back(id);
        }
    }

    int vertexCount() const {
        int n = 0;
        for (std::size_t v = 0; v < m_V.size(); ++v) n += m_VertexAlive[v] && !m_VF[v].empty();
        return n;
    }

    void iterate(double scale, SurfaceProjector& surface) {
        splitLongEdges(scale);
        collapseShortEdges(scale);
        flipTowardsValenceSix();
        relax(scale);
        project(surface);
    }

    // Flips edges whose two opposite angles add up to more than 180 degrees, where the surface is
    // nearly flat: such an edge has a negative cotangent weight.
    int flipToDelaunay() {
        int flips = 0;
        for (int sweep = 0; sweep < 10; ++sweep) {
            int now = 0;
            for (const auto& [a, b] : edges()) {
                int f1 = -1, f2 = -1;
                if (!edgeFaces(a, b, f1, f2)) continue;
                const int c = third(f1, a, b), d = third(f2, a, b);
                if (angleAt(m_V[c], m_V[a], m_V[b]) + angleAt(m_V[d], m_V[a], m_V[b]) <= kPi + 1e-9) continue;
                if (!canFlip(a, b, c, d, f1, f2, std::cos(30.0 * kPi / 180.0))) continue;
                flip(a, b, c, d, f1, f2);
                ++now;
            }
            flips += now;
            if (now == 0) break;
        }
        return flips;
    }

    Mesh result() const {
        std::vector<int> id(m_V.size(), -1);
        int n = 0;
        for (std::size_t v = 0; v < m_V.size(); ++v)
            if (m_VertexAlive[v] && !m_VF[v].empty()) id[v] = n++;
        Mesh mesh;
        mesh.V.resize(n, 3);
        for (std::size_t v = 0; v < m_V.size(); ++v)
            if (id[v] >= 0) mesh.V.row(id[v]) = m_V[v].transpose();
        std::vector<std::array<int, 3>> faces;
        for (std::size_t f = 0; f < m_F.size(); ++f)
            if (m_FaceAlive[f]) faces.push_back({id[m_F[f][0]], id[m_F[f][1]], id[m_F[f][2]]});
        mesh.F.resize(static_cast<Eigen::Index>(faces.size()), 3);
        for (std::size_t f = 0; f < faces.size(); ++f)
            mesh.F.row(static_cast<Eigen::Index>(f)) << faces[f][0], faces[f][1], faces[f][2];
        return mesh;
    }

private:
    // each edge once: from the triangle that runs along it from the lower to the higher id
    std::vector<std::pair<int, int>> edges() const {
        std::vector<std::pair<int, int>> list;
        for (std::size_t f = 0; f < m_F.size(); ++f) {
            if (!m_FaceAlive[f]) continue;
            for (int k = 0; k < 3; ++k) {
                const int a = m_F[f][k], b = m_F[f][(k + 1) % 3];
                if (a < b) list.emplace_back(a, b);
            }
        }
        return list;
    }

    // The two triangles along edge a-b: f1 runs from a to b, f2 from b to a.
    bool edgeFaces(int a, int b, int& f1, int& f2) const {
        f1 = f2 = -1;
        if (!m_VertexAlive[a] || !m_VertexAlive[b]) return false;
        for (const int f : m_VF[a])
            for (int k = 0; k < 3; ++k) {
                const int from = m_F[f][k], to = m_F[f][(k + 1) % 3];
                if (from == a && to == b) {
                    if (f1 >= 0) return false;
                    f1 = f;
                } else if (from == b && to == a) {
                    if (f2 >= 0) return false;
                    f2 = f;
                }
            }
        return f1 >= 0 && f2 >= 0;
    }

    int third(int f, int a, int b) const {
        for (const int v : m_F[f])
            if (v != a && v != b) return v;
        return -1;
    }

    // on a closed surface a vertex has as many neighbours as triangles
    int valence(int v) const { return static_cast<int>(m_VF[v].size()); }

    bool connected(int a, int b) const {
        for (const int f : m_VF[a])
            for (const int v : m_F[f])
                if (v == b) return true;
        return false;
    }

    void neighbours(int v, std::vector<int>& ring) const {
        ring.clear();
        for (const int f : m_VF[v])
            for (const int w : m_F[f])
                if (w != v && std::find(ring.begin(), ring.end(), w) == ring.end()) ring.push_back(w);
    }

    Eigen::Vector3d faceNormal(int f) const {  // length: twice the area
        const auto& t = m_F[f];
        return (m_V[t[1]] - m_V[t[0]]).cross(m_V[t[2]] - m_V[t[0]]);
    }

    std::vector<Eigen::Vector3d> vertexNormals() const {
        std::vector<Eigen::Vector3d> normals(m_V.size(), Eigen::Vector3d::Zero());
        for (std::size_t f = 0; f < m_F.size(); ++f) {
            if (!m_FaceAlive[f]) continue;
            const Eigen::Vector3d n = faceNormal(static_cast<int>(f));
            for (const int v : m_F[f]) normals[v] += n;
        }
        for (Eigen::Vector3d& n : normals)
            if (n.norm() > 0.0) n.normalize();
        return normals;
    }

    static void erase(std::vector<int>& list, int value) { list.erase(std::remove(list.begin(), list.end(), value), list.end()); }

    // the length an edge between vertices a and b should have
    double target(int a, int b, double scale) const { return scale * 0.5 * (m_Length[a] + m_Length[b]); }

    void splitLongEdges(double scale) {
        for (bool again = true; again;) {
            again = false;
            for (const auto& [a, b] : edges()) {
                if ((m_V[a] - m_V[b]).norm() <= 4.0 / 3.0 * target(a, b, scale)) continue;
                int f1 = -1, f2 = -1;
                if (!edgeFaces(a, b, f1, f2)) continue;
                const int c = third(f1, a, b), d = third(f2, a, b);
                const int m = static_cast<int>(m_V.size());
                m_V.push_back(0.5 * (m_V[a] + m_V[b]));
                m_Length.push_back(0.5 * (m_Length[a] + m_Length[b]));
                m_VertexAlive.push_back(1);
                m_VF.emplace_back();
                // a b c becomes a m c and m b c; b a d becomes b m d and m a d
                for (int& v : m_F[f1])
                    if (v == b) v = m;
                for (int& v : m_F[f2])
                    if (v == a) v = m;
                const int f3 = static_cast<int>(m_F.size()), f4 = f3 + 1;
                m_F.push_back({m, b, c});
                m_F.push_back({m, a, d});
                m_FaceAlive.push_back(1);
                m_FaceAlive.push_back(1);
                erase(m_VF[b], f1);
                erase(m_VF[a], f2);
                m_VF[m] = {f1, f2, f3, f4};
                m_VF[b].push_back(f3);
                m_VF[c].push_back(f3);
                m_VF[a].push_back(f4);
                m_VF[d].push_back(f4);
                again = true;
            }
        }
    }

    bool collapse(int a, int b, double scale) {
        int f1 = -1, f2 = -1;
        if (!edgeFaces(a, b, f1, f2)) return false;
        const int c = third(f1, a, b), d = third(f2, a, b);
        if (c == d || valence(c) <= 3 || valence(d) <= 3) return false;  // c and d each lose an edge
        neighbours(a, m_RingA);
        neighbours(b, m_RingB);
        for (const int x : m_RingA)  // a third shared neighbour would pinch the surface
            if (x != c && x != d && std::find(m_RingB.begin(), m_RingB.end(), x) != m_RingB.end()) return false;
        const Eigen::Vector3d p = 0.5 * (m_V[a] + m_V[b]);
        const double length = 0.5 * (m_Length[a] + m_Length[b]);
        for (const std::vector<int>* ring : {&m_RingA, &m_RingB})  // no new edge may be too long
            for (const int x : *ring)
                if (x != a && x != b && (m_V[x] - p).norm() > 4.0 / 3.0 * scale * 0.5 * (length + m_Length[x])) return false;
        const double tiny = 1e-6 * scale * scale * length * length;
        for (const int v : {a, b})  // no triangle may turn over or lose its area
            for (const int f : m_VF[v]) {
                if (f == f1 || f == f2) continue;
                std::array<Eigen::Vector3d, 3> q;
                for (int k = 0; k < 3; ++k) q[k] = (m_F[f][k] == a || m_F[f][k] == b) ? p : m_V[m_F[f][k]];
                const Eigen::Vector3d before = faceNormal(f), after = (q[1] - q[0]).cross(q[2] - q[0]);
                if (!(after.norm() > tiny)) return false;
                if (before.norm() > tiny && after.dot(before) < 0.5 * after.norm() * before.norm()) return false;
            }
        for (const int f : {f1, f2}) {
            m_FaceAlive[f] = 0;
            for (const int v : m_F[f]) erase(m_VF[v], f);
        }
        for (const int f : m_VF[a]) {
            for (int& v : m_F[f])
                if (v == a) v = b;
            m_VF[b].push_back(f);
        }
        m_VF[a].clear();
        m_VertexAlive[a] = 0;
        m_V[b] = p;
        m_Length[b] = length;
        return true;
    }

    void collapseShortEdges(double scale) {
        for (int sweep = 0; sweep < 10; ++sweep) {
            int now = 0;
            for (const auto& [a, b] : edges())
                if (m_VertexAlive[a] && m_VertexAlive[b] && (m_V[a] - m_V[b]).norm() < 0.8 * target(a, b, scale) &&
                    collapse(a, b, scale))
                    ++now;
            if (now == 0) break;
        }
    }

    // Whether turning edge a-b into c-d keeps the surface: the two triangles are within the given angle
    // of each other (cosine) and the new ones face the same way.
    bool canFlip(int a, int b, int c, int d, int f1, int f2, double minCosine) const {
        if (c == d || connected(c, d) || valence(a) <= 3 || valence(b) <= 3) return false;
        const Eigen::Vector3d n1 = faceNormal(f1), n2 = faceNormal(f2);
        if (!(n1.norm() > 0.0) || !(n2.norm() > 0.0) || n1.dot(n2) < minCosine * n1.norm() * n2.norm()) return false;
        const Eigen::Vector3d up = n1.normalized() + n2.normalized();
        const Eigen::Vector3d m1 = (m_V[d] - m_V[a]).cross(m_V[c] - m_V[a]);  // a d c
        const Eigen::Vector3d m2 = (m_V[c] - m_V[b]).cross(m_V[d] - m_V[b]);  // b c d
        return m1.dot(up) > 0.0 && m2.dot(up) > 0.0 && m1.dot(m2) > 0.0;
    }

    void flip(int a, int b, int c, int d, int f1, int f2) {
        m_F[f1] = {a, d, c};
        m_F[f2] = {b, c, d};
        erase(m_VF[a], f2);
        erase(m_VF[b], f1);
        m_VF[c].push_back(f2);
        m_VF[d].push_back(f1);
    }

    void flipTowardsValenceSix() {
        const auto deviation = [](int n) { return (n - 6) * (n - 6); };
        for (const auto& [a, b] : edges()) {
            int f1 = -1, f2 = -1;
            if (!edgeFaces(a, b, f1, f2)) continue;
            const int c = third(f1, a, b), d = third(f2, a, b);
            const int va = valence(a), vb = valence(b), vc = valence(c), vd = valence(d);
            if (deviation(va - 1) + deviation(vb - 1) + deviation(vc + 1) + deviation(vd + 1) >=
                deviation(va) + deviation(vb) + deviation(vc) + deviation(vd))
                continue;
            if (canFlip(a, b, c, d, f1, f2, 0.5)) flip(a, b, c, d, f1, f2);
        }
    }

    // Each vertex to the middle of its neighbours, along the surface only. A neighbour counts less the
    // longer the edge to it should be, so that edges settle at their lengths where these change.
    void relax(double scale) {
        const std::vector<Eigen::Vector3d> normals = vertexNormals();
        std::vector<Eigen::Vector3d> moved = m_V;
        for (std::size_t v = 0; v < m_V.size(); ++v) {
            if (!m_VertexAlive[v] || m_VF[v].empty()) continue;
            neighbours(static_cast<int>(v), m_RingA);
            Eigen::Vector3d middle = Eigen::Vector3d::Zero();
            double total = 0.0;
            for (const int w : m_RingA) {
                const double weight = 1.0 / target(static_cast<int>(v), w, scale);
                middle += weight * m_V[w];
                total += weight;
            }
            middle /= total;
            moved[v] = middle + normals[v] * normals[v].dot(m_V[v] - middle);
        }
        m_V = std::move(moved);
    }

    void project(SurfaceProjector& surface) {
        const std::vector<Eigen::Vector3d> normals = vertexNormals();
        for (std::size_t v = 0; v < m_V.size(); ++v)
            if (m_VertexAlive[v] && !m_VF[v].empty()) m_V[v] = surface.project(m_V[v], normals[v], m_Length[v]);
    }

    std::vector<Eigen::Vector3d> m_V;
    std::vector<double> m_Length;  // the relative edge length at each vertex
    std::vector<std::array<int, 3>> m_F;
    std::vector<char> m_VertexAlive, m_FaceAlive;
    std::vector<std::vector<int>> m_VF;  // the triangles around each vertex
    std::vector<int> m_RingA, m_RingB;   // scratch
};

bool remesh(Mesh& mesh, int vertices, std::string& error) {
    const Topology before = measure(mesh);
    if (!before.closedManifold() || before.flippedEdges > 0) {
        error = "only a closed surface whose triangles are all wound the same way can be remeshed";
        return false;
    }
    Mesh clean;  // without triangles that repeat a corner
    std::vector<Eigen::Index> keep;
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f)
        if (!isDegenerate(mesh, f)) keep.push_back(f);
    Eigen::MatrixXi faces(static_cast<Eigen::Index>(keep.size()), 3);
    for (std::size_t k = 0; k < keep.size(); ++k) faces.row(static_cast<Eigen::Index>(k)) = mesh.F.row(keep[k]);
    Eigen::VectorXi oldToNew, newToOld;
    igl::remove_unreferenced(mesh.V, faces, clean.V, clean.F, oldToNew, newToOld);

    // A closed mesh of equilateral triangles with edge L has about 2 area / (sqrt(3) L^2) vertices.
    std::vector<double> areas(static_cast<std::size_t>(clean.F.rows()));
    for (Eigen::Index f = 0; f < clean.F.rows(); ++f) {
        const Eigen::Vector3d a = clean.V.row(clean.F(f, 0)), b = clean.V.row(clean.F(f, 1)), c = clean.V.row(clean.F(f, 2));
        areas[f] = 0.5 * (b - a).cross(c - a).norm();
    }
    const double area = std::accumulate(areas.begin(), areas.end(), 0.0);
    const double even = std::sqrt(2.0 * area / (std::sqrt(3.0) * vertices));  // the edge length if all were alike
    const std::vector<double> lengths = relativeEdgeLengths(clean, even);
    double count = 0.0;  // the vertices for scale 1
    for (Eigen::Index f = 0; f < clean.F.rows(); ++f) {
        const double l = (lengths[clean.F(f, 0)] + lengths[clean.F(f, 1)] + lengths[clean.F(f, 2)]) / 3.0;
        count += 2.0 * areas[f] / (std::sqrt(3.0) * l * l);
    }
    double scale = std::sqrt(count / vertices);
    SurfaceProjector surface(clean, lengths, even);
    Remesher remesher(clean, lengths);
    constexpr int kIterations = 16;
    for (int i = 0; i < kIterations; ++i) {
        if (i == kIterations / 2) scale *= std::sqrt(remesher.vertexCount() / static_cast<double>(vertices));  // aim at the count
        remesher.iterate(scale, surface);
    }
    remesher.flipToDelaunay();
    Mesh result = remesher.result();
    const Topology after = measure(result);
    if (!after.closedManifold() || after.flippedEdges > 0 || after.pieces != before.pieces || after.euler != before.euler) {
        error = "the result is not a closed surface of the same shape (" + std::to_string(after.boundaryEdges) + " open edges, " +
                std::to_string(after.nonManifoldEdges) + " shared by more than two triangles)";
        return false;
    }
    const auto [shortest, longest] = std::minmax_element(lengths.begin(), lengths.end());
    std::printf("Remeshed from %d to %d vertices with even triangles (edges %.4f to %.4f long, shorter where it bends)\n",
                before.vertices, after.vertices, scale * *shortest, scale * *longest);
    mesh = std::move(result);
    return true;
}

// Drops triangles with a repeated corner and vertices without a triangle, and numbers the vertices in
// the order the triangles first use them. The app reads a mesh file corner by corner and numbers the
// solver vertices by first appearance, so in the saved file vertex k is solver vertex k.
void toSolverOrder(Mesh& mesh) {
    std::vector<int> newId(static_cast<std::size_t>(mesh.V.rows()), -1);
    std::vector<int> order;
    std::vector<Eigen::Index> keep;
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
        if (isDegenerate(mesh, f)) continue;
        keep.push_back(f);
        for (int k = 0; k < 3; ++k) {
            const int v = mesh.F(f, k);
            if (newId[v] < 0) {
                newId[v] = static_cast<int>(order.size());
                order.push_back(v);
            }
        }
    }
    Mesh ordered;
    ordered.V.resize(static_cast<Eigen::Index>(order.size()), 3);
    for (std::size_t k = 0; k < order.size(); ++k) ordered.V.row(static_cast<Eigen::Index>(k)) = mesh.V.row(order[k]);
    ordered.F.resize(static_cast<Eigen::Index>(keep.size()), 3);
    for (std::size_t k = 0; k < keep.size(); ++k)
        for (int c = 0; c < 3; ++c) ordered.F(static_cast<Eigen::Index>(k), c) = newId[mesh.F(keep[k], c)];
    // the file holds 6 decimals: keep exactly what will be read back
    ordered.V = (ordered.V * 1e6).array().round().matrix() / 1e6;
    mesh = std::move(ordered);
}

// Normals for drawing: smooth, but not across an edge where the surface bends by more than 60 degrees. All
// triangles around a vertex that are joined by smoother edges share one normal. corner(f, k) is the number
// of the normal at corner k of triangle f. Without normals in the file, the app would draw flat triangles.
void smoothNormals(const Mesh& mesh, std::vector<Eigen::Vector3d>& normals, Eigen::MatrixXi& corner) {
    const double kSmooth = std::cos(60.0 * 3.14159265358979 / 180.0);
    const Eigen::Index faces = mesh.F.rows();
    std::vector<Eigen::Vector3d> areaNormal(static_cast<std::size_t>(faces));  // twice the area long
    std::vector<std::vector<int>> facesAt(static_cast<std::size_t>(mesh.V.rows()));
    for (Eigen::Index f = 0; f < faces; ++f) {
        const Eigen::Vector3d a = mesh.V.row(mesh.F(f, 0)), b = mesh.V.row(mesh.F(f, 1)), c = mesh.V.row(mesh.F(f, 2));
        areaNormal[static_cast<std::size_t>(f)] = (b - a).cross(c - a);
        for (int k = 0; k < 3; ++k) facesAt[static_cast<std::size_t>(mesh.F(f, k))].push_back(static_cast<int>(f));
    }
    auto cornerOf = [&](int f, int v) { return mesh.F(f, 0) == v ? 0 : mesh.F(f, 1) == v ? 1 : 2; };
    corner.resize(faces, 3);
    normals.clear();
    for (int v = 0; v < static_cast<int>(facesAt.size()); ++v) {
        const std::vector<int>& around = facesAt[static_cast<std::size_t>(v)];
        auto smoothlyJoined = [&](int f, int g) {  // they share an edge at v that is not sharp
            bool share = false;
            for (int k = 0; k < 3; ++k)
                for (int l = 0; l < 3; ++l) share |= mesh.F(f, k) != v && mesh.F(f, k) == mesh.F(g, l);
            return share && areaNormal[f].normalized().dot(areaNormal[g].normalized()) >= kSmooth;
        };
        std::vector<bool> done(around.size(), false);
        for (std::size_t first = 0; first < around.size(); ++first) {
            if (done[first]) continue;
            std::vector<std::size_t> patch = { first };
            done[first] = true;
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            for (std::size_t p = 0; p < patch.size(); ++p) {
                sum += areaNormal[around[patch[p]]];
                for (std::size_t other = 0; other < around.size(); ++other) {
                    if (done[other] || !smoothlyJoined(around[patch[p]], around[other])) continue;
                    done[other] = true;
                    patch.push_back(other);
                }
            }
            for (std::size_t p : patch) corner(around[p], cornerOf(around[p], v)) = static_cast<int>(normals.size());
            normals.push_back(sum.norm() > 0.0 ? Eigen::Vector3d(sum.normalized()) : Eigen::Vector3d(Eigen::Vector3d::UnitY()));
        }
    }
}

bool writeObj(const std::string& path, const Mesh& mesh, const std::string& source) {
    std::ofstream out(utf8ToPath(path), std::ios::binary);
    if (!out) return false;
    out << "# Made by ARAP-Visualizer --mesh from " << source << ": " << mesh.V.rows() << " vertices, " << mesh.F.rows()
        << " triangles.\n# The vertices are in solver order: vertex k (counting from 0) is solver vertex k, the id binding "
           "files use.\n";
    char line[128];
    for (Eigen::Index i = 0; i < mesh.V.rows(); ++i) {
        std::snprintf(line, sizeof line, "v %.6f %.6f %.6f\n", mesh.V(i, 0), mesh.V(i, 1), mesh.V(i, 2));
        out << line;
    }
    std::vector<Eigen::Vector3d> normals;
    Eigen::MatrixXi corner;
    smoothNormals(mesh, normals, corner);
    for (const Eigen::Vector3d& n : normals) {
        std::snprintf(line, sizeof line, "vn %.4f %.4f %.4f\n", n.x(), n.y(), n.z());
        out << line;
    }
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f) {
        out << 'f';
        for (int k = 0; k < 3; ++k) out << ' ' << mesh.F(f, k) + 1 << "//" << corner(f, k) + 1;
        out << '\n';
    }
    return static_cast<bool>(out);
}

// Loads the saved file as the app does and checks that its solver vertices are the saved ones, in order.
bool checkSaved(const std::string& path, const Mesh& saved, std::string& error) {
    Mesh loaded;
    if (!loadSolverMesh(path, loaded, error)) return false;
    if (loaded.V.rows() != saved.V.rows() || loaded.F.rows() != saved.F.rows()) {
        error = "it loads with " + std::to_string(loaded.V.rows()) + " vertices and " + std::to_string(loaded.F.rows()) +
                " triangles instead of " + std::to_string(saved.V.rows()) + " and " + std::to_string(saved.F.rows()) +
                " (vertices closer than 0.000001 join)";
        return false;
    }
    const double tolerance = 1e-5 * std::max(1.0, (saved.V.colwise().maxCoeff() - saved.V.colwise().minCoeff()).norm());
    for (Eigen::Index i = 0; i < saved.V.rows(); ++i)
        if ((loaded.V.row(i) - saved.V.row(i)).norm() > tolerance) {
            error = "it loads in another vertex order (vertex " + std::to_string(i) + " differs)";
            return false;
        }
    if (loaded.F != saved.F) {
        error = "it loads with other triangles";
        return false;
    }
    return true;
}

bool endsWith(const std::string& text, const std::string& end) {
    if (text.size() < end.size()) return false;
    return std::equal(end.rbegin(), end.rend(), text.rbegin(),
                      [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b)); });
}

}  // namespace

int runMeshTool(const MeshToolOptions& options) {
    const std::string input = ResolveMeshPath(options.input);
    const std::string name = pathToUtf8(utf8ToPath(input).filename());
    Mesh mesh;
    std::string error;
    std::error_code ec;
    if (options.vertices > 0 && options.remesh > 0) {
        std::fprintf(stderr, "Use either --decimate or --remesh\n");
        return 1;
    }
    if (!std::filesystem::is_regular_file(utf8ToPath(input), ec)) {
        std::fprintf(stderr, "Cannot read %s: there is no such file\n", options.input.c_str());
        return 1;
    }
    if (endsWith(input, ".txt")) {
        Shape shape;
        if (!readShape(input, shape, error) || !meshShape(shape, mesh, error)) {
            std::fprintf(stderr, "Cannot make a mesh from %s: %s\n", input.c_str(), error.c_str());
            return 1;
        }
    } else if (!loadSolverMesh(input, mesh, error)) {
        std::fprintf(stderr, "Cannot read %s: %s\n", input.c_str(), error.c_str());
        return 1;
    }
    report(name, measure(mesh));

    const bool changed = options.vertices > 0 || options.remesh > 0 || options.turn != 0.0f || options.height > 0.0f;
    if (changed && options.output.empty()) std::printf("No --out file given: the changes are not saved.\n");
    if (options.turn != 0.0f) turnAboutUp(mesh, options.turn);
    if (options.vertices > 0 && !simplify(mesh, options.vertices, error)) {
        std::fprintf(stderr, "Cannot simplify %s: %s\n", name.c_str(), error.c_str());
        return 1;
    }
    if (options.remesh > 0 && !remesh(mesh, options.remesh, error)) {
        std::fprintf(stderr, "Cannot remesh %s: %s\n", name.c_str(), error.c_str());
        return 1;
    }
    if (options.height > 0.0f) fitHeight(mesh, options.height);
    if (options.output.empty()) return 0;

    toSolverOrder(mesh);
    if (changed || endsWith(input, ".txt")) report("Result", measure(mesh));
    if (!writeObj(options.output, mesh, name)) {
        std::fprintf(stderr, "Cannot write %s\n", options.output.c_str());
        return 1;
    }
    if (!checkSaved(options.output, mesh, error)) {
        std::fprintf(stderr, "The saved %s cannot be used: %s\n", options.output.c_str(), error.c_str());
        return 1;
    }
    std::printf("Saved %s: vertex k of the file is solver vertex k.\n", options.output.c_str());
    return 0;
}
