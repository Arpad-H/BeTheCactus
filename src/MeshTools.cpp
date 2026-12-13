#include "MeshTools.h"

#include <algorithm>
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
    Eigen::RowVector3d lo = Eigen::RowVector3d::Zero(), hi = Eigen::RowVector3d::Zero();

    bool closedManifold() const { return boundaryEdges == 0 && nonManifoldEdges == 0; }
};

bool isDegenerate(const Mesh& mesh, Eigen::Index f) {
    return mesh.F(f, 0) == mesh.F(f, 1) || mesh.F(f, 1) == mesh.F(f, 2) || mesh.F(f, 0) == mesh.F(f, 2);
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
    if (t.vertices > kVertexBudget)
        std::printf("  Warning: more than %d vertices: too slow to drive in real time. --decimate %d simplifies it.\n",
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
    for (Eigen::Index f = 0; f < mesh.F.rows(); ++f)
        out << "f " << mesh.F(f, 0) + 1 << ' ' << mesh.F(f, 1) + 1 << ' ' << mesh.F(f, 2) + 1 << '\n';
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

    const bool changed = options.vertices > 0 || options.turn != 0.0f || options.height > 0.0f;
    if (changed && options.output.empty()) std::printf("No --out file given: the changes are not saved.\n");
    if (options.turn != 0.0f) turnAboutUp(mesh, options.turn);
    if (options.vertices > 0 && !simplify(mesh, options.vertices, error)) {
        std::fprintf(stderr, "Cannot simplify %s: %s\n", name.c_str(), error.c_str());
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
