#include "Silhouette.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <utility>

#include "DeformableModel.h"

namespace {

struct Point {
    float u, v;  // grid coordinates: sample point (i, j) is at (i, j)
};

// Rounds to a whole number from 'lo' to 'hi'.
int ceilWithin(float v, int lo, int hi) {
    return static_cast<int>(std::ceil(std::clamp(v, static_cast<float>(lo), static_cast<float>(hi))));
}
int floorWithin(float v, int lo, int hi) {
    return static_cast<int>(std::floor(std::clamp(v, static_cast<float>(lo), static_cast<float>(hi))));
}

Point project(const Vector& p, const SilhouetteGrid& grid) {
    return { (p.X - grid.x0) / grid.cell, (p.Y - grid.y0) / grid.cell };
}

// The mesh edges that can lie on the outline of the projected mesh: those between a triangle facing the
// viewer and one facing away, and the edges of holes in the mesh.
std::vector<std::pair<int, int>> outlineEdges(const DeformableModel& model, const std::vector<Point>& points) {
    struct Side {
        int a, b;    // a < b
        int facing;  // 1 or -1; 0 for a triangle seen edge-on
    };
    std::vector<Side> sides;
    sides.reserve(static_cast<std::size_t>(model.getTriangleCount()) * 3);
    for (int t = 0; t < model.getTriangleCount(); ++t) {
        const DeformableModel::Triangle tri = model.getTriangle(t);
        const Point &a = points[tri.x], &b = points[tri.y], &c = points[tri.z];
        const float area = (b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u);
        const int facing = area > 0.0f ? 1 : (area < 0.0f ? -1 : 0);
        for (const auto& [p, q] : { std::pair(tri.x, tri.y), std::pair(tri.y, tri.z), std::pair(tri.z, tri.x) })
            if (p != q) sides.push_back({ std::min(p, q), std::max(p, q), facing });
    }
    std::sort(sides.begin(), sides.end(), [](const Side& s, const Side& t) { return s.a != t.a ? s.a < t.a : s.b < t.b; });

    std::vector<std::pair<int, int>> edges;
    for (std::size_t first = 0; first < sides.size();) {
        std::size_t last = first;
        bool front = false, back = false, edgeOn = false;
        for (; last < sides.size() && sides[last].a == sides[first].a && sides[last].b == sides[first].b; ++last) {
            front |= sides[last].facing > 0;
            back |= sides[last].facing < 0;
            edgeOn |= sides[last].facing == 0;
        }
        if (last - first == 1 || (front && back) || edgeOn) edges.emplace_back(sides[first].a, sides[first].b);
        first = last;
    }
    return edges;
}

}  // namespace

void Silhouette::cover(const DeformableModel& model, const std::vector<Vector>& positions, const std::vector<int>& triangles,
                       const SilhouetteGrid& grid, std::vector<int>& points) {
    points.clear();
    m_Listed.resize(grid.size(), 0);
    for (int t : triangles) {
        const DeformableModel::Triangle tri = model.getTriangle(t);
        const Point corners[3] = { project(positions[tri.x], grid), project(positions[tri.y], grid), project(positions[tri.z], grid) };
        const auto [low, high] = std::minmax({ corners[0].v, corners[1].v, corners[2].v });
        if (!std::isfinite(low) || !std::isfinite(high)) continue;
        const int firstRow = ceilWithin(low, 0, grid.height);
        const int lastRow = floorWithin(high, -1, grid.height - 1);
        for (int j = firstRow; j <= lastRow; ++j) {
            // the part of row j inside the triangle: between its crossings with the triangle's edges
            const float v = static_cast<float>(j);
            float left = 1e30f, right = -1e30f;
            for (int k = 0; k < 3; ++k) {
                const Point &p = corners[k], &q = corners[(k + 1) % 3];
                if (p.v == q.v || v < std::min(p.v, q.v) || v > std::max(p.v, q.v)) continue;
                const float u = p.u + (v - p.v) / (q.v - p.v) * (q.u - p.u);
                left = std::min(left, u);
                right = std::max(right, u);
            }
            if (!(left <= right)) continue;
            const int first = ceilWithin(left, 0, grid.width);
            const int last = floorWithin(right, -1, grid.width - 1);
            for (int k = j * grid.width + first; k <= j * grid.width + last; ++k) {
                if (m_Listed[static_cast<std::size_t>(k)]) continue;
                m_Listed[static_cast<std::size_t>(k)] = 1;
                points.push_back(k);
            }
        }
    }
    for (int k : points) m_Listed[static_cast<std::size_t>(k)] = 0;
}

std::vector<int> allTriangles(const DeformableModel& model) {
    std::vector<int> triangles(static_cast<std::size_t>(model.getTriangleCount()));
    std::iota(triangles.begin(), triangles.end(), 0);
    return triangles;
}

Hole makeHole(const DeformableModel& model, const std::vector<Vector>& positions, const SilhouetteGrid& grid, float margin) {
    Hole hole;
    hole.grid = grid;
    hole.margin = margin;

    // the squared distance from each sample point to the silhouette, in cells, up to 'reach'
    const float reach = 2.0f * margin / grid.cell;
    std::vector<float> distance2(grid.size(), reach * reach);

    std::vector<Point> points;
    points.reserve(positions.size());
    for (const Vector& p : positions) points.push_back(project(p, grid));
    for (const auto& [a, b] : outlineEdges(model, points)) {
        const Point &p = points[a], &q = points[b];
        const float du = q.u - p.u, dv = q.v - p.v;
        const float length2 = du * du + dv * dv;
        if (!std::isfinite(length2)) continue;
        const int firstColumn = ceilWithin(std::min(p.u, q.u) - reach, 0, grid.width);
        const int lastColumn = floorWithin(std::max(p.u, q.u) + reach, -1, grid.width - 1);
        const int firstRow = ceilWithin(std::min(p.v, q.v) - reach, 0, grid.height);
        const int lastRow = floorWithin(std::max(p.v, q.v) + reach, -1, grid.height - 1);
        for (int j = firstRow; j <= lastRow; ++j) {
            float* row = &distance2[static_cast<std::size_t>(j) * grid.width];
            const float v = static_cast<float>(j) - p.v;
            for (int i = firstColumn; i <= lastColumn; ++i) {
                const float u = static_cast<float>(i) - p.u;
                const float s = length2 > 0.0f ? std::clamp((u * du + v * dv) / length2, 0.0f, 1.0f) : 0.0f;
                const float x = u - s * du, y = v - s * dv;
                row[i] = std::min(row[i], x * x + y * y);
            }
        }
    }

    hole.depth.resize(grid.size());
    for (std::size_t k = 0; k < hole.depth.size(); ++k) hole.depth[k] = margin - grid.cell * std::sqrt(distance2[k]);
    std::vector<int> covered;
    Silhouette().cover(model, positions, allTriangles(model), grid, covered);
    for (int k : covered) hole.depth[static_cast<std::size_t>(k)] = margin;
    return hole;
}

float shareInside(const std::vector<int>& points, const Hole& hole) {
    if (points.empty()) return 1.0f;
    const auto inside = std::count_if(points.begin(), points.end(), [&](int k) { return hole.depth[static_cast<std::size_t>(k)] >= 0.0f; });
    return static_cast<float>(static_cast<double>(inside) / static_cast<double>(points.size()));
}

std::vector<HoleEdgePoint> holeEdge(const Hole& hole) {
    const SilhouetteGrid& grid = hole.grid;
    auto depth = [&](int i, int j) {
        i = std::clamp(i, 0, grid.width - 1);
        j = std::clamp(j, 0, grid.height - 1);
        return hole.depth[static_cast<std::size_t>(j) * grid.width + i];
    };
    auto edgePoint = [&](int i, int j, int i2, int j2, float d, float d2) {  // between two neighbouring sample points
        const float s = d / (d - d2);
        const float u = i + s * (i2 - i), v = j + s * (j2 - j);
        // the depth grows toward the hole: its gradient at the nearer sample point is the normal
        const int ni = s < 0.5f ? i : i2, nj = s < 0.5f ? j : j2;
        float nx = depth(ni + 1, nj) - depth(ni - 1, nj), ny = depth(ni, nj + 1) - depth(ni, nj - 1);
        const float length = std::sqrt(nx * nx + ny * ny);
        if (length > 0.0f) {
            nx /= length;
            ny /= length;
        }
        return HoleEdgePoint{ grid.x0 + grid.cell * u, grid.y0 + grid.cell * v, nx, ny };
    };

    std::vector<HoleEdgePoint> points;
    static const int corner[4][2] = { {0, 0}, {1, 0}, {1, 1}, {0, 1} };  // counter-clockwise
    for (int j = 0; j + 1 < grid.height; ++j) {
        for (int i = 0; i + 1 < grid.width; ++i) {
            float d[4];
            int inside = 0;
            for (int k = 0; k < 4; ++k) {
                d[k] = depth(i + corner[k][0], j + corner[k][1]);
                inside += d[k] >= 0.0f ? 1 : 0;
            }
            if (inside == 0 || inside == 4) continue;
            auto crossing = [&](int k) {  // on the cell's side from corner k to the next
                const int l = (k + 1) % 4;
                return edgePoint(i + corner[k][0], j + corner[k][1], i + corner[l][0], j + corner[l][1], d[k], d[l]);
            };
            // Going round the cell, a segment leads from a side where the hole ends to one where it begins.
            // With two of each (a saddle), the cell's middle decides which belong together.
            const bool middleInside = d[0] + d[1] + d[2] + d[3] >= 0.0f;
            for (int k = 0; k < 4; ++k) {
                if (!(d[k] >= 0.0f && d[(k + 1) % 4] < 0.0f)) continue;  // the hole ends on side k
                const bool forward = inside != 2 || middleInside;
                for (int step = 1; step < 4; ++step) {
                    const int l = (forward ? k + step : k + 4 - step) % 4;
                    if (!(d[l] < 0.0f && d[(l + 1) % 4] >= 0.0f)) continue;  // it begins on side l
                    points.push_back(crossing(k));
                    points.push_back(crossing(l));
                    break;
                }
            }
        }
    }
    return points;
}
