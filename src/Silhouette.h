#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Vector.h"

class DeformableModel;

// The wall game's geometry: the character's silhouette and the holes in the walls. The walls move along
// the z axis, so what has to pass through a hole is the mesh projected onto the x-y plane.

// Sample points in the walls' plane: point (i, j) lies at (x(i), y(j)). Row 0 is the lowest.
struct SilhouetteGrid {
    float x0 = 0.0f, y0 = 0.0f;  // the lower left point
    float cell = 1.0f;           // distance between neighbouring points
    int width = 0, height = 0;   // points per row, rows

    std::size_t size() const { return static_cast<std::size_t>(width) * static_cast<std::size_t>(height); }
    float x(int i) const { return x0 + cell * static_cast<float>(i); }
    float y(int j) const { return y0 + cell * static_cast<float>(j); }
};

// Finds the sample points that a part of the projected mesh covers.
class Silhouette {
public:
    // 'triangles' are the part's triangles, 'positions' solver vertices, like DeformableModel::currentPositions().
    // Each point covered is listed once, as its number j * width + i. What lies outside the grid is left out.
    void cover(const DeformableModel& model, const std::vector<Vector>& positions, const std::vector<int>& triangles,
               const SilhouetteGrid& grid, std::vector<int>& points);

private:
    std::vector<uint8_t> m_Listed;  // per sample point: already in the list; all 0 between calls
};

// Every triangle of the mesh.
std::vector<int> allTriangles(const DeformableModel& model);

// A hole in a wall: a silhouette widened by a margin.
struct Hole {
    SilhouetteGrid grid;
    float margin = 0.0f;
    // At each sample point the margin minus the distance to the silhouette: positive in the hole, 0 at its
    // edge, negative in the wall. Exact from the silhouette to two margins away from it, -margin beyond.
    std::vector<float> depth;
};
Hole makeHole(const DeformableModel& model, const std::vector<Vector>& positions, const SilhouetteGrid& grid, float margin);

// The share of the points that lie in the hole: 1 if they all fit through it. No points fit, too.
float shareInside(const std::vector<int>& points, const Hole& hole);

// The hole's edge (depth 0) as line segments, two points each, with the hole on their left. For drawing.
struct HoleEdgePoint {
    float x, y;
    float nx, ny;  // unit normal, pointing into the hole
};
std::vector<HoleEdgePoint> holeEdge(const Hole& hole);
