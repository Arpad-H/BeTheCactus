#include "AEARAPModel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <unordered_map>

AEARAPModel::AEARAPModel(const char* ModelFile, bool FitSize, Vector initScale)
    : EigenARAPModel(ModelFile, FitSize, initScale, DeferWeights{})
{
    if (m_Rest.empty()) return;

    std::vector<Eigen::Triplet<float>> coefficients = computeARAPWeights();  // cotangent edges
    const std::size_t extraPairs = appendNeighborEdges(coefficients);
    initializeWeights(coefficients);

    std::cout << "AEARAPModel: " << m_Rest.size() << " solver vertices (" << getVertexCount()
              << " render vertices), " << extraPairs << " extra edges within radius " << normalRadius
              << ", weights nnz=" << weightNonZeros() << std::endl;
    if (extraPairs == 0)
        std::cout << "AEARAPModel: no extra edges were added; this mesh behaves like plain ARAP "
                     "(normalRadius is in model units)." << std::endl;
}

namespace {
struct CellHash {
    std::size_t operator()(const std::array<int, 3>& c) const noexcept {
        std::size_t h = static_cast<std::size_t>(static_cast<unsigned int>(c[0]));
        h = h * 0x9E3779B97F4A7C15ull ^ static_cast<unsigned int>(c[1]);
        h = h * 0x9E3779B97F4A7C15ull ^ static_cast<unsigned int>(c[2]);
        return h;
    }
};
}  // namespace

// Connects every ordered pair (i, j), i != j, closer than normalRadius. A uniform grid replaces the
// former all-pairs loop; the pairs are emitted in the same (i, then ascending j) order with the same
// distance test, so the summed weight matrix is bit-identical to the all-pairs version.
std::size_t AEARAPModel::appendNeighborEdges(std::vector<Eigen::Triplet<float>>& coefficients) const
{
    const auto& vertices = m_Rest;
    const int numVerts = static_cast<int>(vertices.size());

    // Cells slightly larger than the radius: any vertex within normalRadius of vertex i lies in the
    // 3x3x3 block of cells around i's cell, even with rounding in the cell computation.
    const float cellSize = normalRadius * 1.001f;
    auto cellOf = [cellSize](const Vector& p) {
        return std::array<int, 3>{ static_cast<int>(std::floor(p.X / cellSize)),
                                   static_cast<int>(std::floor(p.Y / cellSize)),
                                   static_cast<int>(std::floor(p.Z / cellSize)) };
    };
    std::unordered_map<std::array<int, 3>, std::vector<int>, CellHash> grid;
    for (int i = 0; i < numVerts; ++i) grid[cellOf(vertices[i])].push_back(i);

    std::size_t normalEdgeCount = 0;
    std::vector<int> neighbors;
    for (int i = 0; i < numVerts; ++i)
    {
        const Eigen::Vector3f pi = vertices[i].toEigenVector();
        const std::array<int, 3> c = cellOf(vertices[i]);
        neighbors.clear();
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dz = -1; dz <= 1; ++dz)
                {
                    auto it = grid.find({ c[0] + dx, c[1] + dy, c[2] + dz });
                    if (it == grid.end()) continue;
                    for (int j : it->second)
                    {
                        if (i == j) continue;
                        Eigen::Vector3f pj = vertices[j].toEigenVector();
                        Eigen::Vector3f d = pj - pi;
                        float dist = d.norm();
                        if (dist > normalRadius || dist < 1e-6f) continue;
                        neighbors.push_back(j);
                    }
                }
        std::sort(neighbors.begin(), neighbors.end());

        for (int j : neighbors)
        {
            // add all neighbours in the radius (the vertex normals are not used)
            coefficients.emplace_back(i, j, -normalEdgeWeight);
            coefficients.emplace_back(j, i, -normalEdgeWeight);
            coefficients.emplace_back(i, i, normalEdgeWeight);
            coefficients.emplace_back(j, j, normalEdgeWeight);
            normalEdgeCount++;
        }
    }
    return normalEdgeCount;
}
