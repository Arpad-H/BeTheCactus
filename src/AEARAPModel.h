#pragma once

#include <Eigen/Sparse>
#include <cstddef>
#include <vector>

#include "EigenARAPModel.h"

// ARAP with additional edges: besides the cotangent mesh edges, every pair of vertices closer than
// normalRadius (in model units) is connected with a small extra weight ("shell stiffening").
// Everything else (local/global steps, caching, constraints) is EigenARAPModel's solver.
class AEARAPModel : public EigenARAPModel {
public:
    AEARAPModel(const char* ModelFile, bool FitSize, Vector initScale);

private:
    // Appends the extra-edge entries to 'coefficients' and returns the number of vertex pairs.
    std::size_t appendNeighborEdges(std::vector<Eigen::Triplet<float>>& coefficients) const;

    const float normalRadius = 0.5f;
    const float normalEdgeWeight = 0.1f;
};
