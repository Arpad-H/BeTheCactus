#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <vector>

#include "DeformableModel.h"

// ARAP with additional edges: besides the cotangent mesh edges, every pair of vertices closer than
// normalRadius is connected with a small extra weight ("shell stiffening").
class AEARAPModel : public DeformableModel {
public:
    AEARAPModel(const char* ModelFile, bool FitSize, Vector initScale);

    void setMaxIterations(int iterations) { setIterations(iterations); }
    int getMaxIterations() const { return iterations(); }

protected:
    void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) override;
    void onResetPositions() override;

private:
    std::vector<Eigen::Triplet<float>> computeARAPWeights() const;
    float computeCotan(const Vector& u, const Vector& v) const;
    void updateGlobalMatrix(const std::vector<uint8_t>& isConstrained);
    void computeLocalStep();
    void computeGlobalStep();

    std::vector<Eigen::Matrix3f> m_CellRotations;

    Eigen::SparseMatrix<float, Eigen::RowMajor> weights_Full;
    Eigen::SparseMatrix<float, Eigen::RowMajor> L;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float>> solver;
    bool m_FactorizationOk = false;
    std::vector<int> m_FactorizedConstraints;  // constrained set of the current factorization

    std::vector<int> globalToReduced;
    std::vector<int> reducedToGlobal;

    const float normalRadius = 0.5f;
    const float normalEdgeWeight = 0.1f;
};
