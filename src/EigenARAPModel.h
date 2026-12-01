#pragma once

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <vector>

#include "DeformableModel.h"

// Our ARAP implementation (Sorkine & Alexa 2007): per-vertex rotations, cotangent weights,
// alternating local (rotation fitting) and global (sparse linear solve) steps.
class EigenARAPModel : public DeformableModel {
public:
    EigenARAPModel(const char* ModelFile, bool FitSize, Vector initScale);

    void setMaxIterations(int iterations) { setIterations(iterations); }
    int getMaxIterations() const { return iterations(); }

protected:
    // For variants that add their own weights: loads the mesh but leaves the weights to the caller,
    // which must call initializeWeights() (e.g. with computeARAPWeights() plus extra entries).
    struct DeferWeights {};
    EigenARAPModel(const char* ModelFile, bool FitSize, Vector initScale, DeferWeights);
    void initializeWeights(const std::vector<Eigen::Triplet<float>>& triplets);
    // Cotangent Laplacian entries of the merged mesh (off-diagonal -w_ij, diagonal sum of w_ij).
    std::vector<Eigen::Triplet<float>> computeARAPWeights() const;
    int weightNonZeros() const { return static_cast<int>(weights_Full.nonZeros()); }

    void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) override;
    void onResetPositions() override;

private:
    float computeCotan(const Vector& u, const Vector& v) const;
    void updateGlobalMatrix(const std::vector<uint8_t>& isConstrained);
    void computeLocalStep();
    void computeGlobalStep();
    void buildEdgeData();

    std::vector<Eigen::Matrix3f> m_CellRotations;

    // Off-diagonal entries of weights_Full in row order (row i, column j != i), precomputed once.
    std::vector<int> m_RowStart;                // first entry of row i, size n + 1
    std::vector<int> m_EdgeTo;                  // j
    std::vector<float> m_EdgeWeight;            // w_ij = -L_ij
    std::vector<Eigen::Vector3f> m_EdgeRest;    // rest_i - rest_j
    std::vector<Eigen::Vector3f> m_EdgeWRest;   // w_ij * (rest_i - rest_j)
    Eigen::MatrixX3f m_Rhs;                     // right-hand side of the reduced system (x, y, z)

    Eigen::SparseMatrix<float, Eigen::RowMajor> weights_Full;
    Eigen::SparseMatrix<float, Eigen::RowMajor> L;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float>> solver;
    bool m_FactorizationOk = false;
    std::vector<int> m_FactorizedConstraints;  // constrained set of the current factorization

    std::vector<int> globalToReduced;
    std::vector<int> reducedToGlobal;
};
