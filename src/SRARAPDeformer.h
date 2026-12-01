#ifndef SRARAPDEFORMER_H
#define SRARAPDEFORMER_H

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <array>
#include <vector>

#include "DeformableModel.h"

// Smooth-rotation ARAP: per-triangle rotations with a bending term that pulls each rotation
// towards its neighbours' (alpha weights the bending term).
class SRARAPDeformer : public DeformableModel {
public:
    SRARAPDeformer(const char* path, bool FitSize = false, Vector initScale = Vector(1, 1, 1));

    void setAlpha(float alpha) { m_Alpha = alpha; }
    void setMaxIterations(int iterations) { setIterations(iterations); }
    void setLocalRelaxations(int relaxations) { m_LocalRelaxations = relaxations; }

protected:
    void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) override;
    void onResetPositions() override;

private:
    struct TriangleData {
        std::array<int, 3> vertexIndices;
        std::array<float, 3> cotanWeights;
        Eigen::Vector3f p01, p12, p20;  // rest-pose edge vectors
        std::vector<int> neighborTriangles;
        float area;
    };

    void buildTriangleData();
    void buildTriangleAdjacency();
    void buildVertexLaplacian();

    void updateGlobalMatrix(const std::vector<uint8_t>& isConstrained);
    void computeLocalStep();
    void computeGlobalStep();

    float computeCotan(const Vector& u, const Vector& v) const;

    std::vector<TriangleData> m_Triangles;
    std::vector<Eigen::Matrix3f> m_TriangleRotations;
    std::vector<Eigen::Matrix3f> m_NewRotations;  // scratch buffer of the local step

    float m_Alpha;
    int m_LocalRelaxations;
    float m_TotalArea;

    Eigen::SparseMatrix<float, Eigen::RowMajor> m_WeightMatrix;
    Eigen::SparseMatrix<float, Eigen::RowMajor> m_ReducedMatrix;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<float>> m_Solver;
    bool m_FactorizationOk = false;
    std::vector<int> m_FactorizedConstraints;  // constrained set of the current factorization

    std::vector<int> m_GlobalToReduced;
    std::vector<int> m_ReducedToGlobal;
};

#endif
