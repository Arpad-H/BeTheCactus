#include "EigenARAPModel.h"

#include <Eigen/SVD>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>

EigenARAPModel::EigenARAPModel(const char *ModelFile, bool FitSize, Vector initScale)
    : DeformableModel(ModelFile, FitSize, initScale)
{
    setIterations(1);
    if (m_Rest.empty()) return;

    initializeWeights(computeARAPWeights());

    std::cout << "EigenARAPModel: " << m_Rest.size() << " solver vertices (" << getVertexCount()
              << " render vertices), weights nnz=" << weights_Full.nonZeros() << std::endl;
}

EigenARAPModel::EigenARAPModel(const char *ModelFile, bool FitSize, Vector initScale, DeferWeights)
    : DeformableModel(ModelFile, FitSize, initScale)
{
    setIterations(1);
}

void EigenARAPModel::initializeWeights(const std::vector<Eigen::Triplet<float>>& triplets) {
    m_CellRotations.assign(m_Rest.size(), Eigen::Matrix3f::Identity());

    // Duplicate (i, j) entries are summed in the order the triplets are given.
    weights_Full.resize(m_Rest.size(), m_Rest.size());
    weights_Full.setFromTriplets(triplets.begin(), triplets.end());
    weights_Full.makeCompressed();
    buildEdgeData();
}

// Off-diagonal weights and rest-pose edge vectors never change: store them once, in the order the
// sparse rows were iterated before, so the local and global steps do the same arithmetic as before.
void EigenARAPModel::buildEdgeData() {
    const int n = mergedVertexCount();
    m_RowStart.assign(n + 1, 0);
    m_EdgeTo.clear();
    m_EdgeWeight.clear();
    m_EdgeRest.clear();
    m_EdgeWRest.clear();
    for (int i = 0; i < n; ++i) {
        m_RowStart[i] = static_cast<int>(m_EdgeTo.size());
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it) {
            const int j = static_cast<int>(it.col());
            if (j == i) continue;
            const float weight = -it.value(); // Off-diagonal weights are negative
            const Eigen::Vector3f e_i_j = (m_Rest[i] - m_Rest[j]).toEigenVector();
            m_EdgeTo.push_back(j);
            m_EdgeWeight.push_back(weight);
            m_EdgeRest.push_back(e_i_j);
            m_EdgeWRest.push_back(weight * e_i_j);
        }
    }
    m_RowStart[n] = static_cast<int>(m_EdgeTo.size());
}

void EigenARAPModel::onResetPositions() {
    std::fill(m_CellRotations.begin(), m_CellRotations.end(), Eigen::Matrix3f::Identity());
}

void EigenARAPModel::solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) {
    using Clock = std::chrono::steady_clock;
    auto t0 = Clock::now();
    // The reduced system only depends on which vertices are constrained; while dragging only
    // their target positions change (right-hand side), so the factorization is reused.
    const bool refactor = !m_FactorizationOk || constrained != m_FactorizedConstraints;
    if (refactor) {
        updateGlobalMatrix(isConstrained);
        m_FactorizedConstraints = constrained;
    }
    auto t1 = Clock::now();
    for (int i = 0; i < m_Iterations; i++) {
        computeLocalStep();
        computeGlobalStep();
    }
    auto t2 = Clock::now();
    m_Stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    m_Stats.iterateMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    m_Stats.refactored = refactor;
}

void EigenARAPModel::updateGlobalMatrix(const std::vector<uint8_t>& isConstrained) {
    globalToReduced.clear();
    reducedToGlobal.clear();
    globalToReduced.resize(m_Rest.size());

    int numFreeVerts = 0;
    for (size_t i = 0; i < m_Rest.size(); ++i) {
        if (isConstrained[i]) {
            globalToReduced[i] = -1;
        } else {
            globalToReduced[i] = numFreeVerts++;
            reducedToGlobal.push_back(static_cast<int>(i));
        }
    }

    std::vector<Eigen::Triplet<float> > reducedTriplets;
    for (size_t i = 0; i < m_Rest.size(); ++i) {
        if (globalToReduced[i] == -1) continue;

        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it) {
            size_t j = it.col();
            assert(it.row() == static_cast<int>(i));
            assert(!std::isnan(it.value()) && !std::isinf(it.value()));

            if (globalToReduced[j] != -1) {
                reducedTriplets.emplace_back(globalToReduced[i], globalToReduced[j], it.value());
            }
        }
    }
    L.resize(numFreeVerts, numFreeVerts);
    L.setFromTriplets(reducedTriplets.begin(), reducedTriplets.end());
    L.makeCompressed();

    solver.compute(L);
    m_FactorizationOk = (solver.info() == Eigen::Success);
    if (!m_FactorizationOk)
        std::cerr << "EigenARAPModel: factorization failed (is every connected part of the mesh constrained?)" << std::endl;
}

void EigenARAPModel::computeLocalStep() {
    // Each vertex writes only its own rotation, so the loop parallelizes without changing results.
    // (MSVC's OpenMP 2.0 requires a signed loop index.)
    const int numVertices = static_cast<int>(m_Rest.size());
#pragma omp parallel for
    for (int i = 0; i < numVertices; ++i) {
        Eigen::Matrix3f covarianceMatrix = Eigen::Matrix3f::Zero();

        for (int k = m_RowStart[i]; k < m_RowStart[i + 1]; ++k) {
            const auto e_i_j_prime = (m_Cur[i] - m_Cur[m_EdgeTo[k]]).toEigenVector();
            covarianceMatrix += m_EdgeWRest[k] * e_i_j_prime.transpose();  // w_ij * e_ij * e'_ij^T
        }


        Eigen::JacobiSVD<Eigen::Matrix3f> svd(
            covarianceMatrix,
            Eigen::ComputeFullU | Eigen::ComputeFullV
        );

        Eigen::Matrix3f U = svd.matrixU();
        Eigen::Matrix3f V = svd.matrixV();

        // Reflection fix (important for ARAP)
        float d = (V * U.transpose()).determinant();
        Eigen::Matrix3f D = Eigen::Matrix3f::Identity();
        D(2, 2) = d;

        m_CellRotations[i] = V * D * U.transpose();
    }
}

void EigenARAPModel::computeGlobalStep() {
    const int numFree = static_cast<int>(reducedToGlobal.size());
    if (!m_FactorizationOk) return;  // keep the current positions instead of writing NaNs

    m_Rhs.resize(numFree, 3);

    for (int reducedIndex = 0; reducedIndex < numFree; ++reducedIndex) {
        const int i = reducedToGlobal[reducedIndex];
        Eigen::Vector3f rhs = Eigen::Vector3f::Zero();

        for (int k = m_RowStart[i]; k < m_RowStart[i + 1]; ++k) {
            const int j = m_EdgeTo[k];
            const float weight = m_EdgeWeight[k];

            // If j is constrained, move its contribution to RHS (current position of the constrained vertex)
            if (globalToReduced[j] == -1) {
                rhs += weight * m_Cur[j].toEigenVector();
            }

            // Add rotation term (always)
            Eigen::Matrix3f R = m_CellRotations[i] + m_CellRotations[j];
            rhs += (weight / 2.0f) * R * m_EdgeRest[k];
        }

        m_Rhs.row(reducedIndex) = rhs.transpose();
    }

    // Solve for x, y and z at once (same per-column arithmetic as three separate solves)
    const Eigen::MatrixX3f solution = solver.solve(m_Rhs);

    // Update free vertices
    for (int i = 0; i < numFree; ++i) {
        const int globalIndex = reducedToGlobal[i];
        m_Cur[globalIndex].X = solution(i, 0);
        m_Cur[globalIndex].Y = solution(i, 1);
        m_Cur[globalIndex].Z = solution(i, 2);
    }
}

float EigenARAPModel::computeCotan(const Vector &u, const Vector &v) const {
    float dot = u.dot(v);
    float length = (u.cross(v)).length();

    float result = dot / length;
    result = std::clamp(result, -1e6f, 1e6f);

    //assert(not std::isnan(result) and not std::isinf(result));
    return result;
}

std::vector<Eigen::Triplet<float> > EigenARAPModel::computeARAPWeights() const {
    const auto &vertices = m_Rest;
    const auto &indices = m_Tris;
    std::vector<Eigen::Triplet<float> > coefficients;

    for (size_t i = 0; i < indices.size(); i += 3) {
        // get all 3 vertices of the triangle
        const unsigned int i1 = indices[i];
        const unsigned int i2 = indices[i + 1];
        const unsigned int i3 = indices[i + 2];
        const Vector &v1 = vertices[i1];
        const Vector &v2 = vertices[i2];
        const Vector &v3 = vertices[i3];

        // cotan needs the outgoing vectors for each vertex
        // ie. angle v1 computed with v12 and v13
        float cot1 = computeCotan(v2 - v1, v3 - v1);
        float cot2 = computeCotan(v3 - v2, v1 - v2);
        float cot3 = computeCotan(v1 - v3, v2 - v3);

        // cotan of v -> part of weight of edge "opposing" v ->
        // cot(v1) accumulates into w23 (part of weigth of edge between the other two verts in the tri)
        // L must be symmetric (= edge graph undirected) -> always add (i, j, w) and (j, i, w)
        // diag(L)[i] = sum of weights of all edges of i -> w must be added to the diagonal
        // Accumulation is handled by Eigen

        // Edge (i1, i2)
        coefficients.emplace_back(i1, i2, cot3 * -0.5);
        coefficients.emplace_back(i2, i1, cot3 * -0.5);
        // diagonal
        coefficients.emplace_back(i1, i1, cot3 * 0.5);
        coefficients.emplace_back(i2, i2, cot3 * 0.5);

        // Edge (i2, i3)
        coefficients.emplace_back(i2, i3, cot1 * -0.5);
        coefficients.emplace_back(i3, i2, cot1 * -0.5);
        // diagonal
        coefficients.emplace_back(i2, i2, cot1 * 0.5);
        coefficients.emplace_back(i3, i3, cot1 * 0.5);

        // Edge (i3, i1)
        coefficients.emplace_back(i3, i1, cot2 * -0.5);
        coefficients.emplace_back(i1, i3, cot2 * -0.5);
        // diagonal
        coefficients.emplace_back(i3, i3, cot2 * 0.5);
        coefficients.emplace_back(i1, i1, cot2 * 0.5);
    }
    return coefficients;
}
