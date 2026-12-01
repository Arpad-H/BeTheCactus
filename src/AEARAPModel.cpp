#include "AEARAPModel.h"

#include <Eigen/SVD>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>

AEARAPModel::AEARAPModel(const char* ModelFile, bool FitSize, Vector initScale)
    : DeformableModel(ModelFile, FitSize, initScale)
{
    setIterations(1);
    if (m_Rest.empty()) return;

    m_CellRotations.assign(m_Rest.size(), Eigen::Matrix3f::Identity());

    std::vector<Eigen::Triplet<float>> lCoefficients = computeARAPWeights();
    weights_Full.resize(m_Rest.size(), m_Rest.size());
    weights_Full.setFromTriplets(lCoefficients.begin(), lCoefficients.end());
    weights_Full.makeCompressed();

    std::cout << "AEARAPModel: " << m_Rest.size() << " solver vertices (" << getVertexCount()
              << " render vertices), weights nnz=" << weights_Full.nonZeros() << std::endl;
}

void AEARAPModel::onResetPositions()
{
    std::fill(m_CellRotations.begin(), m_CellRotations.end(), Eigen::Matrix3f::Identity());
}

void AEARAPModel::solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained)
{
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
    for (int i = 0; i < m_Iterations; i++)
    {
        computeLocalStep();
        computeGlobalStep();
    }
    auto t2 = Clock::now();
    m_Stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    m_Stats.iterateMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    m_Stats.refactored = refactor;
}

void AEARAPModel::updateGlobalMatrix(const std::vector<uint8_t>& isConstrained)
{
    globalToReduced.clear();
    reducedToGlobal.clear();
    globalToReduced.resize(m_Rest.size());
    
    int numFreeVerts = 0;
    for (size_t i = 0; i < m_Rest.size(); ++i)
    {
        if (isConstrained[i])
        {
            globalToReduced[i] = -1;
        }
        else
        {
            globalToReduced[i] = numFreeVerts++;
            reducedToGlobal.push_back(static_cast<int>(i));
        }
    }

    std::vector<Eigen::Triplet<float>> reducedTriplets;
    for (size_t i = 0; i < m_Rest.size(); ++i)
    {
        if (globalToReduced[i] == -1) continue; 
        
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            assert(it.row() == static_cast<int>(i));
            assert(!std::isnan(it.value()) && !std::isinf(it.value()));
            
            if (globalToReduced[j] != -1)
            {
                reducedTriplets.emplace_back(globalToReduced[i], globalToReduced[j], it.value());
            }
        }
    }
    L.resize(numFreeVerts, numFreeVerts);
    L.setFromTriplets(reducedTriplets.begin(), reducedTriplets.end());
    L.makeCompressed();
    std::cout << "Reduced Laplacian-Beltrami stats:" << std::endl;
    std::cout << "L: " << L.rows() << "x" << L.cols()
      << " nnz=" << L.nonZeros() << "\n";
    std::cout << "constrained=" << (m_Rest.size() - numFreeVerts)
              << " free=" << numFreeVerts << "\n";

    solver.compute(L);
    m_FactorizationOk = (solver.info() == Eigen::Success);
    if (!m_FactorizationOk)
        std::cerr << "AEARAPModel: factorization failed (is every connected part of the mesh constrained?)" << std::endl;
}

void AEARAPModel::computeLocalStep()
{
#pragma omp parallel for
    for (size_t i = 0; i < m_Rest.size(); ++i)
    {
        Eigen::Matrix3f covarianceMatrix = Eigen::Matrix3f::Zero();

        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            assert(it.row() == i);
            if (j == i) continue;

            float weight = -it.value(); // Off-diagonal weights are negative
            auto e_i_j = (m_Rest[i] - m_Rest[j]).toEigenVector();
            auto e_i_j_prime = (m_Cur[i] - m_Cur[j]).toEigenVector();

            covarianceMatrix += weight * e_i_j * e_i_j_prime.transpose();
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

void AEARAPModel::computeGlobalStep()
{
    const int numFree = static_cast<int>(reducedToGlobal.size());
    if (!m_FactorizationOk) return;  // keep the current positions instead of writing NaNs
    
    Eigen::VectorXf b_x = Eigen::VectorXf::Zero(numFree);
    Eigen::VectorXf b_y = Eigen::VectorXf::Zero(numFree);
    Eigen::VectorXf b_z = Eigen::VectorXf::Zero(numFree);

    for (size_t i = 0; i < m_Rest.size(); ++i)
    {
        if (globalToReduced[i] == -1) continue; // Skip constrained vertices

        int reducedIndex = globalToReduced[i];
        Eigen::Vector3f rhs = Eigen::Vector3f::Zero();
        
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it)
        {
            size_t j = it.col();
            if (j == i) continue;
            
            float weight = -it.value(); // Off-diagonal weights are negative
            
            // If j is constrained, move its contribution to RHS
            if (globalToReduced[j] == -1)
            {
                // Use current position of constrained vertex
                rhs += weight * m_Cur[j].toEigenVector();
            }
            
            // Add rotation term (always)
            auto e_i_j = (m_Rest[i] - m_Rest[j]).toEigenVector();
            Eigen::Matrix3f R = m_CellRotations[i] + m_CellRotations[j];
            rhs += (weight / 2.0f) * R * e_i_j;
        }
        
        b_x[reducedIndex] = rhs[0];
        b_y[reducedIndex] = rhs[1];
        b_z[reducedIndex] = rhs[2];
    }
    
    // Solve for updated positions
    Eigen::VectorXf p_prime_x = solver.solve(b_x);
    Eigen::VectorXf p_prime_y = solver.solve(b_y);
    Eigen::VectorXf p_prime_z = solver.solve(b_z);

    // Update free vertices in clean mesh
    for (int i = 0; i < numFree; ++i)
    {
        size_t globalIndex = reducedToGlobal[i];
        m_Cur[globalIndex].X = p_prime_x[i];
        m_Cur[globalIndex].Y = p_prime_y[i];
        m_Cur[globalIndex].Z = p_prime_z[i];
    }
}

float AEARAPModel::computeCotan(const Vector& u, const Vector& v) const
{
    float dot = u.dot(v);
    float length = (u.cross(v)).length();

    float result = dot / length;
    result = std::clamp(result, -1e6f, 1e6f);

    //assert(not std::isnan(result) and not std::isinf(result));
    return result;
}

std::vector<Eigen::Triplet<float>> AEARAPModel::computeARAPWeights() const
{
    const auto& vertices = m_Rest;
    const auto& indices  = m_Tris;
    std::vector<Eigen::Triplet<float>> coefficients;

    // --- 1️⃣ Cotan weights (standard ARAP) ---
    for (size_t i = 0; i < indices.size(); i += 3)
    {
        const unsigned int i1 = indices[i];
        const unsigned int i2 = indices[i + 1];
        const unsigned int i3 = indices[i + 2];
        const Vector& v1 = vertices[i1];
        const Vector& v2 = vertices[i2];
        const Vector& v3 = vertices[i3];

        float cot1 = computeCotan(v2 - v1, v3 - v1);
        float cot2 = computeCotan(v3 - v2, v1 - v2);
        float cot3 = computeCotan(v1 - v3, v2 - v3);

        // Edge (i1,i2)
        coefficients.emplace_back(i1,i2,cot3*-0.5f);
        coefficients.emplace_back(i2,i1,cot3*-0.5f);
        coefficients.emplace_back(i1,i1,cot3*0.5f);
        coefficients.emplace_back(i2,i2,cot3*0.5f);

        // Edge (i2,i3)
        coefficients.emplace_back(i2,i3,cot1*-0.5f);
        coefficients.emplace_back(i3,i2,cot1*-0.5f);
        coefficients.emplace_back(i2,i2,cot1*0.5f);
        coefficients.emplace_back(i3,i3,cot1*0.5f);

        // Edge (i3,i1)
        coefficients.emplace_back(i3,i1,cot2*-0.5f);
        coefficients.emplace_back(i1,i3,cot2*-0.5f);
        coefficients.emplace_back(i3,i3,cot2*0.5f);
        coefficients.emplace_back(i1,i1,cot2*0.5f);
    }

    // --- 2️⃣ Robust Normal-based edges (shell stiffening) ---
    int normalEdgeCount = 0;

    const int numVerts = static_cast<int>(vertices.size());

    for (int i = 0; i < numVerts; ++i)
    {
        const Eigen::Vector3f pi = vertices[i].toEigenVector();

        for (int j = 0; j < numVerts; ++j)
        {
            if (i == j) continue;

            Eigen::Vector3f pj = vertices[j].toEigenVector();
            Eigen::Vector3f d = pj - pi;
            float dist = d.norm();

            if (dist > normalRadius || dist < 1e-6f) continue;

            // --- Add all neighbors in radius, ignore normal alignment ---
            coefficients.emplace_back(i, j, -normalEdgeWeight);
            coefficients.emplace_back(j, i, -normalEdgeWeight);
            coefficients.emplace_back(i, i, normalEdgeWeight);
            coefficients.emplace_back(j, j, normalEdgeWeight);

            normalEdgeCount++;
        }
    }

    // --- 3️⃣ Summary ---
    std::cout << "[SRARAP] Normal edges added = " << normalEdgeCount
              << " / " << numVerts
              << " vertices (ratio = "
              << float(normalEdgeCount)/numVerts << ")"
              << std::endl;

    if (normalEdgeCount == 0)
        std::cout << "[SRARAP] Warning: no normal edges added. "
                  << "Try increasing normalRadius." 
                  << std::endl;

    return coefficients;
}
