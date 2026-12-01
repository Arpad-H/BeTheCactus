#include "SRARAPDeformer.h"

#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <unordered_map>
#include <unordered_set>

SRARAPDeformer::SRARAPDeformer(const char* path, bool FitSize, Vector initScale)
    : DeformableModel(path, FitSize, initScale), m_Alpha(0.01f), m_LocalRelaxations(2), m_TotalArea(0.0f)
{
    setIterations(10);
    if (m_Rest.empty()) return;

    buildTriangleData();
    buildTriangleAdjacency();

    m_TriangleRotations.resize(m_Triangles.size(), Eigen::Matrix3f::Identity());

    // Compute total surface area 
    m_TotalArea = 0.0f;
    for (const auto& tri : m_Triangles) {
        m_TotalArea += tri.area;
    }

    buildVertexLaplacian();
}

void SRARAPDeformer::onResetPositions() {
    for (auto& R : m_TriangleRotations) R = Eigen::Matrix3f::Identity();
}

void SRARAPDeformer::solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) {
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
    for (int iter = 0; iter < m_Iterations; ++iter) {
        for (int localIter = 0; localIter < m_LocalRelaxations; ++localIter) computeLocalStep();
        computeGlobalStep();
    }
    auto t2 = Clock::now();
    m_Stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    m_Stats.iterateMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    m_Stats.refactored = refactor;
}

void SRARAPDeformer::buildTriangleData() {
    int numTriangles = static_cast<int>(m_Tris.size() / 3);
    m_Triangles.resize(numTriangles);

    for (int t = 0; t < numTriangles; ++t) {
        TriangleData& tri = m_Triangles[t];
        
        tri.vertexIndices[0] = m_Tris[t * 3 + 0];
        tri.vertexIndices[1] = m_Tris[t * 3 + 1];
        tri.vertexIndices[2] = m_Tris[t * 3 + 2];

        const Vector& v0 = m_Rest[tri.vertexIndices[0]];
        const Vector& v1 = m_Rest[tri.vertexIndices[1]];
        const Vector& v2 = m_Rest[tri.vertexIndices[2]];

        Vector e1 = v1 - v0;
        Vector e2 = v2 - v0;
        tri.area = 0.5f * (e1.cross(e2)).length();

        Vector e01 = v1 - v0;
        Vector e02 = v2 - v0;
        Vector e12 = v2 - v1;
        Vector e10 = v0 - v1;
        Vector e20 = v0 - v2;
        Vector e21 = v1 - v2;

        tri.cotanWeights[0] = computeCotan(e01, e02);
        tri.cotanWeights[1] = computeCotan(e10, e12);
        tri.cotanWeights[2] = computeCotan(e20, e21);

        tri.p01 = (m_Rest[tri.vertexIndices[1]] - m_Rest[tri.vertexIndices[0]]).toEigenVector();
        tri.p12 = (m_Rest[tri.vertexIndices[2]] - m_Rest[tri.vertexIndices[1]]).toEigenVector();
        tri.p20 = (m_Rest[tri.vertexIndices[0]] - m_Rest[tri.vertexIndices[2]]).toEigenVector();
    }
}

void SRARAPDeformer::buildTriangleAdjacency() {
    std::unordered_map<uint64_t, std::vector<int>> edgeToTriangles;

    auto makeEdgeKey = [](int v0, int v1) -> uint64_t {
        int minV = std::min(v0, v1);
        int maxV = std::max(v0, v1);
        return (static_cast<uint64_t>(minV) << 32) | static_cast<uint64_t>(maxV);
    };

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const auto& tri = m_Triangles[t];
        edgeToTriangles[makeEdgeKey(tri.vertexIndices[0], tri.vertexIndices[1])].push_back(t);
        edgeToTriangles[makeEdgeKey(tri.vertexIndices[1], tri.vertexIndices[2])].push_back(t);
        edgeToTriangles[makeEdgeKey(tri.vertexIndices[2], tri.vertexIndices[0])].push_back(t);
    }

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        TriangleData& tri = m_Triangles[t];
        tri.neighborTriangles.clear();
        
        std::unordered_set<int> neighbors;
        
        uint64_t edges[3] = {
            makeEdgeKey(tri.vertexIndices[0], tri.vertexIndices[1]),
            makeEdgeKey(tri.vertexIndices[1], tri.vertexIndices[2]),
            makeEdgeKey(tri.vertexIndices[2], tri.vertexIndices[0])
        };

        for (int e = 0; e < 3; ++e) {
            const auto& trisOnEdge = edgeToTriangles[edges[e]];
            for (int neighborTri : trisOnEdge) {
                if (neighborTri != t) {
                    neighbors.insert(neighborTri);
                }
            }
        }

        tri.neighborTriangles.assign(neighbors.begin(), neighbors.end());
    }
}

void SRARAPDeformer::buildVertexLaplacian() {
    int numVerts = static_cast<int>(m_Rest.size());
    std::vector<Eigen::Triplet<float>> triplets;

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const auto& tri = m_Triangles[t];
        
        int v0 = tri.vertexIndices[0];
        int v1 = tri.vertexIndices[1];
        int v2 = tri.vertexIndices[2];

        float w12 = 0.5f * tri.cotanWeights[0];
        float w20 = 0.5f * tri.cotanWeights[1];
        float w01 = 0.5f * tri.cotanWeights[2];

        auto addEdgeWeight = [&](int a, int b, float w) {
            triplets.emplace_back(a, b, -w);
            triplets.emplace_back(b, a, -w);
            triplets.emplace_back(a, a, w);
            triplets.emplace_back(b, b, w);
        };

        addEdgeWeight(v1, v2, w12);
        addEdgeWeight(v2, v0, w20);
        addEdgeWeight(v0, v1, w01);
    }

    m_WeightMatrix.resize(numVerts, numVerts);
    m_WeightMatrix.setFromTriplets(triplets.begin(), triplets.end());
    m_WeightMatrix.makeCompressed();
}

void SRARAPDeformer::updateGlobalMatrix(const std::vector<uint8_t>& isConstrained) {
    m_GlobalToReduced.clear();
    m_ReducedToGlobal.clear();
    m_GlobalToReduced.resize(m_Rest.size());

    int numFreeVerts = 0;
    for (size_t i = 0; i < m_Rest.size(); ++i) {
        if (isConstrained[i]) {
            m_GlobalToReduced[i] = -1;
        } else {
            m_GlobalToReduced[i] = numFreeVerts++;
            m_ReducedToGlobal.push_back(static_cast<int>(i));
        }
    }

    std::vector<Eigen::Triplet<float>> reducedTriplets;
    for (int i = 0; i < static_cast<int>(m_Rest.size()); ++i) {
        if (m_GlobalToReduced[i] == -1) continue;
        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(m_WeightMatrix, i); it; ++it) {
            int j = it.col();
            if (m_GlobalToReduced[j] != -1) {
                reducedTriplets.emplace_back(m_GlobalToReduced[i], m_GlobalToReduced[j], it.value());
            }
        }
    }

    m_ReducedMatrix.resize(numFreeVerts, numFreeVerts);
    m_ReducedMatrix.setFromTriplets(reducedTriplets.begin(), reducedTriplets.end());
    m_Solver.compute(m_ReducedMatrix);
    m_FactorizationOk = (m_Solver.info() == Eigen::Success);
    if (!m_FactorizationOk)
        std::cerr << "SRARAPDeformer: factorization failed (is every connected part of the mesh constrained?)" << std::endl;
}

void SRARAPDeformer::computeLocalStep() {
    std::vector<Eigen::Matrix3f>& newRotations = m_NewRotations;
    newRotations.resize(m_Triangles.size());

    #pragma omp parallel for
    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const TriangleData& tri = m_Triangles[t];
        
        Eigen::Matrix3f membraneTerm = Eigen::Matrix3f::Zero();
        int v[3] = { tri.vertexIndices[0], tri.vertexIndices[1], tri.vertexIndices[2] };
        
        const Eigen::Vector3f& p01 = tri.p01;
        const Eigen::Vector3f& p12 = tri.p12;
        const Eigen::Vector3f& p20 = tri.p20;

        Eigen::Vector3f q01 = (m_Cur[v[1]] - m_Cur[v[0]]).toEigenVector();
        Eigen::Vector3f q12 = (m_Cur[v[2]] - m_Cur[v[1]]).toEigenVector();
        Eigen::Vector3f q20 = (m_Cur[v[0]] - m_Cur[v[2]]).toEigenVector();

        membraneTerm += tri.cotanWeights[2] * p01 * q01.transpose();
        membraneTerm += tri.cotanWeights[0] * p12 * q12.transpose();
        membraneTerm += tri.cotanWeights[1] * p20 * q20.transpose();

        // Bending term
        Eigen::Matrix3f bendingSum = Eigen::Matrix3f::Zero();
        for (int neighborIdx : tri.neighborTriangles) {
            bendingSum += (1.0f / tri.neighborTriangles.size()) * m_TriangleRotations[neighborIdx].transpose();
        }

        // Equation (6) from paper
        Eigen::Matrix3f Sk = 2.0f * membraneTerm + 4.0f * m_Alpha * m_TotalArea * bendingSum;

        Eigen::JacobiSVD<Eigen::Matrix3f> svd(Sk, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3f D = Eigen::Matrix3f::Identity();
        if ((svd.matrixV() * svd.matrixU().transpose()).determinant() < 0) D(2, 2) = -1.0f;
        newRotations[t] = svd.matrixV() * D * svd.matrixU().transpose();
    }
    m_TriangleRotations.swap(newRotations);  // every entry was overwritten above
}


void SRARAPDeformer::computeGlobalStep() {
    const int numFree = static_cast<int>(m_ReducedToGlobal.size());
    if (numFree == 0 || !m_FactorizationOk) return;

    Eigen::MatrixXf b = Eigen::MatrixXf::Zero(numFree, 3);

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const TriangleData& tri = m_Triangles[t];
        const Eigen::Matrix3f& Rt = m_TriangleRotations[t];
        int v0 = tri.vertexIndices[0], v1 = tri.vertexIndices[1], v2 = tri.vertexIndices[2];
        const Eigen::Vector3f& p01 = tri.p01;
        const Eigen::Vector3f& p12 = tri.p12;
        const Eigen::Vector3f& p20 = tri.p20;
        float w01 = 0.5f * tri.cotanWeights[2], w12 = 0.5f * tri.cotanWeights[0], w20 = 0.5f * tri.cotanWeights[1];

        auto addToRhs = [&](int vIdx, const Eigen::Vector3f& val) {
            int rIdx = m_GlobalToReduced[vIdx];
            if (rIdx != -1) b.row(rIdx) += val.transpose();
        };

        addToRhs(v0, w01 * Rt * (-p01) + w20 * Rt * p20);
        addToRhs(v1, w01 * Rt * p01 + w12 * Rt * (-p12));
        addToRhs(v2, w12 * Rt * p12 + w20 * Rt * (-p20));

        auto addFixed = [&](int vFree, int vFixed, float w) {
            int rFree = m_GlobalToReduced[vFree];
            if (rFree != -1 && m_GlobalToReduced[vFixed] == -1){
                b.row(rFree) += (w * m_Cur[vFixed].toEigenVector()).transpose();
            }
        };

        addFixed(v0, v1, w01); addFixed(v1, v0, w01);
        addFixed(v1, v2, w12); addFixed(v2, v1, w12);
        addFixed(v2, v0, w20); addFixed(v0, v2, w20);
    }

    Eigen::MatrixXf solution = m_Solver.solve(b);
    for (int i = 0; i < numFree; ++i) {
        int gIdx = m_ReducedToGlobal[i];
        m_Cur[gIdx] = Vector(solution(i, 0), solution(i, 1), solution(i, 2));
    }
}

float SRARAPDeformer::computeCotan(const Vector& u, const Vector& v) const {
    float dot = u.dot(v), crossLen = (u.cross(v)).length();
    return (crossLen < 1e-9f) ? 0.0f : std::clamp(dot / crossLen, -1e6f, 1e6f);
}
