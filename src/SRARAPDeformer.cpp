#include "SRARAPDeformer.h"
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SVD>
#include <vector>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <numeric>
#include <array>

SRARAPDeformer::SRARAPDeformer()
    : Model(), m_Alpha(0.01f), m_MaxIterations(10), m_LocalRelaxations(2), m_HandleIndex(-1), m_TotalArea(0.0f)
{}

SRARAPDeformer::SRARAPDeformer(const char* path, bool FitSize, Vector initScale)
    : Model(path, FitSize, initScale), m_Alpha(0.01f), m_MaxIterations(10), m_LocalRelaxations(2), m_HandleIndex(-1), m_TotalArea(0.0f)
{
    initializeARAP();
}

SRARAPDeformer::~SRARAPDeformer() {}

void SRARAPDeformer::initializeARAP() {
    if (MeshCount == 0) return;

    const auto& vertices = pMeshes[0].VB.vertices();
    m_OriginalVertices = vertices;
    m_CurrentVertices = vertices;

    mergeDuplicateVertices();

    m_CleanOriginalVertices = m_CleanVertices;
    m_CleanCurrentVertices = m_CleanVertices;

    buildTriangleData();
    buildTriangleAdjacency();
    buildVertexToTriangleMap();

    m_TriangleRotations.resize(m_Triangles.size(), Eigen::Matrix3f::Identity());

    // Compute total surface area 
    m_TotalArea = 0.0f;
    for (const auto& tri : m_Triangles) {
        m_TotalArea += tri.area;
    }

    buildVertexLaplacian();
}

void SRARAPDeformer::mergeDuplicateVertices() {
    const auto& vertices = pMeshes[0].VB.vertices();
    const auto& indices = pMeshes[0].IB.getIndices();
    const int n = static_cast<int>(vertices.size());

    std::unordered_map<std::string, int> vertexMap;
    m_VertexMapToClean.resize(n);
    m_CleanVertices.clear();

    const float epsilon = 1e-6f;

    for (int i = 0; i < n; ++i) {
        int xi = static_cast<int>(std::round(vertices[i].X / epsilon));
        int yi = static_cast<int>(std::round(vertices[i].Y / epsilon));
        int zi = static_cast<int>(std::round(vertices[i].Z / epsilon));
        std::string key = std::to_string(xi) + "_" + std::to_string(yi) + "_" + std::to_string(zi);

        auto it = vertexMap.find(key);
        if (it != vertexMap.end()) {
            m_VertexMapToClean[i] = it->second;
        } else {
            int newIndex = static_cast<int>(m_CleanVertices.size());
            vertexMap[key] = newIndex;
            m_VertexMapToClean[i] = newIndex;
            m_CleanVertices.push_back(vertices[i]);
        }
    }

    m_CleanIndices.clear();
    for (size_t i = 0; i < indices.size(); ++i) {
        m_CleanIndices.push_back(m_VertexMapToClean[indices[i]]);
    }
}

void SRARAPDeformer::buildTriangleData() {
    int numTriangles = static_cast<int>(m_CleanIndices.size() / 3);
    m_Triangles.resize(numTriangles);

    for (int t = 0; t < numTriangles; ++t) {
        TriangleData& tri = m_Triangles[t];
        
        tri.vertexIndices[0] = m_CleanIndices[t * 3 + 0];
        tri.vertexIndices[1] = m_CleanIndices[t * 3 + 1];
        tri.vertexIndices[2] = m_CleanIndices[t * 3 + 2];

        const Vector& v0 = m_CleanVertices[tri.vertexIndices[0]];
        const Vector& v1 = m_CleanVertices[tri.vertexIndices[1]];
        const Vector& v2 = m_CleanVertices[tri.vertexIndices[2]];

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

void SRARAPDeformer::buildVertexToTriangleMap() {
    m_VertexToTriangles.clear();
    m_VertexToTriangles.resize(m_CleanVertices.size());

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const auto& tri = m_Triangles[t];
        m_VertexToTriangles[tri.vertexIndices[0]].push_back(t);
        m_VertexToTriangles[tri.vertexIndices[1]].push_back(t);
        m_VertexToTriangles[tri.vertexIndices[2]].push_back(t);
    }
}

void SRARAPDeformer::buildVertexLaplacian() {
    int numVerts = static_cast<int>(m_CleanVertices.size());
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

void SRARAPDeformer::updateGlobalMatrix() {
    m_GlobalToReduced.clear();
    m_ReducedToGlobal.clear();
    m_GlobalToReduced.resize(m_CleanVertices.size());

    int numFreeVerts = 0;
    for (size_t i = 0; i < m_CleanVertices.size(); ++i) {
        bool isFixed = std::find(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end(), (int)i) != m_FixedIndicesClean.end();
        bool isHandle = (m_HandleIndex == (int)i);

        if (isFixed || isHandle) {
            m_GlobalToReduced[i] = -1;
        } else {
            m_GlobalToReduced[i] = numFreeVerts++;
            m_ReducedToGlobal.push_back(i);
        }
    }

    std::vector<Eigen::Triplet<float>> reducedTriplets;
    for (int i = 0; i < static_cast<int>(m_CleanVertices.size()); ++i) {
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
}

void SRARAPDeformer::computeLocalStep() {
    std::vector<Eigen::Matrix3f> newRotations(m_Triangles.size());

    #pragma omp parallel for
    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const TriangleData& tri = m_Triangles[t];
        
        Eigen::Matrix3f membraneTerm = Eigen::Matrix3f::Zero();
        int v[3] = { tri.vertexIndices[0], tri.vertexIndices[1], tri.vertexIndices[2] };
        
        Eigen::Vector3f p01 = (m_CleanOriginalVertices[v[1]] - m_CleanOriginalVertices[v[0]]).toEigenVector();
        Eigen::Vector3f p12 = (m_CleanOriginalVertices[v[2]] - m_CleanOriginalVertices[v[1]]).toEigenVector();
        Eigen::Vector3f p20 = (m_CleanOriginalVertices[v[0]] - m_CleanOriginalVertices[v[2]]).toEigenVector();

        Eigen::Vector3f q01 = (m_CleanCurrentVertices[v[1]] - m_CleanCurrentVertices[v[0]]).toEigenVector();
        Eigen::Vector3f q12 = (m_CleanCurrentVertices[v[2]] - m_CleanCurrentVertices[v[1]]).toEigenVector();
        Eigen::Vector3f q20 = (m_CleanCurrentVertices[v[0]] - m_CleanCurrentVertices[v[2]]).toEigenVector();

        membraneTerm += tri.cotanWeights[2] * p01 * q01.transpose();
        membraneTerm += tri.cotanWeights[0] * p12 * q12.transpose();
        membraneTerm += tri.cotanWeights[1] * p20 * q20.transpose();

        // Bending term
        Eigen::Matrix3f bendingSum = Eigen::Matrix3f::Zero();
        float totalWeight = 0.0f;
        
        for (int neighborIdx : tri.neighborTriangles) {
            float wkl = 1.0f / tri.neighborTriangles.size(); 
            bendingSum += wkl * m_TriangleRotations[neighborIdx].transpose();
            totalWeight += wkl;
        }

        // Equation (6) from paper
        Eigen::Matrix3f Sk = 2.0f * membraneTerm + 4.0f * m_Alpha * m_TotalArea * bendingSum;

        Eigen::JacobiSVD<Eigen::Matrix3f> svd(Sk, Eigen::ComputeFullU | Eigen::ComputeFullV);
        float det = (svd.matrixV() * svd.matrixU().transpose()).determinant();
        Eigen::Matrix3f D = Eigen::Matrix3f::Identity();
        D(2, 2) = (det < 0) ? -1.0f : 1.0f;
        
        newRotations[t] = svd.matrixV() * D * svd.matrixU().transpose();
    }
    m_TriangleRotations = newRotations;
}


void SRARAPDeformer::computeGlobalStep() {
    const int numFree = static_cast<int>(m_ReducedToGlobal.size());
    if (numFree == 0) return;

    Eigen::MatrixXf b = Eigen::MatrixXf::Zero(numFree, 3);

    for (int t = 0; t < static_cast<int>(m_Triangles.size()); ++t) {
        const TriangleData& tri = m_Triangles[t];
        const Eigen::Matrix3f& Rt = m_TriangleRotations[t];

        int v0 = tri.vertexIndices[0];
        int v1 = tri.vertexIndices[1];
        int v2 = tri.vertexIndices[2];

        Eigen::Vector3f p01 = (m_CleanOriginalVertices[v1] - m_CleanOriginalVertices[v0]).toEigenVector();
        Eigen::Vector3f p12 = (m_CleanOriginalVertices[v2] - m_CleanOriginalVertices[v1]).toEigenVector();
        Eigen::Vector3f p20 = (m_CleanOriginalVertices[v0] - m_CleanOriginalVertices[v2]).toEigenVector();

        float w01 = 0.5f * tri.cotanWeights[2];
        float w12 = 0.5f * tri.cotanWeights[0];
        float w20 = 0.5f * tri.cotanWeights[1];

        auto addToRhs = [&](int vIdx, const Eigen::Vector3f& val) {
            int rIdx = m_GlobalToReduced[vIdx];
            if (rIdx != -1) b.row(rIdx) += val.transpose();
        };

        addToRhs(v0, w01 * Rt * (-p01) + w20 * Rt * p20);
        addToRhs(v1, w01 * Rt * p01 + w12 * Rt * (-p12));
        addToRhs(v2, w12 * Rt * p12 + w20 * Rt * (-p20));

        auto addFixed = [&](int vFree, int vFixed, float w) {
            int rFree = m_GlobalToReduced[vFree];
            if (rFree != -1 && m_GlobalToReduced[vFixed] == -1) {
                b.row(rFree) += (w * m_CleanCurrentVertices[vFixed].toEigenVector()).transpose();
            }
        };

        addFixed(v0, v1, w01); addFixed(v1, v0, w01);
        addFixed(v1, v2, w12); addFixed(v2, v1, w12);
        addFixed(v2, v0, w20); addFixed(v0, v2, w20);
    }

    Eigen::MatrixXf solution = m_Solver.solve(b);
    for (int i = 0; i < numFree; ++i) {
        int gIdx = m_ReducedToGlobal[i];
        m_CleanCurrentVertices[gIdx].X = solution(i, 0);
        m_CleanCurrentVertices[gIdx].Y = solution(i, 1);
        m_CleanCurrentVertices[gIdx].Z = solution(i, 2);
    }
}

void SRARAPDeformer::updateMesh() {
    if (MeshCount == 0) return;

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        m_CurrentVertices[i] = m_CleanCurrentVertices[m_VertexMapToClean[i]];
    }

    VertexBuffer& vb = pMeshes[0].VB;
    std::vector<Vector> normals = vb.normals();
    std::vector<Vector> tex0 = vb.texcoord0();

    vb.begin();
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        if (i < normals.size()) vb.addNormal(normals[i]);
        if (i < tex0.size()) vb.addTexcoord0(tex0[i].X, tex0[i].Y, tex0[i].Z);
        vb.addVertex(m_CurrentVertices[i]);
    }
    vb.end();
}

void SRARAPDeformer::deformWithARAP(int handleIndex, const Vector& handleTarget) {
    if (handleIndex < 0 || handleIndex >= static_cast<int>(m_OriginalVertices.size())) return;

    int handleCleanIndex = m_VertexMapToClean[handleIndex];
    m_CleanCurrentVertices[handleCleanIndex] = handleTarget;
    m_HandleIndex = handleCleanIndex;

    updateGlobalMatrix();

    for (int iter = 0; iter < m_MaxIterations; ++iter) {
        for (int localIter = 0; localIter < m_LocalRelaxations; ++localIter) {
            computeLocalStep();
        }
        computeGlobalStep();
    }
    
    updateMesh();
}

void SRARAPDeformer::selectVertex(int index) {
    if (index < 0 || index >= static_cast<int>(m_OriginalVertices.size())) return;
    
    int cleanIdx = m_VertexMapToClean[index];
    if (std::find(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end(), cleanIdx) == m_FixedIndicesClean.end()) {
        m_FixedIndicesClean.push_back(cleanIdx);
    }
}

void SRARAPDeformer::resetVertices() {
    m_CleanCurrentVertices = m_CleanOriginalVertices;
    for (auto& R : m_TriangleRotations) {
        R = Eigen::Matrix3f::Identity();
    }
    m_FixedIndicesClean.clear();
    m_HandleIndex = -1;
    updateMesh();
}

float SRARAPDeformer::computeCotan(const Vector& u, const Vector& v) const {
    float dot = u.dot(v);
    float crossLen = (u.cross(v)).length();
    if (crossLen < 1e-9f) return 0.0f;
    return std::clamp(dot / crossLen, -1e6f, 1e6f);
}

Vector SRARAPDeformer::getVertex(int index) const {
    if (index >= 0 && index < static_cast<int>(m_CurrentVertices.size())) {
        return m_CurrentVertices[index];
    }
    return Vector(0, 0, 0);
}

int SRARAPDeformer::getVertexCount() const {
    return static_cast<int>(m_CurrentVertices.size());
}
