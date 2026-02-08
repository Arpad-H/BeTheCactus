#include "EigenARAPModel.h"
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SVD>
#include <vector>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <numeric>

EigenARAPModel::EigenARAPModel(const char *ModelFile, bool FitSize, Vector initScale)
    : Model(ModelFile, FitSize, initScale), m_HandleIndex(-1), m_HandleOffset(0.1, 0.1, 0.1) // temp translation
{
    initializeARAP();
}

EigenARAPModel::~EigenARAPModel() {
}

void EigenARAPModel::mergeDuplicateVertices() {
    const auto &vertices = pMeshes[0].VB.vertices();
    const auto &indices = pMeshes[0].IB.getIndices();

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
    m_CleanIndices.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        m_CleanIndices.push_back(m_VertexMapToClean[indices[i]]);
    }

    m_CleanToOriginal.clear();
    m_CleanToOriginal.resize(m_CleanVertices.size());
    for (int i = 0; i < n; ++i) {
        m_CleanToOriginal[m_VertexMapToClean[i]].push_back(i);
    }
}

void EigenARAPModel::initializeFixedVertices() {
    // 1. CLEAR previous constraints. Start fresh.
    m_FixedIndicesClean.clear();

    // 2. Only use vertices the USER has explicitly locked.
    // No automatic "bottom 10" logic anymore.
    if (!lockedIndices.empty()) {
        for (int idx: lockedIndices) {
            if (idx >= 0 && idx < static_cast<int>(m_VertexMapToClean.size())) {
                int cleanIdx = m_VertexMapToClean[idx];
                m_FixedIndicesClean.push_back(cleanIdx);
            }
        }

        // Remove potential duplicates in the clean list
        std::sort(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end());
        m_FixedIndicesClean.erase(std::unique(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end()),
                                  m_FixedIndicesClean.end());
    }

    std::cout << "ARAP Initialized with " << m_FixedIndicesClean.size() << " fixed vertices as anchors." << std::endl;
}

void EigenARAPModel::initializeARAP() {
    if (MeshCount == 0) return;

    const auto &vertices = pMeshes[0].VB.vertices();
    m_OriginalVertices = vertices;
    m_CurrentVertices = vertices;

    mergeDuplicateVertices();

    m_CleanOriginalVertices = m_CleanVertices;
    m_CleanCurrentVertices = m_CleanVertices;

    initializeFixedVertices();

    m_CellRotations.resize(m_CleanVertices.size());
    for (auto &R: m_CellRotations) {
        R = Eigen::Matrix3f::Identity();
    }

    std::vector<Eigen::Triplet<float> > lCoefficients = computeARAPWeights();

    weights_Full.resize(m_CleanVertices.size(), m_CleanVertices.size());
    weights_Full.setFromTriplets(lCoefficients.begin(), lCoefficients.end());
    weights_Full.makeCompressed();

    std::cout << "weights_Full nnz=" << weights_Full.nonZeros() << std::endl;
    std::cout << "avg nnz/row = " << (float) weights_Full.nonZeros() / vertices.size() <<
            " (should be ~6 as this is the #constraints per vertex)" << std::endl;

    std::cout << "ARAP initialized with " << m_CurrentVertices.size() << " vertices." << std::endl;
}

void EigenARAPModel::selectVertex(int index) {
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size())) return;

    int cleanIndex = m_VertexMapToClean[index];

    if (isFixedClean(cleanIndex)) return;
    if (!isSelectedClean(cleanIndex)) {
        m_SelectedIndicesClean.push_back(cleanIndex);
    }
}

void EigenARAPModel::setVertexMovable(int index) {
    movableIndices.push_back(index);
}

void EigenARAPModel::setVertexLocked(int index) {
    if (std::find(lockedIndices.begin(), lockedIndices.end(), index) == lockedIndices.end()) {
        lockedIndices.push_back(index);
    }


    if (m_CleanVertices.empty()) return;

    // apply the lock
    if (index >= 0 && index < static_cast<int>(m_VertexMapToClean.size())) {
        int cleanIdx = m_VertexMapToClean[index];

        // Check if already fixed in the solver to avoid redundant matrix rebuilds
        bool alreadyFixed = false;
        for (int f: m_FixedIndicesClean) {
            if (f == cleanIdx) {
                alreadyFixed = true;
                break;
            }
        }

        if (!alreadyFixed) {
            m_FixedIndicesClean.push_back(cleanIdx);

            updateGlobalMatrix();

            updateMesh();
        }
    }
}

void EigenARAPModel::deselectVertex(int index) {

    auto it = std::find(lockedIndices.begin(), lockedIndices.end(), index);
    if (it != lockedIndices.end()) lockedIndices.erase(it);
    if (m_CleanVertices.empty()) return;

    if (index >= 0 && index < static_cast<int>(m_VertexMapToClean.size()))
    {
        int cleanIdx = m_VertexMapToClean[index];
        auto cleanIt = std::find(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end(), cleanIdx);
        if (cleanIt != m_FixedIndicesClean.end())
        {
            m_FixedIndicesClean.erase(cleanIt);
            updateGlobalMatrix();
            updateMesh();
        }
    }
}

void EigenARAPModel::clearSelection() {
    m_SelectedIndicesClean.clear();
}

bool EigenARAPModel::isSelected(int index) const {
    if (index < 0 || index >= static_cast<int>(m_VertexMapToClean.size())) return false;
    int cleanIndex = m_VertexMapToClean[index];
    return isSelectedClean(cleanIndex);
}

bool EigenARAPModel::isSelectedClean(int cleanIndex) const {
    if (m_SelectedIndicesClean.empty()) return false;
    return std::find(m_SelectedIndicesClean.begin(), m_SelectedIndicesClean.end(), cleanIndex)
           != m_SelectedIndicesClean.end();
}

bool EigenARAPModel::isFixedClean(int cleanIndex) const {
    return std::find(m_FixedIndicesClean.begin(), m_FixedIndicesClean.end(), cleanIndex)
           != m_FixedIndicesClean.end();
}

const std::vector<int> &EigenARAPModel::getSelectedIndices() const {
    return m_SelectedIndicesClean;
}

const std::vector<int> &EigenARAPModel::getMovableIndices() const {
    return movableIndices;
}

const std::vector<int> &EigenARAPModel::getLockedIndices() const {
    return lockedIndices;
}

void EigenARAPModel::update(float dt) {
}

void EigenARAPModel::updateGlobalMatrix() {
    globalToReduced.clear();
    reducedToGlobal.clear();
    globalToReduced.resize(m_CleanVertices.size());

    int numFreeVerts = 0;
    for (size_t i = 0; i < m_CleanVertices.size(); ++i) {
        if (isSelectedClean(i) || isFixedClean(i)) {
            globalToReduced[i] = -1;
        } else {
            globalToReduced[i] = numFreeVerts++;
            reducedToGlobal.push_back(i);
        }
    }

    std::vector<Eigen::Triplet<float> > reducedTriplets;
    for (size_t i = 0; i < m_CleanVertices.size(); ++i) {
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
    std::cout << "Reduced Laplacian-Beltrami stats:" << std::endl;
    std::cout << "L: " << L.rows() << "x" << L.cols()
            << " nnz=" << L.nonZeros() << "\n";
    std::cout << "selected=" << m_SelectedIndicesClean.size()
            << " free=" << numFreeVerts << "\n";

    solver.compute(L);
    assert(solver.info() == Eigen::Success);
}

void EigenARAPModel::computeLocalStep() {
#pragma omp parallel for
    for (size_t i = 0; i < m_CleanVertices.size(); ++i) {
        Eigen::Matrix3f covarianceMatrix = Eigen::Matrix3f::Zero();

        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it) {
            size_t j = it.col();
            assert(it.row() == i);
            if (j == i) continue;

            float weight = -it.value(); // Off-diagonal weights are negative
            auto e_i_j = (m_CleanOriginalVertices[i] - m_CleanOriginalVertices[j]).toEigenVector();
            auto e_i_j_prime = (m_CleanCurrentVertices[i] - m_CleanCurrentVertices[j]).toEigenVector();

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

void EigenARAPModel::computeGlobalStep() {
    const int numFree = static_cast<int>(reducedToGlobal.size());

    Eigen::VectorXf b_x = Eigen::VectorXf::Zero(numFree);
    Eigen::VectorXf b_y = Eigen::VectorXf::Zero(numFree);
    Eigen::VectorXf b_z = Eigen::VectorXf::Zero(numFree);

    for (size_t i = 0; i < m_CleanVertices.size(); ++i) {
        if (globalToReduced[i] == -1) continue; // Skip constrained vertices

        int reducedIndex = globalToReduced[i];
        Eigen::Vector3f rhs = Eigen::Vector3f::Zero();

        for (Eigen::SparseMatrix<float, Eigen::RowMajor>::InnerIterator it(weights_Full, i); it; ++it) {
            size_t j = it.col();
            if (j == i) continue;

            float weight = -it.value(); // Off-diagonal weights are negative

            // If j is constrained, move its contribution to RHS
            if (globalToReduced[j] == -1) {
                // Use current position of constrained vertex
                rhs += weight * m_CleanCurrentVertices[j].toEigenVector();
            }

            // Add rotation term (always)
            auto e_i_j = (m_CleanOriginalVertices[i] - m_CleanOriginalVertices[j]).toEigenVector();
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

    assert(solver.info() == Eigen::Success);

    // Update free vertices in clean mesh
    for (int i = 0; i < numFree; ++i) {
        size_t globalIndex = reducedToGlobal[i];
        m_CleanCurrentVertices[globalIndex].X = p_prime_x[i];
        m_CleanCurrentVertices[globalIndex].Y = p_prime_y[i];
        m_CleanCurrentVertices[globalIndex].Z = p_prime_z[i];
    }
}

void EigenARAPModel::updateMesh() {
    if (MeshCount == 0) return;

    // Map clean vertices back to original vertex buffer
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        int cleanIdx = m_VertexMapToClean[i];
        m_CurrentVertices[i] = m_CleanCurrentVertices[cleanIdx];
    }

    VertexBuffer &vb = pMeshes[0].VB;

    std::vector<Vector> normals = vb.normals();
    std::vector<Color> colors = vb.colors();
    std::vector<Vector> tex0 = vb.texcoord0();

    vb.begin();

    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        if (i < normals.size()) vb.addNormal(normals[i]);

        if (isSelected(static_cast<int>(i))) {
            vb.addColor(Color(1.0f, 0.0f, 0.0f));
        } else {
            vb.addColor(Color(1.0f, 1.0f, 1.0f));
        }

        if (i < tex0.size()) vb.addTexcoord0(tex0[i].X, tex0[i].Y, tex0[i].Z);

        vb.addVertex(m_CurrentVertices[i]);
    }

    vb.end();
}

bool EigenARAPModel::isFixed(int index) const {
    if (index < 0 || index >= static_cast<int>(m_VertexMapToClean.size())) return false;
    int cleanIndex = m_VertexMapToClean[index];
    return isFixedClean(cleanIndex);
}

Eigen::MatrixXf &EigenARAPModel::getVertexPositions() {
    if (m_V_Render.rows() != m_CurrentVertices.size()) {
        m_V_Render.resize(m_CurrentVertices.size(), 3);
    }

    for (int i = 0; i < m_CurrentVertices.size(); ++i) {
        m_V_Render(i, 0) = m_CurrentVertices[i].X;
        m_V_Render(i, 1) = m_CurrentVertices[i].Y;
        m_V_Render(i, 2) = m_CurrentVertices[i].Z;
    }
    return m_V_Render;
}

void EigenARAPModel::deformWithARAP(int handleIndex, const Vector &handleTarget) {
    if (handleIndex < 0 || handleIndex >= static_cast<int>(m_OriginalVertices.size()))
        return;

    m_SelectedIndicesClean.clear();
    int handleCleanIndex = m_VertexMapToClean[handleIndex];

    if (isFixedClean(handleCleanIndex))
        return;

    m_CleanCurrentVertices[handleCleanIndex] = handleTarget;

    if (!isSelectedClean(handleCleanIndex)) {
        m_SelectedIndicesClean.push_back(handleCleanIndex);
    }

    m_HandleIndex = handleCleanIndex;

    updateGlobalMatrix();

    for (int i = 0; i < m_maxIterations; i++) {
        computeLocalStep();
        computeGlobalStep();
    }
    updateMesh();
}

void EigenARAPModel::moveVertexTo(int index, const Vector &newPos) {
    if (index < 0 || index >= static_cast<int>(m_CurrentVertices.size()))
        return;

    if (isFixed(index))
        return;

    int cleanIndex = m_VertexMapToClean[index];
    m_CleanCurrentVertices[cleanIndex] = newPos;
    updateMesh();
}

void EigenARAPModel::resetVertices() {
    if (m_CleanOriginalVertices.empty())
        return;

    m_CleanCurrentVertices = m_CleanOriginalVertices;

    for (auto &R: m_CellRotations) {
        R = Eigen::Matrix3f::Identity();
    }

    clearSelection();
    updateMesh();

    std::cout << "ARAP vertices reset to original positions." << std::endl;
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
    // Use clean mesh for weight computation
    const auto &vertices = m_CleanVertices;
    const auto &indices = m_CleanIndices;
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

bool EigenARAPModel::pickVertex(const Ray &ray, float maxDistance, int &outVertexIndex, Vector &outWorldPos) {
    if (MeshCount == 0) return false;

    float bestDist = maxDistance;
    int bestIdx = -1;
    Vector bestPos;

    // Find closest vertex along the ray
    for (size_t i = 0; i < m_CurrentVertices.size(); ++i) {
        Vector diff = m_CurrentVertices[i] - ray.origin;
        float t = diff.dot(ray.direction);
        Vector closest = ray.origin + ray.direction * t;
        float dist = (m_CurrentVertices[i] - closest).length();

        if (dist < bestDist) {
            bestDist = dist;
            bestIdx = static_cast<int>(i);
            bestPos = m_CurrentVertices[i];
        }
    }

    if (bestIdx != -1) {
        outVertexIndex = bestIdx;
        outWorldPos = bestPos;
        std::cout << "Picked closest vertex " << bestIdx << " at ("
                << bestPos.X << ", " << bestPos.Y << ", " << bestPos.Z
                << ") distance: " << bestDist << std::endl;

        VertexBuffer &vb = pMeshes[0].VB;

        vb.clearHighlights();

        vb.highlightVertex(bestIdx, 1.0f);

        selectVertex(bestIdx);

        updateMesh();

        return true;
    }

    return false;
}

Vector EigenARAPModel::getVertex(int index) const {
    if (index >= 0 && index < static_cast<int>(m_CurrentVertices.size())) {
        return m_CurrentVertices[index];
    }
    return Vector(0, 0, 0);
}

int EigenARAPModel::getVertexCount() const {
    return static_cast<int>(m_CurrentVertices.size());
}

bool EigenARAPModel::dragVertex(const Ray &r1, const Ray &r2, float maxDistance) {
    isDragging = false;
    static int draggedVertex = -1;
    static Vector handleOriginalPos;

    if (!isDragging) {
        // Pick the vertex
        float bestDist = maxDistance;
        int bestIdx = -1;
        Vector bestPos;

        for (size_t i = 0; i < m_OriginalVertices.size(); ++i) {
            const Vector &v = m_OriginalVertices[i];
            Vector diff = v - r1.origin;
            float t = diff.dot(r1.direction);
            if (t < 0) continue;
            Vector closest = r1.origin + r1.direction * t;
            float dist = (v - closest).length();
            if (dist < bestDist) {
                bestDist = dist;
                bestIdx = (int) i;
                bestPos = v;
            }
        }


        if (bestIdx < 0) return false;
        VertexBuffer &vb = pMeshes[0].VB;
        vb.clearHighlights();
        vb.highlightVertex(bestIdx, 1.0f);

        draggedVertex = bestIdx;
        handleOriginalPos = m_OriginalVertices[draggedVertex];
        isDragging = true;

        selectVertex(draggedVertex);
    }

    Vector camDir = r2.direction;
    Vector targetPos;
    if (!intersectRayWPlane(r2, handleOriginalPos, camDir, targetPos))
        return false;

    deformWithARAP(draggedVertex, targetPos);


    return true;
}

bool intersectRayWPlane(const Ray &ray, const Vector &planePoint, const Vector &planeNormal, Vector &outIntersection) {
    float denom = planeNormal.dot(ray.direction);
    if (std::abs(denom) < 1e-6f) return false; // parallel

    float t = (planePoint - ray.origin).dot(planeNormal) / denom;
    if (t < 0) return false; // intersection behind ray

    outIntersection = ray.origin + ray.direction * t;
    return true;
}


void EigenARAPModel::finishDragging() {
    isDragging = false;
    m_HandleIndex = -1;
    m_HandleOffset = Vector(.1, 0.1, 0.1).toEigenVector();

    VertexBuffer &vb = pMeshes[0].VB;
    vb.clearHighlights();
    clearSelection();
    m_OriginalVertices = m_CurrentVertices;
    m_CellRotations.resize(m_OriginalVertices.size());

    std::vector<Eigen::Triplet<float> > lCoefficients = computeARAPWeights();

    weights_Full.resize(m_OriginalVertices.size(), m_OriginalVertices.size());
    weights_Full.setFromTriplets(lCoefficients.begin(), lCoefficients.end());

    weights_Full.makeCompressed();

    std::cout << "ARAP initialized with " << m_CurrentVertices.size() << " vertices." << std::endl;
}
