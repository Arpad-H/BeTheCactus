#include "DeformableModel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <unordered_map>

namespace {

struct QuantizedKeyHash {
    std::size_t operator()(const std::array<int, 3>& k) const noexcept {
        std::size_t h = static_cast<std::size_t>(static_cast<unsigned int>(k[0]));
        h = h * 0x9E3779B97F4A7C15ull ^ static_cast<unsigned int>(k[1]);
        h = h * 0x9E3779B97F4A7C15ull ^ static_cast<unsigned int>(k[2]);
        return h;
    }
};

}  // namespace

DeformableModel::DeformableModel(const char* modelFile, bool fitSize, Vector initScale)
    : Model(modelFile, fitSize, initScale) {
    if (MeshCount > 0) mergeVertices();
}

// Render vertices whose positions agree after quantizing to 1e-6 become one solver vertex.
// Merged ids are assigned in order of first occurrence (same numbering as the original per-variant code).
void DeformableModel::mergeVertices() {
    const auto& vertices = pMeshes[0].VB.vertices();
    const auto& indices = pMeshes[0].IB.getIndices();
    const int n = static_cast<int>(vertices.size());
    const float epsilon = 1e-6f;

    std::unordered_map<std::array<int, 3>, int, QuantizedKeyHash> firstIndex;
    firstIndex.reserve(static_cast<std::size_t>(n));
    m_RawToMerged.resize(n);
    for (int i = 0; i < n; ++i) {
        const std::array<int, 3> key = {
            static_cast<int>(std::round(vertices[i].X / epsilon)),
            static_cast<int>(std::round(vertices[i].Y / epsilon)),
            static_cast<int>(std::round(vertices[i].Z / epsilon)),
        };
        auto [it, inserted] = firstIndex.try_emplace(key, static_cast<int>(m_Rest.size()));
        if (inserted) {
            m_Rest.push_back(vertices[i]);
            m_MergedToRaw.push_back(i);
        }
        m_RawToMerged[i] = it->second;
    }

    m_Tris.reserve(indices.size());
    for (unsigned int idx : indices) m_Tris.push_back(static_cast<unsigned int>(m_RawToMerged[idx]));

    m_Cur = m_Rest;
    m_RawCur = vertices;
    m_Locked.assign(m_Rest.size(), 0);

    Vector lo = m_Rest.empty() ? Vector(0, 0, 0) : m_Rest[0], hi = lo;
    for (const Vector& v : m_Rest) {
        lo = Vector(std::min(lo.X, v.X), std::min(lo.Y, v.Y), std::min(lo.Z, v.Z));
        hi = Vector(std::max(hi.X, v.X), std::max(hi.Y, v.Y), std::max(hi.Z, v.Z));
    }
    m_Diagonal = (hi - lo).length();
    m_Movable.assign(m_Rest.size(), 0);

    // Normals are recomputed from the deformed positions. Check once which face winding matches
    // the normals the mesh came with, so the recomputed ones point the same way.
    const auto& fileNormals = pMeshes[0].VB.normals();
    m_HasRenderNormals = !vertices.empty() && fileNormals.size() == vertices.size();
    if (m_HasRenderNormals) {
        m_RawNormals.assign(vertices.size(), Vector(0, 0, 0));
        computeRenderNormals();
        double agreement = 0.0;
        for (std::size_t i = 0; i < fileNormals.size(); ++i) agreement += m_RawNormals[i].dot(fileNormals[i]);
        if (agreement < 0.0) m_NormalSign = -1.0f;
    }
}

// Area-weighted vertex normals over the render mesh's own triangles: render vertices that assimp
// split for flat shading keep their face normal, shared (smooth) vertices get a smooth normal.
void DeformableModel::computeRenderNormals() {
    const auto& indices = pMeshes[0].IB.getIndices();
    std::fill(m_RawNormals.begin(), m_RawNormals.end(), Vector(0, 0, 0));
    for (std::size_t t = 0; t + 2 < indices.size(); t += 3) {
        const unsigned int a = indices[t], b = indices[t + 1], c = indices[t + 2];
        const Vector faceNormal = (m_RawCur[b] - m_RawCur[a]).cross(m_RawCur[c] - m_RawCur[a]);  // |n| = 2 * area
        m_RawNormals[a] += faceNormal;
        m_RawNormals[b] += faceNormal;
        m_RawNormals[c] += faceNormal;
    }
    for (Vector& n : m_RawNormals) {
        const float len = n.length();
        n = len > 0.0f ? n * (m_NormalSign / len) : Vector(0, 1, 0);
    }
}

Vector DeformableModel::getVertex(int rawIndex) const {
    if (rawIndex >= 0 && rawIndex < static_cast<int>(m_RawCur.size())) return m_RawCur[rawIndex];
    return Vector(0, 0, 0);
}

Eigen::MatrixXf& DeformableModel::getVertexPositions() {
    const int n = static_cast<int>(m_RawCur.size());
    m_RawRender.resize(n, 3);
    for (int i = 0; i < n; ++i) {
        m_RawRender(i, 0) = m_RawCur[i].X;
        m_RawRender(i, 1) = m_RawCur[i].Y;
        m_RawRender(i, 2) = m_RawCur[i].Z;
    }
    return m_RawRender;
}

// ---------------------------------------------------------------- constraints

void DeformableModel::setVerticesLocked(const std::vector<int>& rawIndices) {
    bool changed = false;
    for (int r : rawIndices) {
        if (r < 0 || r >= getVertexCount()) continue;
        const int m = m_RawToMerged[r];
        if (!m_Locked[m]) { m_Locked[m] = 1; changed = true; }
        if (m_Movable[m]) { m_Movable[m] = 0; changed = true; }
    }
    if (changed) rebuildConstraintLists();
}

void DeformableModel::setVerticesMovable(const std::vector<int>& rawIndices) {
    bool changed = false;
    for (int r : rawIndices) {
        if (r < 0 || r >= getVertexCount()) continue;
        const int m = m_RawToMerged[r];
        if (m_Locked[m] || m_Movable[m]) continue;
        m_Movable[m] = 1;
        m_MovableMerged.push_back(m);
        changed = true;
    }
    if (changed) rebuildConstraintLists();
}

void DeformableModel::deselectVertices(const std::vector<int>& rawIndices) {
    bool changed = false;
    for (int r : rawIndices) {
        if (r < 0 || r >= getVertexCount()) continue;
        const int m = m_RawToMerged[r];
        if (m_Locked[m]) { m_Locked[m] = 0; changed = true; }
        if (m_Movable[m]) { m_Movable[m] = 0; changed = true; }
    }
    if (changed) rebuildConstraintLists();
}

void DeformableModel::clearConstraints() {
    std::fill(m_Locked.begin(), m_Locked.end(), 0);
    std::fill(m_Movable.begin(), m_Movable.end(), 0);
    rebuildConstraintLists();
}

void DeformableModel::rebuildConstraintLists() {
    std::vector<int> stillMovable;
    stillMovable.reserve(m_MovableMerged.size());
    for (int m : m_MovableMerged)
        if (m_Movable[m]) stillMovable.push_back(m);
    m_MovableMerged.swap(stillMovable);

    m_MovableRaw.clear();
    for (int m : m_MovableMerged) m_MovableRaw.push_back(m_MergedToRaw[m]);
    m_LockedRaw.clear();
    for (int m = 0; m < mergedVertexCount(); ++m)
        if (m_Locked[m]) m_LockedRaw.push_back(m_MergedToRaw[m]);

    m_Dragging = false;  // a running drag snapshot no longer matches the movable set
    m_HasDragged = false;
    m_DragStart.clear();
    m_SettleLeft = 0;
}

// ---------------------------------------------------------------- deformation

void DeformableModel::deformWithARAP(int handleRawIndex, const Vector& target) {
    if (handleRawIndex < 0 || handleRawIndex >= getVertexCount()) return;
    solveWithHandles({ m_RawToMerged[handleRawIndex] }, { target });
}

bool DeformableModel::solveWithTargets(const std::vector<int>& mergedHandles, const std::vector<Vector>& targets,
                                       const std::vector<int>& groupSizes) {
    if (mergedHandles.size() != targets.size()) return false;
    std::size_t grouped = 0;
    for (int size : groupSizes) {
        if (size < 0) return false;
        grouped += static_cast<std::size_t>(size);
    }
    if (!groupSizes.empty() && grouped != mergedHandles.size()) return false;
    const int n = mergedVertexCount();
    bool anyUnlocked = false;
    for (int m : mergedHandles) {
        if (m < 0 || m >= n) return false;
        if (!m_Locked[m]) anyUnlocked = true;
    }
    if (!anyUnlocked) return false;
    m_SettleLeft = 0;  // the caller drives the pose now: drop a settle phase left from a gizmo drag
    solveWithHandles(mergedHandles, targets, groupSizes);
    return true;
}

void DeformableModel::beginHandleDrag() {
    m_DragStart.clear();
    m_DragStart.reserve(m_MovableMerged.size());
    for (int m : m_MovableMerged) m_DragStart.push_back(m_Cur[m]);
    m_Dragging = true;
    m_HasDragged = false;
    m_SettleLeft = 0;
}

void DeformableModel::dragHandlesBy(const Vector& offset) {
    if (m_MovableMerged.empty()) return;
    if (!m_Dragging || m_DragStart.size() != m_MovableMerged.size()) beginHandleDrag();
    std::vector<Vector> targets(m_MovableMerged.size());
    for (std::size_t k = 0; k < targets.size(); ++k) targets[k] = m_DragStart[k] + offset;
    solveWithHandles(m_MovableMerged, targets);
    m_HasDragged = true;
    m_LastOffset = offset;
}

void DeformableModel::endHandleDrag() {
    if (m_Dragging && m_HasDragged && m_SettleBudget > 0) {
        // keep the final targets and continue iterating in settleStep()
        m_SettleHandles = m_MovableMerged;
        m_SettleTargets.resize(m_MovableMerged.size());
        for (std::size_t k = 0; k < m_SettleTargets.size(); ++k) m_SettleTargets[k] = m_DragStart[k] + m_LastOffset;
        m_SettleLeft = m_SettleBudget;
    }
    m_Dragging = false;
    m_HasDragged = false;
    m_DragStart.clear();
}

bool DeformableModel::settleStep() {
    if (m_SettleLeft <= 0 || m_Dragging) return false;
    const std::vector<Vector> before = m_Cur;
    solveWithHandles(m_SettleHandles, m_SettleTargets);  // same constraints: no refactorization
    m_SettleLeft -= m_Iterations;
    float maxStep = 0.0f;
    for (std::size_t i = 0; i < m_Cur.size(); ++i) maxStep = std::max(maxStep, (m_Cur[i] - before[i]).length());
    if (maxStep < 1e-4f * m_Diagonal) m_SettleLeft = 0;  // converged for display purposes
    return m_SettleLeft > 0;
}

void DeformableModel::solveWithHandles(const std::vector<int>& handlesMerged, const std::vector<Vector>& targets,
                                       const std::vector<int>& groupSizes) {
    if (m_Rest.empty()) return;
    std::vector<uint8_t> isConstrained(m_Locked);
    m_HandleOf.resize(m_Rest.size());
    for (std::size_t i = 0; i < m_HandleOf.size(); ++i) m_HandleOf[i] = m_Locked[i] ? 0 : -1;
    bool anyHandle = false;
    int group = 0;
    std::size_t groupEnd = 0;  // the first handle after the group
    for (std::size_t k = 0; k < handlesMerged.size(); ++k) {
        while (k == groupEnd) {  // the next group starts here
            groupEnd += groupSizes.empty() ? handlesMerged.size() : static_cast<std::size_t>(groupSizes[group]);
            ++group;
        }
        const int h = handlesMerged[k];
        if (m_Locked[h]) continue;  // locked vertices never move
        m_Cur[h] = targets[k];
        m_HandleOf[h] = group;
        isConstrained[h] = 1;
        anyHandle = true;
    }
    if (!anyHandle) return;

    std::vector<int> constrained;
    for (int i = 0; i < mergedVertexCount(); ++i)
        if (isConstrained[i]) constrained.push_back(i);

    m_Stats = SolveStats();
    solve(constrained, isConstrained);
    syncRawPositions();
    updateMesh();
}

void DeformableModel::resetPositions() {
    m_Cur = m_Rest;
    m_Dragging = false;
    m_HasDragged = false;
    m_DragStart.clear();
    m_SettleLeft = 0;
    onResetPositions();
    syncRawPositions();
    updateMesh();
}

void DeformableModel::resetVertices() {
    clearConstraints();
    resetPositions();
}

void DeformableModel::syncRawPositions() {
    for (std::size_t i = 0; i < m_RawCur.size(); ++i) m_RawCur[i] = m_Cur[m_RawToMerged[i]];
}

// ---------------------------------------------------------------- GPU upload

void DeformableModel::updateMesh() {
    if (MeshCount == 0) return;
    if (m_HasRenderNormals) computeRenderNormals();
    pMeshes[0].VB.updatePositions(m_RawCur, m_HasRenderNormals ? &m_RawNormals : nullptr);
}
