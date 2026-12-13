#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "BlendWeights.h"
#include "Model.h"
#include "Vector.h"

// Common base of the deformers: the ARAP variants and linear blend skinning.
//
// Render vertices that share a position (assimp splits them at normal/UV seams) are merged into
// one solver vertex. The solvers work on these merged vertices; the GUI and the evaluation pass
// raw render-vertex indices, which are mapped here, while solveWithTargets() takes merged ids.
// The base class also owns the constraint sets, so every variant interprets "Fixed" and "Movable"
// the same way, and uploads results to the GPU.
class DeformableModel : public Model {
public:
    struct Triangle { int x, y, z; };

    struct SolveStats {
        double setupMs = 0;     // building/factorizing the system (0 when a cached one was reused)
        double iterateMs = 0;   // local/global iterations
        bool refactored = false;
    };

    DeformableModel(const char* modelFile, bool fitSize, Vector initScale);
    ~DeformableModel() override = default;

    // ---- render (raw) vertices
    int getVertexCount() const { return static_cast<int>(m_RawToMerged.size()); }
    Vector getVertex(int rawIndex) const;  // current position
    Eigen::MatrixXf& getVertexPositions(); // N x 3 current positions of all render vertices

    // ---- merged (solver) mesh
    int mergedVertexCount() const { return static_cast<int>(m_Rest.size()); }
    int toMerged(int rawIndex) const { return m_RawToMerged[rawIndex]; }
    int toRaw(int mergedIndex) const { return m_MergedToRaw[mergedIndex]; }  // first render vertex of a solver vertex
    const std::vector<Vector>& restPositions() const { return m_Rest; }
    const std::vector<Vector>& currentPositions() const { return m_Cur; }
    int getTriangleCount() const { return static_cast<int>(m_Tris.size() / 3); }
    Triangle getTriangle(int t) const {
        return { static_cast<int>(m_Tris[3 * t]), static_cast<int>(m_Tris[3 * t + 1]), static_cast<int>(m_Tris[3 * t + 2]) };
    }

    // ---- constraints (raw indices in; each merged vertex is stored once)
    void setVerticesLocked(const std::vector<int>& rawIndices);   // also removes them from the movable set
    void setVerticesMovable(const std::vector<int>& rawIndices);  // locked vertices are skipped
    void deselectVertices(const std::vector<int>& rawIndices);
    void setVertexLocked(int rawIndex) { setVerticesLocked({ rawIndex }); }
    void setVertexMovable(int rawIndex) { setVerticesMovable({ rawIndex }); }
    void deselectVertex(int rawIndex) { deselectVertices({ rawIndex }); }
    void clearConstraints();
    // One raw index per constrained merged vertex (used to draw the markers).
    const std::vector<int>& getLockedIndices() const { return m_LockedRaw; }
    const std::vector<int>& getMovableIndices() const { return m_MovableRaw; }

    // ---- deformation
    void setIterations(int iterations) { m_Iterations = iterations < 1 ? 1 : iterations; }
    int iterations() const { return m_Iterations; }

    // Moves one vertex to 'target' while the locked vertices stay put. No-op if that vertex is locked.
    void deformWithARAP(int handleRawIndex, const Vector& target);

    // Continuous driving (motion capture): moves every vertex in 'mergedHandles' (solver ids, the
    // index space of restPositions()) to its own target while the locked vertices stay put, then
    // runs iterations() local/global steps starting from the current pose. Call it once per frame
    // with the same handle list: only the targets change, so the factorization is reused.
    // Locked handles are skipped. Returns false and changes nothing if the sizes differ, an id is
    // out of range or no unlocked handle is left.
    // 'groupSizes' says which handles move together as one rigid piece: the first groupSizes[0] of the
    // list, the next groupSizes[1], and so on; empty: all of them. ARAP does not need it, blending does.
    bool solveWithTargets(const std::vector<int>& mergedHandles, const std::vector<Vector>& targets,
                          const std::vector<int>& groupSizes = {});
    virtual void setBlendWeights(BlendWeights) {}  // only linear blend skinning has weights

    // Region drag (the GUI gizmo): every movable vertex follows the same offset from the position
    // it had at beginHandleDrag(); locked vertices stay put.
    void beginHandleDrag();
    void dragHandlesBy(const Vector& offset);
    void endHandleDrag();

    // Optional settling for variants that run few iterations per frame: after a region drag ends,
    // keep iterating (iterations() per call) with the final targets until no vertex moves more than
    // 1e-4 of the bounding-box diagonal or the budget (total iterations) is used up. 0 disables it.
    void setSettleBudget(int iterations) { m_SettleBudget = iterations; }
    // Call once per frame while no drag is running; returns true while the pose is still settling.
    bool settleStep();

    void resetPositions();  // back to the rest pose, keeping the constraints
    void resetVertices();   // back to the rest pose and clear all constraints ('r' in the GUI)

    const SolveStats& lastSolveStats() const { return m_Stats; }

    // Upload the current positions and matching normals to the GPU (in place, no buffer re-creation).
    void updateMesh();

protected:
    // Deform with m_Cur already holding the target position of every constrained vertex.
    // 'constrained' lists the constrained merged ids in ascending order; 'isConstrained' flags them.
    virtual void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) = 0;
    // Reset per-solve state (e.g. rotations) when the positions go back to the rest pose.
    virtual void onResetPositions() {}

    std::vector<Vector> m_Rest;          // merged rest positions
    std::vector<Vector> m_Cur;           // merged current positions
    std::vector<unsigned int> m_Tris;    // merged triangle indices, 3 per triangle
    // During solve(), what each merged vertex belongs to: -1 free, 0 the locked vertices, 1, 2, ... the
    // groups of handles that move as one piece.
    std::vector<int> m_HandleOf;
    SolveStats m_Stats;
    int m_Iterations = 1;

private:
    void mergeVertices();
    void solveWithHandles(const std::vector<int>& handlesMerged, const std::vector<Vector>& targets,
                          const std::vector<int>& groupSizes = {});
    void syncRawPositions();
    void rebuildConstraintLists();
    void computeRenderNormals();

    std::vector<int> m_RawToMerged;
    std::vector<Vector> m_RawNormals;    // normals of the render vertices for the current positions
    float m_NormalSign = 1.0f;           // +1 if the faces wind counter-clockwise w.r.t. the file's normals
    bool m_HasRenderNormals = false;
    std::vector<int> m_MergedToRaw;      // first raw index of each merged vertex
    std::vector<Vector> m_RawCur;        // current positions of the render vertices
    std::vector<uint8_t> m_Locked, m_Movable;
    std::vector<int> m_MovableMerged;    // movable merged ids, in selection order
    std::vector<int> m_LockedRaw, m_MovableRaw;
    std::vector<Vector> m_DragStart;     // positions of m_MovableMerged at beginHandleDrag()
    bool m_Dragging = false;
    bool m_HasDragged = false;           // dragHandlesBy() ran since beginHandleDrag()
    Vector m_LastOffset;
    float m_Diagonal = 0.0f;             // rest-pose bounding-box diagonal
    int m_SettleBudget = 0;              // 0 = no settling
    int m_SettleLeft = 0;                // iterations left in the current settle phase
    std::vector<int> m_SettleHandles;
    std::vector<Vector> m_SettleTargets;
    Eigen::MatrixXf m_RawRender;
};
