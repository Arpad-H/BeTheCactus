#include "ARAPModel.h"

#include <chrono>
#include <iostream>

ARAPModel::ARAPModel(const char* ModelFile, bool FitSize, Vector initScale)
    : DeformableModel(ModelFile, FitSize, initScale)
{
    // Interactive defaults: libigl's iterations dominate its frame time (~11 ms per iteration on the
    // bunny), so the GUI runs 5 per frame and keeps refining after a drag ends (up to 300 more).
    // Measured on a large drag against the former 20 per frame: 4x the frame rate; the settled pose is
    // closer to the converged one on the bunny, equally close on the cactus, slightly less on the cow.
    // The evaluation sets its own iteration count (--iters).
    setIterations(5);
    setSettleBudget(300);
    if (m_Rest.empty()) return;

    const int n = mergedVertexCount();
    m_V.resize(n, 3);
    for (int i = 0; i < n; ++i) {
        m_V(i, 0) = m_Rest[i].X;
        m_V(i, 1) = m_Rest[i].Y;
        m_V(i, 2) = m_Rest[i].Z;
    }
    const int numFaces = getTriangleCount();
    m_F.resize(numFaces, 3);
    for (int f = 0; f < numFaces; ++f) {
        m_F(f, 0) = static_cast<int>(m_Tris[3 * f + 0]);
        m_F(f, 1) = static_cast<int>(m_Tris[3 * f + 1]);
        m_F(f, 2) = static_cast<int>(m_Tris[3 * f + 2]);
    }
    m_U = m_V;

    std::cout << "ARAPModel (libigl): " << n << " solver vertices (" << getVertexCount()
              << " render vertices), " << numFaces << " faces" << std::endl;
}

void ARAPModel::onResetPositions()
{
    m_U = m_V;
}

void ARAPModel::solve(const std::vector<int>& constrained, const std::vector<uint8_t>& /*isConstrained*/)
{
    using Clock = std::chrono::steady_clock;
    const int nb = static_cast<int>(constrained.size());
    Eigen::VectorXi b(nb);
    Eigen::MatrixXd bc(nb, 3);
    for (int i = 0; i < nb; ++i) {
        const int vi = constrained[i];
        b(i) = vi;
        bc(i, 0) = m_Cur[vi].X;
        bc(i, 1) = m_Cur[vi].Y;
        bc(i, 2) = m_Cur[vi].Z;
    }

    auto t0 = Clock::now();
    // The precomputation only depends on which vertices are constrained; reuse it while dragging.
    const bool refactor = !m_arapData || constrained != m_PrecomputedConstraints;
    if (refactor) {
        m_arapData = std::make_unique<igl::ARAPData>();
        m_arapData->energy = igl::ARAP_ENERGY_TYPE_SPOKES;
        const int dim = 3;
        if (!igl::arap_precomputation(m_V, m_F, dim, b, *m_arapData)) {
            std::cerr << "ARAP precomputation failed!" << std::endl;
            m_arapData.reset();
            m_PrecomputedConstraints.clear();
            return;
        }
        m_PrecomputedConstraints = constrained;
    }
    m_arapData->max_iter = m_Iterations;
    auto t1 = Clock::now();

    igl::arap_solve(bc, *m_arapData, m_U);
    auto t2 = Clock::now();

    for (int i = 0; i < mergedVertexCount(); ++i) {
        m_Cur[i].X = static_cast<float>(m_U(i, 0));
        m_Cur[i].Y = static_cast<float>(m_U(i, 1));
        m_Cur[i].Z = static_cast<float>(m_U(i, 2));
    }
    m_Stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    m_Stats.iterateMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    m_Stats.refactored = refactor;
}
