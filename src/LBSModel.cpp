#ifdef _MSC_VER
#pragma warning(disable : 4244)  // libigl's active set method keeps a list of indices as double
#endif

#include "LBSModel.h"

#include <algorithm>
#include <cassert>  // libigl uses assert without including it
#include <chrono>
#include <iostream>

#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <igl/bbw.h>
#include <igl/harmonic.h>

namespace {

const int kWeightIterations = 100;  // of the active set method, per handle

}  // namespace

LBSModel::LBSModel(const char* modelFile, bool fitSize, Vector initScale) : DeformableModel(modelFile, fitSize, initScale) {
    std::cout << "LBSModel: " << mergedVertexCount() << " solver vertices (" << getVertexCount() << " render vertices)" << std::endl;
}

void LBSModel::setBlendWeights(BlendWeights weights) {
    if (weights == m_WeightsKind) return;
    m_WeightsKind = weights;
    m_WeightsFor.clear();  // the next solve computes them
}

void LBSModel::solve(const std::vector<int>&, const std::vector<uint8_t>&) {
    using Clock = std::chrono::steady_clock;
    const Clock::time_point t0 = Clock::now();
    const bool newHandles = m_HandleOf != m_WeightsFor;
    if (newHandles) {
        m_WeightsFor = m_HandleOf;
        if (!computeWeights()) {
            m_Weights.resize(0, 0);
            std::cerr << "LBSModel: no weights found (is every connected part of the mesh constrained?)" << std::endl;
        }
    }
    const Clock::time_point t1 = Clock::now();
    if (m_Weights.rows() > 0) {
        std::vector<Motion> motions;
        motions.reserve(m_Handles.size());
        for (const std::vector<int>& handle : m_Handles) motions.push_back(rigidMotion(handle));
        for (int i = 0; i < mergedVertexCount(); ++i) {
            if (m_HandleOf[i] >= 0) continue;  // already at its target
            Motion blended = Motion::Zero();
            for (std::size_t k = 0; k < motions.size(); ++k) blended += m_Weights(i, static_cast<Eigen::Index>(k)) * motions[k];
            const Eigen::Vector3d p = blended * m_Rest[i].toEigenVector().cast<double>().homogeneous();
            m_Cur[i] = Vector(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
        }
    }
    const Clock::time_point t2 = Clock::now();
    m_Stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
    m_Stats.iterateMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    m_Stats.refactored = newHandles;
}

bool LBSModel::computeWeights() {
    const int n = mergedVertexCount();
    m_Handles.assign(static_cast<std::size_t>(*std::max_element(m_HandleOf.begin(), m_HandleOf.end())) + 1, {});
    for (int i = 0; i < n; ++i)
        if (m_HandleOf[i] >= 0) m_Handles[static_cast<std::size_t>(m_HandleOf[i])].push_back(i);
    std::erase_if(m_Handles, [](const std::vector<int>& handle) { return handle.empty(); });

    Eigen::MatrixXd positions(n, 3);
    for (int i = 0; i < n; ++i) positions.row(i) = m_Rest[i].toEigenVector().cast<double>().transpose();
    Eigen::MatrixXi triangles(getTriangleCount(), 3);
    for (int t = 0; t < getTriangleCount(); ++t) {
        const Triangle triangle = getTriangle(t);
        triangles.row(t) << triangle.x, triangle.y, triangle.z;
    }
    // the handles' vertices with their weights: 1 for their own handle, 0 for the others
    std::size_t fixed = 0;
    for (const std::vector<int>& handle : m_Handles) fixed += handle.size();
    Eigen::VectorXi vertices(static_cast<Eigen::Index>(fixed));
    Eigen::MatrixXd values = Eigen::MatrixXd::Zero(vertices.size(), static_cast<Eigen::Index>(m_Handles.size()));
    Eigen::Index row = 0;
    for (std::size_t k = 0; k < m_Handles.size(); ++k) {
        for (int i : m_Handles[k]) {
            vertices[row] = i;
            values(row++, static_cast<Eigen::Index>(k)) = 1.0;
        }
    }

    Eigen::MatrixXd weights;
    bool found = false;
    if (m_WeightsKind == BlendWeights::Harmonic) {
        found = igl::harmonic(positions, triangles, vertices, values, 1, weights);
    } else {
        igl::BBWData settings;
        settings.active_set_params.max_iter = kWeightIterations;
        found = igl::bbw(positions, triangles, vertices, values, settings, weights);
    }
    if (!found || !weights.allFinite()) return false;
    // bounded weights were computed handle by handle: scale the weights of a vertex to a sum of 1, as in the
    // paper (harmonic ones have that sum already, and the limits only matter at very blunt triangles)
    m_Weights = weights.cwiseMax(0.0).cwiseMin(1.0);
    const Eigen::VectorXd sums = m_Weights.rowwise().sum();
    if (sums.minCoeff() <= 0.0) return false;
    m_Weights.array().colwise() /= sums.array();
    return true;
}

// The least-squares rotation and translation. The driver's targets are exact rigid images, so it finds the
// very motion they were made with; it is only approximate for handles that were bent by hand.
LBSModel::Motion LBSModel::rigidMotion(const std::vector<int>& vertices) const {
    Eigen::Vector3d from = Eigen::Vector3d::Zero(), to = from;
    for (int i : vertices) {
        from += m_Rest[i].toEigenVector().cast<double>();
        to += m_Cur[i].toEigenVector().cast<double>();
    }
    from /= static_cast<double>(vertices.size());
    to /= static_cast<double>(vertices.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (int i : vertices)
        covariance += (m_Cur[i].toEigenVector().cast<double>() - to) * (m_Rest[i].toEigenVector().cast<double>() - from).transpose();

    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Vector3d& size = svd.singularValues();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    if (size[1] > 1e-9 * size[0]) {
        Eigen::Matrix3d keepHandedness = Eigen::Matrix3d::Identity();
        keepHandedness(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 ? -1.0 : 1.0;
        rotation = svd.matrixU() * keepHandedness * svd.matrixV().transpose();
    } else if (size[0] > 0.0) {  // all on one line: the shortest turn (a single vertex does not turn at all)
        rotation = Eigen::Quaterniond::FromTwoVectors(svd.matrixV().col(0), svd.matrixU().col(0)).toRotationMatrix();
    }
    Motion motion;
    motion << rotation, to - rotation * from;
    return motion;
}
