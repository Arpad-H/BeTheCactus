#pragma once

#include <vector>

#include <Eigen/Core>

#include "DeformableModel.h"

// Linear blend skinning (LBS), the study's baseline for ARAP. It gets the same input: the targets of the
// handles, and nothing else. The handles are the groups that move as one rigid piece and the locked
// vertices. Every other vertex follows the weighted mean of their rigid motions.
//
// The weights are computed, not painted: bounded biharmonic weights (Jacobson, Baran, Popovic and Sorkine
// 2011) or harmonic weights, both on the surface and with libigl. A handle's weight is 1 on the handle
// itself, 0 on the others and between 0 and 1 elsewhere. They depend only on which vertices the handles
// hold, so they are computed once and kept until that changes.
//
// The pose depends on the targets alone: there are no iterations, and it does not matter what came before.
class LBSModel : public DeformableModel {
public:
    LBSModel(const char* modelFile, bool fitSize, Vector initScale);

    void setBlendWeights(BlendWeights weights) override;

protected:
    void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) override;

private:
    using Motion = Eigen::Matrix<double, 3, 4>;  // rotation and translation

    bool computeWeights();
    Motion rigidMotion(const std::vector<int>& vertices) const;  // from their rest positions to their current ones

    BlendWeights m_WeightsKind = BlendWeights::Bounded;
    std::vector<int> m_WeightsFor;             // the handles (m_HandleOf) the weights were computed for
    std::vector<std::vector<int>> m_Handles;   // the vertices of each handle
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> m_Weights;  // vertex x handle; empty if that failed
};
