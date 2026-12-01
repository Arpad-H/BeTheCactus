#ifndef ARAP_VISUALIZER_ARAPMODEL_H
#define ARAP_VISUALIZER_ARAPMODEL_H

#include <cassert>  // libigl's header-only sources use assert() without including it
#include <Eigen/Core>
#include <igl/arap.h>
#include <memory>
#include <vector>

#include "DeformableModel.h"

// Reference ARAP implementation using libigl (spokes energy), on the same merged mesh and
// constraints as the other variants.
class ARAPModel : public DeformableModel {
public:
    ARAPModel(const char* ModelFile, bool FitSize, Vector initScale);

protected:
    void solve(const std::vector<int>& constrained, const std::vector<uint8_t>& isConstrained) override;
    void onResetPositions() override;

private:
    std::unique_ptr<igl::ARAPData> m_arapData;
    std::vector<int> m_PrecomputedConstraints;  // constrained set m_arapData was built for

    Eigen::MatrixXd m_V;   // rest positions (n x 3)
    Eigen::MatrixXd m_U;   // deformed positions (n x 3), also the initial guess of the next solve
    Eigen::MatrixXi m_F;   // faces (m x 3)
};

#endif
