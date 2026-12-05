#pragma once

#include <vector>

#include "DeformableModel.h"
#include "Vector.h"

// Shape measures of a deformed mesh, used by the evaluation (--eval) and the motion-capture playback
// (--play). They work on the solver's merged vertices, so positions and triangles share one index
// space: pass restPositions(), currentPositions() or a copy of either.

// Enclosed volume (absolute value of the signed volume of the closed triangle mesh).
double calculateMeshVolume(const DeformableModel& model, const std::vector<Vector>& positions);

// Mean |l / l_ref - 1| over the triangle edges (edges shorter than 1e-8 in 'reference' are skipped).
double calculateIsometricDistortion(const DeformableModel& model, const std::vector<Vector>& current,
                                    const std::vector<Vector>& reference);

// Mean absolute change of the triangle corner angles, in degrees.
double calculateConformalDistortion(const DeformableModel& model, const std::vector<Vector>& current,
                                    const std::vector<Vector>& reference);
