#pragma once

#include <vector>

#include "DeformableModel.h"
#include "Vector.h"

// Shape measures of a deformed mesh, used by the evaluation (--eval), the motion-capture playback
// (--play) and the wall game without a window. They work on the solver's merged vertices, so positions
// and triangles share one index space: pass restPositions(), currentPositions() or a copy of either.

// Enclosed volume (absolute value of the signed volume of the closed triangle mesh).
double calculateMeshVolume(const DeformableModel& model, const std::vector<Vector>& positions);

// Mean |l / l_ref - 1| over the triangle edges (edges shorter than 1e-8 in 'reference' are skipped).
double calculateIsometricDistortion(const DeformableModel& model, const std::vector<Vector>& current,
                                    const std::vector<Vector>& reference);

// Mean absolute change of the triangle corner angles, in degrees.
double calculateConformalDistortion(const DeformableModel& model, const std::vector<Vector>& current,
                                    const std::vector<Vector>& reference);

// Pairs of triangles that pass through each other: an edge of one goes through the other. Triangles that
// share a vertex do not count, because they always touch. Coplanar triangles that overlap do not either.
int countSelfIntersections(const DeformableModel& model, const std::vector<Vector>& positions);

// All of them for a model's current pose, compared with its rest pose.
struct ShapeMeasures {
    double volume = 0.0;       // % of the rest volume
    double isometric = 0.0;
    double conformal = 0.0;    // degrees
    int selfIntersections = 0;
};
ShapeMeasures measureShape(const DeformableModel& model);

// Their range and mean over many poses.
struct ShapeSummary {
    int poses = 0;
    double volumeLow = 0.0, volumeHigh = 0.0;
    double isometricMean = 0.0, isometricHigh = 0.0;
    double conformalMean = 0.0, conformalHigh = 0.0;
    int crossing = 0;       // poses in which the surface passes through itself
    int mostCrossings = 0;  // the most pairs of triangles in one pose

    void add(const ShapeMeasures& shape);
    double crossingShare() const { return poses > 0 ? static_cast<double>(crossing) / poses : 0.0; }
};
