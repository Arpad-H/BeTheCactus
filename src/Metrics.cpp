#include "Metrics.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace {

using Corners = std::array<Eigen::Vector3d, 3>;

// Whether the segment from p to q meets the triangle (Moller and Trumbore's test).
bool meets(const Eigen::Vector3d& p, const Eigen::Vector3d& q, const Corners& triangle) {
    const Eigen::Vector3d along = q - p, side1 = triangle[1] - triangle[0], side2 = triangle[2] - triangle[0];
    const Eigen::Vector3d h = along.cross(side2);
    const double det = side1.dot(h);
    if (std::abs(det) <= 1e-12 * along.norm() * side1.norm() * side2.norm()) return false;  // parallel
    const Eigen::Vector3d s = p - triangle[0];
    const double u = s.dot(h) / det;
    if (u < 0.0 || u > 1.0) return false;
    const Eigen::Vector3d r = s.cross(side1);
    const double v = along.dot(r) / det;
    if (v < 0.0 || u + v > 1.0) return false;
    const double t = side2.dot(r) / det;
    return t >= 0.0 && t <= 1.0;
}

bool cross(const Corners& a, const Corners& b) {
    for (int k = 0; k < 3; ++k)
        if (meets(a[k], a[(k + 1) % 3], b) || meets(b[k], b[(k + 1) % 3], a)) return true;
    return false;
}

}  // namespace

double calculateMeshVolume(const DeformableModel& model, const std::vector<Vector>& P) {
    double totalVolume = 0.0;
    int faceCount = model.getTriangleCount();
    for (int i = 0; i < faceCount; ++i) {
        auto face = model.getTriangle(i);
        const Vector& v0 = P[face.x];
        const Vector& v1 = P[face.y];
        const Vector& v2 = P[face.z];
        totalVolume += (v0.X * (v1.Y * v2.Z - v1.Z * v2.Y) -
                        v0.Y * (v1.X * v2.Z - v1.Z * v2.X) +
                        v0.Z * (v1.X * v2.Y - v1.Y * v2.X)) / 6.0;
    }
    return std::abs(totalVolume);
}

double calculateIsometricDistortion(const DeformableModel& model, const std::vector<Vector>& current, const std::vector<Vector>& reference) {
    double totalDistortion = 0.0;
    int edgeCount = 0;
    const float epsilon = 1e-8f;

    for (int i = 0; i < model.getTriangleCount(); ++i) {
        auto f = model.getTriangle(i);
        int indices[3][2] = {{f.x, f.y}, {f.y, f.z}, {f.z, f.x}};
        for (auto& edge : indices) {
            float l_curr = (current[edge[0]] - current[edge[1]]).length();
            float l_ref  = (reference[edge[0]] - reference[edge[1]]).length();

            if (l_ref < epsilon) {
                continue;
            }

            totalDistortion += std::abs((l_curr / l_ref) - 1.0);
            edgeCount++;
        }
    }

    if (edgeCount == 0) {
        return 0.0;
    }

    return totalDistortion / edgeCount;
}

double calculateConformalDistortion(const DeformableModel& model, const std::vector<Vector>& current, const std::vector<Vector>& reference) {
    auto getAngle = [](Vector a, Vector b, Vector c) {
        Vector ab = (b - a);
        Vector ac = (c - a);
        return std::acos(std::max(-1.0f, std::min(1.0f, (ab.dot(ac)) / (ab.length() * ac.length()))));
    };

    double totalAngleDiff = 0.0;
    int angleCount = 0;
    for (int i = 0; i < model.getTriangleCount(); ++i) {
        auto f = model.getTriangle(i);
        int idx[3] = {f.x, f.y, f.z};
        for (int j = 0; j < 3; ++j) {
            float ang_curr = getAngle(current[idx[j]], current[idx[(j+1)%3]], current[idx[(j+2)%3]]);
            float ang_ref  = getAngle(reference[idx[j]], reference[idx[(j+1)%3]], reference[idx[(j+2)%3]]);
            totalAngleDiff += std::abs(ang_curr - ang_ref);
            angleCount++;
        }
    }
    // 3.14159 rather than pi: kept so the --eval output stays comparable with earlier runs
    return angleCount ? totalAngleDiff * (180.0 / 3.14159) / angleCount : 0.0;
}

int countSelfIntersections(const DeformableModel& model, const std::vector<Vector>& positions) {
    struct Face {
        Corners corners;
        Eigen::Vector3d low, high;  // its bounding box
        std::array<int, 3> ids;
    };
    std::vector<Face> faces(static_cast<std::size_t>(model.getTriangleCount()));
    if (faces.empty()) return 0;
    Eigen::Vector3d low = positions.front().toEigenVector().cast<double>(), high = low;
    for (std::size_t t = 0; t < faces.size(); ++t) {
        Face& face = faces[t];
        const DeformableModel::Triangle triangle = model.getTriangle(static_cast<int>(t));
        face.ids = { triangle.x, triangle.y, triangle.z };
        for (int k = 0; k < 3; ++k) face.corners[k] = positions[static_cast<std::size_t>(face.ids[k])].toEigenVector().cast<double>();
        face.low = face.corners[0].cwiseMin(face.corners[1]).cwiseMin(face.corners[2]);
        face.high = face.corners[0].cwiseMax(face.corners[1]).cwiseMax(face.corners[2]);
        low = low.cwiseMin(face.low);
        high = high.cwiseMax(face.high);
    }
    // sorted along the mesh's longest side: a face can only meet those that start before it ends
    Eigen::Index axis = 0;
    (high - low).maxCoeff(&axis);
    std::sort(faces.begin(), faces.end(), [axis](const Face& a, const Face& b) { return a.low[axis] < b.low[axis]; });
    int count = 0;
    for (std::size_t i = 0; i < faces.size(); ++i) {
        const Face& a = faces[i];
        for (std::size_t j = i + 1; j < faces.size() && faces[j].low[axis] <= a.high[axis]; ++j) {
            const Face& b = faces[j];
            if ((a.low.array() > b.high.array()).any() || (b.low.array() > a.high.array()).any()) continue;
            const bool neighbours = std::any_of(a.ids.begin(), a.ids.end(), [&b](int id) { return id == b.ids[0] || id == b.ids[1] || id == b.ids[2]; });
            if (!neighbours && cross(a.corners, b.corners)) ++count;
        }
    }
    return count;
}

ShapeMeasures measureShape(const DeformableModel& model) {
    const std::vector<Vector>& rest = model.restPositions();
    const std::vector<Vector>& current = model.currentPositions();
    const double restVolume = calculateMeshVolume(model, rest);
    ShapeMeasures shape;
    shape.volume = restVolume > 0.0 ? 100.0 * calculateMeshVolume(model, current) / restVolume : 0.0;
    shape.isometric = calculateIsometricDistortion(model, current, rest);
    shape.conformal = calculateConformalDistortion(model, current, rest);
    shape.selfIntersections = countSelfIntersections(model, current);
    return shape;
}

void ShapeSummary::add(const ShapeMeasures& shape) {
    volumeLow = poses == 0 ? shape.volume : std::min(volumeLow, shape.volume);
    volumeHigh = poses == 0 ? shape.volume : std::max(volumeHigh, shape.volume);
    isometricHigh = std::max(isometricHigh, shape.isometric);
    conformalHigh = std::max(conformalHigh, shape.conformal);
    mostCrossings = std::max(mostCrossings, shape.selfIntersections);
    if (shape.selfIntersections > 0) ++crossing;
    ++poses;
    isometricMean += (shape.isometric - isometricMean) / poses;
    conformalMean += (shape.conformal - conformalMean) / poses;
}
