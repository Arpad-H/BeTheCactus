#include "Metrics.h"

#include <algorithm>
#include <cmath>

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
