#include "Pose.h"

#include <cctype>

namespace {

// Lower case, without a namespace prefix such as "mixamorig:".
std::string normalizedName(const std::string& name) {
    const std::size_t colon = name.find_last_of(':');
    std::string out = colon == std::string::npos ? name : name.substr(colon + 1);
    for (char& c : out) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
}

}  // namespace

int Skeleton::find(const std::string& name) const {
    for (int j = 0; j < size(); ++j)
        if (names[j] == name) return j;
    const std::string wanted = normalizedName(name);
    for (int j = 0; j < size(); ++j)
        if (normalizedName(names[j]) == wanted) return j;
    return -1;
}

void Skeleton::bindPose(Pose& pose) const {
    const int n = size();
    pose.rotations.assign(n, Eigen::Matrix3f::Identity());
    pose.positions.resize(n);
    for (int j = 0; j < n; ++j)
        pose.positions[j] = parents[j] < 0 ? offsets[j] : Eigen::Vector3f(pose.positions[parents[j]] + offsets[j]);
}
