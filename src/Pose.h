#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

struct Pose;

// Joint hierarchy of a motion source: a BVH clip, mocopi's live stream or a recorded stream.
// Joints are ordered so that every parent comes before its children.
struct Skeleton {
    std::vector<std::string> names;
    std::vector<int> parents;               // -1 for a root
    std::vector<Eigen::Vector3f> offsets;   // position relative to the parent in the bind pose

    int size() const { return static_cast<int>(names.size()); }

    // Index of the joint with this name, or -1. An exact match wins; otherwise the comparison ignores
    // case and a namespace prefix ("mixamorig:LeftHand" matches "lefthand").
    int find(const std::string& name) const;

    // The bind pose: every joint at its offset, no rotations (for mocopi a T-pose).
    void bindPose(Pose& pose) const;
};

// Global transform of every joint for one frame, in the source's own axes and units.
struct Pose {
    std::vector<Eigen::Matrix3f> rotations;
    std::vector<Eigen::Vector3f> positions;

    bool empty() const { return positions.empty(); }
};

// A recorded motion: a BVH file (BvhClip) or a recorded mocopi stream (MocopiClip).
class MotionClip {
public:
    virtual ~MotionClip() = default;

    virtual const Skeleton& skeleton() const = 0;
    virtual int frameCount() const = 0;
    virtual float frameTime() const = 0;  // seconds per frame
    bool empty() const { return frameCount() == 0; }
    double duration() const { return frameCount() * static_cast<double>(frameTime()); }

    // Forward kinematics: global rotation and position of every joint at 'frame' (clamped to the
    // clip). An empty clip gives an empty pose.
    virtual void computePose(int frame, Pose& pose) const = 0;
    // The pose in which the mesh keeps its rest shape until Calibrate: a BVH clip's first frame (for
    // mocopi's a T-pose), a recorded stream's skeleton definition (a T-pose, as when it was live).
    virtual void referencePose(Pose& pose) const = 0;
};

// Anything that delivers poses over time.
class PoseSource {
public:
    virtual ~PoseSource() = default;

    virtual const Skeleton& skeleton() const = 0;
    virtual const Pose& pose() const = 0;
    // Advances by dt seconds. Returns true if pose() changed since the previous call.
    virtual bool update(float dt) = 0;
};
