#pragma once

#include <string>
#include <vector>

#include "MocopiPacket.h"
#include "Pose.h"

// A recorded mocopi stream (a capture file, see MocopiReceiver) played like a BVH clip: the first
// skeleton definition in the file and the frames in the order they arrived (late and repeated ones
// left out, lost ones missing). The reference pose is the definition's T-pose, as it was live.
class MocopiClip : public MotionClip {
public:
    // On failure returns false and leaves the clip empty.
    bool load(const std::string& utf8Path, std::string& error);

    const Skeleton& skeleton() const override { return m_Skeleton.skeleton; }
    int frameCount() const override { return static_cast<int>(m_Frames.size()); }
    float frameTime() const override { return m_FrameTime; }  // the median time between consecutive frames
    void computePose(int frame, Pose& pose) const override;
    void referencePose(Pose& pose) const override { pose = m_Skeleton.rest; }

private:
    mocopi::LiveSkeleton m_Skeleton;
    std::vector<mocopi::Packet> m_Frames;
    float m_FrameTime = 0.02f;  // mocopi sends 50 frames per second
};
