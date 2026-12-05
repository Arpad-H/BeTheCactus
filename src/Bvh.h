#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "Pose.h"

// A motion clip read from a BVH file.
//
// Conventions:
// - Rotation channels apply in the order they are listed (R = R_first * R_second * R_third), in degrees.
// - Position channels hold the joint's whole local translation: they replace the OFFSET value of
//   their axis instead of adding to it. mocopi writes position channels for every joint, filled with
//   the OFFSET values, so adding them would double every bone.
// - End Sites are read but not kept.
class BvhClip {
public:
    // Reads a file (UTF-8 path). On failure returns false, leaves the clip empty and describes the
    // problem in 'error', with the line number where the file is malformed.
    bool load(const std::string& utf8Path, std::string& error);
    // The same for the contents of a file.
    bool parse(const std::string& text, std::string& error);

    bool empty() const { return m_Frames == 0; }
    const Skeleton& skeleton() const { return m_Skeleton; }
    int frameCount() const { return m_Frames; }
    float frameTime() const { return m_FrameTime; }  // seconds per frame
    double duration() const { return m_Frames * static_cast<double>(m_FrameTime); }

    // Forward kinematics: global rotation and position of every joint at 'frame' (clamped to the
    // clip). An empty clip gives an empty pose.
    void computePose(int frame, Pose& pose) const;

private:
    enum class Channel : unsigned char { XPosition, YPosition, ZPosition, XRotation, YRotation, ZRotation };
    struct JointData {
        Eigen::Vector3f offset = Eigen::Vector3f::Zero();
        std::vector<Channel> channels;
        int firstValue = 0;  // index of its first channel value within a frame
    };

    void clear();

    Skeleton m_Skeleton;
    std::vector<JointData> m_Joints;
    int m_ValuesPerFrame = 0;
    int m_Frames = 0;
    float m_FrameTime = 0.0f;
    std::vector<float> m_Values;  // m_Frames rows of m_ValuesPerFrame values
};

// Plays a clip with play, pause, loop and seek. Shows one clip frame at a time (no interpolation).
// The clip must outlive the player or be replaced with setClip().
class BvhPlayer : public PoseSource {
public:
    explicit BvhPlayer(const BvhClip* clip = nullptr) { setClip(clip); }

    // Starts at frame 0, paused.
    void setClip(const BvhClip* clip);
    const BvhClip* clip() const { return m_Clip; }

    const Skeleton& skeleton() const override;
    const Pose& pose() const override { return m_Pose; }
    bool update(float dt) override;

    void play() { m_Playing = m_Clip && !m_Clip->empty(); }
    void pause() { m_Playing = false; }
    bool playing() const { return m_Playing; }
    void setLoop(bool loop) { m_Loop = loop; }
    bool loop() const { return m_Loop; }

    // Jumps to a frame (clamped); the next update() reports the change.
    void seek(int frame);
    int frame() const { return m_Frame; }
    double time() const { return m_Time; }

private:
    const BvhClip* m_Clip = nullptr;
    Pose m_Pose;
    double m_Time = 0.0;  // seconds since the start of the clip
    int m_Frame = -1;
    bool m_Playing = false;
    bool m_Loop = true;
    bool m_Changed = false;  // pose changed outside update() (setClip, seek)
};
