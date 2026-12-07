#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "Pose.h"

// mocopi's live stream ("mocopi (UDP)" in the mocopi app and in BVH Sender): one packet per UDP
// datagram, in Sony's "sony motion format", version 1. Sony documents only the transport; this layout
// follows Sony's serializer (github.com/sony/mocopi-motion-serializer) and community notes
// (github.com/seagetch/mcp-receiver, doc/Protocol.md):
//   box    = payload size (int32) | 4-letter tag | payload          little endian; boxes nest
//   packet = head{ftyp "sony motion format", vrsn 1} sndf{ipad, rcvp} then skdf or fram
//   skdf   = bons{ bndt{bnid int16, pbid int16, tran} per bone }    the skeleton, sent every few seconds
//   fram   = fnum int32, time float32, uttm float64, tmcd, btrs{ btdt{bnid int16, tran} per bone }
//   tran   = 7 float32: rotation quaternion x, y, z, w, then position x, y, z, both relative to the
//            parent bone (the root's are global)
// Boxes are found by their tag, so missing optional boxes (uttm, tmcd) and unknown ones do no harm.
// Sony does not state the axes or units; see MocapDriver for how the axes are detected.
namespace mocopi {

struct Bone {
    int id = -1;
    int parent = -1;  // skeleton definitions only; -1 (or the bone's own id) for the root
    Eigen::Quaternionf rotation = Eigen::Quaternionf::Identity();  // relative to the parent
    Eigen::Vector3f position = Eigen::Vector3f::Zero();            // relative to the parent
};

struct Packet {
    enum class Kind { Skeleton, Frame };
    Kind kind = Kind::Frame;
    int version = 0;              // vrsn
    // frames only
    std::uint32_t frame = 0;      // fnum
    std::uint32_t timeBits = 0;   // time as sent: Sony's serializer writes a float32, older notes say an integer
    bool hasUtc = false;
    double utc = 0.0;             // uttm, if sent
    std::vector<Bone> bones;

    float time() const;           // timeBits read as a float32
};

// Reads one datagram. Returns false and describes the problem if it is not a packet of this format.
bool parsePacket(const unsigned char* data, std::size_t size, Packet& packet, std::string& error);

// The box structure of a datagram for diagnostics, for example
// "head[ftyp:18 vrsn:1] sndf[ipad:8 rcvp:2] fram[fnum:4 time:4 btrs[27 x btdt[bnid:2 tran:28]]]".
std::string describeBoxes(const unsigned char* data, std::size_t size);

// The joint hierarchy of a skeleton definition, for the motion-capture driver.
struct LiveSkeleton {
    // Joints ordered parents first, named after mocopi's joints by bone id ("bone_<id>" for ids mocopi
    // does not have). The offsets give the definition's pose (mocopi: a T-pose) with bindPose().
    Skeleton skeleton;
    std::vector<int> boneIds;  // the bone id of each joint
    Pose rest;                 // the definition's pose, with its rotations
    std::vector<Eigen::Quaternionf> restRotations;  // local, per joint
    std::vector<Eigen::Vector3f> restPositions;     // local, per joint

    int jointOf(int boneId) const;  // -1 if the skeleton has no such bone
};

// Returns false if the definition has no bones, a bone twice, a parent it does not contain, or a loop.
bool makeSkeleton(const Packet& definition, LiveSkeleton& skeleton, std::string& error);

// Forward kinematics of a frame: the global rotation and position of every joint of the skeleton, in
// the stream's own axes and units. Bones the frame does not carry keep their rest transform.
void computePose(const LiveSkeleton& skeleton, const Packet& frame, Pose& pose);

// True if two skeleton definitions have the same bones, parents and rest transforms.
bool sameSkeleton(const Packet& a, const Packet& b);

}  // namespace mocopi
