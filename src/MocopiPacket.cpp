#include "MocopiPacket.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <map>

#include "MocapBinding.h"

namespace mocopi {
namespace {

const int kMaxBoneId = 4095;  // mocopi uses 0-26; anything far beyond is a damaged packet

struct Box {
    std::string tag;
    const unsigned char* data = nullptr;
    std::size_t size = 0;
};

std::uint32_t readU32(const unsigned char* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

std::uint64_t readU64(const unsigned char* p) {
    return static_cast<std::uint64_t>(readU32(p)) | (static_cast<std::uint64_t>(readU32(p + 4)) << 32);
}

// Bytes from the network as text for a message: unprintable characters become '?'.
std::string printable(const unsigned char* p, std::size_t size) {
    std::string text(reinterpret_cast<const char*>(p), size);
    for (char& c : text)
        if (static_cast<unsigned char>(c) < 0x20 || static_cast<unsigned char>(c) > 0x7e) c = '?';
    return text;
}

// Splits a payload into its boxes. False if they do not fill it exactly.
bool splitBoxes(const unsigned char* data, std::size_t size, std::vector<Box>& boxes, std::string& error) {
    boxes.clear();
    std::size_t at = 0;
    while (at < size) {
        if (size - at < 8) {
            error = "a box header is cut off after byte " + std::to_string(at);
            return false;
        }
        const std::uint32_t length = readU32(data + at);
        Box box;
        box.tag = printable(data + at + 4, 4);
        if (length > size - at - 8) {
            error = "box '" + box.tag + "' claims " + std::to_string(length) + " bytes, but " +
                    std::to_string(size - at - 8) + " are left";
            return false;
        }
        box.data = data + at + 8;
        box.size = length;
        boxes.push_back(box);
        at += 8 + static_cast<std::size_t>(length);
    }
    return true;
}

const Box* findBox(const std::vector<Box>& boxes, const char* tag) {
    for (const Box& box : boxes)
        if (box.tag == tag) return &box;
    return nullptr;
}

// A little-endian integer of 1, 2, 4 or 8 bytes; 2- and 4-byte values are signed (Sony writes shorts and ints).
bool readInteger(const Box& box, long long& value) {
    switch (box.size) {
        case 1: value = box.data[0]; return true;
        case 2: value = static_cast<std::int16_t>(box.data[0] | (box.data[1] << 8)); return true;
        case 4: value = static_cast<std::int32_t>(readU32(box.data)); return true;
        case 8: value = static_cast<long long>(readU64(box.data)); return true;
        default: return false;
    }
}

bool readTransform(const Box& box, Bone& bone, std::string& error) {
    if (box.size != 28) {
        error = "bone " + std::to_string(bone.id) + ": tran has " + std::to_string(box.size) + " bytes instead of 28";
        return false;
    }
    float v[7];
    for (int k = 0; k < 7; ++k) {
        v[k] = std::bit_cast<float>(readU32(box.data + 4 * k));
        if (!std::isfinite(v[k])) {
            error = "bone " + std::to_string(bone.id) + ": tran holds a value that is not a number";
            return false;
        }
    }
    Eigen::Quaternionf rotation(v[3], v[0], v[1], v[2]);  // w, x, y, z
    if (rotation.norm() < 1e-3f) {
        error = "bone " + std::to_string(bone.id) + ": its rotation is not a rotation (a zero quaternion)";
        return false;
    }
    rotation.normalize();
    bone.rotation = rotation;
    bone.position = Eigen::Vector3f(v[4], v[5], v[6]);
    return true;
}

// bndt (bnid, pbid, tran) or btdt (bnid, tran)
bool readBone(const Box& box, bool withParent, Bone& bone, std::string& error) {
    std::vector<Box> fields;
    if (!splitBoxes(box.data, box.size, fields, error)) return false;
    long long value = 0;
    const Box* id = findBox(fields, "bnid");
    if (!id || !readInteger(*id, value)) {
        error = "a bone without a bone id (bnid)";
        return false;
    }
    if (value < 0 || value > kMaxBoneId) {
        error = "bone id " + std::to_string(value) + " is out of range";
        return false;
    }
    bone.id = static_cast<int>(value);
    if (withParent) {
        const Box* parent = findBox(fields, "pbid");
        if (!parent || !readInteger(*parent, value)) {
            error = "bone " + std::to_string(bone.id) + " has no parent id (pbid)";
            return false;
        }
        bone.parent = value < 0 || value > kMaxBoneId ? -1 : static_cast<int>(value);
    }
    const Box* transform = findBox(fields, "tran");
    if (!transform) {
        error = "bone " + std::to_string(bone.id) + " has no transform (tran)";
        return false;
    }
    return readTransform(*transform, bone, error);
}

bool readBones(const Box& list, const char* boneTag, bool withParent, std::vector<Bone>& bones, std::string& error) {
    std::vector<Box> items;
    if (!splitBoxes(list.data, list.size, items, error)) return false;
    for (const Box& item : items) {
        if (item.tag != boneTag) continue;
        Bone bone;
        if (!readBone(item, withParent, bone, error)) return false;
        bones.push_back(bone);
    }
    if (bones.empty()) {
        error = list.tag + " holds no bones";
        return false;
    }
    return true;
}

bool isContainer(const std::string& tag) {
    for (const char* known : {"head", "sndf", "skdf", "bons", "bndt", "fram", "btrs", "btdt"})
        if (tag == known) return true;
    return false;
}

std::string describe(const unsigned char* data, std::size_t size, int depth) {
    std::vector<Box> boxes;
    std::string error;
    if (!splitBoxes(data, size, boxes, error)) return "<" + error + ">";
    auto one = [&](const Box& box) {
        if (isContainer(box.tag) && depth < 8) return box.tag + "[" + describe(box.data, box.size, depth + 1) + "]";
        return box.tag + ":" + std::to_string(box.size);
    };
    std::string out;
    for (std::size_t i = 0; i < boxes.size();) {  // runs of identical boxes as "<count> x <box>"
        const std::string text = one(boxes[i]);
        std::size_t j = i + 1;
        while (j < boxes.size() && one(boxes[j]) == text) ++j;
        if (!out.empty()) out += ' ';
        if (j - i > 1) out += std::to_string(j - i) + " x ";
        out += text;
        i = j;
    }
    return out;
}

void forwardKinematics(const std::vector<int>& parents, const std::vector<Eigen::Quaternionf>& rotations,
                       const std::vector<Eigen::Vector3f>& positions, Pose& pose) {
    const std::size_t n = parents.size();
    pose.rotations.resize(n);
    pose.positions.resize(n);
    for (std::size_t j = 0; j < n; ++j) {
        const Eigen::Matrix3f local = rotations[j].toRotationMatrix();
        const int parent = parents[j];
        if (parent < 0) {
            pose.rotations[j] = local;
            pose.positions[j] = positions[j];
        } else {
            pose.rotations[j] = pose.rotations[parent] * local;
            pose.positions[j] = pose.positions[parent] + pose.rotations[parent] * positions[j];
        }
    }
}

}  // namespace

float Packet::time() const { return std::bit_cast<float>(timeBits); }

bool parsePacket(const unsigned char* data, std::size_t size, Packet& packet, std::string& error) {
    packet = Packet();
    std::vector<Box> top;
    if (!splitBoxes(data, size, top, error)) return false;
    const Box* head = findBox(top, "head");
    if (!head) {
        error = top.empty() ? "an empty datagram" : "no head box (the first box is '" + top.front().tag + "')";
        return false;
    }
    std::vector<Box> headFields;
    if (!splitBoxes(head->data, head->size, headFields, error)) {
        error = "head: " + error;
        return false;
    }
    const Box* type = findBox(headFields, "ftyp");
    if (!type) {
        error = "the head has no format type (ftyp)";
        return false;
    }
    std::size_t typeSize = type->size;
    while (typeSize > 0 && type->data[typeSize - 1] == 0) --typeSize;  // a C string's terminator
    const std::string format = printable(type->data, std::min<std::size_t>(typeSize, 40));
    if (format != "sony motion format") {
        error = "format '" + format + "' instead of 'sony motion format'";
        return false;
    }
    long long value = 0;
    if (const Box* version = findBox(headFields, "vrsn"); version && readInteger(*version, value))
        packet.version = static_cast<int>(value);

    std::vector<Box> fields;
    if (const Box* skdf = findBox(top, "skdf")) {
        packet.kind = Packet::Kind::Skeleton;
        if (!splitBoxes(skdf->data, skdf->size, fields, error)) {
            error = "skdf: " + error;
            return false;
        }
        const Box* bones = findBox(fields, "bons");
        if (!bones) {
            error = "the skeleton has no bone list (bons)";
            return false;
        }
        return readBones(*bones, "bndt", true, packet.bones, error);
    }
    if (const Box* fram = findBox(top, "fram")) {
        packet.kind = Packet::Kind::Frame;
        if (!splitBoxes(fram->data, fram->size, fields, error)) {
            error = "fram: " + error;
            return false;
        }
        const Box* number = findBox(fields, "fnum");
        if (!number || !readInteger(*number, value)) {
            error = "the frame has no frame number (fnum)";
            return false;
        }
        packet.frame = static_cast<std::uint32_t>(value);
        if (const Box* time = findBox(fields, "time"); time && time->size == 4) packet.timeBits = readU32(time->data);
        if (const Box* utc = findBox(fields, "uttm"); utc && utc->size == 8) {
            packet.hasUtc = true;
            packet.utc = std::bit_cast<double>(readU64(utc->data));
        }
        const Box* bones = findBox(fields, "btrs");
        if (!bones) {
            error = "the frame has no bone list (btrs)";
            return false;
        }
        return readBones(*bones, "btdt", false, packet.bones, error);
    }
    error = "neither a skeleton (skdf) nor a frame (fram)";
    return false;
}

std::string describeBoxes(const unsigned char* data, std::size_t size) { return describe(data, size, 0); }

// ---------------------------------------------------------------- skeleton

int LiveSkeleton::jointOf(int boneId) const {
    for (std::size_t j = 0; j < boneIds.size(); ++j)
        if (boneIds[j] == boneId) return static_cast<int>(j);
    return -1;
}

bool makeSkeleton(const Packet& definition, LiveSkeleton& out, std::string& error) {
    out = LiveSkeleton();
    if (definition.kind != Packet::Kind::Skeleton || definition.bones.empty()) {
        error = "not a skeleton definition";
        return false;
    }
    const std::vector<Bone>& bones = definition.bones;
    const int n = static_cast<int>(bones.size());
    std::map<int, int> byId;  // bone id -> index in 'bones'
    for (int i = 0; i < n; ++i)
        if (!byId.emplace(bones[i].id, i).second) {
            error = "bone " + std::to_string(bones[i].id) + " appears twice";
            return false;
        }
    auto parentId = [](const Bone& bone) { return bone.parent == bone.id ? -1 : bone.parent; };
    for (const Bone& bone : bones)
        if (parentId(bone) >= 0 && byId.count(parentId(bone)) == 0) {
            error = "bone " + std::to_string(bone.id) + " has parent " + std::to_string(bone.parent) +
                    ", which the skeleton does not contain";
            return false;
        }

    // parents first: passes over the bones in id order (one pass for mocopi, whose parents have lower ids)
    std::vector<int> jointOfIndex(n, -1);
    std::vector<int> order;
    for (bool progress = true; progress && static_cast<int>(order.size()) < n;) {
        progress = false;
        for (const auto& [id, i] : byId) {
            if (jointOfIndex[i] >= 0) continue;
            const int parent = parentId(bones[i]);
            if (parent >= 0 && jointOfIndex[byId.at(parent)] < 0) continue;
            jointOfIndex[i] = static_cast<int>(order.size());
            order.push_back(i);
            progress = true;
        }
    }
    if (static_cast<int>(order.size()) < n) {
        error = "the bones' parents form a loop";
        return false;
    }

    const std::vector<std::string>& names = mocopiJointNames();
    Skeleton& skeleton = out.skeleton;
    for (int i : order) {
        const Bone& bone = bones[i];
        skeleton.names.push_back(bone.id < static_cast<int>(names.size()) ? names[bone.id] : "bone_" + std::to_string(bone.id));
        const int parent = parentId(bone);
        skeleton.parents.push_back(parent < 0 ? -1 : jointOfIndex[byId.at(parent)]);
        out.boneIds.push_back(bone.id);
        out.restRotations.push_back(bone.rotation);
        out.restPositions.push_back(bone.position);
    }
    // the definition's pose, and offsets that give its positions without rotations (Skeleton::bindPose)
    forwardKinematics(skeleton.parents, out.restRotations, out.restPositions, out.rest);
    skeleton.offsets.resize(n);
    for (int j = 0; j < n; ++j) {
        const int parent = skeleton.parents[j];
        skeleton.offsets[j] = parent < 0 ? out.rest.positions[j]
                                         : Eigen::Vector3f(out.rest.positions[j] - out.rest.positions[parent]);
    }
    return true;
}

void computePose(const LiveSkeleton& skeleton, const Packet& frame, Pose& pose) {
    std::vector<Eigen::Quaternionf> rotations = skeleton.restRotations;
    std::vector<Eigen::Vector3f> positions = skeleton.restPositions;
    for (const Bone& bone : frame.bones) {
        const int j = skeleton.jointOf(bone.id);
        if (j < 0) continue;
        rotations[j] = bone.rotation;
        positions[j] = bone.position;
    }
    forwardKinematics(skeleton.skeleton.parents, rotations, positions, pose);
}

bool sameSkeleton(const Packet& a, const Packet& b) {
    if (a.kind != Packet::Kind::Skeleton || b.kind != Packet::Kind::Skeleton || a.bones.size() != b.bones.size())
        return false;
    for (std::size_t i = 0; i < a.bones.size(); ++i) {
        const Bone& x = a.bones[i];
        const Bone& y = b.bones[i];
        if (x.id != y.id || x.parent != y.parent) return false;
        if (!x.rotation.coeffs().isApprox(y.rotation.coeffs(), 1e-6f) && !x.rotation.coeffs().isApprox(-y.rotation.coeffs(), 1e-6f))
            return false;
        if ((x.position - y.position).norm() > 1e-6f * (1.0f + x.position.norm())) return false;
    }
    return true;
}

}  // namespace mocopi
