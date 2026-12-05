#pragma once

#include <string>
#include <vector>

#include "Pose.h"

class DeformableModel;

// Mirror: the mesh moves like the player's mirror image (the player's left hand moves the part on the
// left of the screen). Anatomical: the mesh is the player turned around (their left hand moves the
// mesh's own left side, which is on the right of the screen).
enum class MocapMapping { Mirror, Anatomical };

// A direction in the source's coordinates. Auto: detected from the skeleton's bind pose.
enum class SourceAxis { Auto, PosX, NegX, PosY, NegY, PosZ, NegZ };

// Vertices that follow one joint.
struct BindingGroup {
    std::string joint;          // joint name in the source skeleton
    bool rotate = true;         // follow the joint's rotation as well as its position
    std::vector<int> vertices;  // solver vertex ids
};

// Which vertices follow which joint, which stay locked, and how the motion is mapped onto the mesh.
// Saved as a text file. Vertex ids are solver ids (DeformableModel::restPositions() order), so the
// binding fits every ARAP variant of the same mesh.
struct MocapBinding {
    std::string mesh;             // file name of the mesh it was made for (informational)
    int vertexCount = 0;          // solver vertex count of that mesh
    MocapMapping mapping = MocapMapping::Mirror;
    bool ignoreTurns = true;      // measure the motion in the body's own frame (turning around has no effect)
    SourceAxis up = SourceAxis::Auto;
    SourceAxis facing = SourceAxis::Auto;
    float scale = 1.0f;           // multiplier on the automatic motion scale
    std::string root = "root";    // positions are measured relative to this joint
    std::vector<int> locked;      // solver vertex ids that never move
    std::vector<BindingGroup> groups;

    bool save(const std::string& utf8Path, std::string& error) const;
    // Leaves the binding unchanged on failure.
    bool load(const std::string& utf8Path, std::string& error);
    // Every id in range, no vertex in two groups or both locked and in a group.
    bool validate(int solverVertexCount, std::string& error) const;
};

// The automatic binding for a mesh that stands upright (+Y) and faces +Z: the bottom 10 % is locked,
// and spheres around three tips follow joints: the highest point the head, the highest point of the
// outer band on each side a hand (which hand goes where depends on the mapping). The head group
// rotates with the head; the hand groups only move.
MocapBinding makeAutoBinding(const DeformableModel& model, const std::string& meshName, MocapMapping mapping);

// The same joint on the other side of the body ("l_hand" <-> "r_hand", "LeftHand" <-> "RightHand");
// other names are returned unchanged.
std::string otherSideJoint(const std::string& name);

// Finds a joint by name, also under common other names (mocopi "l_hand" = "LeftHand", "root" = "Hips").
int findJoint(const Skeleton& skeleton, const std::string& name);

const char* mappingName(MocapMapping mapping);  // "mirror", "anatomical"
const char* axisName(SourceAxis axis);          // "auto", "+X", ...
