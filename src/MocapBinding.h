#pragma once

#include <string>
#include <vector>

#include "BlendWeights.h"
#include "Pose.h"

class DeformableModel;

// Mirror: the mesh moves like the player's mirror image (the player's left hand moves the part on the
// left of the screen). Anatomical: the mesh is the player turned around (their left hand moves the
// mesh's own left side, which is on the right of the screen).
enum class MocapMapping { Mirror, Anatomical };

// A direction in the source's coordinates. Auto: detected from the skeleton's bind pose.
enum class SourceAxis { Auto, PosX, NegX, PosY, NegY, PosZ, NegZ };

// How a group follows its joint.
enum class GroupMode {
    Move,    // moves with the joint
    Rotate,  // moves with the joint and turns with it about the group's centre
    Aim,     // turns about its pivot to follow the direction from its start joint to its joint (for a
             // hand: the whole arm's direction), and moves with the start joint
    Swing,   // turns about its pivot as the limb (start joint -> joint) turns away from its direction in
             // the reference pose, by 'gain' of the angle, and moves with the start joint
};

// Vertices that follow one joint.
struct BindingGroup {
    std::string joint;                  // joint name in the source skeleton
    GroupMode mode = GroupMode::Rotate;
    std::vector<int> vertices;          // solver vertex ids (ascending after an edit)
    // used by aim and swing groups:
    std::string from;                   // the start joint; empty: two joints up from 'joint' (a hand's upper arm)
    std::vector<int> pivot;             // it turns about the centre of these vertices; empty: about its own centre
    float gain = 1.0f;                  // swing: the share of the limb's turn that the group makes
};

// Which vertices follow which joint, which stay locked, and how the motion is mapped onto the mesh.
// Saved as a text file. Vertex ids are solver ids (DeformableModel::restPositions() order), so the
// binding fits every deformer of the same mesh.
struct MocapBinding {
    std::string mesh;             // file name of the mesh it was made for (informational)
    int vertexCount = 0;          // solver vertex count of that mesh
    MocapMapping mapping = MocapMapping::Mirror;
    bool ignoreTurns = true;      // measure the motion in the body's own frame (turning around has no effect)
    SourceAxis up = SourceAxis::Auto;
    SourceAxis facing = SourceAxis::Auto;
    float scale = 1.0f;           // multiplier on the automatic motion scale
    std::string root = "root";    // positions are measured relative to this joint
    BlendWeights lbsWeights = BlendWeights::Bounded;  // what suits these groups; only for linear blend skinning
    std::vector<int> locked;      // solver vertex ids that never move
    std::vector<BindingGroup> groups;

    bool save(const std::string& utf8Path, std::string& error) const;
    // Leaves the binding unchanged on failure.
    bool load(const std::string& utf8Path, std::string& error);
    // Every id in range, no vertex in two groups or both locked and in a group.
    bool validate(int solverVertexCount, std::string& error) const;

    // ---- edits (solver ids; negative ids and ids >= vertexCount are ignored)
    // Each vertex is locked, in one group, or free; an edit keeps it that way.
    int addGroup(const std::string& joint, GroupMode mode);  // a new empty group; returns its index
    void removeGroup(int group);                             // its vertices become free
    void assign(int group, const std::vector<int>& ids);     // into this group, out of the others and the locked set
    void lock(const std::vector<int>& ids);                  // into the locked set, out of every group
    void release(const std::vector<int>& ids);               // free: out of the locked set and every group
    void setPivot(int group, const std::vector<int>& ids);   // the vertices whose centre an aim group turns about
    void clear();                                            // nothing locked and no groups; the settings stay
};

// The automatic binding for a mesh that stands upright (+Y) and faces +Z, like the cactus: the bottom
// 10 % is locked, and spheres around three tips follow joints: the highest point the head, the highest
// point of the outer band on each side a hand (which hand goes where depends on the mapping). The
// head group rotates with the head. A hand group aims with the arm, about the ring where its arm
// leaves the trunk (the trunk is as wide as the locked base, plus 25 %); without such a ring it
// only moves.
MocapBinding makeAutoBinding(const DeformableModel& model, const std::string& meshName, MocapMapping mapping);

// The same joint on the other side of the body ("l_hand" <-> "r_hand", "LeftHand" <-> "RightHand");
// other names are returned unchanged.
std::string otherSideJoint(const std::string& name);

// Finds a joint by name, also under common other names (mocopi "l_hand" = "LeftHand", "root" = "Hips").
int findJoint(const Skeleton& skeleton, const std::string& name);

// mocopi's 27 joints in its order: the joints to choose from when no clip is loaded.
const std::vector<std::string>& mocopiJointNames();

const char* mappingName(MocapMapping mapping);  // "mirror", "anatomical"
const char* axisName(SourceAxis axis);          // "auto", "+X", ...
const char* blendWeightsName(BlendWeights weights);  // "bounded", "harmonic"
const char* groupModeName(GroupMode mode);      // "move", "rotate", "aim"
bool parseGroupMode(const std::string& word, GroupMode& mode);
