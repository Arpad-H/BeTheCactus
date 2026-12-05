#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "Bvh.h"
#include "MocapBinding.h"
#include "Pose.h"
#include "Vector.h"

class DeformableModel;

// Drives a mesh with motion capture, without a rig: each group of vertices follows one joint, the
// locked vertices stay, and ARAP deforms the rest.
//
// Positions are measured relative to the root joint and, with ignoreTurns, in the body's own frame
// (the body's turn about the up axis removed). For a group bound to joint j, per frame:
//   d  = s * C * (p_j - p0_j)              p0 = the same joint in the reference pose
//   dR = C * (R_j * R0_j^T) * C^T          only for groups that rotate
//   target(v) = c + dR * (v0 - c) + d      c = rest centroid of the group, v0 = rest position
// C turns the source's axes into the mesh's (Y up, facing +Z, the mesh's own left at +X) and mirrors
// left and right for the mirror mapping. s fits the skeleton's bind pose into the mesh's bounding box
// (the smaller of the height and width ratios), times the binding's scale.
class MocapDriver {
public:
    MocapDriver();
    ~MocapDriver();

    // ---- motion source: a BVH clip
    // Keeps the previous clip on failure. The reference pose becomes the clip's first frame.
    bool loadClip(const std::string& utf8Path, std::string& error);
    bool hasClip() const { return m_Clip && !m_Clip->empty(); }
    const BvhClip* clip() const { return m_Clip.get(); }
    const std::string& clipPath() const { return m_ClipPath; }
    BvhPlayer& player() { return m_Player; }
    const BvhPlayer& player() const { return m_Player; }

    // ---- mesh and binding
    // Call whenever a model is loaded (also for another ARAP variant of the same mesh). The binding is
    // kept if it was made for this mesh, otherwise the automatic binding replaces it. If the driver is
    // active, the new model is driven right away.
    void setModel(DeformableModel* model, const std::string& meshPath);
    const MocapBinding& binding() const { return m_Binding; }
    void useAutoBinding();  // keeps the mapping and the other settings
    // Keeps the current binding on failure (unreadable file, made for another mesh, bad ids).
    bool loadBinding(const std::string& utf8Path, std::string& error);
    bool saveBinding(const std::string& utf8Path, std::string& error);
    std::string defaultBindingPath() const;  // next to the mesh: <name>.binding.txt
    // True after any change to the binding, until it is saved, loaded or made automatically.
    bool bindingEdited() const { return m_BindingEdited; }

    // Settings; each keeps the reference pose.
    void setMapping(MocapMapping mapping);  // also moves the hands' groups to the other side's joints
    void setIgnoreTurns(bool ignore);
    void setScale(float multiplier);
    void calibrate();  // the pose shown now becomes the reference pose

    // ---- binding edits (the painting tools); vertex ids are render ids, as the box selection gives them
    // The joints to choose from: the clip's, or mocopi's while no clip is loaded.
    std::vector<std::string> jointNames() const;
    int addGroup(const std::string& joint, GroupMode mode);  // a new empty group; returns its index
    void removeGroup(int group);
    void setGroupJoint(int group, const std::string& joint);
    void setGroupMode(int group, GroupMode mode);
    void assignVertices(int group, const std::vector<int>& renderIds);  // out of the locked set and other groups
    void lockVertices(const std::vector<int>& renderIds);                // out of every group
    void releaseVertices(const std::vector<int>& renderIds);             // out of the locked set and every group
    void clearBinding();                                                 // nothing locked, no groups

    // ---- driving
    bool active() const { return m_Active; }
    // On: the binding's locked set replaces the model's constraints and iterationsPerFrame() its
    // iteration count. Off: the model's own constraints and iteration count come back, in the rest pose.
    void setActive(bool on);
    int iterationsPerFrame() const { return m_Iterations; }
    void setIterationsPerFrame(int iterations);
    // Advances the clip and solves once for each new pose (iterationsPerFrame() iterations), so the
    // result does not depend on the display's frame rate. While paused it keeps iterating until the
    // pose has settled. Returns true if the mesh changed.
    bool update(float dt);
    // Headless playback: solves once for this pose, whether or not the driver is active.
    bool applyPose(const Pose& pose);

    // ---- state for the GUI and the playback report
    bool ready() const { return m_Ready; }  // model, clip and at least one driven group
    float autoScale() const { return m_AutoScale; }
    float motionScale() const { return m_AutoScale * m_Binding.scale; }
    const std::string& axesDescription() const { return m_AxesText; }
    const std::vector<std::string>& warnings() const { return m_Warnings; }
    // The driven vertices (solver ids) and their targets for the last driven pose.
    const std::vector<int>& handles() const { return m_Handles; }
    const std::vector<Vector>& targets() const { return m_Targets; }
    // Render vertex ids of each binding group and of the locked set (for drawing them), also without a clip.
    const std::vector<std::vector<int>>& groupRawIndices() const { return m_GroupRaw; }
    const std::vector<int>& lockedRawIndices() const { return m_LockedRaw; }
    // Bones of the last driven pose in mesh coordinates, beside the mesh: pairs of end points.
    void skeletonSegments(std::vector<Vector>& endpoints) const;

private:
    struct DrivenGroup {
        int joint = -1;
        GroupMode mode = GroupMode::Rotate;
        Eigen::Vector3f pivot = Eigen::Vector3f::Zero();
        std::vector<Eigen::Vector3f> rest;  // rest positions of its vertices
    };

    void prepare();           // joints, axes, scale and groups for the current clip, model and binding
    void applyConstraints();  // the binding's locked set on the active model, rest pose
    void bindingChanged(bool lockedSetChanged);  // after an edit: prepare again and re-apply
    std::vector<int> toSolverIds(const std::vector<int>& renderIds) const;
    void detectAxes(const Skeleton& skeleton, const Pose& bind);
    // Positions relative to the root and rotations, with the body's turn removed if ignoreTurns.
    void toBodyFrame(const Pose& pose, Eigen::Matrix3f& heading, std::vector<Eigen::Vector3f>& positions,
                     std::vector<Eigen::Matrix3f>& rotations) const;
    void computeTargets(const Pose& pose);

    std::unique_ptr<BvhClip> m_Clip;
    std::string m_ClipPath;
    BvhPlayer m_Player;

    DeformableModel* m_Model = nullptr;
    std::string m_MeshPath;
    MocapBinding m_Binding;
    bool m_BindingEdited = false;

    bool m_Active = false;
    int m_Iterations = 10;
    int m_SavedIterations = 1;
    std::vector<int> m_SavedLocked, m_SavedMovable;  // the model's own constraints (raw ids)
    bool m_NeedsSolve = false;  // solve for the current pose even if the clip did not move
    int m_SettleLeft = 0;       // iterations left for settling while paused

    // prepared by prepare()
    bool m_Ready = false;
    std::vector<DrivenGroup> m_Groups;
    std::vector<std::vector<int>> m_GroupRaw;
    std::vector<int> m_LockedRaw;
    std::vector<int> m_Handles;    // solver ids of all driven vertices, group after group
    std::vector<Vector> m_Targets;
    int m_Root = 0;
    Eigen::Vector3f m_Up = Eigen::Vector3f::UnitY();
    Eigen::Vector3f m_Forward = Eigen::Vector3f::UnitZ();
    Eigen::Matrix3f m_C = Eigen::Matrix3f::Identity();
    float m_AutoScale = 1.0f;
    float m_Diagonal = 1.0f;
    Eigen::Vector3f m_DisplayAnchor = Eigen::Vector3f::Zero();
    std::string m_AxesText;
    std::vector<std::string> m_Warnings;

    // reference pose: as delivered, and in the body frame
    Pose m_ReferencePose;
    std::vector<Eigen::Vector3f> m_RefPositions;
    std::vector<Eigen::Matrix3f> m_RefRotations;

    // the last driven pose in the body frame
    Eigen::Matrix3f m_Heading = Eigen::Matrix3f::Identity();
    std::vector<Eigen::Vector3f> m_BodyPositions;
    std::vector<Eigen::Matrix3f> m_BodyRotations;
};
