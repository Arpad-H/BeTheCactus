#pragma once

#include <chrono>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "Bvh.h"
#include "MocapBinding.h"
#include "MocopiPacket.h"
#include "Pose.h"
#include "Vector.h"

class DeformableModel;
class MocopiReceiver;

// Drives a mesh with motion capture, without a rig: each group of vertices follows one joint, the
// locked vertices stay, and ARAP deforms the rest.
//
// Positions are measured relative to the root joint and, with ignoreTurns, in the body's own frame
// (the body's turn about the up axis removed). For a group bound to joint j, per frame:
//   d  = s * C * (p_j - p0_j)              p0 = the same joint in the reference pose
//   move:   target(v) = v0 + d             v0 = rest position
//   rotate: target(v) = c + dR * (v0 - c) + d,  dR = C * (R_j * R0_j^T) * C^T, c = rest centroid of the group
//   aim:    target(v) = P + d_a + A * (v0 - P): the group turns about its pivot P so that its rest
//           direction (P to the group's centre) points along the limb, u = C * (p_j - p_a), and moves with
//           the limb's start joint a (by default two joints up from j): d_a = s * C * (p_a - p0_a).
//           A = turn(n -> u) * turn(rest direction -> n), each the shortest turn, through the limb's
//           sideways direction n (a T-pose arm), so A only flips when the limb points into the body.
//           P is the rest centre of the group's pivot vertices (or of the group).
// C turns the source's axes into the mesh's (Y up, facing +Z, the mesh's own left at +X) and mirrors
// left and right for the mirror mapping. s fits the skeleton's bind pose into the mesh's bounding box
// (the smaller of the height and width ratios), times the binding's scale.
class MocapDriver {
public:
    MocapDriver();
    ~MocapDriver();

    // ---- motion source: a clip, a BVH file or a recorded mocopi stream (.mcap, see startLiveRecording)
    // Keeps the previous clip on failure. The reference pose becomes the clip's: a BVH file's first frame,
    // a recorded stream's skeleton definition (a T-pose, as it was live).
    bool loadClip(const std::string& utf8Path, std::string& error);
    bool hasClip() const { return m_Clip && !m_Clip->empty(); }
    const MotionClip* clip() const { return m_Clip.get(); }
    const std::string& clipPath() const { return m_ClipPath; }
    BvhPlayer& player() { return m_Player; }
    const BvhPlayer& player() const { return m_Player; }

    // ---- motion source: mocopi's live stream
    // Listens on a UDP port. As soon as mocopi's skeleton definition arrives, the stream drives the mesh
    // instead of the clip, with the definition's pose (a T-pose) as the reference pose until Calibrate
    // (a different definition later starts over from its own pose). Each new frame is solved once; while
    // none arrives the mesh keeps the last pose and settles.
    bool startLive(int port, std::string& error, const std::string& address = "0.0.0.0");
    void stopLive();  // the clip drives again, from its first frame as the reference
    bool liveListening() const { return m_Receiver != nullptr; }
    bool live() const { return m_LiveReady; }  // the stream is the motion source
    const MocopiReceiver* receiver() const { return m_Receiver.get(); }
    const std::string& liveError() const { return m_LiveError; }  // why the last skeleton definition was unusable
    // Call after each buffer swap: a frame solved for this image counts as shown now.
    void framePresented();
    // Over the last 2 s of shown frames: from a frame's arrival until it was solved, and until shown (ms).
    struct LiveLatency {
        int frames = 0;
        float solvedMean = 0.0f, solvedMax = 0.0f, shownMean = 0.0f, shownMax = 0.0f;
    };
    LiveLatency liveLatency() const;
    // The newest frame that was shown: its number and the time from its arrival until then.
    struct ShownFrame {
        unsigned int frame = 0;
        float delayMs = 0.0f;
    };
    const ShownFrame& lastShown() const { return m_LastShown; }
    // Writes the stream to <base>.mcap (see MocopiReceiver) and one line per shown frame to <base>.csv.
    bool startLiveRecording(const std::string& utf8Base, std::string& error);
    void stopLiveRecording();
    bool liveRecording() const { return m_LiveLog.is_open(); }

    // ---- mesh and binding
    // Call whenever a model is loaded (also for another deformer of the same mesh). For the same mesh
    // file the binding is kept. For another mesh, the binding saved next to it (defaultBindingPath()) is
    // loaded if there is one and it fits, otherwise the automatic binding is made. If the driver is
    // active, the new model is driven right away.
    void setModel(DeformableModel* model, const std::string& meshPath);
    const MocapBinding& binding() const { return m_Binding; }
    void useAutoBinding();  // keeps the mapping and the other settings, except the LBS weights
    // The binding saved next to the mesh, otherwise the automatic one with the standard settings. Changes
    // that were not saved are lost.
    void useDefaultBinding();
    // Where the binding came from: "automatic", "loaded from <file>", "saved to <file>" or "cleared".
    const std::string& bindingOrigin() const { return m_BindingOrigin; }
    // Keeps the current binding on failure (unreadable file, made for another mesh, bad ids).
    bool loadBinding(const std::string& utf8Path, std::string& error);
    bool saveBinding(const std::string& utf8Path, std::string& error);
    std::string defaultBindingPath() const;  // next to the mesh: <name>.binding.txt
    const std::string& meshPath() const { return m_MeshPath; }
    // Drives this driver's mesh the way 'other' drives the same mesh: its binding with all edits and, if
    // both play the same clip, its reference pose. False if the meshes differ.
    bool follow(const MocapDriver& other);
    // True after any change to the binding, until it is saved, loaded or made automatically.
    bool bindingEdited() const { return m_BindingEdited; }

    // Settings; each keeps the reference pose.
    void setMapping(MocapMapping mapping);  // also moves the groups to the other side's joints (and start joints)
    void setIgnoreTurns(bool ignore);
    void setScale(float multiplier);
    void setLbsWeights(BlendWeights weights);
    void calibrate();  // the pose shown now becomes the reference pose
    // The frame calibrate() took the reference pose from; -1: the source's own (see loadClip and startLive).
    long long referenceFrame() const { return m_ReferenceFrame; }

    // ---- binding edits (the painting tools); vertex ids are render ids, as the box selection gives them
    // The joints to choose from: the motion source's, or mocopi's while there is none.
    std::vector<std::string> jointNames() const;
    int addGroup(const std::string& joint, GroupMode mode);  // a new empty group; returns its index
    void removeGroup(int group);
    void setGroupJoint(int group, const std::string& joint);
    void setGroupMode(int group, GroupMode mode);
    void setGroupFrom(int group, const std::string& joint);                // an aim or swing group's start joint; "" = automatic
    void setGroupPivot(int group, const std::vector<int>& renderIds);     // the vertices an aim or swing group turns about
    void setGroupGain(int group, float gain);                             // a swing group's share of the limb's turn
    // The start joint an aim group uses (resolved against the clip; "" without a clip).
    std::string fromJointName(int group) const;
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
    // Advances the clip (or takes the stream's newest frame) and solves once for each new pose
    // (iterationsPerFrame() iterations), so the result does not depend on the display's frame rate.
    // While paused, or while the stream sends nothing, it keeps iterating until the pose has settled.
    // Returns true if the mesh changed.
    bool update(float dt);
    // Headless playback: solves once for this pose, whether or not the driver is active.
    bool applyPose(const Pose& pose);
    // Solves for this pose until the mesh has settled, whatever pose it had before: from the rest pose, the
    // joints are led there in small steps, so that the mesh arrives as it would with a moving player.
    bool settleAt(const Pose& pose);

    // ---- state for the GUI and the playback report
    bool hasSource() const { return source() != nullptr; }  // the live stream or a clip
    long long sourceFrame() const;  // the number of the pose's frame, in the stream or in the clip
    bool ready() const { return m_Ready; }  // model, motion source and at least one driven group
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
    // The rest-pose pivot of each group (meaningful for aim groups; the group's centre if it has no pivot).
    const std::vector<Vector>& groupPivots() const { return m_GroupPivots; }
    // Bones of the last driven pose in mesh coordinates, beside the mesh: pairs of end points.
    void skeletonSegments(std::vector<Vector>& endpoints) const;

private:
    struct DrivenGroup {
        int joint = -1;
        GroupMode mode = GroupMode::Rotate;
        Eigen::Vector3f pivot = Eigen::Vector3f::Zero();  // rotate: the rest centre; aim, swing: the pivot
        std::vector<Eigen::Vector3f> rest;  // rest positions of its vertices
        // aim and swing
        int from = -1;                                         // the start joint
        Eigen::Vector3f sideways = Eigen::Vector3f::UnitX();   // n: the limb's neutral direction (mesh axes)
        Eigen::Matrix3f toSideways = Eigen::Matrix3f::Identity();  // aim: turns the rest direction to n
        float gain = 1.0f;                                     // swing: the share of the limb's turn
    };
    int fromJoint(const BindingGroup& group, int joint) const;  // an aim group's start joint in the source

    // The skeleton of the motion source: the stream's once its definition arrived, else the clip's.
    const Skeleton* source() const;
    void useSavedOrAutoBinding();  // for a newly chosen mesh
    void makeAutomaticBinding();   // the automatic binding with the current settings
    // Takes the receiver's newest skeleton definition and frame; true if there is a new frame.
    bool pollLive();
    void sourceChanged();     // a new reference pose: prepare again and start the solver from the rest pose

    void prepare();           // joints, axes, scale and groups for the current source, model and binding
    void applyConstraints();  // the binding's locked set on the active model, rest pose
    void bindingChanged(bool lockedSetChanged);  // after an edit: prepare again and re-apply
    std::vector<int> toSolverIds(const std::vector<int>& renderIds) const;
    void detectAxes(const Skeleton& skeleton, const Pose& bind);
    // Positions relative to the root and rotations, with the body's turn removed if ignoreTurns.
    void toBodyFrame(const Pose& pose, Eigen::Matrix3f& heading, std::vector<Eigen::Vector3f>& positions,
                     std::vector<Eigen::Matrix3f>& rotations) const;
    void computeTargets(const Pose& pose);
    void computeBodyTargets();  // the targets for m_BodyPositions and m_BodyRotations
    float solveStep();          // one solve towards the targets; returns the largest move of a vertex

    std::unique_ptr<MotionClip> m_Clip;
    std::string m_ClipPath;
    BvhPlayer m_Player;

    using Clock = std::chrono::steady_clock;
    std::unique_ptr<MocopiReceiver> m_Receiver;
    bool m_LiveReady = false;          // a skeleton definition arrived: the stream is the source
    int m_LiveSerial = 0;              // the receiver's definition in use
    mocopi::LiveSkeleton m_LiveSkeleton;
    std::string m_LiveError;
    mocopi::Packet m_LiveFrame;        // the newest frame taken
    Pose m_LivePose;                   // its pose (the definition's before the first frame)
    Clock::time_point m_LiveArrival{}, m_LiveSolved{};
    bool m_LiveAwaitingShow = false;   // solved, not shown yet
    struct LatencySample {
        Clock::time_point shown;
        float solvedMs = 0.0f, shownMs = 0.0f;
    };
    std::deque<LatencySample> m_Latency;
    ShownFrame m_LastShown;
    std::ofstream m_LiveLog;
    Clock::time_point m_LiveLogStart{}, m_LiveLogFlushed{};

    DeformableModel* m_Model = nullptr;
    std::string m_MeshPath;
    MocapBinding m_Binding;
    bool m_BindingEdited = false;
    std::string m_BindingOrigin = "automatic";
    std::string m_SavedBindingProblem;  // why the chosen mesh's saved binding is not used (shown as a warning)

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
    std::vector<Vector> m_GroupPivots;
    std::vector<int> m_Handles;    // solver ids of all driven vertices, group after group
    std::vector<int> m_GroupSizes; // how many of them each group has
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
    long long m_ReferenceFrame = -1;
    std::vector<Eigen::Vector3f> m_RefPositions;
    std::vector<Eigen::Matrix3f> m_RefRotations;

    // the last driven pose in the body frame
    Eigen::Matrix3f m_Heading = Eigen::Matrix3f::Identity();
    std::vector<Eigen::Vector3f> m_BodyPositions;
    std::vector<Eigen::Matrix3f> m_BodyRotations;
};
