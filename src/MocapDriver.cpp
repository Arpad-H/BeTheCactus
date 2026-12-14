#include "MocapDriver.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <system_error>
#include <utility>

#include <Eigen/Geometry>

#include "AssetPath.h"
#include "DeformableModel.h"
#include "MocopiClip.h"
#include "MocopiReceiver.h"

namespace {

const int kSettleBudget = 300;         // iterations spent settling a paused pose
const float kSettleTolerance = 1e-4f;  // settled: no vertex moved more than this fraction of the diagonal
const auto kLiveStall = std::chrono::milliseconds(100);  // no frame for this long: the stream pauses, the mesh settles
const auto kLatencyWindow = std::chrono::seconds(2);
const int kLeadSteps = 20;             // settleAt(): steps from the reference pose to the wanted one

Eigen::Vector3f axisVector(SourceAxis axis) {
    switch (axis) {
        case SourceAxis::PosX: return Eigen::Vector3f::UnitX();
        case SourceAxis::NegX: return -Eigen::Vector3f::UnitX();
        case SourceAxis::PosY: return Eigen::Vector3f::UnitY();
        case SourceAxis::NegY: return -Eigen::Vector3f::UnitY();
        case SourceAxis::PosZ: return Eigen::Vector3f::UnitZ();
        case SourceAxis::NegZ: return -Eigen::Vector3f::UnitZ();
        default: return Eigen::Vector3f::Zero();
    }
}

// The signed coordinate axis closest to a non-zero vector.
Eigen::Vector3f snapToAxis(const Eigen::Vector3f& v) {
    Eigen::Index k = 0;
    v.cwiseAbs().maxCoeff(&k);
    Eigen::Vector3f axis = Eigen::Vector3f::Zero();
    axis[k] = v[k] < 0.0f ? -1.0f : 1.0f;
    return axis;
}

std::string axisLabel(const Eigen::Vector3f& axis) {
    Eigen::Index k = 0;
    axis.cwiseAbs().maxCoeff(&k);
    return std::string(axis[k] < 0.0f ? "-" : "+") + "XYZ"[k];
}

Vector toVector(const Eigen::Vector3f& v) { return Vector(v.x(), v.y(), v.z()); }

std::string fileName(const std::string& utf8Path) { return pathToUtf8(utf8ToPath(utf8Path).filename()); }

}  // namespace

MocapDriver::MocapDriver() = default;
MocapDriver::~MocapDriver() = default;

// ---------------------------------------------------------------- source

bool MocapDriver::loadClip(const std::string& utf8Path, std::string& error) {
    std::string extension = pathToUtf8(utf8ToPath(utf8Path).extension());
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    std::unique_ptr<MotionClip> clip;
    if (extension == ".mcap") {
        auto recorded = std::make_unique<MocopiClip>();
        if (!recorded->load(utf8Path, error)) return false;
        clip = std::move(recorded);
    } else {
        auto bvh = std::make_unique<BvhClip>();
        if (!bvh->load(utf8Path, error)) return false;
        clip = std::move(bvh);
    }
    m_Player.setClip(clip.get());
    m_Clip = std::move(clip);
    m_ClipPath = utf8Path;
    if (m_LiveReady) return true;  // the stream stays the source; the clip drives once it stops
    m_Clip->referencePose(m_ReferencePose);
    m_ReferenceFrame = -1;
    sourceChanged();
    return true;
}

const Skeleton* MocapDriver::source() const {
    if (m_LiveReady) return &m_LiveSkeleton.skeleton;
    return hasClip() ? &m_Clip->skeleton() : nullptr;
}

long long MocapDriver::sourceFrame() const {
    return m_LiveReady ? static_cast<long long>(m_LiveFrame.frame) : static_cast<long long>(m_Player.frame());
}

void MocapDriver::sourceChanged() {
    prepare();
    if (m_Active && m_Model) m_Model->resetPositions();
    m_NeedsSolve = true;
}

// ---------------------------------------------------------------- live stream

bool MocapDriver::startLive(int port, std::string& error, const std::string& address) {
    stopLive();
    auto receiver = std::make_unique<MocopiReceiver>();
    if (!receiver->start(port, error, address)) return false;
    m_Receiver = std::move(receiver);
    m_LiveError.clear();
    return true;
}

void MocapDriver::stopLive() {
    stopLiveRecording();
    m_Receiver.reset();  // joins its thread
    m_LiveSerial = 0;
    m_LiveAwaitingShow = false;
    m_Latency.clear();
    if (!m_LiveReady) return;
    m_LiveReady = false;
    m_LiveFrame = mocopi::Packet();
    m_LivePose = Pose();
    m_ReferencePose = Pose();  // prepare() takes the clip's first frame
    m_ReferenceFrame = -1;
    m_LastShown = ShownFrame();
    sourceChanged();
}

bool MocapDriver::pollLive() {
    const int serial = m_Receiver->skeletonSerial();
    if (serial != m_LiveSerial) {
        m_LiveSerial = serial;
        mocopi::LiveSkeleton skeleton;
        if (mocopi::makeSkeleton(m_Receiver->skeleton(), skeleton, m_LiveError)) {
            m_LiveError.clear();
            m_LiveSkeleton = std::move(skeleton);
            m_LiveReady = true;
            m_Player.pause();
            m_LivePose = m_LiveSkeleton.rest;
            m_ReferencePose = m_LiveSkeleton.rest;
            m_ReferenceFrame = -1;
            sourceChanged();
        }
    }
    if (!m_LiveReady) return false;
    Clock::time_point arrival;
    if (!m_Receiver->takeFrame(m_LiveFrame, arrival)) return false;
    mocopi::computePose(m_LiveSkeleton, m_LiveFrame, m_LivePose);
    m_LiveArrival = arrival;
    return true;
}

void MocapDriver::framePresented() {
    if (!m_LiveAwaitingShow) return;
    m_LiveAwaitingShow = false;
    const Clock::time_point now = Clock::now();
    LatencySample sample;
    sample.shown = now;
    sample.solvedMs = std::chrono::duration<float, std::milli>(m_LiveSolved - m_LiveArrival).count();
    sample.shownMs = std::chrono::duration<float, std::milli>(now - m_LiveArrival).count();
    m_Latency.push_back(sample);
    m_LastShown.frame = m_LiveFrame.frame;
    m_LastShown.delayMs = sample.shownMs;
    while (now - m_Latency.front().shown > kLatencyWindow) m_Latency.pop_front();
    if (m_LiveLog.is_open()) {
        const DeformableModel::SolveStats& solve = m_Model->lastSolveStats();
        char line[128];
        std::snprintf(line, sizeof line, "%u,%.4f,%.3f,%.3f,%.3f\n", m_LiveFrame.frame,
                      std::chrono::duration<double>(m_LiveArrival - m_LiveLogStart).count(), sample.solvedMs, sample.shownMs,
                      solve.setupMs + solve.iterateMs);
        m_LiveLog << line;
        if (now - m_LiveLogFlushed > std::chrono::seconds(1)) {  // little is lost if the program is killed
            m_LiveLog.flush();
            m_LiveLogFlushed = now;
        }
    }
}

MocapDriver::LiveLatency MocapDriver::liveLatency() const {
    LiveLatency latency;
    const Clock::time_point now = Clock::now();
    for (const LatencySample& sample : m_Latency) {
        if (now - sample.shown > kLatencyWindow) continue;
        ++latency.frames;
        latency.solvedMean += sample.solvedMs;
        latency.shownMean += sample.shownMs;
        latency.solvedMax = std::max(latency.solvedMax, sample.solvedMs);
        latency.shownMax = std::max(latency.shownMax, sample.shownMs);
    }
    if (latency.frames > 0) {
        latency.solvedMean /= static_cast<float>(latency.frames);
        latency.shownMean /= static_cast<float>(latency.frames);
    }
    return latency;
}

bool MocapDriver::startLiveRecording(const std::string& utf8Base, std::string& error) {
    stopLiveRecording();
    if (!m_Receiver) {
        error = "not listening";
        return false;
    }
    if (!m_Receiver->startCapture(utf8Base + ".mcap", error)) return false;
    m_LiveLog.clear();
    m_LiveLog.open(utf8ToPath(utf8Base + ".csv"), std::ios::binary | std::ios::trunc);
    if (!m_LiveLog) {
        m_Receiver->stopCapture();
        error = "cannot write " + utf8Base + ".csv";
        return false;
    }
    // per shown frame: its number, arrival (seconds into the capture), arrival to solved and to shown, the solve itself
    m_LiveLog << "frame,arrival_s,solved_ms,shown_ms,solve_ms\n";
    m_LiveLogStart = m_Receiver->captureStart();
    return true;
}

void MocapDriver::stopLiveRecording() {
    if (m_Receiver) m_Receiver->stopCapture();
    if (m_LiveLog.is_open()) m_LiveLog.close();
}

// ---------------------------------------------------------------- model and binding

void MocapDriver::setModel(DeformableModel* model, const std::string& meshPath) {
    const bool wasActive = m_Active;
    m_Active = false;  // the saved constraints belonged to the previous model
    const bool otherMesh = meshPath != m_MeshPath;
    m_Model = model;
    m_MeshPath = meshPath;
    if (m_Model && (otherMesh || m_Binding.vertexCount != m_Model->mergedVertexCount()))
        useSavedOrAutoBinding();
    else
        prepare();
    if (wasActive && m_Model) setActive(true);
}

void MocapDriver::useSavedOrAutoBinding() {
    m_SavedBindingProblem.clear();
    const std::string saved = defaultBindingPath();
    std::error_code ec;
    if (std::filesystem::is_regular_file(utf8ToPath(saved), ec)) {
        std::string error;
        if (loadBinding(saved, error)) return;
        m_SavedBindingProblem = "The saved binding " + fileName(saved) + " cannot be used (" + error +
                                "); the automatic binding is used instead.";
    }
    makeAutomaticBinding();
}

void MocapDriver::useDefaultBinding() {
    m_Binding = MocapBinding();  // the automatic binding takes its settings from the one before
    useSavedOrAutoBinding();
}

void MocapDriver::useAutoBinding() {
    m_SavedBindingProblem.clear();
    makeAutomaticBinding();
}

void MocapDriver::makeAutomaticBinding() {
    if (!m_Model) return;
    MocapBinding binding = makeAutoBinding(*m_Model, fileName(m_MeshPath), m_Binding.mapping);
    binding.ignoreTurns = m_Binding.ignoreTurns;
    binding.up = m_Binding.up;
    binding.facing = m_Binding.facing;
    binding.scale = m_Binding.scale;
    binding.root = m_Binding.root;
    m_Binding = std::move(binding);
    m_BindingEdited = false;
    m_BindingOrigin = "automatic";
    prepare();
    if (m_Active) applyConstraints();
}

bool MocapDriver::loadBinding(const std::string& utf8Path, std::string& error) {
    if (!m_Model) {
        error = "no mesh is loaded";
        return false;
    }
    MocapBinding binding;
    if (!binding.load(utf8Path, error)) return false;
    const int n = m_Model->mergedVertexCount();
    if (binding.vertexCount != n) {
        error = "it was made for a mesh with " + std::to_string(binding.vertexCount) + " solver vertices; this one has " +
                std::to_string(n);
        return false;
    }
    if (!binding.validate(n, error)) return false;
    binding.mesh = fileName(m_MeshPath);  // the vertex count matched: keep it when the variant changes
    m_Binding = std::move(binding);
    m_BindingEdited = false;
    m_BindingOrigin = "loaded from " + fileName(utf8Path);
    m_SavedBindingProblem.clear();
    prepare();
    if (m_Active) applyConstraints();
    return true;
}

bool MocapDriver::follow(const MocapDriver& other) {
    if (!m_Model || m_Model->mergedVertexCount() != other.m_Binding.vertexCount) return false;
    m_Binding = other.m_Binding;
    m_BindingEdited = other.m_BindingEdited;
    m_BindingOrigin = other.m_BindingOrigin;
    m_SavedBindingProblem.clear();
    if (hasClip() && m_ClipPath == other.m_ClipPath && !other.m_LiveReady && !other.m_ReferencePose.empty()) {
        m_ReferencePose = other.m_ReferencePose;
        m_ReferenceFrame = other.m_ReferenceFrame;
    }
    prepare();
    if (m_Active) applyConstraints();
    return true;
}

bool MocapDriver::saveBinding(const std::string& utf8Path, std::string& error) {
    if (!m_Binding.save(utf8Path, error)) return false;
    m_BindingEdited = false;
    m_BindingOrigin = "saved to " + fileName(utf8Path);
    return true;
}

std::string MocapDriver::defaultBindingPath() const {
    if (m_MeshPath.empty()) return "binding.txt";
    std::filesystem::path path = utf8ToPath(m_MeshPath);
    path.replace_extension(".binding.txt");
    return pathToUtf8(path);
}

void MocapDriver::setMapping(MocapMapping mapping) {
    if (mapping == m_Binding.mapping) return;
    m_Binding.mapping = mapping;
    for (BindingGroup& group : m_Binding.groups) {
        group.joint = otherSideJoint(group.joint);
        if (!group.from.empty()) group.from = otherSideJoint(group.from);
    }
    bindingChanged(false);
}

void MocapDriver::setIgnoreTurns(bool ignore) {
    if (ignore == m_Binding.ignoreTurns) return;
    m_Binding.ignoreTurns = ignore;
    bindingChanged(false);
}

void MocapDriver::setScale(float multiplier) {
    const float scale = std::clamp(multiplier, 0.01f, 100.0f);
    if (scale == m_Binding.scale) return;
    m_Binding.scale = scale;
    bindingChanged(false);
}

void MocapDriver::setLbsWeights(BlendWeights weights) {
    if (weights == m_Binding.lbsWeights) return;
    m_Binding.lbsWeights = weights;
    bindingChanged(false);
}

// ---------------------------------------------------------------- binding edits

std::vector<std::string> MocapDriver::jointNames() const {
    const Skeleton* skeleton = source();
    return skeleton ? skeleton->names : mocopiJointNames();
}

std::vector<int> MocapDriver::toSolverIds(const std::vector<int>& renderIds) const {
    std::vector<int> ids;
    if (!m_Model) return ids;
    ids.reserve(renderIds.size());
    const int n = m_Model->getVertexCount();
    for (int r : renderIds)
        if (r >= 0 && r < n) ids.push_back(m_Model->toMerged(r));
    return ids;
}

void MocapDriver::bindingChanged(bool lockedSetChanged) {
    m_BindingEdited = true;
    prepare();
    if (m_Active && lockedSetChanged) applyConstraints();  // also solves again
    else m_NeedsSolve = true;
}

int MocapDriver::addGroup(const std::string& joint, GroupMode mode) {
    const int group = m_Binding.addGroup(joint, mode);
    bindingChanged(false);
    return group;
}

void MocapDriver::removeGroup(int group) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return;
    m_Binding.removeGroup(group);
    bindingChanged(false);
}

void MocapDriver::setGroupJoint(int group, const std::string& joint) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size()) || joint.empty()) return;
    m_Binding.groups[group].joint = joint;
    bindingChanged(false);
}

void MocapDriver::setGroupMode(int group, GroupMode mode) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return;
    m_Binding.groups[group].mode = mode;
    bindingChanged(false);
}

void MocapDriver::setGroupFrom(int group, const std::string& joint) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return;
    m_Binding.groups[group].from = joint;
    bindingChanged(false);
}

void MocapDriver::setGroupPivot(int group, const std::vector<int>& renderIds) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return;
    m_Binding.setPivot(group, toSolverIds(renderIds));
    bindingChanged(false);
}

void MocapDriver::setGroupGain(int group, float gain) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size()) || !(gain >= 0.0f && gain <= 4.0f)) return;
    m_Binding.groups[group].gain = gain;
    bindingChanged(false);
}

int MocapDriver::fromJoint(const BindingGroup& group, int joint) const {
    const Skeleton& skeleton = *source();
    if (!group.from.empty()) {
        const int from = findJoint(skeleton, group.from);
        if (from >= 0) return from;
    }
    // two joints up: a hand's upper arm (mocopi: l_hand -> l_low_arm -> l_up_arm), a foot's upper leg
    int from = skeleton.parents[joint];
    if (from >= 0 && skeleton.parents[from] >= 0) from = skeleton.parents[from];
    return from >= 0 ? from : m_Root;
}

std::string MocapDriver::fromJointName(int group) const {
    const Skeleton* skeleton = source();
    if (!skeleton || group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return "";
    const int joint = findJoint(*skeleton, m_Binding.groups[group].joint);
    return joint < 0 ? "" : skeleton->names[fromJoint(m_Binding.groups[group], joint)];
}

void MocapDriver::assignVertices(int group, const std::vector<int>& renderIds) {
    if (group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return;
    const std::size_t lockedBefore = m_Binding.locked.size();
    m_Binding.assign(group, toSolverIds(renderIds));
    bindingChanged(m_Binding.locked.size() != lockedBefore);
}

void MocapDriver::lockVertices(const std::vector<int>& renderIds) {
    m_Binding.lock(toSolverIds(renderIds));
    bindingChanged(true);
}

void MocapDriver::releaseVertices(const std::vector<int>& renderIds) {
    const std::size_t lockedBefore = m_Binding.locked.size();
    m_Binding.release(toSolverIds(renderIds));
    bindingChanged(m_Binding.locked.size() != lockedBefore);
}

void MocapDriver::clearBinding() {
    m_Binding.clear();
    m_BindingOrigin = "cleared";
    m_SavedBindingProblem.clear();
    bindingChanged(true);
}

void MocapDriver::calibrate() {
    const Pose& shown = m_LiveReady ? m_LivePose : m_Player.pose();
    if (!hasSource() || shown.empty()) return;
    m_ReferencePose = shown;
    m_ReferenceFrame = sourceFrame();
    prepare();
    m_NeedsSolve = true;
}

// ---------------------------------------------------------------- driving

void MocapDriver::setActive(bool on) {
    if (on == m_Active) return;
    if (on) {
        if (!m_Model) return;
        m_SavedIterations = m_Model->iterations();
        m_SavedLocked = m_Model->getLockedIndices();
        m_SavedMovable = m_Model->getMovableIndices();
        m_Active = true;
        applyConstraints();
    } else {
        m_Active = false;
        if (!m_Model) return;
        m_Model->clearConstraints();
        m_Model->setVerticesLocked(m_SavedLocked);
        m_Model->setVerticesMovable(m_SavedMovable);
        m_Model->setIterations(m_SavedIterations);
        m_Model->resetPositions();
    }
}

void MocapDriver::applyConstraints() {
    m_Model->clearConstraints();
    std::vector<int> raw;
    raw.reserve(m_Binding.locked.size());
    for (int m : m_Binding.locked) raw.push_back(m_Model->toRaw(m));
    m_Model->setVerticesLocked(raw);
    m_Model->setIterations(m_Iterations);
    m_Model->resetPositions();
    m_NeedsSolve = true;
}

void MocapDriver::setIterationsPerFrame(int iterations) {
    m_Iterations = std::clamp(iterations, 1, 500);
    if (m_Active && m_Model) m_Model->setIterations(m_Iterations);
}

bool MocapDriver::update(float dt) {
    const bool liveFrame = m_Receiver && pollLive();
    const bool poseChanged = m_LiveReady ? liveFrame : m_Player.update(dt);
    if (!m_Active || !m_Ready) return false;
    if (poseChanged || m_NeedsSolve) {
        m_NeedsSolve = false;
        computeTargets(m_LiveReady ? m_LivePose : m_Player.pose());
        m_Model->solveWithTargets(m_Handles, m_Targets, m_GroupSizes);
        m_SettleLeft = kSettleBudget;
        if (liveFrame) {
            m_LiveSolved = Clock::now();
            m_LiveAwaitingShow = true;
        }
        return true;
    }
    const bool moving = m_LiveReady ? Clock::now() - m_LiveArrival < kLiveStall : m_Player.playing();
    if (moving || m_SettleLeft <= 0) return false;

    // paused (or the stream sends nothing): keep iterating towards the same targets until the pose stops changing
    m_SettleLeft -= m_Iterations;
    if (solveStep() < kSettleTolerance * m_Diagonal) m_SettleLeft = 0;
    return true;
}

float MocapDriver::solveStep() {
    const std::vector<Vector> before = m_Model->currentPositions();
    m_Model->solveWithTargets(m_Handles, m_Targets, m_GroupSizes);
    const std::vector<Vector>& now = m_Model->currentPositions();
    float largest = 0.0f;
    for (std::size_t i = 0; i < now.size(); ++i) largest = std::max(largest, (now[i] - before[i]).length());
    return largest;
}

bool MocapDriver::applyPose(const Pose& pose) {
    if (!m_Active || !m_Ready || static_cast<int>(pose.positions.size()) != source()->size()) return false;
    computeTargets(pose);
    return m_Model->solveWithTargets(m_Handles, m_Targets, m_GroupSizes);
}

bool MocapDriver::settleAt(const Pose& pose) {
    if (!m_Active || !m_Ready || static_cast<int>(pose.positions.size()) != source()->size()) return false;
    std::vector<Eigen::Vector3f> positions;
    std::vector<Eigen::Matrix3f> rotations;
    toBodyFrame(pose, m_Heading, positions, rotations);
    m_Model->resetPositions();
    m_BodyPositions.resize(positions.size());
    m_BodyRotations.resize(positions.size());
    for (int step = 1; step <= kLeadSteps; ++step) {
        const float t = static_cast<float>(step) / kLeadSteps;
        for (std::size_t j = 0; j < positions.size(); ++j) {
            m_BodyPositions[j] = (1.0f - t) * m_RefPositions[j] + t * positions[j];
            m_BodyRotations[j] = Eigen::Quaternionf(m_RefRotations[j]).slerp(t, Eigen::Quaternionf(rotations[j])).toRotationMatrix();
        }
        computeBodyTargets();
        m_Model->solveWithTargets(m_Handles, m_Targets, m_GroupSizes);
    }
    for (int left = kSettleBudget; left > 0; left -= m_Iterations)
        if (solveStep() < kSettleTolerance * m_Diagonal) break;
    return true;
}

void MocapDriver::computeTargets(const Pose& pose) {
    toBodyFrame(pose, m_Heading, m_BodyPositions, m_BodyRotations);
    computeBodyTargets();
}

void MocapDriver::computeBodyTargets() {
    const float s = motionScale();
    std::size_t k = 0;
    for (const DrivenGroup& group : m_Groups) {
        const Eigen::Vector3f d = s * (m_C * (m_BodyPositions[group.joint] - m_RefPositions[group.joint]));
        if (group.mode == GroupMode::Rotate) {
            const Eigen::Matrix3f dR =
                m_C * (m_BodyRotations[group.joint] * m_RefRotations[group.joint].transpose()) * m_C.transpose();
            for (const Eigen::Vector3f& v : group.rest) m_Targets[k++] = toVector(group.pivot + dR * (v - group.pivot) + d);
        } else if (group.mode == GroupMode::Aim) {
            // point the group along the limb (start joint -> joint), turning through the sideways direction
            const Eigen::Vector3f limb = m_C * (m_BodyPositions[group.joint] - m_BodyPositions[group.from]);
            const Eigen::Vector3f along = limb.norm() > 1e-6f ? Eigen::Vector3f(limb.normalized()) : group.sideways;
            const Eigen::Matrix3f turn =
                Eigen::Quaternionf::FromTwoVectors(group.sideways, along).toRotationMatrix() * group.toSideways;
            const Eigen::Vector3f shift = s * (m_C * (m_BodyPositions[group.from] - m_RefPositions[group.from]));
            for (const Eigen::Vector3f& v : group.rest)
                m_Targets[k++] = toVector(group.pivot + shift + turn * (v - group.pivot));
        } else if (group.mode == GroupMode::Swing) {
            // turn as the limb turned away from its reference direction n, by 'gain' of the angle
            const Eigen::Vector3f limb = m_C * (m_BodyPositions[group.joint] - m_BodyPositions[group.from]);
            const Eigen::Vector3f along = limb.norm() > 1e-6f ? Eigen::Vector3f(limb.normalized()) : group.sideways;
            Eigen::AngleAxisf swing(Eigen::Quaternionf::FromTwoVectors(group.sideways, along));
            swing.angle() *= group.gain;
            const Eigen::Matrix3f turn = swing.toRotationMatrix();
            const Eigen::Vector3f shift = s * (m_C * (m_BodyPositions[group.from] - m_RefPositions[group.from]));
            for (const Eigen::Vector3f& v : group.rest)
                m_Targets[k++] = toVector(group.pivot + shift + turn * (v - group.pivot));
        } else {
            for (const Eigen::Vector3f& v : group.rest) m_Targets[k++] = toVector(v + d);
        }
    }
}

void MocapDriver::toBodyFrame(const Pose& pose, Eigen::Matrix3f& heading, std::vector<Eigen::Vector3f>& positions,
                              std::vector<Eigen::Matrix3f>& rotations) const {
    if (m_Binding.ignoreTurns) {
        // The root faces m_Forward in the bind pose; its turn about the up axis is the heading.
        Eigen::Vector3f facing = pose.rotations[m_Root] * m_Forward;
        facing -= facing.dot(m_Up) * m_Up;
        if (facing.norm() > 0.2f) {  // otherwise the root points almost straight up or down: keep the last heading
            facing.normalize();
            const float angle = std::atan2(m_Forward.cross(facing).dot(m_Up), m_Forward.dot(facing));
            heading = Eigen::AngleAxisf(angle, m_Up).toRotationMatrix();
        }
    } else {
        heading.setIdentity();
    }
    const Eigen::Matrix3f toBody = heading.transpose();
    const std::size_t n = pose.positions.size();
    positions.resize(n);
    rotations.resize(n);
    const Eigen::Vector3f root = pose.positions[m_Root];
    for (std::size_t j = 0; j < n; ++j) {
        positions[j] = toBody * (pose.positions[j] - root);
        rotations[j] = toBody * pose.rotations[j];
    }
}

// ---------------------------------------------------------------- preparation

void MocapDriver::prepare() {
    m_Ready = false;
    m_Groups.clear();
    m_GroupRaw.clear();
    m_LockedRaw.clear();
    m_GroupPivots.clear();
    m_Handles.clear();
    m_GroupSizes.clear();
    m_Targets.clear();
    m_Warnings.clear();
    if (!m_SavedBindingProblem.empty()) m_Warnings.push_back(m_SavedBindingProblem);
    m_AxesText.clear();
    m_AutoScale = 1.0f;
    m_BodyPositions.clear();
    m_BodyRotations.clear();
    if (!m_Model) return;
    m_Model->setBlendWeights(m_Binding.lbsWeights);

    for (const BindingGroup& group : m_Binding.groups) {
        std::vector<int> raw;
        raw.reserve(group.vertices.size());
        for (int m : group.vertices) raw.push_back(m_Model->toRaw(m));
        m_GroupRaw.push_back(std::move(raw));
    }
    m_LockedRaw.reserve(m_Binding.locked.size());
    for (int m : m_Binding.locked) m_LockedRaw.push_back(m_Model->toRaw(m));
    const std::vector<Vector>& rest = m_Model->restPositions();
    if (rest.empty()) return;
    for (const BindingGroup& group : m_Binding.groups) {  // the pivot vertices' centre, or the group's
        const std::vector<int>& ids = group.pivot.empty() ? group.vertices : group.pivot;
        Vector centre(0, 0, 0);
        for (int m : ids) centre += rest[m];
        m_GroupPivots.push_back(ids.empty() ? centre : centre * (1.0f / static_cast<float>(ids.size())));
    }
    Eigen::Vector3f lo = rest[0].toEigenVector(), hi = lo;
    for (const Vector& v : rest) {
        lo = lo.cwiseMin(v.toEigenVector());
        hi = hi.cwiseMax(v.toEigenVector());
    }
    m_Diagonal = (hi - lo).norm();
    const Skeleton* sourceSkeleton = source();
    if (!sourceSkeleton) return;

    const Skeleton& skeleton = *sourceSkeleton;
    const std::string sourceName = m_LiveReady ? "stream" : "clip";
    m_Root = findJoint(skeleton, m_Binding.root);
    if (m_Root < 0) {
        m_Root = 0;
        m_Warnings.push_back("The " + sourceName + " has no joint '" + m_Binding.root + "'; positions are measured from '" +
                             skeleton.names[0] + "'.");
    }

    Pose bind;
    skeleton.bindPose(bind);
    detectAxes(skeleton, bind);
    const Eigen::Vector3f left = m_Up.cross(m_Forward);
    Eigen::Matrix3f toMesh;  // the body's left, up and facing become the mesh's +X, +Y and +Z
    toMesh.row(0) = left.transpose();
    toMesh.row(1) = m_Up.transpose();
    toMesh.row(2) = m_Forward.transpose();
    Eigen::Matrix3f mirror = Eigen::Matrix3f::Identity();
    if (m_Binding.mapping == MocapMapping::Mirror) mirror(0, 0) = -1.0f;
    m_C = mirror * toMesh;

    // motion scale: the bind pose's extent along up and across the body against the mesh's height and width
    float upMin = std::numeric_limits<float>::max(), upMax = -upMin, leftMin = upMin, leftMax = -upMin;
    for (const Eigen::Vector3f& p : bind.positions) {
        upMin = std::min(upMin, p.dot(m_Up));
        upMax = std::max(upMax, p.dot(m_Up));
        leftMin = std::min(leftMin, p.dot(left));
        leftMax = std::max(leftMax, p.dot(left));
    }
    const float skeletonHeight = upMax - upMin, skeletonWidth = leftMax - leftMin;
    const float meshHeight = hi.y() - lo.y(), meshWidth = hi.x() - lo.x();
    float scale = std::numeric_limits<float>::max();
    if (skeletonHeight > 1e-6f) scale = std::min(scale, meshHeight / skeletonHeight);
    if (skeletonWidth > 1e-6f) scale = std::min(scale, meshWidth / skeletonWidth);
    m_AutoScale = scale > 0.0f && scale < std::numeric_limits<float>::max() ? scale : 1.0f;

    // the drawn skeleton stands on the mesh's floor, to its right
    const float s = motionScale();
    const float rootHeight = bind.positions[m_Root].dot(m_Up) - upMin;
    m_DisplayAnchor = Eigen::Vector3f(hi.x() + 0.15f * meshWidth + 0.5f * s * skeletonWidth, lo.y() + s * rootHeight,
                                      0.5f * (lo.z() + hi.z()));

    if (static_cast<int>(m_ReferencePose.positions.size()) != skeleton.size()) {
        if (m_LiveReady) m_ReferencePose = m_LiveSkeleton.rest;
        else m_Clip->referencePose(m_ReferencePose);
        m_ReferenceFrame = -1;
    }
    Eigen::Matrix3f referenceHeading = Eigen::Matrix3f::Identity();
    toBodyFrame(m_ReferencePose, referenceHeading, m_RefPositions, m_RefRotations);
    m_Heading = referenceHeading;

    for (int g = 0; g < static_cast<int>(m_Binding.groups.size()); ++g) {
        const BindingGroup& group = m_Binding.groups[g];
        if (group.vertices.empty()) continue;
        const int joint = findJoint(skeleton, group.joint);
        if (joint < 0) {
            m_Warnings.push_back("The " + sourceName + " has no joint '" + group.joint + "'; its group stays in place.");
            continue;
        }
        DrivenGroup driven;
        driven.joint = joint;
        driven.mode = group.mode;
        for (int m : group.vertices) {
            driven.rest.push_back(rest[m].toEigenVector());
            driven.pivot += driven.rest.back();
            m_Handles.push_back(m);
        }
        m_GroupSizes.push_back(static_cast<int>(driven.rest.size()));
        driven.pivot /= static_cast<float>(driven.rest.size());
        if (group.mode == GroupMode::Swing) {
            driven.pivot = m_GroupPivots[g].toEigenVector();
            driven.from = fromJoint(group, joint);
            if (!group.from.empty() && findJoint(skeleton, group.from) < 0)
                m_Warnings.push_back("The " + sourceName + " has no joint '" + group.from + "'; the group of " + group.joint +
                                     " swings from " + skeleton.names[driven.from] + ".");
            // n: the limb's direction in the reference pose, where the group is at rest
            const Eigen::Vector3f limb = m_C * (m_RefPositions[joint] - m_RefPositions[driven.from]);
            if (limb.norm() > 1e-6f) driven.sideways = limb.normalized();
            driven.gain = group.gain;
        } else if (group.mode == GroupMode::Aim) {
            const Eigen::Vector3f centre = driven.pivot;
            driven.pivot = m_GroupPivots[g].toEigenVector();
            driven.from = fromJoint(group, joint);
            if (!group.from.empty() && findJoint(skeleton, group.from) < 0)
                m_Warnings.push_back("The " + sourceName + " has no joint '" + group.from + "'; the group of " + group.joint +
                                     " aims from " + skeleton.names[driven.from] + ".");
            // n: the start joint's sideways offset from the root in the reference pose (a shoulder's, so
            // n is where a T-pose arm points); for a limb on the body's middle line, the limb's own direction
            const Eigen::Vector3f limb = m_C * (m_RefPositions[joint] - m_RefPositions[driven.from]);
            Eigen::Vector3f sideways = m_C * m_RefPositions[driven.from];
            sideways.y() = 0.0f;  // the mesh's up axis
            if (sideways.norm() > 0.1f * limb.norm() && sideways.norm() > 1e-6f) driven.sideways = sideways.normalized();
            else if (limb.norm() > 1e-6f) driven.sideways = limb.normalized();
            const Eigen::Vector3f restDirection = centre - driven.pivot;
            driven.toSideways = restDirection.norm() > 1e-6f
                                    ? Eigen::Quaternionf::FromTwoVectors(restDirection, driven.sideways).toRotationMatrix()
                                    : Eigen::Matrix3f::Identity();
        }
        m_Groups.push_back(std::move(driven));
    }
    m_Targets.resize(m_Handles.size());
    if (m_Groups.empty()) m_Warnings.push_back("No group follows a joint of this " + sourceName + ".");
    m_Ready = !m_Groups.empty();
}

void MocapDriver::detectAxes(const Skeleton& skeleton, const Pose& bind) {
    std::string upSource = "set", facingSource = "set";

    Eigen::Vector3f up = axisVector(m_Binding.up);
    if (up.isZero()) {  // from the root to the head
        upSource = "detected";
        const int head = findJoint(skeleton, "head");
        const Eigen::Vector3f rise =
            head >= 0 ? Eigen::Vector3f(bind.positions[head] - bind.positions[m_Root]) : Eigen::Vector3f::Zero();
        if (rise.norm() > 1e-6f) {
            up = snapToAxis(rise);
        } else {
            up = Eigen::Vector3f::UnitY();
            upSource = "assumed";
        }
    }

    Eigen::Vector3f forward = axisVector(m_Binding.facing);
    if (!forward.isZero() && std::abs(forward.dot(up)) > 0.5f) {
        m_Warnings.push_back("The facing axis cannot be the up axis; it is detected instead.");
        forward.setZero();
    }
    if (forward.isZero()) {  // from the body's right side to its left, then facing = left x up
        facingSource = "detected";
        const std::pair<const char*, const char*> sides[] = {
            {"l_up_arm", "r_up_arm"}, {"l_shoulder", "r_shoulder"}, {"l_hand", "r_hand"}};
        Eigen::Vector3f across = Eigen::Vector3f::Zero();
        for (const auto& [leftName, rightName] : sides) {
            const int l = findJoint(skeleton, leftName), r = findJoint(skeleton, rightName);
            if (l < 0 || r < 0) continue;
            across = bind.positions[l] - bind.positions[r];
            across -= across.dot(up) * up;
            if (across.norm() > 1e-6f) break;
            across.setZero();
        }
        if (!across.isZero()) {
            forward = snapToAxis(across).cross(up);
        } else {  // usual conventions: Y up faces +Z, Z up faces -Y
            facingSource = "assumed";
            forward = std::abs(up.z()) > 0.5f ? Eigen::Vector3f(-Eigen::Vector3f::UnitY()) : Eigen::Vector3f::UnitZ();
        }
    }
    m_Up = up;
    m_Forward = forward;
    m_AxesText = "up " + axisLabel(up) + " (" + upSource + "), facing " + axisLabel(forward) + " (" + facingSource + ")";
}

void MocapDriver::skeletonSegments(std::vector<Vector>& endpoints) const {
    endpoints.clear();
    if (!m_Active || !m_Ready || m_BodyPositions.empty()) return;
    const Skeleton& skeleton = *source();
    const float s = motionScale();
    auto place = [&](int j) { return toVector(m_DisplayAnchor + s * (m_C * m_BodyPositions[j])); };
    for (int j = 0; j < skeleton.size() && j < static_cast<int>(m_BodyPositions.size()); ++j) {
        const int parent = skeleton.parents[j];
        if (parent < 0) continue;
        endpoints.push_back(place(parent));
        endpoints.push_back(place(j));
    }
}
