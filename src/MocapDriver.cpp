#include "MocapDriver.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <utility>

#include <Eigen/Geometry>

#include "AssetPath.h"
#include "DeformableModel.h"

namespace {

const int kSettleBudget = 300;         // iterations spent settling a paused pose
const float kSettleTolerance = 1e-4f;  // settled: no vertex moved more than this fraction of the diagonal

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
    auto clip = std::make_unique<BvhClip>();
    if (!clip->load(utf8Path, error)) return false;
    m_Player.setClip(clip.get());
    m_Clip = std::move(clip);
    m_ClipPath = utf8Path;
    m_Clip->computePose(0, m_ReferencePose);
    prepare();
    if (m_Active && m_Model) m_Model->resetPositions();
    m_NeedsSolve = true;
    return true;
}

// ---------------------------------------------------------------- model and binding

void MocapDriver::setModel(DeformableModel* model, const std::string& meshPath) {
    const bool wasActive = m_Active;
    m_Active = false;  // the saved constraints belonged to the previous model
    m_Model = model;
    m_MeshPath = meshPath;
    if (m_Model && (m_Binding.vertexCount != m_Model->mergedVertexCount() || m_Binding.mesh != fileName(meshPath)))
        useAutoBinding();
    else
        prepare();
    if (wasActive && m_Model) setActive(true);
}

void MocapDriver::useAutoBinding() {
    if (!m_Model) return;
    MocapBinding binding = makeAutoBinding(*m_Model, fileName(m_MeshPath), m_Binding.mapping);
    binding.ignoreTurns = m_Binding.ignoreTurns;
    binding.up = m_Binding.up;
    binding.facing = m_Binding.facing;
    binding.scale = m_Binding.scale;
    binding.root = m_Binding.root;
    m_Binding = std::move(binding);
    m_BindingEdited = false;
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
    prepare();
    if (m_Active) applyConstraints();
    return true;
}

bool MocapDriver::saveBinding(const std::string& utf8Path, std::string& error) {
    if (!m_Binding.save(utf8Path, error)) return false;
    m_BindingEdited = false;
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

// ---------------------------------------------------------------- binding edits

std::vector<std::string> MocapDriver::jointNames() const {
    return hasClip() ? m_Clip->skeleton().names : mocopiJointNames();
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

int MocapDriver::fromJoint(const BindingGroup& group, int joint) const {
    const Skeleton& skeleton = m_Clip->skeleton();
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
    if (!hasClip() || group < 0 || group >= static_cast<int>(m_Binding.groups.size())) return "";
    const int joint = findJoint(m_Clip->skeleton(), m_Binding.groups[group].joint);
    return joint < 0 ? "" : m_Clip->skeleton().names[fromJoint(m_Binding.groups[group], joint)];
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
    bindingChanged(true);
}

void MocapDriver::calibrate() {
    if (!hasClip() || m_Player.pose().empty()) return;
    m_ReferencePose = m_Player.pose();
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
    const bool poseChanged = m_Player.update(dt);
    if (!m_Active || !m_Ready) return false;
    if (poseChanged || m_NeedsSolve) {
        m_NeedsSolve = false;
        computeTargets(m_Player.pose());
        m_Model->solveWithTargets(m_Handles, m_Targets);
        m_SettleLeft = kSettleBudget;
        return true;
    }
    if (m_Player.playing() || m_SettleLeft <= 0) return false;

    // paused: keep iterating towards the same targets until the pose stops changing
    const std::vector<Vector> before = m_Model->currentPositions();
    m_Model->solveWithTargets(m_Handles, m_Targets);
    m_SettleLeft -= m_Iterations;
    const std::vector<Vector>& now = m_Model->currentPositions();
    float maxStep = 0.0f;
    for (std::size_t i = 0; i < now.size(); ++i) maxStep = std::max(maxStep, (now[i] - before[i]).length());
    if (maxStep < kSettleTolerance * m_Diagonal) m_SettleLeft = 0;
    return true;
}

bool MocapDriver::applyPose(const Pose& pose) {
    if (!m_Active || !m_Ready || static_cast<int>(pose.positions.size()) != m_Clip->skeleton().size()) return false;
    computeTargets(pose);
    return m_Model->solveWithTargets(m_Handles, m_Targets);
}

void MocapDriver::computeTargets(const Pose& pose) {
    toBodyFrame(pose, m_Heading, m_BodyPositions, m_BodyRotations);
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
    m_Targets.clear();
    m_Warnings.clear();
    m_AxesText.clear();
    m_AutoScale = 1.0f;
    m_BodyPositions.clear();
    m_BodyRotations.clear();
    if (!m_Model) return;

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
    if (!hasClip()) return;

    const Skeleton& skeleton = m_Clip->skeleton();
    m_Root = findJoint(skeleton, m_Binding.root);
    if (m_Root < 0) {
        m_Root = 0;
        m_Warnings.push_back("The clip has no joint '" + m_Binding.root + "'; positions are measured from '" +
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

    if (static_cast<int>(m_ReferencePose.positions.size()) != skeleton.size()) m_Clip->computePose(0, m_ReferencePose);
    Eigen::Matrix3f referenceHeading = Eigen::Matrix3f::Identity();
    toBodyFrame(m_ReferencePose, referenceHeading, m_RefPositions, m_RefRotations);
    m_Heading = referenceHeading;

    for (int g = 0; g < static_cast<int>(m_Binding.groups.size()); ++g) {
        const BindingGroup& group = m_Binding.groups[g];
        if (group.vertices.empty()) continue;
        const int joint = findJoint(skeleton, group.joint);
        if (joint < 0) {
            m_Warnings.push_back("The clip has no joint '" + group.joint + "'; its group stays in place.");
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
        driven.pivot /= static_cast<float>(driven.rest.size());
        if (group.mode == GroupMode::Aim) {
            const Eigen::Vector3f centre = driven.pivot;
            driven.pivot = m_GroupPivots[g].toEigenVector();
            driven.from = fromJoint(group, joint);
            if (!group.from.empty() && findJoint(skeleton, group.from) < 0)
                m_Warnings.push_back("The clip has no joint '" + group.from + "'; the group of " + group.joint +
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
    if (m_Groups.empty()) m_Warnings.push_back("No group follows a joint of this clip.");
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
    const Skeleton& skeleton = m_Clip->skeleton();
    const float s = motionScale();
    auto place = [&](int j) { return toVector(m_DisplayAnchor + s * (m_C * m_BodyPositions[j])); };
    for (int j = 0; j < skeleton.size() && j < static_cast<int>(m_BodyPositions.size()); ++j) {
        const int parent = skeleton.parents[j];
        if (parent < 0) continue;
        endpoints.push_back(place(parent));
        endpoints.push_back(place(j));
    }
}
