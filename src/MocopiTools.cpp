#include "MocopiTools.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include "Bvh.h"
#include "MocapBinding.h"
#include "MocopiPacket.h"
#include "MocopiReceiver.h"

namespace {

using Clock = MocopiReceiver::Clock;

double secondsOf(Clock::duration d) { return std::chrono::duration<double>(d).count(); }

// The value below which 'share' of the values lie (sorts them).
double percentile(std::vector<double> values, double share) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const std::size_t i = std::min(values.size() - 1, static_cast<std::size_t>(share * static_cast<double>(values.size() - 1) + 0.5));
    return values[i];
}

double mean(const std::vector<double>& values) {
    double sum = 0.0;
    for (double v : values) sum += v;
    return values.empty() ? 0.0 : sum / static_cast<double>(values.size());
}

std::string axisName(const Eigen::Vector3f& v) {  // the closest signed axis
    Eigen::Index k = 0;
    v.cwiseAbs().maxCoeff(&k);
    return std::string(v[k] < 0.0f ? "-" : "+") + "XYZ"[k];
}

Eigen::Vector3f snap(const Eigen::Vector3f& v) {
    Eigen::Index k = 0;
    v.cwiseAbs().maxCoeff(&k);
    Eigen::Vector3f axis = Eigen::Vector3f::Zero();
    axis[k] = v[k] < 0.0f ? -1.0f : 1.0f;
    return axis;
}

// The angle of a rotation, precise also for tiny angles.
float angleDegrees(const Eigen::Matrix3f& rotation) {
    const Eigen::Quaternionf q(rotation);
    return 2.0f * std::atan2(q.vec().norm(), std::abs(q.w())) * 180.0f / 3.14159265358979f;
}

unsigned long long count(std::uint64_t n) { return static_cast<unsigned long long>(n); }

}  // namespace

// ---------------------------------------------------------------- record

int runMocopiRecord(const MocopiRecordOptions& options) {
    MocopiReceiver receiver;
    std::string error;
    if (!receiver.start(options.port, error, options.address)) {
        std::fprintf(stderr, "Cannot listen: %s\n", error.c_str());
        return 1;
    }
    if (!receiver.startCapture(options.path, error)) {
        std::fprintf(stderr, "Cannot write %s: %s\n", options.path.c_str(), error.c_str());
        return 1;
    }
    std::string addresses;
    for (const std::string& address : localIPv4Addresses()) addresses += (addresses.empty() ? "" : ", ") + address;
    std::printf("Listening on %s:%d, writing %s\n", options.address.c_str(), options.port, options.path.c_str());
    std::printf("Send to this computer's address (%s), port %d\n", addresses.empty() ? "not found" : addresses.c_str(), options.port);
    std::fflush(stdout);

    const Clock::time_point start = Clock::now();
    while (receiver.stats().datagrams == 0) {
        if (secondsOf(Clock::now() - start) > options.wait) {
            std::printf("Nothing arrived in %.0f s.\n", options.wait);
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const Clock::time_point first = Clock::now();
    std::printf("Receiving from %s\n", receiver.stats().sender.c_str());
    int reported = 0;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const MocopiReceiver::Stats stats = receiver.stats();
        const double elapsed = secondsOf(Clock::now() - first);
        if (static_cast<int>(elapsed) > reported) {
            reported = static_cast<int>(elapsed);
            std::printf("%4d s: %llu frames (%.0f/s), %llu skeletons, %llu lost, %llu invalid\n", reported, count(stats.frames),
                        stats.framesPerSecond, count(stats.skeletons), count(stats.lost), count(stats.invalid));
            std::fflush(stdout);
        }
        if (elapsed >= options.seconds) break;
        if (stats.secondsSinceData > 5.0f) {
            std::printf("The stream stopped.\n");
            break;
        }
    }
    receiver.stopCapture();
    const MocopiReceiver::Stats stats = receiver.stats();
    receiver.stop();
    std::printf("Received %llu datagrams: %llu frames, %llu skeleton definitions, %llu invalid\n", count(stats.datagrams),
                count(stats.frames), count(stats.skeletons), count(stats.invalid));
    std::printf("Frame numbers: %llu lost, %llu late or repeated, %llu restarts\n", count(stats.lost), count(stats.late),
                count(stats.restarts));
    if (stats.invalid > 0) std::printf("Last invalid datagram: %s\n", stats.lastError.c_str());
    return stats.frames > 0 ? 0 : 1;
}

// ---------------------------------------------------------------- check

int runMocopiCheck(const std::string& capturePath, const std::string& clipPath) {
    std::vector<CapturedDatagram> datagrams;
    std::string error;
    if (!readCapture(capturePath, datagrams, error)) {
        std::fprintf(stderr, "Cannot read %s: %s\n", capturePath.c_str(), error.c_str());
        return 1;
    }
    if (datagrams.empty()) {
        std::printf("%s holds no datagrams.\n", capturePath.c_str());
        return 1;
    }
    std::printf("%s: %zu datagrams in %.1f s\n", capturePath.c_str(), datagrams.size(),
                datagrams.back().seconds - datagrams.front().seconds);

    // ---- what arrived
    struct Frame {
        mocopi::Packet packet;
        double seconds = 0.0;
    };
    struct Layout {
        int count = 0;
        std::size_t smallest = std::numeric_limits<std::size_t>::max(), largest = 0;
    };
    std::vector<Frame> frames;
    mocopi::Packet definition;
    int definitions = 0, otherDefinitions = 0;
    std::vector<double> definitionTimes;
    std::map<std::string, Layout> layouts;
    std::map<std::string, int> problems;
    std::map<int, int> versions;
    for (const CapturedDatagram& d : datagrams) {
        Layout& layout = layouts[mocopi::describeBoxes(d.bytes.data(), d.bytes.size())];
        ++layout.count;
        layout.smallest = std::min(layout.smallest, d.bytes.size());
        layout.largest = std::max(layout.largest, d.bytes.size());
        mocopi::Packet packet;
        if (!mocopi::parsePacket(d.bytes.data(), d.bytes.size(), packet, error)) {
            ++problems[error];
            continue;
        }
        ++versions[packet.version];
        if (packet.kind == mocopi::Packet::Kind::Skeleton) {
            if (definitions++ == 0) definition = packet;
            else if (!mocopi::sameSkeleton(packet, definition)) ++otherDefinitions;
            definitionTimes.push_back(d.seconds);
            continue;
        }
        frames.push_back({std::move(packet), d.seconds});
    }
    int invalid = 0;
    for (const auto& [problem, n] : problems) invalid += n;
    std::printf("Packets: %d skeleton definitions, %zu frames, %d invalid\n", definitions, frames.size(), invalid);
    for (const auto& [text, layout] : layouts)
        std::printf("  %6d x %zu%s bytes: %s\n", layout.count, layout.smallest,
                    layout.largest > layout.smallest ? ("-" + std::to_string(layout.largest)).c_str() : "", text.c_str());
    for (const auto& [version, n] : versions) std::printf("  format version %d: %d packets\n", version, n);
    for (const auto& [problem, n] : problems) std::printf("  invalid (%d): %s\n", n, problem.c_str());

    // ---- frame numbers and timing
    if (!frames.empty()) {
        long long lost = 0, repeats = 0, backwards = 0;
        std::vector<double> intervals, floatSteps, integerSteps, utcSteps;
        for (std::size_t i = 1; i < frames.size(); ++i) {
            const mocopi::Packet& a = frames[i - 1].packet;
            const mocopi::Packet& b = frames[i].packet;
            const long long step = static_cast<long long>(b.frame) - static_cast<long long>(a.frame);
            if (step == 1) {
                intervals.push_back(1000.0 * (frames[i].seconds - frames[i - 1].seconds));
                floatSteps.push_back(static_cast<double>(b.time()) - static_cast<double>(a.time()));
                integerSteps.push_back(static_cast<double>(b.timeBits) - static_cast<double>(a.timeBits));
                if (a.hasUtc && b.hasUtc) utcSteps.push_back(b.utc - a.utc);
            } else if (step > 1) {
                lost += step - 1;
            } else if (step == 0) {
                ++repeats;
            } else {
                ++backwards;
            }
        }
        std::printf("Frame numbers %u to %u: %lld missing, %lld repeated, %lld backward jumps\n", frames.front().packet.frame,
                    frames.back().packet.frame, lost, repeats, backwards);
        std::printf("Arrival interval of consecutive frames: median %.2f ms, 95%% %.2f ms, max %.2f ms\n",
                    percentile(intervals, 0.5), percentile(intervals, 0.95), percentile(intervals, 1.0));
        std::printf("Sender time per frame: %.6f as float32, %.0f as integer (median)\n", percentile(floatSteps, 0.5),
                    percentile(integerSteps, 0.5));
        if (!utcSteps.empty()) std::printf("UTC time (uttm) per frame: median %.6f s\n", percentile(utcSteps, 0.5));
        // arrival against the sender's clock: how much later than the quickest frame each one arrived
        std::vector<double> delays;
        for (const Frame& f : frames)
            if (f.packet.hasUtc) delays.push_back(f.seconds - f.packet.utc);
        if (!delays.empty()) {
            const double quickest = *std::min_element(delays.begin(), delays.end());
            for (double& d : delays) d = 1000.0 * (d - quickest);
            std::printf("Arrival later than the quickest frame (sender's UTC clock): median %.2f ms, 95%% %.2f ms, max %.2f ms\n",
                        percentile(delays, 0.5), percentile(delays, 0.95), percentile(delays, 1.0));
        }
    }

    // ---- skeleton
    if (definitions == 0) {
        std::printf("No skeleton definition arrived, so the frames cannot be turned into poses.\n");
        return 1;
    }
    mocopi::LiveSkeleton live;
    if (!mocopi::makeSkeleton(definition, live, error)) {
        std::printf("The skeleton definition cannot be used: %s\n", error.c_str());
        return 1;
    }
    const Skeleton& skeleton = live.skeleton;
    std::vector<double> definitionIntervals;
    for (std::size_t i = 1; i < definitionTimes.size(); ++i) definitionIntervals.push_back(definitionTimes[i] - definitionTimes[i - 1]);
    std::printf("Skeleton: %d bones; a definition every %.2f s (median); %d of %d differ from the first\n", skeleton.size(),
                percentile(definitionIntervals, 0.5), otherDefinitions, definitions);
    float largestRestTurn = 0.0f;
    for (const Eigen::Quaternionf& q : live.restRotations) largestRestTurn = std::max(largestRestTurn, angleDegrees(q.toRotationMatrix()));
    const int root = 0;
    const int head = skeleton.find("head"), leftArm = skeleton.find("l_up_arm"), rightArm = skeleton.find("r_up_arm");
    if (head >= 0 && leftArm >= 0 && rightArm >= 0) {
        const Eigen::Vector3f up = live.rest.positions[head] - live.rest.positions[root];
        const Eigen::Vector3f left = live.rest.positions[leftArm] - live.rest.positions[rightArm];
        std::printf("Rest pose: root to head %.4f along %s, right to left arm %.4f along %s, so it faces %s if the axes are "
                    "right-handed; largest rest rotation %.3f degrees\n",
                    up.norm(), axisName(up).c_str(), left.norm(), axisName(left).c_str(), axisName(snap(left).cross(snap(up))).c_str(),
                    largestRestTurn);
    }
    if (clipPath.empty()) return frames.empty() ? 1 : 0;

    // ---- against the clip the stream was sent from
    BvhClip clip;
    if (!clip.load(clipPath, error)) {
        std::fprintf(stderr, "Cannot read %s: %s\n", clipPath.c_str(), error.c_str());
        return 1;
    }
    const Skeleton& clipSkeleton = clip.skeleton();
    std::vector<int> match(skeleton.size(), -1);  // stream joint -> clip joint
    int matched = 0;
    std::string parentProblems;
    for (int j = 0; j < skeleton.size(); ++j)
        if ((match[j] = findJoint(clipSkeleton, skeleton.names[j])) >= 0) ++matched;
    for (int j = 0; j < skeleton.size(); ++j) {
        const int parent = skeleton.parents[j];
        if (match[j] >= 0 && parent >= 0 && match[parent] != clipSkeleton.parents[match[j]]) parentProblems += " " + skeleton.names[j];
    }
    std::printf("Joints: %d of the stream's %d are in the clip (%d joints)%s%s\n", matched, skeleton.size(), clipSkeleton.size(),
                parentProblems.empty() ? "" : "; other parents:", parentProblems.c_str());
    const int clipRoot = match[root];
    if (clipRoot < 0 || matched < 4) {
        std::printf("Too few joints in common to compare.\n");
        return 1;
    }

    // units and axes from the two rest poses (positions relative to the root)
    Pose clipBind;
    clipSkeleton.bindPose(clipBind);
    std::vector<double> ratios;
    for (int j = 0; j < skeleton.size(); ++j) {
        if (j == root || match[j] < 0) continue;
        const float a = (live.rest.positions[j] - live.rest.positions[root]).norm();
        const float b = (clipBind.positions[match[j]] - clipBind.positions[clipRoot]).norm();
        if (a > 1e-6f && b > 1e-6f) ratios.push_back(b / a);
    }
    const float scale = static_cast<float>(percentile(ratios, 0.5));
    Eigen::Matrix3f axes = Eigen::Matrix3f::Identity();
    float restDifference = std::numeric_limits<float>::max();
    const std::array<std::array<int, 3>, 6> permutations = {{{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}}};
    for (const auto& permutation : permutations)
        for (int signs = 0; signs < 8; ++signs) {
            Eigen::Matrix3f m = Eigen::Matrix3f::Zero();
            for (int i = 0; i < 3; ++i) m(i, permutation[i]) = (signs >> i) & 1 ? -1.0f : 1.0f;
            float worst = 0.0f;
            for (int j = 0; j < skeleton.size(); ++j) {
                if (match[j] < 0) continue;
                const Eigen::Vector3f a = scale * (m * (live.rest.positions[j] - live.rest.positions[root]));
                const Eigen::Vector3f b = clipBind.positions[match[j]] - clipBind.positions[clipRoot];
                worst = std::max(worst, (a - b).norm());
            }
            if (worst < restDifference) {
                restDifference = worst;
                axes = m;
            }
        }
    std::printf("Units: 1 stream unit = %.6g clip units (median bone ratio of %zu)\n", scale, ratios.size());
    std::printf("Axes, stream -> clip: X -> %s, Y -> %s, Z -> %s (%s); the rest poses then differ by at most %.5f clip units\n",
                axisName(axes.col(0)).c_str(), axisName(axes.col(1)).c_str(), axisName(axes.col(2)).c_str(),
                axes.determinant() > 0.0f ? "a rotation" : "a mirror image", restDifference);
    if (frames.empty()) return 1;

    // every received frame against the clip frame it came from
    const int clipFrames = clip.frameCount();
    std::vector<Pose> clipPoses(clipFrames);
    for (int f = 0; f < clipFrames; ++f) clip.computePose(f, clipPoses[f]);
    struct Difference {
        float position = 0.0f, rotation = 0.0f;  // clip units, degrees
        int positionJoint = 0, rotationJoint = 0;
    };
    auto compare = [&](const Pose& pose, int f) {
        Difference d;
        const Pose& clipPose = clipPoses[f];
        for (int j = 0; j < skeleton.size(); ++j) {
            const int c = match[j];
            if (c < 0) continue;
            const Eigen::Vector3f a = scale * (axes * (pose.positions[j] - pose.positions[root]));
            const Eigen::Vector3f b = clipPose.positions[c] - clipPose.positions[clipRoot];
            const float distance = (a - b).norm();
            if (distance > d.position) {
                d.position = distance;
                d.positionJoint = j;
            }
            // the turn from the rest pose, in the clip's axes (the clip's rest pose has no rotations)
            const Eigen::Matrix3f turn = axes * (pose.rotations[j] * live.rest.rotations[j].transpose()) * axes.transpose();
            const float angle = angleDegrees(clipPose.rotations[c].transpose() * turn);
            if (angle > d.rotation) {
                d.rotation = angle;
                d.rotationJoint = j;
            }
        }
        return d;
    };
    auto wrap = [clipFrames](long long f) {
        f %= clipFrames;
        return static_cast<int>(f < 0 ? f + clipFrames : f);
    };
    const float sameFrame = 0.5f;  // clip units; another clip frame is further off
    std::vector<double> positionErrors, rotationErrors, rootErrors;
    Difference worstPosition, worstRotation;
    std::uint32_t worstPositionFrame = 0, worstRotationFrame = 0;
    std::map<int, int> offsets;  // (clip frame - frame number) mod clip length -> frames
    int searches = 0, anchor = -1;
    std::uint32_t anchorNumber = 0;
    Eigen::Vector3f firstRootOffset = Eigen::Vector3f::Zero();
    Pose pose;
    for (const Frame& frame : frames) {
        mocopi::computePose(live, frame.packet, pose);
        int best = -1;
        Difference bestDifference;
        if (anchor >= 0) {  // near the clip frame the frame numbers predict
            const long long predicted = anchor + static_cast<long long>(frame.packet.frame) - static_cast<long long>(anchorNumber);
            for (long long f = predicted - 2; f <= predicted + 2; ++f) {
                const Difference d = compare(pose, wrap(f));
                if (best < 0 || d.position < bestDifference.position) {
                    best = wrap(f);
                    bestDifference = d;
                }
            }
        }
        if (best < 0 || bestDifference.position > sameFrame) {
            ++searches;
            for (int f = 0; f < clipFrames; ++f) {
                const Difference d = compare(pose, f);
                if (best < 0 || d.position < bestDifference.position) {
                    best = f;
                    bestDifference = d;
                }
            }
        }
        anchor = best;
        anchorNumber = frame.packet.frame;
        ++offsets[wrap(static_cast<long long>(best) - static_cast<long long>(frame.packet.frame))];
        positionErrors.push_back(bestDifference.position);
        rotationErrors.push_back(bestDifference.rotation);
        if (bestDifference.position >= worstPosition.position) {
            worstPosition = bestDifference;
            worstPositionFrame = frame.packet.frame;
        }
        if (bestDifference.rotation >= worstRotation.rotation) {
            worstRotation = bestDifference;
            worstRotationFrame = frame.packet.frame;
        }
        const Eigen::Vector3f rootOffset = scale * (axes * pose.positions[root]) - clipPoses[best].positions[clipRoot];
        if (positionErrors.size() == 1) firstRootOffset = rootOffset;
        rootErrors.push_back((rootOffset - firstRootOffset).norm());
    }
    const auto common = std::max_element(offsets.begin(), offsets.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
    std::printf("Compared %zu frames with the clip's %d (%d full searches); clip frame = frame number + %d (mod %d) for %.1f%% of them\n",
                frames.size(), clipFrames, searches, common->first, clipFrames, 100.0 * common->second / static_cast<double>(frames.size()));
    std::printf("Joint positions relative to the root: mean %.5f, max %.5f clip units (%s, frame %u)\n", mean(positionErrors),
                worstPosition.position, skeleton.names[worstPosition.positionJoint].c_str(), worstPositionFrame);
    std::printf("Joint turns from the rest pose: mean %.5f, max %.5f degrees (%s, frame %u)\n", mean(rotationErrors),
                worstRotation.rotation, skeleton.names[worstRotation.rotationJoint].c_str(), worstRotationFrame);
    std::printf("Root position: the stream's is the clip's + (%.4f, %.4f, %.4f) clip units in the first frame; this offset varies by at most %.5f\n",
                firstRootOffset.x(), firstRootOffset.y(), firstRootOffset.z(), percentile(rootErrors, 1.0));
    const bool same = worstPosition.position < 0.1f && worstRotation.rotation < 0.1f;
    std::printf(same ? "PASS: every received frame matches a clip frame (positions within 0.1 clip units, turns within 0.1 degrees)\n"
                     : "FAIL: some received frames differ from every clip frame by more than 0.1 clip units or 0.1 degrees\n");
    return same ? 0 : 1;
}
