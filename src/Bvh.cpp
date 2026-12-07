#include "Bvh.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iterator>
#include <string_view>

#include <Eigen/Geometry>

#include "AssetPath.h"

namespace {

// Whitespace-separated tokens, with the line of the last token for error messages.
class Tokens {
public:
    explicit Tokens(const std::string& text) : m_P(text.data()), m_End(text.data() + text.size()) {}

    // The next token; empty at the end of the text.
    std::string_view next() {
        while (m_P < m_End && std::isspace(static_cast<unsigned char>(*m_P))) {
            if (*m_P == '\n') ++m_Line;
            ++m_P;
        }
        const char* start = m_P;
        while (m_P < m_End && !std::isspace(static_cast<unsigned char>(*m_P))) ++m_P;
        return std::string_view(start, static_cast<std::size_t>(m_P - start));
    }

    int line() const { return m_Line; }

private:
    const char* m_P;
    const char* m_End;
    int m_Line = 1;
};

// Locale-independent number parsing. Doubles first, so tiny values such as 1e-40 become 0 instead
// of failing as out of range.
bool toFloat(std::string_view t, float& out) {
    if (!t.empty() && t.front() == '+') t.remove_prefix(1);
    if (t.empty()) return false;
    double value = 0.0;
    const auto result = std::from_chars(t.data(), t.data() + t.size(), value);
    if (result.ec != std::errc() || result.ptr != t.data() + t.size() || !std::isfinite(value)) return false;
    out = static_cast<float>(value);
    return std::isfinite(out);
}

bool toInt(std::string_view t, int& out) {
    if (t.empty()) return false;
    const auto result = std::from_chars(t.data(), t.data() + t.size(), out);
    return result.ec == std::errc() && result.ptr == t.data() + t.size();
}

std::string quoted(std::string_view t) {
    return t.empty() ? std::string("the end of the file") : "'" + std::string(t) + "'";
}

}  // namespace

void BvhClip::clear() {
    m_Skeleton = Skeleton();
    m_Joints.clear();
    m_ValuesPerFrame = 0;
    m_Frames = 0;
    m_FrameTime = 0.0f;
    m_Values.clear();
}

bool BvhClip::load(const std::string& utf8Path, std::string& error) {
    std::ifstream in(utf8ToPath(utf8Path), std::ios::binary);
    if (!in) {
        clear();
        error = "cannot open the file";
        return false;
    }
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return parse(text, error);
}

bool BvhClip::parse(const std::string& text, std::string& error) {
    clear();
    Tokens tokens(text);
    auto fail = [&](const std::string& what) {
        error = "line " + std::to_string(tokens.line()) + ": " + what;
        clear();
        return false;
    };
    auto readNumber = [&](float& out, const char* what) {
        const std::string_view t = tokens.next();
        if (toFloat(t, out)) return true;
        error = "line " + std::to_string(tokens.line()) + ": expected " + what + ", found " + quoted(t);
        return false;
    };

    std::string_view t = tokens.next();
    if (t != "HIERARCHY") return fail("expected HIERARCHY at the start of the file, found " + quoted(t));

    std::vector<int> open;  // joints whose '{' is not closed yet
    for (;;) {
        t = tokens.next();
        if (t == "ROOT" || t == "JOINT") {
            if (t == "ROOT" && !open.empty()) return fail("ROOT inside another joint");
            if (t == "JOINT" && open.empty()) return fail("JOINT outside of a joint");
            const std::string_view name = tokens.next();
            if (name.empty() || name == "{" || name == "}") return fail("missing joint name after " + std::string(t));
            m_Skeleton.names.emplace_back(name);
            m_Skeleton.parents.push_back(open.empty() ? -1 : open.back());
            m_Skeleton.offsets.push_back(Eigen::Vector3f::Zero());
            m_Joints.emplace_back();
            if ((t = tokens.next()) != "{") return fail("expected '{' after joint " + std::string(name) + ", found " + quoted(t));
            open.push_back(m_Skeleton.size() - 1);
        } else if (t == "End") {
            if (open.empty()) return fail("End Site outside of a joint");
            if ((t = tokens.next()) != "Site") return fail("expected 'Site' after End, found " + quoted(t));
            if ((t = tokens.next()) != "{") return fail("expected '{' after End Site, found " + quoted(t));
            if ((t = tokens.next()) != "OFFSET") return fail("expected OFFSET in End Site, found " + quoted(t));
            float ignored;
            for (int k = 0; k < 3; ++k)
                if (!readNumber(ignored, "a number after OFFSET")) { clear(); return false; }
            if ((t = tokens.next()) != "}") return fail("expected '}' after the End Site OFFSET, found " + quoted(t));
        } else if (t == "OFFSET") {
            if (open.empty()) return fail("OFFSET outside of a joint");
            Eigen::Vector3f& offset = m_Joints[open.back()].offset;
            for (int k = 0; k < 3; ++k)
                if (!readNumber(offset[k], "a number after OFFSET")) { clear(); return false; }
            m_Skeleton.offsets[open.back()] = offset;
        } else if (t == "CHANNELS") {
            if (open.empty()) return fail("CHANNELS outside of a joint");
            JointData& joint = m_Joints[open.back()];
            if (!joint.channels.empty()) return fail("second CHANNELS line for joint " + m_Skeleton.names[open.back()]);
            int count = 0;
            if (!toInt(t = tokens.next(), count) || count < 0 || count > 6)
                return fail("expected a channel count from 0 to 6, found " + quoted(t));
            joint.firstValue = m_ValuesPerFrame;
            for (int k = 0; k < count; ++k) {
                t = tokens.next();
                if (t == "Xposition") joint.channels.push_back(Channel::XPosition);
                else if (t == "Yposition") joint.channels.push_back(Channel::YPosition);
                else if (t == "Zposition") joint.channels.push_back(Channel::ZPosition);
                else if (t == "Xrotation") joint.channels.push_back(Channel::XRotation);
                else if (t == "Yrotation") joint.channels.push_back(Channel::YRotation);
                else if (t == "Zrotation") joint.channels.push_back(Channel::ZRotation);
                else return fail("unknown channel " + quoted(t));
            }
            m_ValuesPerFrame += count;
        } else if (t == "}") {
            if (open.empty()) return fail("'}' without a matching '{'");
            open.pop_back();
        } else if (t == "MOTION") {
            if (!open.empty()) return fail("MOTION before joint " + m_Skeleton.names[open.back()] + " is closed");
            break;
        } else if (t.empty()) {
            return fail("the file ends before the MOTION section");
        } else {
            return fail("unexpected " + quoted(t) + " in the hierarchy");
        }
    }
    if (m_Skeleton.size() == 0) return fail("no joints before MOTION");

    if ((t = tokens.next()) != "Frames:") return fail("expected 'Frames:' after MOTION, found " + quoted(t));
    int frames = 0;
    if (!toInt(t = tokens.next(), frames) || frames < 1) return fail("expected a frame count of at least 1, found " + quoted(t));
    if ((t = tokens.next()) != "Frame") return fail("expected 'Frame Time:', found " + quoted(t));
    if ((t = tokens.next()) != "Time:") return fail("expected 'Frame Time:', found 'Frame " + std::string(t) + "'");
    float frameTime = 0.0f;
    if (!readNumber(frameTime, "the frame time")) { clear(); return false; }
    if (frameTime <= 0.0f) return fail("the frame time must be positive");

    m_Values.resize(static_cast<std::size_t>(frames) * m_ValuesPerFrame);
    for (std::size_t i = 0; i < m_Values.size(); ++i) {
        t = tokens.next();
        if (!toFloat(t, m_Values[i])) {
            const std::size_t frame = i / m_ValuesPerFrame;
            return fail(t.empty() ? "the file ends in frame " + std::to_string(frame) + " of the " +
                                        std::to_string(frames) + " it announces"
                                  : "expected a channel value in frame " + std::to_string(frame) + ", found " + quoted(t));
        }
    }
    m_Frames = frames;
    m_FrameTime = frameTime;
    error.clear();
    return true;
}

void BvhClip::computePose(int frame, Pose& pose) const {
    if (m_Frames == 0) {
        pose.rotations.clear();
        pose.positions.clear();
        return;
    }
    const int n = m_Skeleton.size();
    pose.rotations.resize(n);
    pose.positions.resize(n);
    frame = std::clamp(frame, 0, m_Frames - 1);
    const float* values = m_Values.data() + static_cast<std::size_t>(frame) * m_ValuesPerFrame;
    constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

    for (int j = 0; j < n; ++j) {
        const JointData& joint = m_Joints[j];
        Eigen::Matrix3f local = Eigen::Matrix3f::Identity();
        Eigen::Vector3f translation = joint.offset;
        for (std::size_t c = 0; c < joint.channels.size(); ++c) {
            const float v = values[joint.firstValue + c];
            switch (joint.channels[c]) {
                case Channel::XPosition: translation.x() = v; break;
                case Channel::YPosition: translation.y() = v; break;
                case Channel::ZPosition: translation.z() = v; break;
                case Channel::XRotation: local = local * Eigen::AngleAxisf(v * kDegToRad, Eigen::Vector3f::UnitX()).toRotationMatrix(); break;
                case Channel::YRotation: local = local * Eigen::AngleAxisf(v * kDegToRad, Eigen::Vector3f::UnitY()).toRotationMatrix(); break;
                case Channel::ZRotation: local = local * Eigen::AngleAxisf(v * kDegToRad, Eigen::Vector3f::UnitZ()).toRotationMatrix(); break;
            }
        }
        const int parent = m_Skeleton.parents[j];
        if (parent < 0) {
            pose.rotations[j] = local;
            pose.positions[j] = translation;
        } else {
            pose.rotations[j] = pose.rotations[parent] * local;
            pose.positions[j] = pose.positions[parent] + pose.rotations[parent] * translation;
        }
    }
}

// ---------------------------------------------------------------- player

void BvhPlayer::setClip(const MotionClip* clip) {
    m_Clip = clip;
    m_Time = 0.0;
    m_Playing = false;
    if (m_Clip && !m_Clip->empty()) {
        m_Frame = 0;
        m_Clip->computePose(0, m_Pose);
    } else {
        m_Frame = -1;
        m_Pose = Pose();
    }
    m_Changed = true;
}

const Skeleton& BvhPlayer::skeleton() const {
    static const Skeleton none;
    return m_Clip ? m_Clip->skeleton() : none;
}

bool BvhPlayer::update(float dt) {
    if (!m_Clip || m_Clip->empty()) return false;
    const int last = m_Clip->frameCount() - 1;
    if (m_Playing && dt > 0.0f) {
        m_Time += dt;
        if (m_Time >= m_Clip->duration()) {
            if (m_Loop) {
                m_Time = std::fmod(m_Time, m_Clip->duration());
            } else {
                m_Time = last * static_cast<double>(m_Clip->frameTime());
                m_Playing = false;
            }
        }
    }
    const int frame = std::clamp(static_cast<int>(m_Time / m_Clip->frameTime()), 0, last);
    bool changed = m_Changed;
    if (frame != m_Frame) {
        m_Frame = frame;
        m_Clip->computePose(frame, m_Pose);
        changed = true;
    }
    m_Changed = false;
    return changed;
}

void BvhPlayer::seek(int frame) {
    if (!m_Clip || m_Clip->empty()) return;
    m_Frame = std::clamp(frame, 0, m_Clip->frameCount() - 1);
    m_Time = m_Frame * static_cast<double>(m_Clip->frameTime());
    m_Clip->computePose(m_Frame, m_Pose);
    m_Changed = true;
}
