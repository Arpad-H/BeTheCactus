#include "MocopiClip.h"

#include <algorithm>

#include "MocopiReceiver.h"

bool MocopiClip::load(const std::string& utf8Path, std::string& error) {
    *this = MocopiClip();
    std::vector<CapturedDatagram> datagrams;
    if (!readCapture(utf8Path, datagrams, error)) return false;
    bool haveSkeleton = false;
    std::vector<mocopi::Packet> frames;
    std::vector<double> arrivals;
    for (const CapturedDatagram& datagram : datagrams) {
        mocopi::Packet packet;
        std::string ignored;
        if (!mocopi::parsePacket(datagram.bytes.data(), datagram.bytes.size(), packet, ignored)) continue;
        if (packet.kind == mocopi::Packet::Kind::Skeleton) {
            if (!haveSkeleton && !mocopi::makeSkeleton(packet, m_Skeleton, error)) {
                error = "its skeleton definition cannot be used: " + error;
                *this = MocopiClip();
                return false;
            }
            haveSkeleton = true;
            continue;
        }
        if (!frames.empty()) {  // as the receiver does: up to 50 frames behind the last one, within 1 s, is late
            const long long step = static_cast<long long>(packet.frame) - static_cast<long long>(frames.back().frame);
            if (step <= 0 && step >= -50 && datagram.seconds - arrivals.back() < 1.0) continue;
        }
        arrivals.push_back(datagram.seconds);
        frames.push_back(std::move(packet));
    }
    if (!haveSkeleton || frames.empty()) {
        error = haveSkeleton ? "it holds no frames" : "it holds no skeleton definition";
        *this = MocopiClip();
        return false;
    }
    std::vector<double> intervals;
    for (std::size_t i = 1; i < frames.size(); ++i)
        if (frames[i].frame == frames[i - 1].frame + 1) intervals.push_back(arrivals[i] - arrivals[i - 1]);
    if (!intervals.empty()) {
        std::nth_element(intervals.begin(), intervals.begin() + intervals.size() / 2, intervals.end());
        const double median = intervals[intervals.size() / 2];
        if (median > 0.001 && median < 1.0) m_FrameTime = static_cast<float>(median);
    }
    m_Frames = std::move(frames);
    return true;
}

void MocopiClip::computePose(int frame, Pose& pose) const {
    if (m_Frames.empty()) {
        pose = Pose();
        return;
    }
    mocopi::computePose(m_Skeleton, m_Frames[std::clamp(frame, 0, frameCount() - 1)], pose);
}
