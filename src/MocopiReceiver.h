#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "MocopiPacket.h"

// Receives mocopi's live stream on a UDP port, in a thread of its own. The render loop takes the
// newest frame; a frame it did not take before the next one arrived is skipped, so it never falls
// behind. The newest skeleton definition stays until a different one arrives. Optionally every
// datagram goes to a capture file, with its arrival time.
class MocopiReceiver {
public:
    using Clock = std::chrono::steady_clock;

    struct Stats {
        std::uint64_t datagrams = 0;
        std::uint64_t skeletons = 0;
        std::uint64_t frames = 0;
        std::uint64_t invalid = 0;       // datagrams that are not packets of mocopi's format
        std::uint64_t lost = 0;          // frame numbers that never arrived
        std::uint64_t late = 0;          // frames not newer than one received before (not used)
        std::uint64_t skipped = 0;       // frames replaced by a newer one before they were taken
        std::uint64_t restarts = 0;      // the frame numbers started over (a new stream)
        float framesPerSecond = 0.0f;    // over the last second
        float secondsSinceData = -1.0f;  // since the last datagram; -1 before the first
        std::string sender;              // address of the last datagram
        std::string lastError;           // why the last invalid datagram was rejected
    };

    MocopiReceiver() = default;
    ~MocopiReceiver();
    MocopiReceiver(const MocopiReceiver&) = delete;
    MocopiReceiver& operator=(const MocopiReceiver&) = delete;

    // Listens on 'port' at 'address', an IPv4 address of this computer (0.0.0.0: all of them).
    // Starting again first stops and forgets everything received.
    bool start(int port, std::string& error, const std::string& address = "0.0.0.0");
    void stop();  // also ends a capture
    bool running() const { return m_Thread.joinable(); }
    int port() const { return m_Port; }
    const std::string& address() const { return m_Address; }

    // Grows by one with every skeleton definition that differs from the previous one (0: none yet).
    int skeletonSerial() const;
    mocopi::Packet skeleton() const;  // the newest definition
    // The newest frame and its arrival time, if one arrived since the last call.
    bool takeFrame(mocopi::Packet& frame, Clock::time_point& arrival);
    Stats stats() const;

    // Capture file: a text line "mocopi capture 1", then per datagram its arrival time in seconds since
    // the capture started (float64), its size (uint32), both little endian, and its bytes.
    bool startCapture(const std::string& utf8Path, std::string& error);
    void stopCapture();
    bool capturing() const;
    Clock::time_point captureStart() const;

private:
    void run();
    void handle(const unsigned char* data, std::size_t size, Clock::time_point arrival, const std::string& sender);

    std::uintptr_t m_Socket = ~std::uintptr_t(0);
    bool m_WinsockStarted = false;
    int m_Port = 0;
    std::string m_Address;
    std::thread m_Thread;
    std::atomic<bool> m_StopRequested{false};

    mutable std::mutex m_Mutex;  // everything below
    Stats m_Stats;
    std::deque<Clock::time_point> m_FrameArrivals;  // the last second's
    Clock::time_point m_LastData{};
    int m_SkeletonSerial = 0;
    mocopi::Packet m_Skeleton;
    bool m_HasNewFrame = false;
    mocopi::Packet m_Frame;
    Clock::time_point m_FrameArrival{};
    bool m_HaveFrameNumber = false;
    std::uint32_t m_LastFrameNumber = 0;
    Clock::time_point m_LastFrameArrival{};
    std::ofstream m_Capture;
    Clock::time_point m_CaptureStart{}, m_LastFlush{};
};

struct CapturedDatagram {
    double seconds = 0.0;  // arrival, since the capture started
    std::vector<unsigned char> bytes;
};

// Reads a capture file. A record cut off at the end (the program was stopped) is left out.
bool readCapture(const std::string& utf8Path, std::vector<CapturedDatagram>& datagrams, std::string& error);

// The IPv4 addresses of this computer that a phone on the same network could send to (no loopback or
// link-local ones), the address of the default route first.
std::vector<std::string> localIPv4Addresses();
