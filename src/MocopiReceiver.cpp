#include "MocopiReceiver.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#endif

#include <algorithm>
#include <bit>

#include "AssetPath.h"

namespace {

#ifdef _WIN32
using SocketHandle = SOCKET;
using AddressLength = int;
int lastSocketError() { return WSAGetLastError(); }
void closeSocket(SocketHandle s) { closesocket(s); }
#else
using SocketHandle = int;
using AddressLength = socklen_t;
int lastSocketError() { return errno; }
void closeSocket(SocketHandle s) { close(s); }
#endif
const std::uintptr_t kNoSocket = ~std::uintptr_t(0);  // INVALID_SOCKET and -1 alike

SocketHandle handleOf(std::uintptr_t s) { return static_cast<SocketHandle>(s); }

std::string describeSocketError(int code) {
#ifdef _WIN32
    switch (code) {
        case WSAEADDRINUSE: return "another program uses this port";
        case WSAEADDRNOTAVAIL: return "this computer has no such address";
        case WSAEACCES: return "access denied (another program may hold the port exclusively)";
        default: return "socket error " + std::to_string(code);
    }
#else
    switch (code) {
        case EADDRINUSE: return "another program uses this port";
        case EADDRNOTAVAIL: return "this computer has no such address";
        default: return std::strerror(code);
    }
#endif
}

const char kCaptureMagic[] = "mocopi capture 1\n";
const std::size_t kCaptureMagicSize = sizeof kCaptureMagic - 1;

// A frame number at most this far behind the last one, within a second of it, is a late or repeated
// frame; further back, the numbers started over. A jump ahead beyond kMaxGap is also a new stream.
const long long kReorderWindow = 50;
const long long kMaxGap = 3000;

void putLE(unsigned char* out, std::uint64_t value, int bytes) {
    for (int k = 0; k < bytes; ++k) out[k] = static_cast<unsigned char>(value >> (8 * k));
}

std::uint64_t getLE(const unsigned char* in, int bytes) {
    std::uint64_t value = 0;
    for (int k = 0; k < bytes; ++k) value |= static_cast<std::uint64_t>(in[k]) << (8 * k);
    return value;
}

}  // namespace

MocopiReceiver::~MocopiReceiver() { stop(); }

bool MocopiReceiver::start(int port, std::string& error, const std::string& address) {
    stop();
    if (port < 1 || port > 65535) {
        error = "the port must be from 1 to 65535";
        return false;
    }
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(static_cast<unsigned short>(port));
    if (inet_pton(AF_INET, address.c_str(), &local.sin_addr) != 1) {
        error = "'" + address + "' is not an IPv4 address";
        return false;
    }
#ifdef _WIN32
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0) {
        error = "Windows sockets are not available";
        return false;
    }
    m_WinsockStarted = true;
#endif
    const SocketHandle s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (static_cast<std::uintptr_t>(s) == kNoSocket) {
        error = "cannot open a UDP socket: " + describeSocketError(lastSocketError());
        stop();
        return false;
    }
    const int bufferSize = 1 << 20;  // about 600 packets, if this thread is ever held up
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&bufferSize), sizeof bufferSize);
    if (bind(s, reinterpret_cast<const sockaddr*>(&local), sizeof local) != 0) {
        error = "cannot listen on " + address + ":" + std::to_string(port) + ": " + describeSocketError(lastSocketError());
        closeSocket(s);
        stop();
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(m_Mutex);
        m_Stats = Stats();
        m_FrameArrivals.clear();
        m_SkeletonSerial = 0;
        m_Skeleton = mocopi::Packet();
        m_HasNewFrame = false;
        m_HaveFrameNumber = false;
    }
    m_Socket = static_cast<std::uintptr_t>(s);
    m_Port = port;
    m_Address = address;
    m_StopRequested = false;
    m_Thread = std::thread(&MocopiReceiver::run, this);
    return true;
}

void MocopiReceiver::stop() {
    if (m_Thread.joinable()) {
        m_StopRequested = true;
        m_Thread.join();
    }
    if (m_Socket != kNoSocket) {
        closeSocket(handleOf(m_Socket));
        m_Socket = kNoSocket;
    }
    stopCapture();
#ifdef _WIN32
    if (m_WinsockStarted) {
        WSACleanup();
        m_WinsockStarted = false;
    }
#endif
}

void MocopiReceiver::run() {
    const SocketHandle s = handleOf(m_Socket);
    std::vector<unsigned char> buffer(65536);
    while (!m_StopRequested) {
        fd_set readable;
        FD_ZERO(&readable);
        FD_SET(s, &readable);
        timeval timeout{0, 100000};  // look at the stop flag ten times a second
        const int ready = select(static_cast<int>(s) + 1, &readable, nullptr, nullptr, &timeout);
        if (ready < 0) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        if (ready <= 0) continue;
        sockaddr_in from{};
        AddressLength fromLength = sizeof from;
        const int received = static_cast<int>(recvfrom(s, reinterpret_cast<char*>(buffer.data()), static_cast<int>(buffer.size()),
                                                       0, reinterpret_cast<sockaddr*>(&from), &fromLength));
        const Clock::time_point arrival = Clock::now();
        if (received < 0) continue;  // for example a datagram larger than the buffer: not mocopi's
        char text[INET_ADDRSTRLEN] = {};
        inet_ntop(AF_INET, &from.sin_addr, text, sizeof text);
        handle(buffer.data(), static_cast<std::size_t>(received), arrival, std::string(text) + ":" + std::to_string(ntohs(from.sin_port)));
    }
}

void MocopiReceiver::handle(const unsigned char* data, std::size_t size, Clock::time_point arrival, const std::string& sender) {
    mocopi::Packet packet;
    std::string error;
    const bool valid = mocopi::parsePacket(data, size, packet, error);

    std::lock_guard<std::mutex> lock(m_Mutex);
    ++m_Stats.datagrams;
    m_LastData = arrival;
    m_Stats.sender = sender;
    if (m_Capture.is_open()) {
        unsigned char header[12];
        putLE(header, std::bit_cast<std::uint64_t>(std::chrono::duration<double>(arrival - m_CaptureStart).count()), 8);
        putLE(header + 8, size, 4);
        m_Capture.write(reinterpret_cast<const char*>(header), sizeof header);
        m_Capture.write(reinterpret_cast<const char*>(data), static_cast<std::streamsize>(size));
        if (arrival - m_LastFlush > std::chrono::seconds(1)) {
            m_Capture.flush();
            m_LastFlush = arrival;
        }
    }
    if (!valid) {
        ++m_Stats.invalid;
        m_Stats.lastError = error;
        return;
    }
    if (packet.kind == mocopi::Packet::Kind::Skeleton) {
        ++m_Stats.skeletons;
        if (m_SkeletonSerial == 0 || !mocopi::sameSkeleton(packet, m_Skeleton)) {
            m_Skeleton = std::move(packet);
            ++m_SkeletonSerial;
        }
        return;
    }

    ++m_Stats.frames;
    m_FrameArrivals.push_back(arrival);
    while (!m_FrameArrivals.empty() && arrival - m_FrameArrivals.front() > std::chrono::seconds(1)) m_FrameArrivals.pop_front();
    if (m_HaveFrameNumber) {
        const long long step = static_cast<long long>(packet.frame) - static_cast<long long>(m_LastFrameNumber);
        const bool recent = arrival - m_LastFrameArrival < std::chrono::seconds(1);
        if (step <= 0 && step >= -kReorderWindow && recent) {
            ++m_Stats.late;
            return;
        }
        if (step > 1 && step <= kMaxGap) m_Stats.lost += static_cast<std::uint64_t>(step - 1);
        else if (step != 1) ++m_Stats.restarts;
    }
    m_HaveFrameNumber = true;
    m_LastFrameNumber = packet.frame;
    m_LastFrameArrival = arrival;
    if (m_HasNewFrame) ++m_Stats.skipped;
    m_Frame = std::move(packet);
    m_FrameArrival = arrival;
    m_HasNewFrame = true;
}

int MocopiReceiver::skeletonSerial() const {
    std::lock_guard<std::mutex> lock(m_Mutex);
    return m_SkeletonSerial;
}

mocopi::Packet MocopiReceiver::skeleton() const {
    std::lock_guard<std::mutex> lock(m_Mutex);
    return m_Skeleton;
}

bool MocopiReceiver::takeFrame(mocopi::Packet& frame, Clock::time_point& arrival) {
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (!m_HasNewFrame) return false;
    std::swap(frame, m_Frame);
    arrival = m_FrameArrival;
    m_HasNewFrame = false;
    return true;
}

MocopiReceiver::Stats MocopiReceiver::stats() const {
    std::lock_guard<std::mutex> lock(m_Mutex);
    Stats stats = m_Stats;
    const Clock::time_point now = Clock::now();
    stats.framesPerSecond = static_cast<float>(
        std::count_if(m_FrameArrivals.begin(), m_FrameArrivals.end(),
                      [&](const Clock::time_point& t) { return now - t <= std::chrono::seconds(1); }));
    stats.secondsSinceData = m_Stats.datagrams == 0 ? -1.0f : std::chrono::duration<float>(now - m_LastData).count();
    return stats;
}

// ---------------------------------------------------------------- capture

bool MocopiReceiver::startCapture(const std::string& utf8Path, std::string& error) {
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Capture.is_open()) m_Capture.close();
    m_Capture.clear();
    m_Capture.open(utf8ToPath(utf8Path), std::ios::binary | std::ios::trunc);
    if (!m_Capture) {
        error = "cannot write the file";
        return false;
    }
    m_Capture.write(kCaptureMagic, static_cast<std::streamsize>(kCaptureMagicSize));
    m_CaptureStart = m_LastFlush = Clock::now();
    return true;
}

void MocopiReceiver::stopCapture() {
    std::lock_guard<std::mutex> lock(m_Mutex);
    if (m_Capture.is_open()) m_Capture.close();
}

bool MocopiReceiver::capturing() const {
    std::lock_guard<std::mutex> lock(m_Mutex);
    return m_Capture.is_open();
}

MocopiReceiver::Clock::time_point MocopiReceiver::captureStart() const {
    std::lock_guard<std::mutex> lock(m_Mutex);
    return m_CaptureStart;
}

bool readCapture(const std::string& utf8Path, std::vector<CapturedDatagram>& datagrams, std::string& error) {
    datagrams.clear();
    std::ifstream in(utf8ToPath(utf8Path), std::ios::binary);
    if (!in) {
        error = "cannot open the file";
        return false;
    }
    std::string magic(kCaptureMagicSize, '\0');
    in.read(magic.data(), static_cast<std::streamsize>(magic.size()));
    if (!in || magic != kCaptureMagic) {
        error = "not a mocopi capture (it does not start with \"mocopi capture 1\")";
        return false;
    }
    for (;;) {
        unsigned char header[12];
        in.read(reinterpret_cast<char*>(header), sizeof header);
        if (in.gcount() < static_cast<std::streamsize>(sizeof header)) break;  // the end, or a cut-off record
        CapturedDatagram datagram;
        datagram.seconds = std::bit_cast<double>(getLE(header, 8));
        const std::uint64_t size = getLE(header + 8, 4);
        if (size > 65536) {
            error = "record " + std::to_string(datagrams.size()) + " claims " + std::to_string(size) + " bytes: the file is damaged";
            return false;
        }
        datagram.bytes.resize(static_cast<std::size_t>(size));
        in.read(reinterpret_cast<char*>(datagram.bytes.data()), static_cast<std::streamsize>(size));
        if (in.gcount() < static_cast<std::streamsize>(size)) break;
        datagrams.push_back(std::move(datagram));
    }
    return true;
}

// ---------------------------------------------------------------- addresses

std::vector<std::string> localIPv4Addresses() {
    std::vector<std::string> addresses;
#ifdef _WIN32
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0) return addresses;
#endif
    auto add = [&](const in_addr& address) {
        const unsigned char* b = reinterpret_cast<const unsigned char*>(&address);  // network order
        if (b[0] == 0 || b[0] == 127 || (b[0] == 169 && b[1] == 254)) return;
        char text[INET_ADDRSTRLEN] = {};
        if (!inet_ntop(AF_INET, &address, text, sizeof text)) return;
        if (std::find(addresses.begin(), addresses.end(), text) == addresses.end()) addresses.push_back(text);
    };
    // The default route's address: a UDP socket "connected" to a documentation address (192.0.2.1,
    // never routed) knows which local address it would send from. Nothing is sent.
    const SocketHandle s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (static_cast<std::uintptr_t>(s) != kNoSocket) {
        sockaddr_in remote{};
        remote.sin_family = AF_INET;
        remote.sin_port = htons(9);
        inet_pton(AF_INET, "192.0.2.1", &remote.sin_addr);
        if (connect(s, reinterpret_cast<const sockaddr*>(&remote), sizeof remote) == 0) {
            sockaddr_in local{};
            AddressLength length = sizeof local;
            if (getsockname(s, reinterpret_cast<sockaddr*>(&local), &length) == 0) add(local.sin_addr);
        }
        closeSocket(s);
    }
    // and every other address of the host name
    char host[256] = {};
    if (gethostname(host, sizeof host - 1) == 0) {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* list = nullptr;
        if (getaddrinfo(host, nullptr, &hints, &list) == 0) {
            for (const addrinfo* a = list; a; a = a->ai_next)
                if (a->ai_family == AF_INET) add(reinterpret_cast<const sockaddr_in*>(a->ai_addr)->sin_addr);
            freeaddrinfo(list);
        }
    }
#ifdef _WIN32
    WSACleanup();
#endif
    return addresses;
}
