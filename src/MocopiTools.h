#pragma once

#include <string>

// Headless tools for mocopi's live stream (no window needed).

struct MocopiRecordOptions {
    std::string path;                  // the capture file to write
    int port = 12351;
    std::string address = "0.0.0.0";   // an IPv4 address of this computer; 0.0.0.0: all of them
    double seconds = 30.0;             // record at most this long after the first datagram
    double wait = 600.0;               // give up if nothing arrives in this time
};

// --mocopi-record: listens, writes every datagram to a capture file, and reports what arrived. It
// stops after 'seconds', or 5 s after the stream stops. Returns the exit code (1 if no frame arrived).
int runMocopiRecord(const MocopiRecordOptions& options);

// --mocopi-check: describes a capture (packet layouts, frame numbers, timing). With a BVH clip, also
// compares every received frame with the clip it was sent from (BVH Sender): it finds the units, the
// axes and the clip frame of each packet, then reports how far the received joints are from the
// file's. Returns the exit code: 0 if the capture is readable (and, with a clip, everything matches).
int runMocopiCheck(const std::string& capturePath, const std::string& clipPath);
