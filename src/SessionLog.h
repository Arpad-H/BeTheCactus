#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <string>

#include "Metrics.h"

class DeformableModel;
class MocapDriver;
class WallGame;

// Writes down what happens in the wall game. Each session gets a folder of its own with three tables:
//   rounds.csv  one row per round: a level from its first moment until it ended or was stopped
//   walls.csv   one row per wall that reached the character
//   frames.csv  one row per pose the character took
// Every row begins with the same columns (session, participant, round, character, deformer, level and so
// on), so the tables of many sessions can be put together as they are. They hold a participant's number,
// but no names, no network addresses and no folders.
//
// Like the game it needs no window: the game without one (--play with --game) writes the same tables.
class SessionLog {
public:
    // What is played in a round.
    struct Round {
        std::string character;      // the mesh's file name without its ending
        std::string deformer;       // its command-line name
        std::string level;          // the level's file name without its ending
        std::string kind = "free";  // "study", "practice", or "free": a game outside of a study
        int studyRound = 0;         // its place in the participant's order, from 1; 0: none
        std::string study;          // the study file's name without its ending
    };

    ~SessionLog() { stop(); }

    // Makes a folder named after the time and the participant (0: none) in 'utf8Folder', with the tables.
    bool start(const std::string& utf8Folder, int participant, std::string& error);
    void stop();
    bool on() const { return m_Rounds.is_open(); }
    const std::string& folder() const { return m_Folder; }
    bool failed() const { return m_Failed; }  // a table could not be written, for example because the disk is full

    // Call beginRound() when a level was started, update() once per frame after the game's update(), and
    // endRound() before the level is stopped. A level that is stopped before its walls come leaves no row.
    // 'dt' is the time since the last image (0 without a window), 'newPose' whether the driver's update()
    // moved the character.
    void beginRound(const Round& round);
    void update(const WallGame& game, const MocapDriver& driver, const DeformableModel& model, float dt, bool newPose);
    void endRound(const WallGame& game, const MocapDriver& driver);

    static std::string defaultFolder();  // "sessions" next to the assets folder
    static int sessionsOf(const std::string& utf8Folder, int participant);  // how many this participant has there

private:
    using Clock = std::chrono::steady_clock;
    struct Average {
        int count = 0;
        double sum = 0.0, highest = 0.0;
        void add(double value);
        double mean() const { return count > 0 ? sum / count : 0.0; }
    };
    void startRunning(const WallGame& game, const MocapDriver& driver);
    void writeWall(const WallGame& game, std::size_t wall);
    void finishFrame(const MocapDriver& driver);  // completes the last frame's row and writes it
    void flush();

    std::string m_Folder;   // absolute
    std::string m_Session;  // its name
    int m_Participant = 0;
    std::ofstream m_Rounds, m_Walls, m_Frames;
    bool m_Failed = false;
    Clock::time_point m_Flushed{};

    // the current round
    Round m_Round;
    bool m_Open = false;       // between beginRound() and its end
    bool m_Running = false;    // its walls come
    bool m_FirstImage = false; // the last update() was the one in which they began to come
    int m_Number = 0;          // counts the rounds whose walls came
    std::string m_Key;         // the columns every row begins with
    std::string m_Source, m_Binding, m_CalibratedAt, m_Started;
    double m_StartClock = 0.0;
    std::uint64_t m_Received = 0, m_Lost = 0;  // the stream's counts when the walls began to come
    std::size_t m_WallsWritten = 0;
    ShapeSummary m_Shape;
    Average m_Solve, m_Delay, m_Image;
    // The last pose's row waits for the next update(): how long it took to the screen is known then.
    std::string m_Waiting;
    bool m_WaitingForDelay = false;  // it is a new frame of the live stream
    long long m_SourceFrame = -1;    // of the last row
};
