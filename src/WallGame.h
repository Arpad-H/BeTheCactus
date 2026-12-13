#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "MocapDriver.h"
#include "Silhouette.h"
#include "WallLevel.h"

class DeformableModel;

// The wall game: walls with a hole move toward the character, along +z. When the middle of a wall reaches
// the middle of the character, the game measures how much of the character is inside the hole.
//
// It looks at the character's silhouette part by part: what each joint drives (an arm, an ear, the lid) and
// the rest of the body. The wall's fit is that of the worst part, because every part has to get through. A
// share of the whole silhouette would hardly notice a misplaced ear: the body is large and always fits.
// The fill tells the other way round how much of each part's place in the hole the character covers.
//
// This class plays a level; it draws nothing (GameScene does) and needs no window, so the headless run
// (--play with --game) plays the same game. The character on screen is moved by its MocapDriver alone;
// the game only looks at it, and starts the clip. The holes come from a second, hidden copy of the
// character, which takes the pose of each hole's frame.
class WallGame {
public:
    WallGame();
    ~WallGame();

    enum class Phase {
        Off,        // no level
        Preparing,  // the holes are being made, one per update()
        Running,    // the walls come
        Finished,   // all walls are through; the results stay until stop() or the next start()
    };

    // A part of the character that is scored on its own.
    struct Part {
        std::string joint;           // the joint that drives it; "body" for the rest of the mesh
        std::vector<int> triangles;
    };
    // How the character fits a hole. All shares are from 0 to 1.
    struct Score {
        float fit = 0.0f;   // the lowest share of a part that is inside the hole
        int worst = 0;      // that part
        float fill = 0.0f;  // the lowest share of a part's shape in the hole's pose that the character covers
        int emptiest = 0;   // that part
    };

    struct Wall {
        WallSpec spec;
        double arrival = 0.0;  // when its middle is at the character's middle, on the level's clock (s)
        Hole hole;             // empty until it is made
        std::vector<std::vector<int>> shape;  // the parts in the hole's pose: the sample points each covers
        bool scored = false;
        Score score;           // at its arrival
        bool passed = false;   // the fit and the fill were at least the level's 'pass' and 'fill'
    };

    // The space the level plays in, in the mesh's coordinates.
    struct Arena {
        SilhouetteGrid grid;       // covers the face of the walls
        float floor = 0.0f;        // y of the floor, where the walls stand
        float height = 1.0f;       // the character's height
        Vector middle;             // the middle of the character
        float depth = 1.0f;        // the character's depth along z
    };

    // Starts a level with the mesh, the binding and the mapping of 'driver', which has to drive 'model'.
    // 'variant' is the model's ARAP variant by its command-line name: the hidden copy uses the same.
    // The driver loads the level's clip if the walls come with the clip (timing clip) or if nothing else
    // can drive the character; the live stream stays the source. A level that is on ends first. On failure
    // no level is on, but the clip may have been loaded.
    bool start(const WallLevel& level, MocapDriver& driver, DeformableModel& model, const std::string& variant, std::string& error);
    void stop();  // also call it before the model is destroyed

    // Call once per frame after the driver's update(): makes the next hole, or moves the walls and scores.
    void update(float dt);

    Phase phase() const { return m_Phase; }
    bool playing() const { return m_Phase == Phase::Preparing || m_Phase == Phase::Running; }
    int startCount() const { return m_StartCount; }  // how many levels have started: tells whether it is still the same
    const WallLevel& level() const { return m_Level; }
    const std::vector<Wall>& walls() const { return m_Walls; }
    const Arena& arena() const { return m_Arena; }
    int holesMade() const { return m_HolesMade; }

    double clock() const { return m_Clock; }
    // How far a wall still is, in approach times: 1 when it appears, 0 at the character, negative behind it.
    float distance(const Wall& wall) const { return static_cast<float>((wall.arrival - m_Clock) / wall.spec.approach); }
    bool visible(const Wall& wall) const;  // it has appeared and has not faded yet
    static constexpr float kFadeTime = 0.8f;  // seconds a wall stays visible after its arrival
    int nextWall() const;  // the first wall that is not scored yet; -1 if there is none
    int lastWall() const;  // the last scored wall; -1 if there is none

    const std::vector<Part>& parts() const { return m_Parts; }
    // The sample points each part covers now.
    const std::vector<std::vector<int>>& silhouette() const { return m_Silhouette; }
    Score scoreIn(const Wall& wall) const;     // the character now in this wall's hole
    bool wouldPass(const Score& score) const { return 100.0f * score.fit >= m_Level.pass && 100.0f * score.fill >= m_Level.fill; }
    const Score& scoreNow() const { return m_ScoreNow; }  // the character now in the next wall's hole
    int passedCount() const;
    float averageFit() const;  // over the scored walls, 0 to 1

private:
    void makeArena();
    void makeParts();
    void makeHole(Wall& wall);
    void lookAtCharacter();  // the silhouette of every part now
    void begin();  // all holes are made: the walls come
    bool arrived(const Wall& wall) const;

    Phase m_Phase = Phase::Off;
    int m_StartCount = 0;
    WallLevel m_Level;
    std::vector<Wall> m_Walls;
    Arena m_Arena;
    int m_HolesMade = 0;
    double m_Clock = 0.0;        // seconds; timing clip: the clip's time
    bool m_ClipLocked = false;   // the clip drives the character and the walls come with it
    bool m_ClipLoops = true;     // the clip's loop setting before the level
    std::vector<Part> m_Parts;
    Silhouette m_Rasterizer;
    std::vector<std::vector<int>> m_Silhouette;
    std::vector<uint8_t> m_Covered;  // per sample point: the character covers it now
    Score m_ScoreNow;

    MocapDriver* m_Driver = nullptr;
    DeformableModel* m_Model = nullptr;
    // the hidden copy that takes the holes' poses
    std::unique_ptr<DeformableModel> m_CopyModel;
    std::unique_ptr<MocapDriver> m_Copy;
};
