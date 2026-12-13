#pragma once

#include <string>
#include <vector>

// A level of the wall game: which walls come, and when. Saved as a text file in assets/levels/. A wall's
// hole is the shape the character takes in one frame of the level's clip, so the same level works for
// every character.
struct WallSpec {
    int frame = 0;          // the hole: the character's pose in this frame of the clip
    int at = 0;             // timing clip: it reaches the character in this frame (default: the hole's own)
    float margin = 5.0f;    // how much wider than the character the hole is, in % of the character's height
    float approach = 4.0f;  // seconds from its appearance until it reaches the character
    float pause = 1.0f;     // timing sequence: seconds until the next wall appears
};

struct WallLevel {
    enum class Timing {
        Clip,      // each wall arrives when the clip reaches its frame: a demo of the clip, and the self-test
        Sequence,  // one wall after the other, for a player
    };

    std::string path;             // the file it was read from (UTF-8)
    std::string name;             // shown in the list of levels; the file's name if it gives none
    std::string clip;             // file name of the clip the holes are made from
    Timing timing = Timing::Sequence;
    // To pass a wall, every part of the character (an arm, an ear, ...) has to be in the hole with at least
    // 'pass' % of its area, and has to cover at least 'fill' % of its place in the hole: otherwise a part
    // could hide in front of the body and fit every hole. fill 0: only touching the wall counts.
    float pass = 90.0f;
    float fill = 50.0f;
    std::vector<WallSpec> walls;  // in the file's order; timing clip: sorted by arrival

    // Leaves the level unchanged on failure and describes the problem, with the line number.
    bool load(const std::string& utf8Path, std::string& error);
};

// A level named on the command line: the path itself if that file exists, otherwise the file of that
// name in assets/levels/, with or without its ".txt".
std::string resolveLevelPath(const std::string& nameOrPath);
// The level files in assets/levels/, sorted by name.
std::vector<std::string> levelFiles();
// Where the level's clip is: 'loadedClip' if that is the file's name, next to the level, or in
// assets/mocap/. Empty if it is in none of them.
std::string findLevelClip(const WallLevel& level, const std::string& loadedClip);
