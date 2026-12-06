#pragma once

#include <string>
#include <vector>

// Headless motion-capture playback (--play): drives a mesh with a BVH clip through the same
// MocapDriver as the GUI, one solve per clip frame, for each ARAP variant, and reports the solve
// time and shape measures; optionally one CSV row per frame (for regression checks).
struct PlaybackOptions {
    std::string clip;                     // BVH file
    std::string mesh = "cactus.obj";      // a path, or a file name in the assets folder
    std::vector<std::string> variants = { "eigen", "sr", "ae", "arap" };
    int iterations = 10;                  // per clip frame
    int frames = 0;                       // 0: the whole clip
    std::string csvPath;
    std::string bindingPath;              // a saved binding instead of the automatic one
    std::string saveBindingPath;          // save the binding that is used
    std::string mapping;                  // "mirror" or "anatomical"; empty: the binding's
    float scale = 0.0f;                   // > 0: replaces the binding's scale multiplier
    bool followTurns = false;             // let the body's turns move the mesh
    std::vector<int> objFrames;           // write the mesh at these frames as <objDir>/<variant>_<frame>.obj
    std::string objDir = ".";
};

// Returns the exit code: 0, or 1 if the clip, the mesh or the binding cannot be used.
int runPlayback(const PlaybackOptions& options);
