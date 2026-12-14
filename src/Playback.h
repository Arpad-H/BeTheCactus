#pragma once

#include <string>
#include <vector>

class DeformableModel;
class MocapDriver;

// Headless motion-capture playback (--play): drives a mesh with a BVH clip through the same
// MocapDriver as the GUI, one solve per clip frame, for each deformer, and reports the solve
// time and shape measures; optionally one CSV row per frame (for regression checks).
struct PlaybackOptions {
    std::string clip;                     // BVH file
    std::string mesh = "cactus.obj";      // a path, or a file name in the assets folder
    std::vector<std::string> variants = { "eigen", "sr", "ae", "arap", "lbs" };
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
    // the wall game (GameRun.h)
    std::string level;                    // play this level instead of the plain clip
    std::string holes;                    // whose holes the walls have: one variant's for all; empty: each its own
    std::string imageDir;                 // a picture of each wall at its arrival, in this folder
    std::string filmDir;                  // the game as it looks in the window: pictures in this folder
    int filmEvery = 2;                    // one picture for every so many frames of the clip
    int filmWidth = 1280, filmHeight = 720;
    std::string logFolder;                // write the tables of the session log into a new folder in this one
};

// The options that concern the driver, for one whose mesh (and clip) is loaded: binding, mapping, scale and
// turns. If the binding cannot be used, 'error' says why; the driver keeps its own and takes the other options.
bool applyDriverOptions(MocapDriver& driver, const PlaybackOptions& options, std::string& error);
// Prints what is played: the clip, the mesh, the axes, the scale, the binding and the driver's warnings.
void printPlaybackSetup(const MocapDriver& driver, const DeformableModel& model, const std::string& meshPath);

// Returns the exit code: 0, or 1 if the clip, the mesh or the binding cannot be used.
int runPlayback(const PlaybackOptions& options);
