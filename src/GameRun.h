#pragma once

#include "Playback.h"

// The wall game without a window (--play clip --game level): the clip drives the mesh, one solve per
// clip frame, and each wall's fit is printed. With options.csvPath, one row per frame with the fit and the
// fill of the character in every hole of the level; with options.imageDir, a picture of each wall at its
// arrival.
// Returns the exit code: 0, or 1 if the level, the clip, the mesh or the binding cannot be used.
int runGame(const PlaybackOptions& options);
