#pragma once

#include <string>
#include <vector>

// Moving-target benchmark (ARAP-Visualizer --bench), the motion-capture case: a fixed set of handle
// vertices gets new targets every frame, and the solver runs a fixed number of iterations per frame,
// starting from the previous frame's pose. Needs a current OpenGL context (the models own GPU buffers).
struct BenchOptions {
    std::vector<std::string> meshes;    // .obj paths or file names in assets/; empty: cactus.obj
    std::vector<std::string> variants;  // "eigen", "sr", "ae", "arap", "lbs"; empty: the four ARAP variants
    int frames = 120;
};

void runBenchmark(const BenchOptions& options);
