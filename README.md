This project started as a copy of [Arpad-H/ARAP_Visualizer](https://github.com/Arpad-H/ARAP_Visualizer) at commit `4bc2f67` and is developed separately. Changes made here do not go into that repository.

## Getting started

All dependencies come from the `vcpkg` git submodule, which CMake uses as its toolchain, so clone with submodules:

```bash
git clone --recurse-submodules https://github.com/Arpad-H/BeTheCactus
cd BeTheCactus
# already cloned without submodules? run: git submodule update --init
```

The first configure downloads and builds every dependency from source (about 7 to 10 minutes on a 6-core laptop with a fast connection). Later configures reuse vcpkg's binary cache and take seconds. You need CMake 3.20 or newer and a C++20 compiler. On Linux, vcpkg may ask you to install some system packages (X11/OpenGL development headers) on the first run.

Always build the **Release** configuration: an unoptimized build makes the ARAP solvers 50–150× slower. When the compiler supports OpenMP (MSVC, GCC, or Clang with libomp), the rotation-fitting steps run on all cores; otherwise they run serially.

### Linux / macOS

```bash
cmake -S . -B build                  # CMAKE_BUILD_TYPE defaults to Release
cmake --build build --config Release -j
./build/ARAP-Visualizer
```

### Windows (Visual Studio 2022 or newer)

```powershell
cmake -S . -B build
cmake --build build --config Release
.\build\Release\ARAP-Visualizer.exe
```

The Visual Studio generator ignores `CMAKE_BUILD_TYPE`: without `--config Release`, `cmake --build` produces an unoptimized Debug build.

Clone into a folder with a short path (at most about 85 characters) that contains only ASCII characters; spaces are fine. With a longer path the first configure fails while building draco, because its files exceed Windows' 260-character limit. With characters such as `ü` or `日` vcpkg cannot run its own tools ("unable to detect the active compiler's information").

The program finds the `assets/` folder from any working directory: the build records the source tree's `assets/` path, and an `assets/` folder next to the executable also works. To use a different folder, set the `ARAP_ASSET_DIR` environment variable.

## Different ARAP classes

All variants derive from `DeformableModel`. It merges render vertices that share a position (meshes are split at normal and UV seams) into one solver vertex and keeps the fixed and movable vertex sets, so every variant handles constraints the same way in the GUI and in the evaluation.

- `EigenARAPModel` is our ARAP implementation (Eigen and the C++ standard library only).
- `SRARAPDeformer` implements an ARAP variant with smooth rotations.
- `AEARAPModel` is ARAP with additional edges between nearby vertices.
- `ARAPModel` is the reference ARAP implementation using `libigl`.

## How to use the project

Pick the mesh and the ARAP variant in the "Model Selection" window and the rendering style in the "Shading Model" window.

To deform the mesh:

1. Click **Fixed** in the "Mark Vertex Actions" window, then drag a box with the left mouse button around the vertices that must stay in place (drawn red).
2. Click **Movable**, then drag a box around the vertices you want to move (drawn green). A transform gizmo appears at their centre.
3. Drag one of the gizmo's axes with the left mouse button. The movable vertices follow the gizmo, the fixed ones stay put, and the rest of the mesh deforms as rigidly as possible.

**Deselect** removes vertices from both sets. Hold the right mouse button to orbit the camera and use the scroll wheel to zoom. Press `r` to move the mesh back to its rest pose and clear both sets.

To stay interactive, the libigl variant runs 5 iterations per frame while you drag and keeps refining for a moment after you release the gizmo (until the mesh stops moving). The other variants run a fixed number of iterations per frame (Eigen and AE 1, SR 10) and do not refine afterwards.

The ARAP variant can also be chosen on the command line: `ARAP-Visualizer eigen` (our implementation), `sr` (smooth rotations), `ae` (additional edges) or `arap` (the libigl reference, which is the default).

## Evaluation mode

`ARAP-Visualizer <variant> --eval` deforms every mesh in `assets/` the same way and prints per-mesh and mean results; no window is shown. On each mesh the bottom 10% (by height) is fixed and the highest vertex is moved by (2, -1, 2).

By default the result is compared with the libigl reference (`arap`) under the same constraints and iteration count: RMSE, max error, and relative error in % of the bounding-box diagonal. With `--no-gt` it is compared with the rest pose instead.

Both modes also report:

- the setup time (building and factorizing the linear system) and the solve time (the iterations; median of several runs; the GPU upload is not timed),
- volume preservation, the isometric error (mean relative change of edge lengths) and the conformal error (mean change of triangle angles), all relative to the rest pose.

Options: `--iters N` sets the iteration count for every variant (default 10), `--repeats N` the number of timed runs per mesh (default 3).

Earlier versions of the evaluation dropped the fixed vertices, read vertex positions in the wrong index space on meshes with split vertices, and used a different iteration count per variant, so their numbers are not comparable with the current ones.

## Credits
3D Models were taken from this repository: https://github.com/brown-cs-224/ARAP-Stencil