This project started as a copy of [Arpad-H/ARAP_Visualizer](https://github.com/Arpad-H/ARAP_Visualizer)

## Getting started

All dependencies come from the `vcpkg` git submodule, which CMake uses as its toolchain, so clone with submodules:

```bash
git clone --recurse-submodules https://github.com/Arpad-H/BeTheCactus
cd BeTheCactus
# already cloned without submodules? run: git submodule update --init
```

The first configure downloads and builds every dependency from source. You need CMake 3.20 or newer and a C++20 compiler. On Linux, vcpkg may ask you to install some system packages (X11/OpenGL development headers) on the first run.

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

To drive the mesh from outside every frame (motion capture), `DeformableModel::solveWithTargets()` moves a fixed set of vertices, each to its own target. The factorization is reused as long as the set stays the same.

## How to use the project

Pick the mesh and the ARAP variant in the "Model Selection" window and the rendering style in the "Shading Model" window.

To deform the mesh:

1. Click **Fixed** in the "Mark Vertex Actions" window, then drag a box with the left mouse button around the vertices that must stay in place (drawn red).
2. Click **Movable**, then drag a box around the vertices you want to move (drawn green). A transform gizmo appears at their centre.
3. Drag one of the gizmo's axes with the left mouse button. The movable vertices follow the gizmo, the fixed ones stay put, and the rest of the mesh deforms as rigidly as possible.

**Deselect** removes vertices from both sets. Hold the right mouse button to orbit the camera and use the scroll wheel to zoom. Press `r` to move the mesh back to its rest pose and clear both sets (keys typed into a text field, such as a file path, do not count).

The "Motion capture" window lets a recorded motion drive the mesh instead of the gizmo (see [Motion capture](#motion-capture)).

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

## Benchmark mode

`ARAP-Visualizer --bench` measures the motion-capture case: a fixed set of vertices gets new targets every frame, and the solver runs a fixed number of iterations per frame, starting from the previous frame's pose. No window is shown. The bottom 12% of the mesh (by height) is locked. The top 12% and the left and right 12% (by width) are three handle regions; each one is rotated (up to about 34°) and moved (up to 8% of the bounding-box diagonal) on its own, like vertex groups that follow three joints.

For each variant and for 1, 2, 3, 5, 10, 20 and 30 iterations per frame, it prints:

- the solver time per frame (mean and 95th percentile), and the time of the whole call including the normals and the GPU upload. The factorization happens once, before the first frame, and is printed separately.
- the lag: how far the mesh is from the fully converged pose of the same frame (the RMS over the vertices, averaged over the frames, and the largest distance of any vertex), in % of the bounding-box diagonal. Every run starts from the converged pose of the first frame.

For each variant it also prints how many iterations a full convergence takes per frame, and how far its converged poses are from libigl's. SR and AE minimize different energies, so for them this difference is expected.

By default the benchmark runs all four variants on `cactus.obj` for 120 frames, which takes about 30 seconds. Options: mesh file names (in `assets/`) or paths, a variant name to run only that variant (libigl still runs as the reference), and `--frames N`. Large meshes take much longer: `ARAP-Visualizer --bench bunny.obj --frames 30` takes about 25 minutes, mostly for the converged reference poses. To compare thread counts, set the `OMP_NUM_THREADS` environment variable.

## Motion capture

A motion clip can drive the mesh without a rig. A *binding* gives each driving joint one group of vertices and locks the bottom of the mesh; ARAP deforms everything in between. Clips are BVH files. So far they have been tested with clips recorded by Sony mocopi.

### In the window

`ARAP-Visualizer eigen --bvh path/to/clip.bvh` opens the window with the clip playing. Otherwise, load a clip in the "Motion capture" window: pick one from the `assets/mocap/` list (any BVH files you put in that folder), or type a path and press **Load**.

- **Drive the mesh** switches between the clip and the gizmo. While the clip drives the mesh, the gizmo, the box selection and the "Mark Vertex Actions" buttons are off. `r` ends it.
- **Play**/**Pause**, **Loop** and the **Frame** slider control the clip. **Calibrate** makes the pose shown now the reference pose: in that pose the mesh has its rest shape, except for aim groups, which always point along their limb. A newly loaded clip uses its first frame.
- **Iterations / frame** (default 10): each new frame of the clip gets one solve with this many iterations. While the clip is paused, the solver keeps refining until the mesh stops moving. Each solve starts from the previous pose, so after a jump (the Frame slider, loading a binding) a pose whose targets cross the trunk can settle into another shape, for example with an arm in front of the trunk instead of behind it.
- **Mirror** and **Anatomical** set the mapping. With Mirror, the player's left hand moves the arm on the left of the screen, as in a mirror. With Anatomical it moves the mesh's own left arm, which is on the right of the screen. Switching gives each group the matching joint on the other side of the body (an aim group's start joint too), so each arm keeps its vertices.
- **Ignore body turns** measures the motion in the body's own frame, so the mesh does not swing round when the player turns. **Scale** multiplies the automatic motion scale.
- **Binding** lists the locked vertices and the groups in their colours, with the tools to paint them (see [Painting a binding](#painting-a-binding)). **Automatic** rebuilds the default binding and **Clear** empties it. **Save** and **Load** write and read a binding file (by default `<mesh>.binding.txt` next to the mesh). While the binding has edits that are not saved, "(changed, not saved)" shows, and **Automatic**, **Clear** and **Load** ask before they replace it.
- **Show skeleton** draws the clip's skeleton beside the mesh, scaled and mapped the way the binding uses it.

### Painting a binding

A binding is painted with boxes, like the fixed and movable vertices. While a paint tool is on, the clip does not drive the mesh, the mesh shows its rest pose, and a frame in the tool's colour goes round the window, with a hint at the top. **Done** or a right-click (without dragging) ends painting.

1. Start from **Automatic** or from nothing (**Clear**).
2. Pick a joint in the list next to **Add group** and click **Add group**. The new group becomes the paint target (the round button in its row is on): drag boxes over the vertices that should follow the joint. To paint another group later, click the round button in its row.
3. **Lock** paints the locked vertices (red), for example the bottom of the mesh. **Free** takes vertices out of the locked set and out of every group.
4. In a group's row, choose its joint and its mode (**move**, **rotate** or **aim**; see below). **x** removes the group, and its vertices become free.
5. An aim group has a second row. **from** is its start joint (**auto**: two joints up, for a hand the upper arm). **Set** picks its pivot: drag one box over the vertices where the limb meets the body. While painting, each pivot shows as a dot ringed in white.
6. **Save**, then switch **Drive the mesh** on to try the binding.

A vertex belongs to one group or to the locked set at most: painting it into one takes it out of the others. A box selects every vertex inside it, including those hidden behind the mesh, so a box over an arm takes its whole cross-section.

### How the groups follow the joints

Each frame, the joints' positions and rotations are taken relative to the root and compared with the reference pose. A group follows its joint in one of three modes:

- **move**: the group moves by its joint's displacement times the motion scale.
- **rotate**: it also turns about its own centre by the joint's change of rotation.
- **aim**: it turns about its pivot so that it points along the limb, from its start joint to its joint, and moves with the start joint. The direction is absolute: when the player's arm hangs down, the mesh's arm hangs down too, whatever shape the arm has at rest. In a T-pose the arm points sideways. Without a pivot the group turns about its own centre.

The motion scale fits the skeleton's height and width in the reference pose to the mesh's. The clip's up axis comes from the root-to-head direction and its facing direction from the left and right arm joints, both in the reference pose. The motion is then converted to the mesh's axes (Y up, facing +Z).

Without a binding file, a binding is made from the mesh's shape:

- the bottom 10% (by height) is locked;
- the vertices within 10% of the height of the highest point follow `head` and rotate with it;
- those around the highest points of the left and right 15% (by width) follow the hands and aim. The pivot is the ring where the arm leaves the trunk: the arm's vertices next to the trunk, which is taken as the locked base's width plus 25%. A hand group whose arm has no such ring only moves.

This suits the cactus; other meshes need their own binding, painted in the window or written as a file.

The cactus's arms used to follow the hands with **move**. When the player lowered their arms, the hands' displacement pulled the arm tips into the trunk and the arms looped around it. With **aim**, lowered arms hang at the cactus's sides. When the player's hands cross in front of the body, the arms still cross the trunk, because they point where the player's arms point.

### Headless playback

`ARAP-Visualizer --play clip.bvh` plays the whole clip without a window, one solve per frame, with every variant (or only the one named) on `cactus.obj` (or the mesh named). It prints the setup and one line per variant:

- the solve time per frame: mean, 95th percentile and maximum. The first frame includes the factorization and is printed separately.
- the range of the volume, and the isometric and conformal errors (mean and maximum), relative to the rest pose.
- the largest distance any vertex moves from one frame to the next, the same for the driven targets, and the largest distance from the rest pose. All distances are in % of the bounding-box diagonal.

A mesh that jumps much more than its targets would show that the solver pops.

Options:

- `--csv file.csv` writes one row per frame and variant: `variant,frame,time_s,solve_ms,refactored,volume_pct,isometric,conformal_deg,max_jump_pct,max_jump_vertex,target_jump_pct,max_disp_pct`.
- `--frames N` plays only the first N frames. `--iters N` sets the iterations per frame (default 10).
- `--binding file` uses a binding file. `--save-binding file` writes the binding in use, for example the automatic one as a starting point for your own.
- `--mapping mirror|anatomical`, `--scale X` (a multiplier) and `--follow-turns` set the mapping options.
- `--obj-frames 766,1444 --obj-dir folder` writes the mesh at those frames as `folder/<variant>_<frame>.obj` (default folder: the current one), for figures or checks outside the app. The vertices are in solver order, so a vertex's id in a binding file is its line number minus one.

`--bvh` takes `--binding`, `--mapping`, `--scale`, `--follow-turns` and `--iters` as well.

### Binding files

A binding file is plain text; `#` starts a comment. The vertex ids are solver ids (vertices at the same position count once), so one file works for every ARAP variant of a mesh. It is only accepted for a mesh with the same number of solver vertices.

```
version 1
mesh cactus.obj
vertices 394
mapping mirror                  # or anatomical
ignore_turns yes
up auto                         # the clip's up axis: auto, +X, -X, +Y, -Y, +Z or -Z
facing auto                     # the direction the character faces in the reference pose
scale 1                         # multiplies the automatic motion scale
root root                       # the joint the motion is measured from
locked 0 1 2 3 4 5 ...          # vertices that stay in place
group head rotate 18 21 24 ...  # a joint, its mode (move, rotate or aim) and its vertices
group l_hand aim 357 359 ...
pivot 304 305 307 ...           # optional, for the group above: the vertices it turns about
group r_hand aim 284 285 ...
from r_up_arm                   # optional, for the group above: its start joint (default: two joints up)
pivot 196 197 198 ...
```

`from` and `pivot` lines belong to the `group` line above them.

Joint names are matched exactly first, then ignoring case and a `namespace:` prefix. For the root, the hands, the arms and the shoulders, common names from other skeletons (`Hips`, `LeftHand`, `RightArm`, ...) and mocopi's names also match each other.

### mocopi clips

Sony's BVH Sender download includes a `Sample.BVH` recorded with mocopi. Its license is not stated, so it is not in this repository. That clip shows these conventions:

- 27 joints: `root`, `torso_1` to `torso_7`, `neck_1`, `neck_2`, `head`, then for `l_` and `r_`: `shoulder`, `up_arm`, `low_arm`, `hand`, `up_leg`, `low_leg`, `foot`, `toes`.
- Y up, centimetres, 50 frames per second. The character faces +Z with its left side at +X.
- Every joint has six channels. The position channels repeat the joint offsets: they replace the offsets instead of adding to them.
- The first frame is a T-pose, and it is the default reference pose. The second frame already jumps into the recorded motion, so `--play` counts jumps from frame 2 on.

## Credits
3D Models were taken from this repository: https://github.com/brown-cs-224/ARAP-Stencil
