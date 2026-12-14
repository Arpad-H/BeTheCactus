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

## The deformers

All deformers derive from `DeformableModel`. It merges render vertices that share a position (meshes are split at normal and UV seams) into one solver vertex and keeps the fixed and movable vertex sets, so every deformer handles constraints the same way in the GUI and in the evaluation. Four of them are variants of ARAP:

- `EigenARAPModel` is our ARAP implementation (Eigen and the C++ standard library only).
- `SRARAPDeformer` implements an ARAP variant with smooth rotations.
- `AEARAPModel` is ARAP with additional edges between nearby vertices.
- `ARAPModel` is the reference ARAP implementation using `libigl`.

`LBSModel` is linear blend skinning (LBS), the baseline to compare ARAP with. The fixed vertices and each group of vertices that moves as one piece are its handles. Every other vertex follows the weighted mean of the handles' rigid motions. The weights are computed from the handles with `libigl` (bounded biharmonic weights, Jacobson et al. 2011, or harmonic ones), so LBS needs no rig and no painted weights either. See [Comparing ARAP with LBS](#comparing-arap-with-lbs).

To drive the mesh from outside every frame (motion capture), `DeformableModel::solveWithTargets()` moves a fixed set of vertices, each to its own target. The ARAP variants keep their factorization as long as the set stays the same, and LBS keeps its weights. LBS also needs to know which vertices form a group.

## How to use the project

Pick the mesh and the deformer (one of the ARAP variants, or LBS) in the "Model Selection" window and the rendering style in the "Shading Model" window.

To deform the mesh:

1. Click **Fixed** in the "Mark Vertex Actions" window, then drag a box with the left mouse button around the vertices that must stay in place (drawn red).
2. Click **Movable**, then drag a box around the vertices you want to move (drawn green). A transform gizmo appears at their centre.
3. Drag one of the gizmo's axes with the left mouse button. The movable vertices follow the gizmo, the fixed ones stay put, and the rest of the mesh deforms as rigidly as possible.

**Deselect** removes vertices from both sets. Hold the right mouse button to orbit the camera and use the scroll wheel to zoom. Press `r` to move the mesh back to its rest pose and clear both sets (keys typed into a text field, such as a file path, do not count).

The "Motion capture" window lets a recorded motion drive the mesh instead of the gizmo (see [Motion capture](#motion-capture)), and the "Wall game" window starts a level of the game built on it (see [Wall game](#wall-game)). Esc closes the program; while a level is on, it ends the level first.

To stay interactive, the libigl variant runs 5 iterations per frame while you drag and keeps refining for a moment after you release the gizmo (until the mesh stops moving). The other variants run a fixed number of iterations per frame (Eigen and AE 1, SR 10) and do not refine afterwards. LBS has no iterations: its pose depends only on where the handles are.

The deformer can also be chosen on the command line: `ARAP-Visualizer eigen` (our implementation), `sr` (smooth rotations), `ae` (additional edges), `arap` (the libigl reference, which is the default) or `lbs` (linear blend skinning).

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

By default the benchmark runs the four ARAP variants on `cactus.obj` for 120 frames, which takes about 30 seconds. Options: mesh file names (in `assets/`) or paths, variant names to run only those (libigl still runs as the reference), and `--frames N`. Large meshes take much longer: `ARAP-Visualizer --bench bunny.obj --frames 30` takes about 25 minutes, mostly for the converged reference poses. To compare thread counts, set the `OMP_NUM_THREADS` environment variable.

## Motion capture

Motion capture can drive the mesh without a rig. A *binding* gives each driving joint one group of vertices and locks the bottom of the mesh; ARAP deforms everything in between (or LBS, see [Comparing ARAP with LBS](#comparing-arap-with-lbs)). The motion comes from a clip (a BVH file or a recorded mocopi session) or live from Sony mocopi (see [Live mocopi](#live-mocopi)). So far all clips were recorded with mocopi. Besides the cactus, three characters with their own bindings are ready: a teapot, a bunny and a starfish (see [Characters](#characters)).

### In the window

`ARAP-Visualizer eigen --bvh path/to/clip.bvh` opens the window with the clip playing. A mesh argument opens that mesh instead of the cactus: `ARAP-Visualizer characters/teapot.obj --bvh path/to/clip.bvh`. Otherwise, load a clip in the "Motion capture" window: pick one from the `assets/mocap/` list (any BVH files and recorded sessions, `.mcap`, that you put in that folder), or type a path and press **Load**.

- **Drive the mesh** switches between the clip and the gizmo. While the clip drives the mesh, the gizmo, the box selection and the "Mark Vertex Actions" buttons are off. `r` ends it.
- **Play**/**Pause**, **Loop** and the **Frame** slider control the clip. **Calibrate** makes the pose shown now the reference pose: in that pose the mesh has its rest shape, except for aim groups, which always point along their limb. A newly loaded clip uses its first frame.
- **Iterations / frame** (default 10): each new frame of the clip gets one solve with this many iterations. With LBS, which has no iterations, the kind of its **Weights** is here instead (see [Comparing ARAP with LBS](#comparing-arap-with-lbs)). While the clip is paused, the solver keeps refining until the mesh stops moving. Each solve starts from the previous pose, so after a jump (the Frame slider, loading a binding) a pose whose targets cross the trunk can settle into another shape, for example with an arm in front of the trunk instead of behind it.
- **Mirror** and **Anatomical** set the mapping. With Mirror, the player's left hand moves the arm on the left of the screen, as in a mirror. With Anatomical it moves the mesh's own left arm, which is on the right of the screen. Switching gives each group the matching joint on the other side of the body (an aim group's start joint too), so each arm keeps its vertices.
- **Ignore body turns** measures the motion in the body's own frame, so the mesh does not swing round when the player turns. **Scale** multiplies the automatic motion scale.
- **Binding** lists the locked vertices and the groups in their colours, with the tools to paint them (see [Painting a binding](#painting-a-binding)). **Automatic** rebuilds the default binding and **Clear** empties it. **Save** and **Load** write and read a binding file (by default `<mesh>.binding.txt` next to the mesh). The line beside the buttons says where the binding came from (automatic, loaded from, saved to, cleared) and adds "changed, not saved" while it has edits that are not saved; then **Automatic**, **Clear** and **Load** ask before they replace it.
- **Choosing a mesh** in the model list (which also lists `assets/characters/`) loads its saved binding, `<mesh>.binding.txt` next to it, if there is one. If that file does not fit the mesh, a warning says why and the automatic binding is used. Choosing another deformer keeps the binding, edits included, and the motion.
- **Show skeleton** draws the skeleton of the clip or the live stream beside the mesh, scaled and mapped the way the binding uses it.

### Painting a binding

A binding is painted with boxes, like the fixed and movable vertices. While a paint tool is on, the clip does not drive the mesh, the mesh shows its rest pose, and a frame in the tool's colour goes round the window, with a hint at the top. **Done** or a right-click (without dragging) ends painting.

1. Start from **Automatic** or from nothing (**Clear**).
2. Pick a joint in the list next to **Add group** and click **Add group**. The new group becomes the paint target (the round button in its row is on): drag boxes over the vertices that should follow the joint. To paint another group later, click the round button in its row.
3. **Lock** paints the locked vertices (red), for example the bottom of the mesh. **Free** takes vertices out of the locked set and out of every group.
4. In a group's row, choose its joint and its mode (**move**, **rotate**, **aim** or **swing**; see below). **x** removes the group, and its vertices become free.
5. An aim or swing group has a second row. **from** is its start joint (**auto**: two joints up, for a hand the upper arm). **Set** picks its pivot: drag one box over the vertices where the limb meets the body. While painting, each pivot shows as a dot ringed in white. A swing group also has a **gain** slider.
6. **Save**, then switch **Drive the mesh** on to try the binding.

A vertex belongs to one group or to the locked set at most: painting it into one takes it out of the others. A box selects every vertex inside it, including those hidden behind the mesh, so a box over an arm takes its whole cross-section.

### How the groups follow the joints

Each frame, the joints' positions and rotations are taken relative to the root and compared with the reference pose. A group follows its joint in one of four modes:

- **move**: the group moves by its joint's displacement times the motion scale.
- **rotate**: it also turns about its own centre by the joint's change of rotation.
- **aim**: it turns about its pivot so that it points along the limb, from its start joint to its joint, and moves with the start joint. The direction is absolute: when the player's arm hangs down, the mesh's arm hangs down too, whatever shape the arm has at rest. In a T-pose the arm points sideways. Without a pivot the group turns about its own centre.
- **swing**: it turns about its pivot as the limb turns away from its direction in the reference pose, by the **gain**'s share of the angle, and moves with the start joint. In the reference pose (a T-pose) the part has its rest shape. With gain 0.5, lowering the arms from the T-pose turns the part by 45 degrees: a part that sits between others (a starfish arm, a spout, an ear) stays clear of them, where aim would point it straight down through its neighbour.

The motion scale fits the skeleton's height and width in the reference pose to the mesh's. The clip's up axis comes from the root-to-head direction and its facing direction from the left and right arm joints, both in the reference pose. The motion is then converted to the mesh's axes (Y up, facing +Z).

Without a binding file, a binding is made from the mesh's shape:

- the bottom 10% (by height) is locked;
- the vertices within 10% of the height of the highest point follow `head` and rotate with it;
- those around the highest points of the left and right 15% (by width) follow the hands and aim. The pivot is the ring where the arm leaves the trunk: the arm's vertices next to the trunk, which is taken as the locked base's width plus 25%. A hand group whose arm has no such ring only moves.

This suits the cactus; other meshes need their own binding, painted in the window or written as a file.

The cactus's arms used to follow the hands with **move**. When the player lowered their arms, the hands' displacement pulled the arm tips into the trunk and the arms looped around it. With **aim**, lowered arms hang at the cactus's sides. When the player's hands cross in front of the body, the arms still cross the trunk, because they point where the player's arms point.

### Characters

`assets/characters/` holds characters that are not humanoid, each with its binding next to it (`<name>.binding.txt`). `--eval` does not read that folder.

| Character | Driven by | Locked |
|---|---|---|
| `teapot.obj` (903 vertices) | the lid turns with the head (rotate); the spout swings with the right hand and the handle with the left (gain 0.5) | the base |
| `bunny.obj` (994 vertices) | the ears swing with the hands (gain 0.5) | the bottom |
| `starfish.obj` (1001 vertices) | the five arms swing with the head, the hands and the feet (gain 0.5) | the centre |

The mapping is the mirror one: the player's right hand moves the part on the right of the screen (the teapot's spout, the bunny's right ear). Played with `Sample.BVH` (3067 frames, Eigen, 10 iterations per frame), each takes 2.7–3.4 ms per frame on average and at most 8 ms, and no mesh jumps more than its targets. In eight test frames the bunny's and the starfish's triangles never cross each other; where the player's arms cross, the lower end of the teapot's handle presses into the body in two frames (16 and 2 triangle pairs).

#### Preparing a mesh

`ARAP-Visualizer --mesh file` reports what the solver sees of a mesh: its vertices after joining equal positions, whether it is closed, in one piece and wound one way, its size, and the shape of its triangles. Options change it, and `--out file.obj` saves the result with its vertices in solver order, so vertex k of the file is the id a binding file uses. The saved normals are smooth, except at edges sharper than 60 degrees. The options:

- `--remesh N` rebuilds a closed surface with about N vertices and even triangles. At thin triangles (an angle near 180 degrees) ARAP's cotangent weights get large and negative, and the solver pushes vertices out in spikes. The edges are shorter where the surface bends, so small round parts keep their shape.
- `--decimate N` simplifies to at most N vertices with libigl's qslim. It keeps more detail, but leaves thin triangles.
- `--turn degrees` turns the mesh about the vertical axis (90 turns a mesh that faces −X to face +Z, the camera), and `--height h` scales it to that height, standing on y = 0 and centred.

The characters were made with:

```
ARAP-Visualizer --mesh teapot.obj --remesh 900 --height 5 --out assets/characters/teapot.obj
ARAP-Visualizer --mesh bunny.obj --turn 90 --remesh 1000 --height 7 --out assets/characters/bunny.obj
ARAP-Visualizer --mesh assets/characters/starfish.shape.txt --remesh 1000 --height 9 --out assets/characters/starfish.obj
```

A shape file (`.txt`) describes a body as spheres and capsules blended into one surface, meshed with marching cubes; `starfish.shape.txt` explains its words. Remeshing gives new vertex ids, so the binding has to be made again. Keep a character under about 1500 vertices: a frame costs about 3 µs per vertex with Eigen at 10 iterations. The bindings were made from regions of the meshes and can be repainted in the window.

### Live mocopi

The mocopi app sends the motion over UDP. Sony's BVH Sender sends a recorded BVH file the same way, which is useful for tests without the sensors. To receive the stream:

1. In the Live section of the "Motion capture" window, press **Listen** (port 12351 by default), or start the app with `ARAP-Visualizer eigen --live`. The first time, Windows asks whether the app may receive from the network: allow it for the kind of network you are on. Windows calls an untrusted Wi-Fi "Public".
2. In the mocopi app or BVH Sender, choose the transfer format **mocopi (UDP)**, this computer's IPv4 address and the same port. The Live section shows the address. `localhost` and `127.0.0.1` do not work there, even when the sender runs on the same computer.
3. As soon as the stream's skeleton definition arrives, the stream replaces the clip and **Drive the mesh** switches on (unless a paint tool is on). The stream's T-pose is the reference pose until you press **Calibrate**, which makes the pose shown now the reference pose. **Stop** gives the clip back.

The Live section also shows:

- the stream's state: nothing received yet, waiting for the skeleton definition, the frame rate and the sender, or how long no frame has come. Without frames the mesh keeps the last pose and settles.
- the frames received, lost and invalid. The tooltip adds the skeleton definitions, the late or repeated frames and the frames replaced before they were shown.
- the time from a frame's arrival until its image went to the display, mean and maximum over the last 2 seconds. The tooltip adds the time until the solve.

Each new frame gets one solve with **Iterations / frame**. When two frames arrive within one display frame, only the newer one is solved.

**Record** writes the session to `mocopi-<date>-<time>.mcap` in the working folder, and a `.csv` file with one line per frame shown: `frame,arrival_s,solved_ms,shown_ms,solve_ms` (the times from arrival until solved and until shown, and the solve time). A recorded session plays like a BVH clip: with `--bvh` or `--play`, in the clip field, or from `assets/mocap/`. Its reference pose is the stream's T-pose, as it was live.

Options:

- `--live` listens from the start. `--port N` (default 12351) and `--bind address` (default `0.0.0.0`, every address of the computer) set where. `--record base` records the session to `base.mcap` and `base.csv`.
- `--mocopi-record file.mcap` records the stream without a window. It waits up to `--wait` seconds (default 600) for the first packet, then records for `--seconds` (default 30), and stops early once nothing has come for 5 seconds.
- `--mocopi-check file.mcap` describes a recording: packet layouts, frame numbers, arrival times and the skeleton definitions. With `--bvh clip.bvh`, the file that BVH Sender streamed, it also works out the stream's units and axes, matches every received frame with a frame of the file and compares every joint. It reports PASS if all positions agree within 0.1 units of the file and all rotations within 0.1 degrees.

BVH Sender streaming `Sample.BVH` on the same computer (60 Hz display, the default libigl variant, 10 iterations per frame): every received frame matched the file. From a frame's arrival to the display took 25 ms on average, 33 ms for 95 % of the frames and 41 ms at most. The solve took 5 ms of that; the Eigen variant solves about three times faster.

### Headless playback

`ARAP-Visualizer --play clip.bvh` (or a recorded session, `.mcap`) plays the whole clip without a window, one solve per frame, with every deformer (or only those named, for example `eigen lbs`) on `cactus.obj` (or the mesh named). It prints the setup and one line per deformer:

- the solve time per frame: mean, 95th percentile and maximum. The first frame includes the factorization, or the weights of LBS, and is printed separately.
- the range of the volume, and the isometric and conformal errors (mean and maximum), relative to the rest pose.
- the largest distance any vertex moves from one frame to the next, the same for the driven targets, and the largest distance from the rest pose. All distances are in % of the bounding-box diagonal.
- the self-intersections: in how many frames the surface passes through itself, and how many pairs of triangles do at most. Triangles that share a vertex do not count.

A mesh that jumps much more than its targets would show that the solver pops.

Options:

- `--csv file.csv` writes one row per frame and variant: `variant,frame,time_s,solve_ms,refactored,volume_pct,isometric,conformal_deg,max_jump_pct,max_jump_vertex,target_jump_pct,max_disp_pct,self_intersections`.
- `--frames N` plays only the first N frames. `--iters N` sets the iterations per frame (default 10).
- `--binding file` uses a binding file. Without it, the mesh's saved binding (`<mesh>.binding.txt` next to it) is used if there is one, otherwise the automatic one; the setup says which. `--save-binding file` writes the binding in use, for example the automatic one as a starting point for your own.
- `--mapping mirror|anatomical`, `--scale X` (a multiplier) and `--follow-turns` set the mapping options.
- `--obj-frames 766,1444 --obj-dir folder` writes the mesh at those frames as `folder/<variant>_<frame>.obj` (default folder: the current one), for figures or checks outside the app. The vertices are in solver order, so a vertex's id in a binding file is its line number minus one.

`--bvh` takes `--binding`, `--mapping`, `--scale`, `--follow-turns` and `--iters` as well.

### Binding files

A binding file is plain text; `#` starts a comment. The vertex ids are solver ids (vertices at the same position count once), so one file works for every deformer. It is only accepted for a mesh with the same number of solver vertices.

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
lbs_weights bounded             # only for LBS: bounded (biharmonic) or harmonic weights
locked 0 1 2 3 4 5 ...          # vertices that stay in place
group head rotate 18 21 24 ...  # a joint, its mode (move, rotate, aim or swing) and its vertices
group l_hand aim 357 359 ...
pivot 304 305 307 ...           # optional, for the group above: the vertices it turns about
group r_hand aim 284 285 ...
from r_up_arm                   # optional, for the group above: its start joint (default: two joints up)
pivot 196 197 198 ...
```

`from`, `pivot` and `gain` lines belong to the `group` line above them. A swing group takes `gain 0.5` (from 0 to 4; default 1), the share of the limb's turn it makes.

Joint names are matched exactly first, then ignoring case and a `namespace:` prefix. For the root, the hands, the arms and the shoulders, common names from other skeletons (`Hips`, `LeftHand`, `RightArm`, ...) and mocopi's names also match each other.

### mocopi data

Sony's BVH Sender download includes a `Sample.BVH` recorded with mocopi. Its license is not stated, so it is not in this repository. That clip shows these conventions:

- 27 joints: `root`, `torso_1` to `torso_7`, `neck_1`, `neck_2`, `head`, then for `l_` and `r_`: `shoulder`, `up_arm`, `low_arm`, `hand`, `up_leg`, `low_leg`, `foot`, `toes`.
- Y up, centimetres, 50 frames per second. The character faces +Z with its left side at +X.
- Every joint has six channels. The position channels repeat the joint offsets: they replace the offsets instead of adding to them.
- The first frame is a T-pose, and it is the default reference pose. The second frame already jumps into the recorded motion, so `--play` counts jumps from frame 2 on.

The live stream, as BVH Sender sent `Sample.BVH`:

- The same joints, numbered 0 to 26 in the order above, and the same axes as the file, but in metres.
- A skeleton definition every 3 seconds: each bone's parent and its transform in the T-pose.
- One packet per frame at 50 fps, with the frame number, the sender's time in seconds and its UTC time. The rotation and position of every bone are relative to its parent; the root's are global.
- Every frame of the file, in order, numbered from 1. The packets carry no timecode. Sony's open-source serializer also writes one, and community receivers describe an older layout with the time in milliseconds and no UTC time. The parser finds each field by its tag, so it reads all three layouts. The app goes by the frame numbers and arrival times, not the sender's time.

A recording (`.mcap`) is the text line `mocopi capture 1` followed by every received packet, unchanged, each preceded by its arrival time in seconds since the recording started (float64) and its size in bytes (uint32), both little-endian.

## Wall game

Walls with a hole come toward the character, and the player contorts so that the character fits through. The game plays with every mesh that has a binding (see [Characters](#characters)), driven by a clip, a recorded session or the live stream.

### Playing in the window

Both levels take their holes from the clip `Sample.BVH` (see [mocopi data](#mocopi-data)). Put it into `assets/mocap/`, or load it in the "Motion capture" window. Then choose a character and a level, and press **Play** in the "Wall game" window. The same from the command line, where `--game` takes the name of a file in `assets/levels/` or a path:

```
ARAP-Visualizer characters/starfish.obj eigen --game demo
```

- **Demo** comes with the clip: each wall arrives exactly when the clip reaches the pose its hole was made from. With the clip driving the character, every wall fits.
- **Contort** is for a live player: one wall after the other, whatever the player does. A clip does not follow the walls, so it misses most of them.

While a level is on:

- The walls come from behind the character toward the camera, so the next hole is always visible around the character.
- An outline at the character shows the shape to take: green if the pose would pass now, orange if not. What sticks out of the hole turns red.
- The panel at the bottom shows the fit now, the joint to move and the time left. The mark on the bar is the fit the level asks for.
- The boxes at the top stand for the walls: green if passed, red if missed, with the fit.
- The player's skeleton is in the corner at the bottom left.
- The "Wall game" window lists the results. It also switches the outline, the red parts and the skeleton on and off, for example to make it harder. **Stop** or Esc ends the level.

With **Write a log**, every level you play is written into tables (see [Session log](#session-log)). To let several people play the same characters in a balanced order, see [Studies](#studies).

The editing windows are hidden during a level. If the live stream starts while a clip drives a level, the player takes over and the remaining walls keep their times.

### How a wall is scored

A wall is scored at the moment its middle reaches the middle of the character. The game looks at the character from the front, part by part: what each joint drives (an arm, an ear, the lid), and the rest of the body.

- **Fit** is the share of a part that is inside the hole. The worst part counts, because every part has to get through.
- **Fill** is the share of a part's place in the hole that the character covers. Again the worst part counts. Without the fill, a part could hide in front of the body and pass every wall.

A wall is passed from fit 90 % and fill 50 %, unless the level sets other values.

A hole is the character's own shape in one frame of the level's clip, widened by a margin. While the level gets ready, a hidden copy of the character takes these poses, with the same binding, settings and deformer. So one level works for every character and every deformer, and no hole asks for an impossible pose. The holes assume a T-pose as the reference pose, as `Sample.BVH` and the live stream bring it. After **Calibrate** in another pose, a live player has to hold the arms differently to fill the same hole.

### Level files

A level is a text file in `assets/levels/`; `#` starts a comment. Only `clip` and one `wall` are required.

```
version 1
name My level                  # shown in the list
clip Sample.BVH                # the holes are made from this clip
timing sequence                # or clip
pass 90                        # the fit a wall asks for, in %
fill 50                        # the fill a wall asks for, in %
margin 8                       # how much wider than the character the holes are, in % of its height
approach 6                     # seconds from a wall's appearance until it reaches the character
pause 1.5                      # seconds until the next wall appears (timing sequence)
wall 1250                      # a wall with the character's shape in frame 1250
wall 2360 margin 5 approach 4  # these settings are for this wall only
```

- `margin`, `approach` and `pause` lines apply to the walls below them. Without them, the margin is 5, the approach 4 and the pause 1.
- `timing sequence` (the default) sends one wall after the other. With `timing clip`, each wall arrives when the clip reaches its frame, or another one: `wall 1250 at 1300`.
- The clip is the loaded one if it has that name; otherwise it is looked up next to the level and in `assets/mocap/`.
- Frames count from 0. Do not use frame 0 of `Sample.BVH`: it is the T-pose, and the motion jumps out of it at frame 1.

To choose frames, `--csv` (below) shows how well every pose of a clip fits every hole.

### Without a window

`ARAP-Visualizer --play path/to/Sample.BVH --game demo characters/teapot.obj eigen` plays a level without a window. It prints the fit and the fill of every wall with the part that was worst, and the game's share of the time per frame. A table at the end puts the deformers side by side: the walls passed, the fit and the fill, and over all frames the volume, the isometric and conformal errors, the self-intersections and the solve time. For the demo level this is a self-test: every wall has to pass. Options:

- `--csv file.csv` writes one row per frame: `variant,frame,time_s,next_wall,volume_pct,isometric,conformal_deg,self_intersections`, then `fit_k,fill_k` for every wall k, as if that wall arrived now.
- `--holes variant` gives the walls the holes of that deformer, whoever plays. Without it, each deformer gets holes of its own shape.
- `--wall-images folder` writes a picture of each wall at its arrival (`eigen_wall01.png`, ...): the wall dark, the hole light, the pose it was made from white, and the character green inside the hole and red outside.
- `--film folder` draws the level as the window shows it, with the first deformer named, into numbered pictures (`frame_00001.png`, ...), for figures and videos, and prints how long a frame takes to solve, score and draw. `--film-every N` saves every N-th frame (default 2, which gives 25 pictures per second for a 50 fps clip), and `--film-size 1920x1080` sets the size (default 1280x720).

### Session log

The program can keep a record of every level that is played: how each wall went, how much the mesh was distorted, and how long the solver and the display took. Tick **Write a log** in the "Wall game" window before you press Play, or start the program with `--log folder`. Without a window, add `--log folder` to `--play` and `--game`.

A session begins with the first level you play and lasts until you close the program or untick **Write a log**; a study is a session of its own. Each session gets a folder named after the time it began, in `sessions/` next to `assets/`, or in the folder given with `--log`. It holds three tables.

`rounds.csv` has one row for each level played:

| Columns | Meaning |
|---|---|
| `study` | the study file's name; empty outside of a study |
| `source`, `binding` | the clip's name, or `live`; where the binding came from |
| `calibrated_at` | the frame of the clip or stream whose pose is the reference pose; empty if that is the T-pose that came with it |
| `started`, `seconds`, `ended` | the local time, the duration, and `finished` or `stopped` (before the last wall) |
| `walls`, `reached`, `passed` | the level's walls, those that reached the character, and those it passed |
| `mean_fit_pct`, `mean_fill_pct` | the averages over the walls that reached the character |
| `needs_fit_pct`, `needs_fill_pct` | what the level asks for |
| `poses` | how many poses were solved; the next columns are about all of them |
| `volume_low_pct`, `volume_high_pct`, `isometric_mean`, `isometric_max`, `conformal_mean_deg`, `conformal_max_deg` | the shape compared with the rest pose, as in the [headless playback](#headless-playback) |
| `crossing_poses_pct`, `most_crossings` | in how many poses the surface passes through itself, and how many pairs of triangles do at most |
| `solve_mean_ms`, `solve_max_ms` | the solver's time for a pose |
| `delay_mean_ms`, `delay_max_ms`, `received`, `lost` | only live: the time from a frame's arrival until its image went to the display; the stream's frames in that time (mocopi sends 50 per second) and those lost on the way |
| `display_fps`, `display_longest_ms` | the images per second, and the longest time between two images; empty without a window |

`walls.csv` has one row for each wall that reached the character:

| Columns | Meaning |
|---|---|
| `wall`, `hole_frame`, `margin_pct`, `approach_s` | its number, and its settings in the level file |
| `arrival_s` | when it reached the character, in seconds of the level |
| `fit_pct`, `worst_part`, `fill_pct`, `emptiest_part`, `passed` | its score, and the parts that decided it (empty at 100 %): the joint that drives the part, or `body` |

`frames.csv` has one row for each solved pose: `time_s,source_frame,next_wall,fit_pct,fill_pct,volume_pct,isometric,conformal_deg,self_intersections,iterations,solve_ms,delay_ms`. The fit and the fill are those of the next wall if it arrived now.

All rows begin with the same columns: `session,participant,round,kind,study_round,character,deformer,level`. The `kind` is `study`, `practice`, or `free` for a level outside of a study. So the tables of all sessions can be put together as they are, for example in PowerShell, where `-Unique` keeps the line with the column names only once:

```powershell
Get-Content sessions\*\rounds.csv | Select-Object -Unique | Set-Content all-rounds.csv
```

The tables are data about people. They hold a participant's number, but no names, no network addresses and no folders, and git ignores `sessions/`. The motion itself is not in them. To keep it as well, press **Record** in the Live section of the "Motion capture" window before you begin, or start with `--record`. The `source_frame` in the log is the stream's own frame number, which the recording's table also has.

### Studies

In a study, everyone plays the same characters with the same deformers, one level per round, and the participant's number decides the order. `assets/studies/arap-lbs.txt` is a first suggestion: the cactus, the teapot and the bunny, each with ARAP and with LBS, after a practice round with the starfish.

1. Start the live stream (see [Live mocopi](#live-mocopi)), or load a clip to try it out.
2. Under Study in the "Wall game" window, choose the study, enter the participant's number and press **Begin**. Or start the program with the study: `ARAP-Visualizer --live --study arap-lbs --participant 1`.
3. From now on the window shows only the game, and a plain page between the rounds. The small window at the top right is for you: **Calibrate** if you need it, then **Start** the round.
4. When the last wall is through, the results stay until you press **Continue** or Esc. Then the next round is ready.
5. After the last round, **End study** brings the normal window back.

- The window never says which deformer is on, so neither the participant nor you are influenced by it. The log has it.
- **Stop** or Esc ends a round early. It then comes next again, and the log keeps both rows. Click on a round in the list to play another one, for example to skip the practice round or to repeat a round. If the program had to be started again in the middle, enter the same number and click on the round to go on with.
- A study always writes its log, in a folder whose name ends with the participant's number, such as `2026-12-15_14-30-00_p07`.
- Esc between the rounds and R do nothing during a study, so that nobody ends it by accident.

A study is a text file in `assets/studies/`; `#` starts a comment. One `character`, one `deformer` and one `level` are required.

```
version 1
name My study                     # shown in the list
character cactus.obj              # a mesh, as on the command line; one line for each
character characters/teapot.obj
deformer eigen                    # eigen, sr, ae, arap or lbs; one line for each
deformer lbs
level contort                     # a file in assets/levels/; one line for each, they take turns
iterations 10                     # for each pose (ARAP)
blocks characters                 # the rounds with one character follow each other; or: deformers
practice characters/starfish.obj  # a round before the others, which does not count
practice_level contort            # its level; without this line, the first one
```

`ARAP-Visualizer --study-orders arap-lbs` prints who plays what in which order, and after how many participants the order is even: then every character and every deformer was equally often at each place and right after each other one. With 3 characters, 2 deformers and 1 level, that takes 6 participants, so plan for 6, 12 or 18. `--participants N` prints the orders of the first N.

## Comparing ARAP with LBS

Both deformers get the same input: the same binding and the same motion, and so the same targets for the driven vertices. The driven and the locked vertices are at the same places with both. Only the vertices in between differ.

In the window, choose **LBS** in the Deformer list, also while a clip plays. Without a window, name both deformers, and the table at the end puts them side by side:

```
ARAP-Visualizer --play path/to/Sample.BVH characters/teapot.obj eigen lbs
ARAP-Visualizer --play path/to/Sample.BVH characters/teapot.obj eigen lbs --game demo
```

To compare them with players, see [Studies](#studies).

LBS computes its weights again whenever the groups or the locked vertices change. There are two kinds, and a character's binding file says which one it uses (`lbs_weights`):

- **bounded** biharmonic weights (the default) are smooth at the edges of the groups, but they reach far into the body.
- **harmonic** weights fall off faster beside a group and have a kink at its edge.

Neither is better for every character. Played with `Sample.BVH`, the bounded weights distort the cactus and the starfish less, the harmonic ones the teapot and the bunny, so these two use harmonic weights. To see the difference, switch **Weights** in the Solver section of the "Motion capture" window while LBS is on.

Every connected part of the mesh needs a driven or a locked vertex. Otherwise there are no weights: the program says so, and the vertices in between stay where they are.

With `Sample.BVH`, ARAP (Eigen, 10 iterations per frame) bends the characters with less distortion. LBS's isometric error is on average 3.2 times ARAP's on the cactus, 3.1 times on the bunny and 1.9 times on the teapot, and the cactus keeps only 70–93 % of its volume with LBS, but 95–99 % with ARAP. The starfish looks almost the same with both, because most of its vertices are driven or locked. LBS is much faster: 0.02–0.04 ms per frame instead of 1.1–2.9. The [plan](docs/mocap-plan.md) has the numbers for every character (step 8).

## Credits
3D Models were taken from this repository: https://github.com/brown-cs-224/ARAP-Stencil
