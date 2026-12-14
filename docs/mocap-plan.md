# Motion capture extension: plan

Sony mocopi drives non-humanoid characters in real time, the cactus first. A character gets no rig and no skin weights: one vertex group is painted per mocopi joint (for the cactus: head → top of the trunk, hands → arm tips), the base is locked, and ARAP deforms everything in between. On top of that come a hole-in-the-wall game and a study that compares ARAP with linear blend skinning (LBS). In the game, walls with a cut-out move toward the character, and the player contorts so that the character fits through the hole.

Written on 2026-12-05 from a review of an earlier plan and test harness (made on 2026-11-27 against the original code, commit 4bc2f67). Steps 2–5 keep that plan's numbers. Revised on 2026-12-13, after step 5:
- more characters get a step of their own;
- the game and the study are split;
- everything is tested with recorded motion (`Sample.BVH`, recorded sessions) until the suit is worn again.

## Starting point

| Step | Status |
|---|---|
| 1 Housekeeping | Done in `main`: Release by default, OpenMP, fixed evaluation (2298aeb, c105615, 77f2800). `--eval` was re-run on 2026-12-05 with the same results as after the cleanup. |
| 2 Solver API | Mostly done in `main`: normals recomputed every frame and the GPU mesh updated in place (4afae93), factorization reused while the constrained set is unchanged (1a988f9), one constraint model for all variants, `--eval` compares against libigl with the same constraints. Missing: a public call that gives each handle vertex its own target, and a benchmark with moving targets. |
| 3–7 | Not started. |

The earlier harness no longer builds against `main`: it accessed private members that the cleanup removed (via `#define private public`), linked FreeImage and used Ubuntu system packages. Worth porting: the moving-target measurement in `bench.cpp`, and the BVH reader, forward kinematics and target formula in `proto.cpp`. Its own `--eval`, CMake file and `render.py` are not needed.

On the cactus (394 vertices) one ARAP iteration takes 0.12 ms (Eigen), about 0.3 ms (SR) and about 0.4 ms (libigl) in a Release build, so 10–20 iterations per frame fit at 60 fps. The prototype was limited to 2.

## Architecture

```
BVH clip or recorded session (3, 5) ──┐
mocopi UDP, live (5) ─────────────────┴──► Pose: 27 joints (rotation + position)
                                                 │
Character: mesh + binding file (4, 6) ───────────┤  joint → vertex group, reference pose, scale, axes
                                                 ▼
                                   per-joint motion of each group
                       ┌─────────────────────────┴──────────────────────────┐
                       ▼                                                    ▼
          ARAP variant: solveWithTargets()                        LBS deformer (8)
                       └─────────────────────────┬──────────────────────────┘
                                                 ▼
                         deformed character ──► silhouette ──► fit score (7) ──► CSV log (9)
                                                                   ▲
                         wall: hole = a pose's silhouette + margin (7)
```

- The pose interface comes in step 3, so the live receiver in step 5 plugs in and can be compared frame by frame with the file player.
- Bindings are stored in a file from step 3 on (the first one generated from the prototype's cactus regions); step 4 adds the painting UI.
- From step 3 on, all tests use a BVH recorded with mocopi, so joint names and axes are mocopi's from the start.
- The game only sees the deformed character, so it works the same with a clip, a recorded session or the live suit, for every character and both deformers.

## Steps

Rough relative sizes: S < M < L.

### Step 2: finish the solver API (S)
- Make the multi-target solve public as `solveWithTargets(handles, targets)`: locked vertices stay put, and the factorization is reused while the handle set stays the same.
- Port `bench.cpp` as `ARAP-Visualizer --bench`: a fixed handle set whose targets move every frame. For each variant and 1–30 iterations it reports milliseconds per frame and how far the result lags a fully converged solve, and it compares the converged poses with libigl.
- Check whether OpenMP helps or hurts on a mesh as small as the cactus.
- Done when: `--eval` output is unchanged, and a benchmark table for the cactus and the bunny tells how many iterations to run per frame.

Result (2026-12-05, branch `mocap/2-solver-api`): done, `--eval` output unchanged. Cactus, 120 frames, Release, 12 threads. Lag = distance to the converged pose of the same frame, in % of the diagonal (mean RMS / largest vertex):

| Variant | 10 iterations per frame | 30 iterations per frame |
|---|---|---|
| Eigen | 1.0 ms, lag 0.045 / 0.39 | 2.9 ms, lag 0.006 / 0.06 |
| AE | 1.4 ms, lag 0.045 / 0.36 | 4.6 ms, lag 0.005 / 0.05 |
| SR | 4.3 ms, lag 0.20 / 1.3 | 13.2 ms, lag 0.05 / 0.39 |
| libigl | 3.8 ms, lag 0.045 / 0.39 | 11.5 ms, lag 0.006 / 0.06 |

- Start step 3 with 10 iterations per frame for every variant; Eigen and AE can afford 20–30.
- Eigen's converged poses equal libigl's, now also with three moving handle regions.
- OpenMP helps even on the cactus: Eigen at 10 iterations takes 2.3 ms with 1 thread and 1.0–1.2 ms with 4 or 12; the results are identical.
- Bunny (8710 vertices, 30 frames): 10 iterations take 35 ms (Eigen), 97 ms (libigl), 101 ms (SR) and 445 ms (AE) per frame, with a mean lag of 0.7–0.85 % (AE 0.007 %). Real-time tracking needs small meshes like the cactus.

### Step 3: BVH playback in the app (M)
- Loading: BVH reader and forward kinematics from `proto.cpp`, with non-ASCII paths and an error message instead of a crash on bad files. A `Pose`/`PoseSource` interface and a BVH player with play, pause and loop.
- Binding: a file format; a reference pose (frame 0, plus a "Calibrate" button for live use later); automatic motion scale with a slider; axis conversion as a setting (Sony's pages don't say which axis is up, so check the first mocopi file).
- App: a mocap mode with the gizmo off, the skeleton drawn next to the cactus, and an iterations-per-frame slider. A headless `--play clip.bvh` writes one CSV row per frame for regression checks.
- Done when: the cactus follows a mocopi BVH smoothly in all 4 variants.

Result (2026-12-05, branch `mocap/3-bvh-playback`): done, `--eval` output unchanged after every commit.

What was built:
- **Clip loading.** The BVH reader and forward kinematics match an independent Python reference within 0.0001 cm (6 frames × 27 joints). Bad files give an error with a line number. A clip and a CSV in a Japanese-named folder work.
- **Binding.** A text file format, and an automatic binding for the cactus: base locked, `head` rotates the trunk top, the hands move the arm tips. Up and facing axes are detected from the reference pose; for `Sample.BVH` they are +Y and +Z. The automatic scale is 0.0418 mesh units per cm. Mirror and anatomical mappings and "ignore body turns" are settings.
- **App.** A "Motion capture" window with player, calibration, iteration slider, mapping, binding save and load, and the skeleton drawn beside the mesh; `--bvh` opens it with a clip playing. `--play` runs headless and writes a CSV.

`--play Sample.BVH` (3067 frames at 50 fps, 10 iterations per frame, Release, 12 threads). Distances are in % of the diagonal.

| Variant | Solve ms mean / p95 / max | Volume % | Conformal ° mean / max | Largest vertex jump per frame |
|---|---|---|---|---|
| Eigen | 1.5 / 1.9 / 5.2 | 94.6–100 | 4.0 / 5.0 | 2.95 |
| AE | 1.7 / 2.2 / 6.6 | 94.2–100 | 4.1 / 5.1 | 2.42 |
| SR | 5.5 / 6.8 / 20.6 | 92.3–100 | 4.9 / 6.2 | 1.90 |
| libigl | 4.1 / 5.1 / 9.8 | same as Eigen | same as Eigen | 2.95 |

- **Smooth: no popping.** The targets move up to 1.71 % per frame. The largest mesh jump is at the free elbow of the −X arm (driven by `l_hand` in the mirror mapping) during the fastest hand motion. Per frame, the mesh's largest jump divided by the targets' is 1.04 (median), 1.67 (95th percentile) and 2.24 at most.
- **Timing.** Only the first frame factorizes. The slowest solves take 2.4–3.8× the mean, and one earlier Eigen run had a single 19.8 ms frame. They are not refactorizations; they look like OS scheduling. At 50 fps a frame has 20 ms: Eigen and AE leave the most room.
- **GUI check.** The window ran at 59–60 fps with Eigen. Checked by hand: the skeleton and groups draw, Pause, Anatomical, Calibrate, and switching to libigl while playing. Save and Load were not clicked in the window; the same code passed the headless `--binding` and `--save-binding` runs.

Open points for step 4:
- **Loops when the hands are near the body.** When the hands come close to the body or cross in front of it, the hand targets land at the trunk's sides or by the head, and the cactus arms curl into loops around the trunk. This comes from the mapping (arm tips follow the hands' displacement), not the solver. Options:
  - drive the arm tips by the arm's direction (shoulder to hand) instead of the hand's position;
  - limit how far a tip may move;
  - add elbow groups.
- **Mirror or anatomical.** The window can switch both ways; the default is mirror.
- **First frame.** Frame 1 of a mocopi clip jumps from the T-pose into the motion (21 % of the diagonal in `Sample.BVH`). Live use will need Calibrate in a known pose.

### Step 4: binding UI (M)
- A joint dropdown and an "assign to joint" box selection, one colour per group, remove from group, save and load.
- Decide mirror or anatomical mapping: should the arm on the right of the screen follow the player's right hand?
- Known limit: the box also selects vertices hidden behind the mesh.
- Done when: a binding can be painted from scratch, saved, reloaded and gives the same motion.

Result (2026-12-06, branch `mocap/4-binding-ui`): done, `--eval` output unchanged after every commit.

What was built:
- **Binding edits.** Assign, lock and free vertices; add and remove groups; change a group's joint and mode. A vertex belongs to one group or to the locked set at most. After this refactor, `--play` gave the same CSV as in step 3 for all variants (apart from the timings).
- **Painting.** The Motion capture window paints the binding with box selections. It has Group, Lock and Free tools, a joint list for new groups, one colour per group, a remove button per group and Clear. Before Automatic, Clear or Load replace unsaved edits, it asks. While a tool is on, the mesh shows its rest pose, and a frame in the tool's colour with a hint goes round the window.
- **Aim mode** (for the step 3 open point "loops"). An aim group turns about a pivot so that it points along the limb, from a start joint (default: two joints up, for a hand the upper arm) to its joint, and moves with the start joint. The automatic binding now aims the hands about the ring where each arm leaves the trunk. The window shows an aim group's start joint and pivot, and **Set** picks the pivot with one box. Binding files get optional `from` and `pivot` lines.
- **Keys.** `r` and Esc no longer act while you type in a text field. Before, a path containing an `r` reset the mesh and ended the motion capture.

Decisions:
- **Mirror stays the default**, because the player faces the screen. Anatomical remains a setting. Switching gives every group the joint on the other side, and an aim group's start joint too.
- **Aim is absolute**: the arm points where the player's arm points. A relative version turned the arm by how much the limb's direction had changed since the reference pose. It threw the arms over the cactus's head when the player raised an arm (largest displacement 65.6 %, target jumps 3.7 %). The price of absolute aim: in the reference pose the arms point along the player's arms (sideways in a T-pose) instead of keeping their rest shape.
- **Hidden vertices stay selectable.** A box over an arm takes its whole cross-section, which is what a group needs.

Checks:
- **Painted from scratch in the window.** Clear, then three groups (head 20, l_hand 17, r_hand 20 vertices) and the base locked (27). Head set to rotate, the hands to aim, and each pivot set with one box (10 and 11 vertices). Saved, loaded in a new app instance, and saved again.
  - Loading that file and saving it again (`--binding`, `--save-binding`) gave the same bytes.
  - `--play` with the two files gave identical numbers for all 3067 frames in every column except the solve time.
  - In the window, the reloaded binding gave the same shape at a frame without crossing (2844).
  - Also checked: the unsaved-changes label, and the prompt before Automatic and Load (Cancel keeps the edits).
- **Fixed during that test.** With "pivot: centre", the aim row was wider than the window and the Set button was cut off. It now wraps to its own line when it does not fit.
- **Unit test** of the edits and the file format (scratch, not in the repository). It covers sorting, duplicates, out-of-range ids, moving vertices between groups and the locked set, the round trip with `aim`, `from` and `pivot`, and errors with line numbers.

`--play Sample.BVH` with the automatic binding (hands aim). Distances are in % of the diagonal.

| Variant | Solve ms mean / p95 / max | Volume % | Conformal ° mean / max | Largest vertex jump per frame |
|---|---|---|---|---|
| Eigen | 1.0 / 1.4 / 6.4 | 94.6–99.2 | 3.8 / 4.7 | 3.48 (frame 2) |
| AE | 1.1 / 1.5 / 7.5 | 95.0–99.4 | 3.6 / 4.3 | 3.83 (frame 2) |
| SR | 3.4 / 4.4 / 10.5 | 92.4–101.6 | 4.8 / 8.2 | 3.09 |
| libigl | 3.7 / 4.6 / 6.4 | same as Eigen | same as Eigen | 3.48 (frame 2) |

- **Arms down: no loops.** Where the player's arms hang lowest (frames 1514 and 2844), the step 3 binding pulled the arm tips into the trunk and the arms looped around it. With aim they hang at the cactus's sides.
- **Hands crossed: the arms still cross the trunk.** When the hands cross in front of the body or meet at its middle (frames 766, 1258, 1444), both bindings cross the trunk. With move the arms loop up around the head; with aim they pass in front of the trunk, lower down. Aim follows the player's arms, so this is expected.
- **Smoothness.**
  - The targets move faster with aim: up to 3.09 % per frame, against 1.71 % with move, because the whole arm swings with the player's arm. From frame 3 on, the largest mesh jump is that fastest swing itself (frame 197).
  - Frames where the free vertices re-settle while the targets barely move: 26 with aim and 77 with move where the mesh jumps at least 0.3 % more than the targets, and 9 and 6 where it is at least 1 % more.
  - The worst re-settle with aim is frame 1521: the mesh moves 2.37 % while the targets move 0.26 %. With move it is frame 1453: 2.95 % against 1.53 %.
- **Frame 2** still has the largest jump: the mesh settling after the T-pose frame.
- **Volume** no longer reaches 100 %, because the arms never take their rest shape (see "Aim is absolute").
- **Warm start.** ARAP starts each solve from the previous pose. After a jump (the Frame slider, loading a binding), a pose whose targets cross the trunk can settle into another shape, for example an arm in front of the trunk instead of behind it. Playing the clip from the start gives the same result every time. Live input has no such jumps, except at the start and at Calibrate.

**Follow-up: aim groups that cover more of the arm** (tried after the step 4 report; the automatic binding keeps the tip groups).
- **Setup.** A script made the variants from the automatic binding, with the same pivots. The hand groups covered the outer half of the arm, the outer three quarters, or the whole arm except the pivot ring (67 and 98 vertices instead of 17).
- **Method.** The meshes were exported with the new `--obj-frames` option at every 10th frame. A script counted self-intersecting triangle pairs (an arm through the trunk, or a fold) and rendered front views.

| Hand groups | Frames with self-intersections (of 307) | Conformal ° mean / max | Re-settles > 0.3 % / > 1 % | Crossing pairs, arms down (2844) |
|---|---|---|---|---|
| move, tips (step 3) | 272 | 4.00 / 4.99 | 77 / 6 | 77 |
| aim, tips (automatic) | 159 | 3.79 / 4.68 | 26 / 9 | 0 |
| aim, outer half | 210 | 3.13 / 3.95 | 34 / 9 | 40 |
| aim, outer three quarters | 237 | 2.73 / 3.47 | 25 / 10 | 49 |
| aim, whole arm | 268 | 2.51 / 3.24 | 2 / 0 | 86 |

- **More driven arm, less distortion.** The more of the arm is driven, the less the mesh distorts. The whole arm also hardly re-settles, because only the joint with the trunk bends.
- **But a stiff arm cannot bend away from the trunk.** With the arms down, its root presses into the trunk at the joint. With tip groups, the free part of the arm bends like an elbow, and the arm hangs beside the trunk.
- **Fewer self-intersections with aim.** Aim with tip groups halves the frames with self-intersections compared with step 3 (159 against 272 of 307), which confirms the visual check. The rest come from poses such as crossed hands (frame 766: 165 pairs) and one arm raised with the other in front (frame 2588: 49).

Open points:
- **Crossed arms.** If they look wrong in the game, an aim group could be kept from pointing into the trunk, for example by a cone around the sideways direction. Alternatively, the hole shapes could avoid crossed arms.
- **Calibration pose** (from step 3): live use still needs Calibrate in a known pose.

### Step 5: live mocopi (M–L)
- Parser: first check whether Sony's open-source Motion Serializer (Apache-2.0, a Visual Studio solution) decodes the live "mocopi (UDP)" packets. If not, a small parser following the community documentation.
- Receiver: a thread on UDP port 12351 hands the newest pose to the render loop, keeps the last pose when packets are lost, and logs timestamps to measure latency.
- Test: Sony's BVH Sender streams the same file as in step 3, and the received joints must match the file player. Then the real sensors.
- Setup: mocopi and BVH Sender only send to an IPv4 address and `localhost` is not supported, so even on one PC use its network address; allow UDP 12351 through the Windows firewall.
- Done when: BVH Sender and the file player agree, and the live suit drives the cactus.

Result (2026-12-07, branch `mocap/5-live-mocopi`): BVH Sender and the file player agree. The live suit has not been tried yet. `--eval` output unchanged after every commit.

Parser decision: our own small parser (`MocopiPacket`), not Sony's Motion Serializer. The serializer reads and writes the same "sony motion format" boxes (format name and version 1 match), but it is a byte-level library without network code, built from Visual Studio, Xcode and NDK projects. Its C API returns arrays that the caller must free, and it offers no function to free them. Our parser follows the serializer's layout and the community notes, finds each box by its tag, and so reads three layouts: Sony's serializer (with UTC time and timecode), BVH Sender's (UTC time, no timecode) and the older community one (no UTC time, the time possibly in milliseconds).

What was built:
- **Receiver** (`MocopiReceiver`). A thread on UDP port 12351 keeps the newest frame and the newest skeleton definition, and counts lost, late, repeated and invalid packets. It can write every packet with its arrival time to a recording (`.mcap`).
- **Live drive.** A Live section in the Motion capture window, and `--live`. The stream replaces the clip as soon as its skeleton definition arrives. The definition's T-pose is the reference pose until Calibrate. Each new frame is solved once; without frames the mesh keeps the last pose and settles. Record writes the session and the latency of every frame shown.
- **Tools.** `--mocopi-record` records without a window. `--mocopi-check` describes a recording, and with the BVH file that was streamed it works out units and axes and compares every joint of every frame.
- **Recorded sessions as clips** (`MocopiClip`). A `.mcap` plays wherever a BVH file does.

Checks:
- **Unit test** of the parser (scratch, not in the repository). It covers packets in Sony's and the older layout, the one real `tran` box quoted in the `mocopi_parser` crate's tests, and truncated and malformed packets.
- **Synthetic streams.** A Python sender (scratch) streamed `Sample.BVH` in several forms. `--mocopi-check` passed each of them:
  - with 1 % of the frames dropped and 3 junk packets: the checker counted the junk as invalid and found the 35 missing frames;
  - mirrored in X, in the older layout and in centimetres: found as a mirror image, 1 unit = 1 cm;
  - over UDP on one computer.
- **Live in the window** with that sender (60 Hz display, the default libigl variant, 10 iterations): 2196 of 2200 frames shown. From arrival to the display took 24 ms on average (95 %: 31 ms, at most 44 ms), until solved 12 ms, the solve 4.5 ms. The window's own recording also passed the check.
- **Recorded sessions.** A clean recording of `Sample.BVH`, played with `--play`, gave the same per-frame metrics as the BVH in all 3067 frames. The only differences were float rounding in the last printed digit, which made 4 near-ties pick another vertex as the largest jump. BVH playback gave exactly the same CSV as before the change.
- **BVH Sender** (v1.0.5) streamed `Sample.BVH` to the computer's own Wi-Fi address while the window recorded. 2314 frames arrived in 46 s, none lost, late or invalid, and every frame matched the file: positions within 0.00006 cm, turns within 0.00004°. With the same settings as above, from arrival to the display took 25 ms on average (95 %: 33 ms, at most 41 ms), until solved 13.5 ms, the solve 4.8 ms. Eigen would save about 3 ms of that (step 3: 1.5 against 4.1 ms per frame). 2308 frames were shown; 6 were replaced by a newer frame before the next image.

What the stream looks like (BVH Sender; also in the facts at the end):
- Metres, and the same axes as the BVH file. The checker and the driver's axis detection need no change.
- 50 frames per second (median arrival interval 20.0 ms, 95 % within 22.2 ms). Frame numbers start at 1. Every frame of the file comes, in order.
- `time` is a float32 in seconds (0.02 per frame), `uttm` the sender's UTC time in seconds (float64). There is no `tmcd` timecode, so a frame is 1591 bytes (Sony's serializer: 1605).
- A skeleton definition every 3 s, always the same, with identity rotations: a T-pose, as in the file's first frame.

Setup notes:
- The first time the app listened on all addresses, Windows asked about the firewall. The rule it made allows UDP and TCP for the app in the network profile chosen, here Public, which is what Windows calls an untrusted Wi-Fi. Sending to the computer's Wi-Fi address from the same computer then worked.
- If nothing arrives, check first that the sender actually runs and sends. The Live section shows "Nothing received yet" until the first packet.

Open points:
- **The live suit.** It still needs a test: the mocopi app sending to the computer over Wi-Fi, the mesh following, and the latency measured with Record.
- **Calibration.** With BVH Sender, the definition's T-pose fits the motion. With the suit, check whether it fits the player or whether the player should stand in a T-pose and press Calibrate. Aim groups depend little on the reference pose.
- **Latency over Wi-Fi.** On one computer the network adds almost nothing: arrival was 0.23 ms (median) behind the sender's UTC clock. Over Wi-Fi, the phone's clock and the computer's differ, so only the spread of the arrival times can be measured.
- **Postponed on 2026-12-13:** the suit test waits until the suit is worn again. Steps 6–8 use recorded motion; step 9 needs the suit.

### Step 6: more characters (M–L)
Several non-humanoid characters, each with its own binding, in the window and later in the game. Chosen on 2026-12-13: the teapot, the bunny and a generated starfish. Others can follow the same way.
- **Meshes.** Each mesh must be closed, in one piece, Y up and facing +Z. It must also be small enough for real time.
  - With 10 iterations per frame (`--bench`), Eigen needs 1.0 ms for the cactus (394 vertices), 2.6 ms for the teapot (726), 16.6 ms for the cow (2903) and 35 ms for the bunny (8710). That is 2.5–6 µs per vertex, and the cow costs the most per vertex.
  - So the limit is about 1500 vertices, to stay under 10 ms. The cow and the bunny need simplifying.
- **Sources:**
  - in the repository: `teapot.obj` (726 vertices), `cow.obj` (2903) and `bunny.obj` (8710), the last two simplified first;
  - generated: spheres and capsules blended into one surface with libigl's marching cubes, then simplified. Examples: a starfish, an octopus, a tree, a snake. No license questions, and any vertex count;
  - modelled by you, or downloaded, for example CC0 low-poly packs (each download needs your OK).
- **Simplifying.** A `--decimate` tool (libigl's qslim, already in the build) brings dense meshes under the limit.
- **Choosing a character.** Choosing a mesh loads its saved binding (`<mesh>.binding.txt` next to it) if there is one. Today it always makes the automatic cactus binding.
- **Binding features for other bodies,** added only when a character needs them:
  - rotate groups with a pivot: a part turns about the ring where it meets the body, for example a trunk or a neck bending with the torso joints, instead of about its own centre;
  - legs and the spine as drivers (aim from `l_up_leg` to `l_foot`, the torso joints). The binding allows this already; it needs trying;
  - optionally, the locked base follows the root sideways and down (stepping aside, crouching), for holes off the centre.
- **One binding per character,** saved next to the mesh, with a line in the README saying which body part drives what. It is made from regions of the mesh, checked in the window, and can be repainted there.
  - teapot: the spout and the handle follow the arms, the lid the head, and the base is locked;
  - bunny: the ears follow the arms, the head the head, and the bottom is locked;
  - starfish: the five arms follow the head, the hands and the feet, and the centre is locked.
- **Checks per character** with `Sample.BVH`:
  - `--play` for the solve time, distortion and jumps;
  - self-intersections at sampled frames, with the step 4 script;
  - front views at a few frames.
- Done when: the teapot, the bunny and the starfish follow `Sample.BVH` in the window and with `--play` within the frame budget, each with a saved binding.

Done on 2026-12-13 (branch `mocap/6-characters`):
- **Mesh tool** (`--mesh`): reports what the solver sees (closed, pieces, holes, winding, size, the largest triangle angle). `--remesh`, `--decimate`, `--turn`, `--height` and `--out` prepare a character, saved in solver order. Shape files (spheres and capsules) are meshed with marching cubes.
- **Thin triangles make ARAP spike.** The cotangent weights get large and negative at triangles with an angle near 180°. Driven with `Sample.BVH`, the teapot asset (76 triangles above 150°, up to 178°, where the lid meets the body) threw a vertex 6 units out with only the lid moving. The starfish simplified with qslim had 3318 crossing triangle pairs at the T-pose. `--remesh` (isotropic remeshing after Botsch and Kobbelt, with shorter edges where the surface bends) gives largest angles of 110–131° and almost no negative weights, in 0.5–2.2 s. `--decimate` (qslim) stays for keeping detail.
- **Swing groups.** With aim, lowered arms point a starfish arm, the spout or an ear straight down, through the next arm or the head. With move, the hands' displacement pulls the parts into the body: the starfish had 146–328 crossings in 6 of 8 test frames. Swing turns a part about its pivot by a share (gain) of the limb's turn away from the T-pose. At gain 0.5, lowered arms turn a part by 45°, and a starfish arm stays clear of its neighbours 72° away.
- **Choosing a character** loads its saved binding. The window lists `assets/characters/` and opens a mesh named on the command line. The binding line says where the binding came from. The binding path follows the mesh: it used to keep the first mesh's path, so Save could write another mesh's file.
- **Characters** in `assets/characters/`, with `Sample.BVH`, Eigen, 10 iterations per frame (a quiet run; other programs on the computer doubled some times in another run):

| Character | Made with | Vertices | Driven by | Solve ms mean / p95 / max | Volume % | Isometric mean / max | Largest jump % (targets) | Crossing pairs in 8 test frames |
|---|---|---|---|---|---|---|---|---|
| cactus (step 4) | asset | 394 | head rotate, hands aim | 1.37 / 1.72 / 3.54 | 94.6–99.2 | 0.047 / 0.058 | 3.48 (3.09) | (step 4) |
| teapot | `--remesh 900 --height 5` | 903 | lid: head (rotate); spout: right hand, handle: left hand (swing 0.5); base locked | 3.17 / 3.84 / 6.21 | 91.0–100.7 | 0.047 / 0.069 | 1.01 (1.01) | 16 and 2 in two frames, else 0 |
| bunny | `--turn 90 --remesh 1000 --height 7` | 994 | ears: hands (swing 0.5); bottom locked | 3.42 / 4.10 / 8.02 | 99.0–100.5 | 0.014 / 0.018 | 0.74 (0.74) | 0 |
| starfish | shape file, `--remesh 1000 --height 9` | 1001 | five arms: head, hands, feet (swing 0.5); centre locked | 2.69 / 3.34 / 6.77 | 94.9–100.0 | 0.023 / 0.032 | 1.30 (1.30) | 0 |

- The test frames are 57 (T-pose), 197, 766 (arms crossed), 1258, 1444, 1514 and 2844 (arms down) and 2588 (one arm up). The teapot's crossings are where the lower end of the handle meets the body, while the arms cross.
- Each saved binding loads by itself and gives the same per-frame results as the binding it was saved from. `--eval` and the cactus's playback are unchanged.

Open points:
- **The window check** of the three characters is yours: `ARAP-Visualizer characters/teapot.obj --bvh <Sample.BVH>` (also `bunny`, `starfish`). It was not run here, because the computer was in use.
- **The bunny's head** stays still. As a rotate or swing group it turns away from the ears, which do not turn with it, and they cross (20–58 pairs). A head that carries the ears needs groups that follow another group (parent groups).
- **Swing turns in 3D.** An arm moved toward the camera turns the part toward the camera, which the front view shows foreshortened (a bunny ear seen end-on). For a wall game, turns in the screen plane may read better (step 7).
- **The cow** remeshes (889 vertices; it touches itself at one vertex) but has no binding.

### Step 7: wall game (L)
The game loop, playable with recorded motion, for the cactus and the step 6 characters. Walls with a hole move toward the character. When a wall reaches it, the share of the character inside the hole is the score.
- **Holes from poses.** A hole is the character's silhouette in a target pose, widened by a margin.
  - The pose is a frame of a clip (`Sample.BVH` or a recorded session), solved to convergence with the character's own binding. So every hole fits a pose the player can reach.
  - A second, hidden copy of the character solves the target poses. The character on screen is not disturbed, and the holes do not depend on what drives it (a clip or the live suit).
  - The silhouette is the deformed mesh projected along the wall's direction. A hole stores the distance to it on a grid, about 256 points over the character's height: positive inside the hole, zero at its edge. A grid is used rather than the projected vertices, because a long triangle can leave the hole while all three of its corners are inside.
  - The margin starts at 5 % of the character's height. For a character that stands on the floor, the hole reaches down to the floor under its locked base.
  - Holes drawn by hand (a polygon in a file) can come later.
- **Fit.** When the wall reaches the character, its silhouette is rasterized on the same grid, part by part: what each joint drives (an arm, an ear, the lid), and the rest of the body.
  - The fit is the share of the worst part that is inside the hole. The fill is the other way round: the lowest share of a part's place in the hole that the character covers. Without it, a part could hide in front of the body and fit every hole.
  - A wall is passed from fit 90 % and fill 50 %. A level can set both.
  - First planned was the share of the whole silhouette, passed from 95 %. Measured with 62 holes from `Sample.BVH` (margin 5 % of the height), it hardly tells poses apart, because the still body is always inside: any pose of the clip passes every bunny wall and 97 % of the teapot walls.
  - Share of all pairs of a pose and a hole that pass, without and with the fill: cactus 46 and 15 %, teapot 33 and 30 %, bunny 55 and 36 %, starfish 30 and 14 %. In its own pose, every hole fits (at least 99.97 %). Frame 0 is left out here, and no level should use it: it is the clip's T-pose, and the motion jumps out of it at frame 1.
  - It is measured at one moment, when the middle of the wall is at the middle of the character. Whether a player has to hold the pose longer is a question for step 9.
- **Scene.**
  - The wall comes from behind the character toward the camera, so the player sees the hole around the character at all times, and the wall moves toward the player.
  - The game camera is fixed, in front of the character. It is a perspective camera far away with a narrow view (a long lens): the approach is visible, and the character looks almost as in the projection that is scored.
  - The wall is a slab. Its front is one quad; the pixels in the hole are discarded, so no polygon triangulation is needed (libigl's Triangle module is not in the build). The sides of the hole are drawn from the hole's outline.
  - While the wall approaches, an outline of the hole at the character's depth shows the target, and the parts of the character outside the hole turn red.
  - At the pass, the score shows and the wall turns green or red and fades.
- **Levels.** A text file lists the walls: the hole (clip, frame and margin), the approach time, and the pause before the next wall. Two timings:
  - `clip`: each wall arrives when the clip reaches the frame its hole was made from. With the clip driving the character this is a demo, and the self-test.
  - `sequence`: one wall after the other, for a player.
- **Game window.** It lists the levels in `assets/levels/`, starts and stops one, and shows each wall's fit and the total. While a level runs, the editing windows are hidden.
- **Without a window.**
  - `--game level` together with `--play clip` runs a level headless and prints each wall's fit. In a self-test level the walls pass exactly at the frames their holes were made from, so every wall must fit. Holes from other frames show how the score falls off with the pose.
  - `--film folder` draws the game into image files instead of a window, to check the scene and for figures and videos.
- **Items**, one commit each:
  1. silhouettes, holes, levels, the game logic and the headless run;
  2. levels for `Sample.BVH`: frames, margin and threshold chosen from the fits of all poses in all holes;
  3. the scene and `--film`;
  4. the Game window, the score display and `--game` in the window;
  5. README and results.
- Done when: a level of at least 5 walls plays in the window with `Sample.BVH` driving each character at 60 fps, and the self-test level fits every wall (≥ 99 %) for every character.
- To tune with players in step 9: the margin, the threshold and the approach time. Here they are set with the clip.

Done on 2026-12-13 (branch `mocap/7-wall-game`), `--eval` and the playback unchanged:
- **Code.** `WallGame` holds the rules, `Silhouette` the holes and what a part covers, and `WallLevel` the level files. `GameScene` with `GameShader` draws the scene, `GameOverlay` the score display, and `GameRun` plays without a window.
- **Levels** in `assets/levels/`: `demo` has 10 walls that come with the clip, `contort` 8 walls one after the other for a player. Their frames were chosen from 300 candidates (every 10th frame), so that few other poses of the clip pass their holes, for all four characters. In `contort`, no pose passes the hole after its own.
- **Results** with `Sample.BVH`, Eigen, 10 iterations per frame:

| Character | `demo`: walls passed | Lowest fit / fill | Poses that pass any hole: by the fit / by fit and fill | `contort`, each pose taken in time | Solve, score and draw, ms: mean / p95 |
|---|---|---|---|---|---|
| cactus | 10 of 10 | 100 / 88.3 % | 46 / 15 % | 8 of 8 | 4.0 / 6.3 |
| teapot | 10 of 10 | 100 / 99.5 % | 34 / 31 % | 8 of 8 | 7.6 / 9.8 |
| bunny | 10 of 10 | 100 / 99.9 % | 56 / 36 % | 8 of 8 | 6.7 / 8.8 |
| starfish | 10 of 10 | 100 / 99.9 % | 30 / 15 % | 8 of 8 | 5.7 / 7.6 |

- With the other three ARAP variants, every character passes every wall of both levels as well. The lowest result is the cactus with SR in `contort` (fit 92 %, fill 76 %); SR also lagged the most in step 3. In the window (Eigen), `demo` passes 10 of 10 for all four.
- The fourth column takes every pose of the clip in each of 302 holes. Its own pose fits each of them (at least 99.97 %).
- **Being late.** With the clip running 0.1 s late, the teapot, the bunny and the starfish still pass all of these holes and the cactus 89 %; 0.2 s late it is 97–100 % and 83 %. So a small delay of the live stream costs few walls.
- `contort` was played by a test clip that takes each pose in time (blended from `Sample.BVH`, not in the repository). The starfish also played it in the window from a stream sent on the same computer: 8 of 8. With the plain clip, 0 to 2 of 8 walls pass, because the clip does not follow the walls.
- **Frame times** are for 1280×720 without the score display. At 1920×1080 with it, the teapot takes 8.6 ms (p95 11.8). 1 to 3 of the 2500–3000 frames took longer than 16.7 ms, and in runs beside other programs up to 257. They were other frames in every run, so they come from the computer rather than the game.
- **Frame rate in the window** (1920×1061, Eigen, the whole `demo` level on a quiet computer, measured on 2026-12-14): cactus 59.7 fps, teapot 58.8, bunny 57.2 and starfish 57.1. At most 3.2 % of the frames took longer than 20 ms. While another program used the graphics card, they ran at 15–25 fps and still passed every wall.
- **Reference pose.** The holes are made with the clip's reference pose, a T-pose. The live stream brings its own T-pose, so the holes suit a live player, but after Calibrate in another pose the arms have to be held differently.

Open points:
- **A real player.** Whether a person gets into the poses in time, and how the margins, the threshold and the times feel, needs the suit (step 9).
- **Swing turns in 3D** stay as they are. The holes are made with the same turns, so each one can be reached, but a part that turns toward the camera gets small in the silhouette. Whether turns in the screen plane are easier to play is also a question for players.
- **Threads.** The solver uses all logical processors, and a frame waits for the slowest of them. When other programs need the processor too, frames can be late. Measured on 2026-12-14 on a quiet computer (6 cores, 12 logical processors; three rounds of 1000 frames each): 6 to 8 threads are the fastest, with 2.6–2.8 ms per frame on the teapot and 1.1–1.2 ms on the cactus. All 12 take 2.8–3.2 and 1.3–1.5 ms. So one thread per core would be faster and leave room for other programs. Not changed yet.
- **For step 8:** the hidden copy uses the character's own deformer, so ARAP and LBS each get holes of their own shape. Settled in step 8: it stays that way.

### Step 8: study baseline: LBS (M)
The same character, binding and motion with another deformer, so that the study compares one thing: how the free surface follows the driven parts.
- **Same input.** LBS is one more variant behind `solveWithTargets()` and gets what the ARAP variants get: the targets of the driven vertices. The driver only adds which of them form a group. A group's targets are a rigid image of its rest shape, so its motion (a rotation and a translation) follows from them. The driven and the locked vertices are at the same places in both conditions; only the free ones differ.
- **Weights.** Bounded biharmonic weights (Jacobson et al. 2011, `igl::bbw`) on the surface, the usual choice when nobody paints weights. The handles are the painted groups and the locked set, so LBS needs no rig either.
  - Tried on the four characters: 5–45 ms per binding, all weights between 0 and 1, and sums of 1.00–1.02 before they are scaled to 1. They can be computed again after every brush stroke.
  - Harmonic weights (`igl::harmonic`) take 1–4 ms, but they have a kink at the edge of every group. To be compared, so that the baseline gets the better ones.
- **Switch.** `lbs` on the command line, an entry in the window's list, and one more row in the reports of `--play` and of the game without a window. Several variants can be named, for example `eigen lbs`.
- **Measures.** Counting self-intersections moves into `Metrics`: pairs of triangles that share no vertex and pass through each other, as the step 4 script counted them. `--play` reports them, and the game without a window reports volume, distortion and self-intersections over the level next to the fit and the fill.
- **Holes.** Each deformer gets holes of its own shape. With holes of the other one's shape, a player in exactly the right pose could still touch the wall, because the body between the driven parts differs. The score would then measure the deformer instead of the player. To know how much the shapes differ, the game without a window can also take the holes from another variant (`--holes`).
- **Items**, one commit each:
  1. the LBS deformer;
  2. the switch in the window, and several variants in one run;
  3. self-intersections in `Metrics` and in both reports;
  4. `--holes`, and the comparison for every character and level;
  5. README and results.
- Done when: every character runs with ARAP and with LBS from the same binding, and the same level gives the fit, the distortion and the self-intersections for both.

Done on 2026-12-14 (branch `mocap/8-lbs`), `--eval` and the playback of the ARAP variants unchanged:
- **Code.** `LBSModel` computes the weights and blends the groups' motions. `solveWithTargets()` also takes the size of each group. The window's list is now called Deformer and includes LBS. The self-intersections and the summary over many poses are in `Metrics`, and `--holes` is in `GameRun`.
- **Checked.** In eight frames of each character, LBS agrees with a separate computation in numpy to 4e-06 units. The number of self-intersections agrees with the script of steps 4 and 6 in all 48 frames compared. In the window, the whole `demo` level runs at 60 fps with LBS for every character, and switching the deformer, the weights or the character and removing groups work while LBS drives the mesh. From a stream sent on the same computer, the teapot passes 8 of 8 walls of `contort` with LBS.
- **Weights.** Neither kind is better for every character (`Sample.BVH`, 3067 frames):

| Character | Isometric error, bounded / harmonic | Conformal error, ° | Volume, % | Used |
|---|---|---|---|---|
| cactus | 0.153 / 0.226 | 8.1 / 9.9 | 70–93 / 61–89 | bounded |
| teapot | 0.102 / 0.089 | 8.5 / 7.4 | 82–107 / 84–107 | harmonic |
| bunny | 0.045 / 0.043 | 3.7 / 3.2 | 84–100 / 86–101 | harmonic |
| starfish | 0.026 / 0.032 | 2.0 / 2.3 | 98–101 / 97–100 | bounded |

  With bounded weights the bunny's head collapses when the ears turn, which the mean errors hardly show. So this became a setting of the character, `lbs_weights` in the binding file, and every character gets the better kind.
- **ARAP against LBS** with the same binding and clip (ARAP: Eigen, 10 iterations per frame; the solve time is the median of three runs on a quiet computer):

| Character | Deformer | Volume, % | Isometric error, mean / max | Conformal error, °, mean / max | Frames with self-intersections / most pairs | Solve, ms |
|---|---|---|---|---|---|---|
| cactus | ARAP | 94.6–99.2 | 0.047 / 0.058 | 3.8 / 4.7 | 52 % / 190 | 1.1 |
| | LBS | 70.1–92.7 | 0.153 / 0.184 | 8.1 / 10.7 | 56 % / 209 | 0.02 |
| teapot | ARAP | 91.0–100.7 | 0.047 / 0.069 | 3.7 / 5.6 | 21 % / 18 | 2.7 |
| | LBS | 83.5–106.6 | 0.089 / 0.141 | 7.4 / 12.2 | 23 % / 21 | 0.03 |
| bunny | ARAP | 99.0–100.5 | 0.014 / 0.018 | 1.1 / 1.5 | 0 | 2.9 |
| | LBS | 86.4–100.7 | 0.043 / 0.060 | 3.2 / 4.3 | 0 | 0.03 |
| starfish | ARAP | 94.9–100.0 | 0.023 / 0.032 | 1.5 / 2.2 | 0 | 2.2 |
| | LBS | 97.8–100.5 | 0.026 / 0.037 | 2.0 / 2.8 | 0 | 0.04 |

  On average, LBS's isometric error is 3.2 times ARAP's on the cactus, 1.9 times on the teapot and 3.1 times on the bunny. The starfish is the exception: 1.1 times, and LBS even keeps its volume better. Only 395 of its 1001 vertices are free, so both look almost the same. Self-intersections are about as frequent with both, because they come from where the arms point.
- **In the game**, with holes of its own shape for each deformer, every character passes every wall of `demo` and of `contort` with both, always with 100 % fit (`contort` played by the test clip that takes each pose in time). LBS also fills its place completely, because its pose depends only on the targets. ARAP fills 88–100 %, because it can settle in another shape when it comes from another pose. The holes are about as selective with both: of all poses of the clip, 11, 32, 42 and 15 % pass any hole with LBS (cactus, teapot, bunny, starfish), and 15, 31, 36 and 15 % with ARAP.
- **Holes of the other shape** (`--holes`) shift the score. Every wall is still passed, but in exactly the right pose the cactus gets as little as 92 % fit with ARAP in LBS's holes, where a wall asks for 90 %, and 75 % fill with LBS in ARAP's holes. So each deformer keeps its own holes. Otherwise the score would partly measure the deformer instead of the player.
- **The binding decides how well LBS does.** The cactus's trunk has no handle between its base and its head. With the trunk locked up to 75 % of the height, LBS keeps 88–96 % of the volume instead of 70–93 %, and its isometric error falls from 0.153 to 0.124. ARAP hardly changes (93–99 %, 0.045). With hand groups as large as the whole arm, LBS's isometric error falls to 0.134, but it loses even more volume (58–93 %), and ARAP's error falls to 0.029.

Open points:
- **Fair to LBS?** The study shows what each deformer makes of the same few painted groups. With more handles or weights tuned by hand, LBS gets better. For example, smoothed harmonic weights (3w² − 2w³, scaled to a sum of 1) lower the isometric error to 0.119 on the cactus and 0.029 on the bunny, which is still 2 to 2.5 times ARAP's. The study has to say this, or also test a binding with the trunk locked.
- **Characters for the study.** The cactus, the teapot and the bunny separate the two deformers, the starfish does not.

### Step 9: logging and pilot (M)
Since 2026-12-15 there is no suit at hand. So the step has two parts: the log and the study mode, which clips and a simulated stream can test, and the pilot, which waits for the suit.

**Log and study mode**
- **Three tables instead of one.** A game played in the window leaves no record so far. `SessionLog` gives each session a folder with three tables, because rounds, walls and frames are counted differently:
  - `rounds.csv`: one row per level played, with the clip or stream that drove it, how it ended, the walls passed, the mean fit, the distortion, the solve time, the delay and the lost frames;
  - `walls.csv`: one row per wall, with the fit, the fill, the worst part and whether it was passed;
  - `frames.csv`: one row per solved pose, with the time, the source's frame, the fit, the fill, the shape measures of `Metrics`, the iterations, the solve time and the delay until it was shown.
  - Every row names its session, participant, character, deformer and level. The tables of all participants can then be put together as they are.
- **Cost.** Measuring the shape takes 0.5 to 2 ms per frame (the playback with LBS takes no longer than that in total), so it can be done while somebody plays. To be checked: 60 fps with every character.
- **Data about people.** The logs go to `sessions/` next to `assets/`, whatever folder the program was started in, and git ignores that folder. They hold a participant number, no names, no network addresses and no paths. Everything is on the disk after a second at the latest.
- **When.** Off by default: a checkbox in the window, or `--log`. A study always writes its log. The game without a window can write the same tables, which gives a reference player for each character and a check of the log itself.
- **Study mode.** A text file in `assets/studies` names the characters, the deformers and the levels. Every participant plays each character with each deformer, one level per round. The participant number alone decides the order:
  - The rounds come in blocks of one character (or of one deformer). A balanced Latin square gives the order of the blocks.
  - Inside the blocks, the deformer that comes first alternates, and the levels rotate.
  - Tried for up to 5 characters, 4 deformers and 3 levels: it always comes out even. For 3 characters and 2 deformers, that is after 6 participants with one level and after 12 with two. A command prints the orders and checks this.
- **Hidden deformer.** In a study the window shows the number of the round and the character, but not the deformer, not even to the experimenter. Between the rounds, a plain page covers the normal view. Only the log knows.
- **Interruptions.** A round can be stopped and played again, and the log keeps both. The keys that would end everything by accident (Esc between rounds, r) do nothing during a study.
- **Items**, one commit each:
  1. the session log, in the window and without one;
  2. the study file, the orders, and the command that prints them;
  3. the study in the window;
  4. README and results.
- Done when: a simulated player plays a whole study and its tables are complete, the log agrees with the game without a window, the window keeps 60 fps, and the orders are even.

Log and study mode done on 2026-12-15 (branch `mocap/9-session-log`), `--eval` and the playback of every character unchanged; only the 60 fps are not checked yet:
- **Code.** `SessionLog` writes the three tables, `Study` reads the study file and gives each participant an order, and `Application` goes through the rounds. A study file can also set the iterations per pose, the practice round and its level. The README describes the tables and the file.
- **Log checked without a window**: the four characters with `demo` and `contort`, with ARAP and LBS. All 43 440 rows of `frames.csv` agree with the table that `--csv` writes, and the averages in `rounds.csv` agree with the rows they come from.
- **A whole study in the window**: a stream sent on the same computer, whose player takes each pose of `contort` in time, played participant 2's study.
  - The rounds came in the printed order. The practice round was stopped and skipped, round 4 was stopped and played again, and the log has all 8 rows.
  - 47 of the 48 walls were passed, always with 100 % fit. The bunny missed one with ARAP, because the holes took longer to make on the busy computer and the level began 2.3 s late for this player, who does not react to the walls. For every wall that can be compared (all but one), the score is exactly the one that the game without a window gives for the same pose.
- **Interruptions checked**: calibrating between the rounds (the log names the frame), a stream that stops for 10 s in the middle of a level and comes back, **Start again**, closing the window during a level (its row is still written), and Esc and R at the wrong time. Wrong study files, a missing number, a log folder that cannot be made and a binding with unsaved changes each give a message.
- **Orders checked** with a separate script: 120 studies with 1 to 5 characters, 1 to 4 deformers and 1 to 3 levels, in blocks of characters and of deformers. All come out even after the number of participants that the program prints.
- **Cost.** The log takes 1.1 (cactus) to 3.5 ms (bunny) per image (median), measured while other programs kept the computer busy.

Open points:
- **60 fps with the log** for every character: to be measured on a quiet computer.
- **The study file is a suggestion.** The practice round uses the starfish, because ARAP and LBS look almost the same on it, so it gives nothing away. `contort` is still the only level for a player. So everyone takes the same 8 poses in every round and gets better at them. The orders spread this evenly over the characters and the deformers, but a second level of the same difficulty and one for practice would be better.
- **The motion is not in the log.** With **Record** the stream can be kept as well: the log says which of its frames belong to which round, and the same motion can be played with the other deformer later. But it is personal data, so the application for ethics approval has to mention it.

**Pilot** (waits for the suit): a few players, and a check of their logs before the questionnaire study. Ask early whether the study needs ethics approval.

## Decisions for later
- **Order of steps 6 and 7.** Settled on 2026-12-13: the characters first, then the game, which is designed around them. (The game first had been recommended as the larger unknown.)
- **Characters** (step 6): chosen on 2026-12-13: the teapot, the bunny and a generated starfish. More can follow: the cow (simplified), generated ones such as a tree, an octopus or a snake, your own models, or downloads.
- **Live suit:** postponed on 2026-12-13. Step 5's "the live suit drives the cactus" stays open. Steps 6–8 run on recorded motion; step 9 needs the suit.
- Test data: step 3 used `Sample.BVH` from the BVH Sender download. Its license is not stated, so it stays out of the repository; our own mocopi recordings can replace it. Since step 5, Record in the Live section saves a session as a `.mcap` that plays like a BVH clip.
- Which ARAP variants go into the study. After step 3: Eigen gives the same poses as libigl at 2.7× the speed. AE is close to both. SR is 3–4× slower and lags more.
- Which joints drive each character. Since step 6, parts between other parts swing at gain 0.5 (teapot, bunny, starfish). For the cactus, the torso could also bend the trunk (a swing group from the root to the head, with its pivot at the base).
- How the arms follow the player's arms: aim since step 4; crossed arms are still open (see the step 4 open points).
- Self-intersections as a study measure (ARAP vs LBS): counted in `Metrics` since step 8. They hardly differ between the two, so they say more about the binding than about the deformer.

## Working rules
One branch per step, cut from `main`; one commit per item; a Release rebuild after each item with unchanged `--eval` output; README updated; review after every step before the next one starts. Nothing is pushed without being asked.

## mocopi facts (checked 2026-12-05)
- Skeleton: 27 joints: 0 `root`, 1–7 `torso_1`…`torso_7`, 8 `neck_1`, 9 `neck_2`, 10 `head`, 11–14 `l_shoulder`, `l_up_arm`, `l_low_arm`, `l_hand`, 15–18 the same for `r_`, 19–22 `l_up_leg`, `l_low_leg`, `l_foot`, `l_toes`, 23–26 the same for `r_` ([technical specifications](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/Home/TechSpec.html)).
- Streaming: transfer format "mocopi (UDP)", default port 12351, IPv4 only, no `localhost`, not encrypted ([sending data](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/SendData.html)).
- BVH Sender (v1.0.5, Windows and macOS) streams BVH files recorded by the mocopi app; the Windows package includes `Sample.BVH` ([BVH Sender](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/BVHSender/AboutApp.html), [downloads](https://www.sony.co.jp/en/Products/mocopi-dev/en/downloads/DownloadInfo.html)).
- [sony/mocopi-motion-serializer](https://github.com/sony/mocopi-motion-serializer): open source since 2025-12-18, Apache-2.0. It reads and writes the "sony motion format" boxes of the live stream but has no network code (see step 5).
- The packet layout is documented by community receivers: [seagetch/mcp-receiver](https://github.com/seagetch/mcp-receiver), [ousttrue/ipocom](https://github.com/ousttrue/ipocom), [mocopi_parser](https://docs.rs/crate/mocopi_parser/latest).
- Not stated on Sony's pages: axis convention and handedness, units, frame rate. `Sample.BVH` shows them (checked in step 3):
  - Y up, centimetres, 50 fps (frame time 0.02 s); the character faces +Z with its left at +X.
  - Every joint has 6 channels. The position channels repeat the offsets, so they replace the offsets (adding them would double every bone).
  - The first frame is a T-pose.
- The live stream, as BVH Sender sent `Sample.BVH` (checked 2026-12-07 in step 5):
  - Bone ids 0–26 as in the skeleton above. Each bone has a rotation (quaternion x, y, z, w) and a position relative to its parent; the root's are global.
  - Metres, and the same axes as the file.
  - 50 fps. Frame numbers start at 1, and every frame of the file comes in order.
  - Frames carry `fnum`, `time` (float32 seconds) and `uttm` (UTC seconds, float64), but no `tmcd`: 1591 bytes per frame.
  - A skeleton definition (1821 bytes) every 3 s, the same each time, with identity rotations (a T-pose).
