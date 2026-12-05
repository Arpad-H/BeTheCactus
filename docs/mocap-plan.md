# Motion capture extension: plan

Sony mocopi drives the cactus in real time. The mesh gets no rig and no skin weights: one vertex group is painted per mocopi joint (head → top of the trunk, hands → arm tips), the base is locked, and ARAP deforms everything in between. On top of that come a hole-in-the-wall game and a study that compares ARAP with linear blend skinning (LBS).

Written on 2026-12-05 from a review of an earlier plan and test harness (made on 2026-11-27 against the original code, commit 4bc2f67). Steps keep that plan's numbers.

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
BVH file player (3) ──┐
mocopi UDP (5) ───────┴──► Pose: 27 joints (rotation + position)
                                │
Binding file (painted in 4) ────┤  joint → vertex group, reference pose, scale, axes
                                ▼
            per-vertex targets (prototype's formula)
              ┌─────────────────┴──────────────────┐
              ▼                                    ▼
   ARAP variant: solveWithTargets()        LBS deformer (6)
              └─────────────────┬──────────────────┘
                                ▼
                 GPU → game: wall + score (6) → CSV log (7)
```

- The pose interface comes in step 3, so the live receiver in step 5 plugs in and can be compared frame by frame with the file player.
- Bindings are stored in a file from step 3 on (the first one generated from the prototype's cactus regions); step 4 adds the painting UI.
- From step 3 on, all tests use a BVH recorded with mocopi, so joint names and axes are mocopi's from the start.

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

### Step 5: live mocopi (M–L)
- Parser: first check whether Sony's open-source Motion Serializer (Apache-2.0, a Visual Studio solution) decodes the live "mocopi (UDP)" packets. If not, a small parser following the community documentation.
- Receiver: a thread on UDP port 12351 hands the newest pose to the render loop, keeps the last pose when packets are lost, and logs timestamps to measure latency.
- Test: Sony's BVH Sender streams the same file as in step 3, and the received joints must match the file player. Then the real sensors.
- Setup: mocopi and BVH Sender only send to an IPv4 address and `localhost` is not supported, so even on one PC use its network address; allow UDP 12351 through the Windows firewall.
- Done when: BVH Sender and the file player agree, and the live suit drives the cactus.

### Step 6: game and study baseline (L)
- Game: a wall with a hole moves toward the cactus, with several hole shapes. Score = share of the cactus inside the hole when the wall passes (first projected vertices; a silhouette mask if that feels wrong).
- LBS condition: blend the same per-joint transforms with weights computed from the painted groups (`igl::harmonic`; libigl is already linked). Same binding and same input, so the comparison is fair.
- A condition switch that changes only the deformer.

### Step 7: logging and pilot (M)
- The distortion metrics are in `Metrics` since step 3, used by `--eval` and `--play`; the logger reuses them. One CSV per session: frame, time, solve time, iterations, distortion, score, condition.
- Pilot with a few players and check the logs before the questionnaire study. Ask early whether the study needs ethics approval.

## Decisions for later
- Test data: step 3 used `Sample.BVH` from the BVH Sender download. Its license is not stated, so it stays out of the repository; our own mocopi recordings can replace it.
- Which ARAP variants go into the study. After step 3: Eigen gives the same poses as libigl at 2.7× the speed. AE is close to both. SR is 3–4× slower and lags more.
- Which joints besides head and hands drive the cactus (for example the torso bending the trunk).
- How the arm tips follow the hands (see the step 3 open points).

## Working rules
One branch per step, cut from `main`; one commit per item; a Release rebuild after each item with unchanged `--eval` output; README updated; review after every step before the next one starts. Nothing is pushed without being asked.

## mocopi facts (checked 2026-12-05)
- Skeleton: 27 joints: 0 `root`, 1–7 `torso_1`…`torso_7`, 8 `neck_1`, 9 `neck_2`, 10 `head`, 11–14 `l_shoulder`, `l_up_arm`, `l_low_arm`, `l_hand`, 15–18 the same for `r_`, 19–22 `l_up_leg`, `l_low_leg`, `l_foot`, `l_toes`, 23–26 the same for `r_` ([technical specifications](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/Home/TechSpec.html)).
- Streaming: transfer format "mocopi (UDP)", default port 12351, IPv4 only, no `localhost`, not encrypted ([sending data](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/SendData.html)).
- BVH Sender (v1.0.5, Windows and macOS) streams BVH files recorded by the mocopi app; the Windows package includes `Sample.BVH` ([BVH Sender](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/BVHSender/AboutApp.html), [downloads](https://www.sony.co.jp/en/Products/mocopi-dev/en/downloads/DownloadInfo.html)).
- [sony/mocopi-motion-serializer](https://github.com/sony/mocopi-motion-serializer): open source since 2025-12-18, Apache-2.0. Its README does not say whether it decodes the live UDP packets.
- The packet layout is documented by community receivers: [seagetch/mcp-receiver](https://github.com/seagetch/mcp-receiver), [ousttrue/ipocom](https://github.com/ousttrue/ipocom), [mocopi_parser](https://docs.rs/crate/mocopi_parser/latest).
- Not stated on Sony's pages: axis convention and handedness, units, frame rate. `Sample.BVH` shows them (checked in step 3):
  - Y up, centimetres, 50 fps (frame time 0.02 s); the character faces +Z with its left at +X.
  - Every joint has 6 channels. The position channels repeat the offsets, so they replace the offsets (adding them would double every bone).
  - The first frame is a T-pose.
