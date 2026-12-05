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
- Move the distortion metrics out of `main.cpp` into a module used by both `--eval` and the logger. One CSV per session: frame, time, solve time, iterations, distortion, score, condition.
- Pilot with a few players and check the logs before the questionnaire study. Ask early whether the study needs ethics approval.

## Decisions for later
- Test data for step 3: a BVH recorded with mocopi (the BVH Sender download includes `Sample.BVH`).
- Which ARAP variants go into the study (easier to judge side by side in step 3).
- Which joints besides head and hands drive the cactus (for example the torso bending the trunk).

## Working rules
One branch per step, cut from `main`; one commit per item; a Release rebuild after each item with unchanged `--eval` output; README updated; review after every step before the next one starts. Nothing is pushed without being asked.

## mocopi facts (checked 2026-12-05)
- Skeleton: 27 joints: 0 `root`, 1–7 `torso_1`…`torso_7`, 8 `neck_1`, 9 `neck_2`, 10 `head`, 11–14 `l_shoulder`, `l_up_arm`, `l_low_arm`, `l_hand`, 15–18 the same for `r_`, 19–22 `l_up_leg`, `l_low_leg`, `l_foot`, `l_toes`, 23–26 the same for `r_` ([technical specifications](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/Home/TechSpec.html)).
- Streaming: transfer format "mocopi (UDP)", default port 12351, IPv4 only, no `localhost`, not encrypted ([sending data](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/SendData.html)).
- BVH Sender (v1.0.5, Windows and macOS) streams BVH files recorded by the mocopi app; the Windows package includes `Sample.BVH` ([BVH Sender](https://www.sony.co.jp/en/Products/mocopi-dev/en/documents/ReceiverPlugin/BVHSender/AboutApp.html), [downloads](https://www.sony.co.jp/en/Products/mocopi-dev/en/downloads/DownloadInfo.html)).
- [sony/mocopi-motion-serializer](https://github.com/sony/mocopi-motion-serializer): open source since 2025-12-18, Apache-2.0. Its README does not say whether it decodes the live UDP packets.
- The packet layout is documented by community receivers: [seagetch/mcp-receiver](https://github.com/seagetch/mcp-receiver), [ousttrue/ipocom](https://github.com/ousttrue/ipocom), [mocopi_parser](https://docs.rs/crate/mocopi_parser/latest).
- Not stated on Sony's pages: axis convention and handedness, units, frame rate.
