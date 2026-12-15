# Rumoca Robot Lab roadmap

Written 2026-12-09, after the six original objectives and the stepping-recovery
follow-ups. This plan proposes work; it does not record results. Measured
outcomes belong in [the validation notes](../evidence/robot-lab-validation.md),
and the current resume point is in [Handoff.md](../../Handoff.md).

## Working rules

These carry over from [AGENTS.md](../../AGENTS.md) and the work so far:

- Work on one independently verifiable objective at a time. Each gets its own
  signed-off commit with tests, `npx tsc --noEmit`, `npm run build`, the Edge
  check when the browser is affected, and entries in the changelog and
  validation notes.
- Declare acceptance criteria before running frozen evaluation seeds. Explore on
  development seeds only. If a target is missed, report it and add the missing
  prerequisite as a separate objective. Never weaken a bar to pass.
- Rumoca owns generated Modelica, kinematics and geometry checks; MuJoCo owns
  coupled dynamics and contacts; ONNX executes policies.
- Everything here is a simulation result. Hardware and sim-to-real claims stay
  out of scope until track G's gate is met.

## Where the lab stands

Updated 2026-12-14 at the second re-plan; see "Re-plan 2026-12-14 (second)" at the end.

| Area | Current verified capability | Main known gap |
| --- | --- | --- |
| Navigation | Replay maps, swept-body route gate, heading-aware body planning in Node and in the lab (C4, C5), body-shaped obstacle watch (C4b), detours, multi-goal missions, push recovery mid-route (49/50), loop closure and relocalization, all matching Node exactly in Edge | No late insertions close in front of a walking robot; C4's fixture 5 stays missed as declared |
| Stance | Pose IK with feasibility preview; supported stances on soft servos; slope-compensated stance | No ankle roll, so lateral targets are unreachable |
| Push recovery | Stepping plus hand-back: 100/100 held-out, two pushes, return to start, model variants, 4 of 5 terrains | Strong backward pushes (above 0.50 m/s at 180°) and the 5° side slope; no available gait steps backward fast enough |
| Sensors | IMU noise and latency, LiDAR and depth self-occlusion, depth camera noise, all off by default and run combined (B5); mapping math engine-independent (B4a) | Realism models are Microduck-only; all are assumed, not identified |
| Learning and evidence | ES trainer, parallel evaluation, external gait evaluation (`npm run eval:gait`), manifests that reproduce every evidence file | No trained push-recovery gait that steps backward fast enough; fast suite near its 240 s budget under load |
| Platform | `RobotEpisode`, Microduck and Go1 in the lab; Go1 seeded pushes (E4), terrain (E5) and route following in a Go1-scale lab (E6) | Go1 creeps downhill standing on slopes; no Go1 pushes during routes, terrain in the lab or sensor realism |

## Tracks and objectives

Each objective lists its acceptance as it is planned now. Confirm or tighten the
numbers before running frozen seeds, and record the final bar in the
validation notes before that run.

### A. Balance and recovery robustness

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| A1 | **Repeated pushes.** Done 2026-12-09. A second seeded push after hand-back, separated by a declared interval. | On a new frozen seed set, both pushes ≤ 0.45 m/s: ≥ 95% success, 0 limit violations, every stepped episode hands back after each push. |
| A2 | **Backward-push recovery.** Blocked 2026-12-09: neither commands nor the D2 residual helped. Corrected 2026-12-11: VelStand v8 can step backward, but only past a command deadband (≤ −0.38), and its backward walking is too slow to catch strong pushes; commanding it made the development grid worse. Needs A2a. Feed an IMU-estimated push direction into the gait's velocity command, or train a gait residual. | Clean boundary at 180° rises from 0.50 to ≥ 0.60 m/s on the fixed grid. No other heading's boundary drops, and held-out success stays 100/100. |
| A2a | **Backward-capable stepping.** Open; explored 2026-12-11. All three available Pollen walking policies step backward past a deadband, but none at −0.2, and none raises the 191.25° development boundary above 0.475 m/s. Remaining scope: train a push-recovery gait that steps backward fast (outside this lab's ES trainer). A stepping policy with backward steps: train one, or find an openly licensed one, with a richer action space than mirrored ankle and hip offsets. | Steps backward under a −0.2 m/s command in the coupled sim; then retry A2's unchanged target and A5's unchanged side-slope set. |
| A3 | **Return to start.** Done 2026-12-10 (held-out max drift 2.88 cm). After hand-back, walk back to the pre-push position with the existing route follower. | Held-out final drift ≤ 3 cm (now up to 18 cm). No falls, and the episode ends under stance control. |
| A4 | **Model variation.** Done 2026-12-09 with A4a (hand-back 640/640 across the frozen variants). Seeded variants of mass (±10%), friction (±30%), servo stiffness and force limit (±15%), declared as a frozen variant set. | Report stance, stepping and hand-back success for each variant. Acceptance: stepping plus hand-back ≥ 90% across the set, no limit violations. This is a prerequisite for track G. |
| A4a | **Load-robust hand-back stance.** Done 2026-12-09 (stiffer ankle pitch balance after hand-back). Keep the post-stepping stance upright when load or stiffness differs from nominal. | Rerun A4's frozen set unchanged: stepping plus hand-back ≥ 90%, no limit violations, nominal results unchanged. |
| A5 | **Non-flat ground.** Terrain groundwork and a development baseline landed 2026-12-10; A5a (slope stance) is done. Per-terrain criteria declared 2026-12-10 below. Frozen run 2026-12-10: slopes up and down and both near-edge steps pass (100/100 each); the side slope fails the 0-limit-violation bar with one backward-push fall (99/100), so A5 stays open until A2a. Slopes of ±5° and small steps in the scene. | Standing and stepping recovery on each declared terrain, with criteria written per terrain before the run. |
| A2b | **External gait-policy evaluation.** Done 2026-12-11 ([brief](gait-policy-brief.md); `npm run eval:gait` reproduces v8's records exactly in about 50 s). New 2026-12-11. A2a needs a gait trained outside this lab (GPU RL, for example Pollen's mjlab). Give that work a target and a one-command check: a written training brief (observation and action layout, command slots, the pinned Microduck MJCF and its hash, the push contract and what A2 and A5 measure) and `npm run eval:gait -- <policy.onnx>`, which validates the interface and reports held-out stepping and hand-back, the development push grid and A5's side-slope development set against plain VelStand. | The brief is committed. With VelStand v8 as the candidate, the command reproduces the committed plain-stepping results exactly. It never touches the frozen A2 grid unless a candidate's acceptance has been declared first. |
| A5a | **Slope-compensated stance.** Done 2026-12-10 (margins 10.58, 10.76 and 11.13 mm against 10.73 mm flat). Solve a standing pose with Rumoca kinematics that keeps both feet flat on a declared slope with the trunk upright. Measure the trigger and settle tests relative to that stance. | On ±5° and 5° side slopes, the robot stands with no push, and the static margin is within 2 mm of flat. Flat results are unchanged. |

### B. Perception and mapping

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| B1 | **Loop closure on replay maps.** Done 2026-12-09 (batch closure in `closeReplayLoops`; lab UI not wired). Scan-matching revisits of an earlier map region, with verified geometry before acceptance. | On a recorded loop trace: return-to-start pose error lower than odometry alone, no false closures on the stress-test traces, deterministic results across reruns. |
| B2 | **Relocalization.** Done 2026-12-09 (57/60 frozen loss points, 0 wrong poses; lab UI not wired). Recover a pose from the stored map after a seeded tracking loss. | Relocalizes within a declared error and time on a frozen set of loss points. Failures are reported as `tracking-lost`, never as a silent wrong pose. |
| B3 | **Sensor realism.** Robot self-occlusion for LiDAR and depth; IMU noise and latency in the coupled sim. | Existing navigation and recovery suites rerun with realism switched on, with each changed outcome recorded and explained. |
| B4 | **Loop closure and relocalization in the lab.** Done 2026-12-14 with B4a: Edge now equals Node exactly in every closure and relocalization number. Wired and drawn 2026-12-11, when the exact-match bar was first missed. Edge agrees with Node on every discrete result, but poses differ by up to 8.9e-15 because Edge's `Math.sin`, `cos` and `atan2` round differently. Needs B4a. New 2026-12-11. Wire `closeReplayLoops` and `relocalizeAfterLoss` into the lab's replay map, with the closures and the relocalized pose drawn on the map. | On the committed loop traces, the browser reproduces the Node results exactly (closures, corrected poses, relocalized poses), checked in Edge. Existing Edge checks are unchanged. |
| B4a | **Engine-independent math for mapping.** Done 2026-12-14: fdlibm ports of sin, cos and atan2 equal Node's Math bit for bit, no Node record changed, and B4's Edge check passes exactly (0 differing numbers, down from 859 of 974). Criteria declared 2026-12-14 below. New 2026-12-11. Replace the `Math` transcendental functions used by LiDAR odometry, scan matching, loop closure and relocalization with deterministic JavaScript versions, so Node and every browser compute bit-identical results. | B4's Edge check then passes with exact equality. Every changed B1, B2 and navigation record is regenerated, and each change is explained; discrete outcomes (closures, relocalizations, route results) are unchanged, or each change is explained. |
| B5 | **Combined sensor realism.** New 2026-12-14. Done 2026-12-14: with both on, route push went from 49 passed + 1 replan refused to 49 passed + 1 fallen; missions were unchanged. Both changes come from the IMU model. Criteria declared 2026-12-14 below. Run IMU noise and latency (B3a) and LiDAR self-occlusion (B3b) together, in one run. | The route-plus-push suite (C2) and the mission suite rerun with both on, on their frozen seeds, with each changed outcome recorded and explained. With both off, every record is unchanged. |
| B6 | **Depth camera noise.** New 2026-12-14. Criteria declared 2026-12-14 below. Done 2026-12-14: flat-wall statistics match the declared model, and in Edge the lab option is seeded, repeatable and exactly off when off. A seeded depth noise model (range-proportional noise, dropout and edge flicker), off by default. | Declared noise parameters; with it off, every capture and record is unchanged; with it on, captures are seeded and reproducible, and the noise statistics on a flat-wall fixture match the declared model. |
| B7 | **IMU realism on Go1.** New 2026-12-14 (second re-plan). Apply B3a's assumed IMU model to what Go1's policy reads (gravity and gyro), not to scoring. | Declared before the run: the E4 held-out contract pushes and the E6 fixture routes rerun with it on; each changed outcome is listed with its mechanism. With it off, every record is unchanged. |
| B3a | **IMU noise and latency.** Done 2026-12-10 (stance 27→21%, residual 50→46%, stepping 100→98, hand-back 100/100 unchanged; every change explained). Split from B3 2026-12-10; criteria declared below. A seeded IMU model in the coupled sim, applied to what controllers read. | The held-out recovery suites rerun with it on, with each changed outcome recorded and explained; with it off, every fixture is unchanged. |
| B3b | **LiDAR and depth self-occlusion.** Done 2026-12-11 (no navigation outcome changed; the neck briefly hides the forward sector; lab option checked in Edge). Split from B3 2026-12-10. Rays that hit the robot's own body. Criteria declared 2026-12-11 below. | Navigation suites rerun with it on, with each changed outcome recorded and explained. |

### C. Navigation and planning

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| C1 | **Full-body clearance.** Done 2026-12-09 as a gate; heading-aware planning remains. Check routes against the robot's swept geometry, using Rumoca FK of the collision shapes, instead of a point radius. | Obstacle and detour scenarios still match. New fixtures where the radius model passes but the body would collide, or the reverse, are classified correctly. |
| C2 | **Recovery during navigation.** Done 2026-12-10 (49/50 frozen cases, 0 unsafe resumes). Push the robot mid-route; it steps, hands back and resumes the route. | On frozen route-plus-push seeds: reaches the goal within the existing goal tolerance in ≥ 90% of cases, with no unsafe resumes. |
| C4 | **Heading-aware body clearance.** Open: bar missed on one fixture, 2026-12-11. Fixtures 1–4 met: three routes the circle refuses were planned and walked with no scene contact, and the blocked turn was refused. Declared fixture 5 put the test block touching the robot, because the insertion guard uses root distance, so it failed; supplementary fixture 5b stopped cleanly. A body-aware insertion guard (2026-12-13) now refuses that insertion without contact; fixture 5's declared `blocked` bar stays missed. Criteria declared 2026-12-11 below. New 2026-12-11. C1 gates routes on the swept body but plans with a point radius. Plan in position and heading, so a route can turn the body to fit where the gate now refuses. | New fixtures where the current planner refuses but a heading-aware route exists are planned and executed without contact. Existing obstacle, detour, route-push and mission results are unchanged, or each change is explained. |
| C4b | **Body-watch stops on accepted insertions.** Done 2026-12-14: 60/60 held-out insertions accepted and blocked, with no test-block or scene contact. All insertions came early, so no stop was closer than 12.5 cm. Criteria declared 2026-12-14 below. New 2026-12-14. C4's fixture 5 failed as declared and cannot be rerun to pass, because the guard now refuses that insertion. Test the body-shaped obstacle watch on a frozen set of seeded block insertions along body-planned routes. | Declared before the frozen run: a seed set of insertion times and positions on the C4 routes. Every insertion the body-aware guard accepts ends `blocked`, with no test-block contact and no scene contact; refused insertions are counted and reported. C4 stays recorded as missed on fixture 5. |
| C5 | **Body planning in the lab.** Done 2026-12-14: chosen-pose starts; body-planner fallback when the circle refuses; Edge plans equal Node exactly and the run matches Node bit for bit. Criteria declared 2026-12-14 below. New 2026-12-14. When the circle planner refuses a replay route, the lab's route preview falls back to `planBodyRoute`, from the robot's current heading, and draws the swept body. | Circle-planned previews and every existing Edge check are unchanged; a C4 fixture start planned in the lab equals the Node plan exactly and executes without scene contact in Edge. |
| C4c | **Late insertions ahead of a walking robot.** New 2026-12-14 (second re-plan). C4b's insertions all came early, so no stop was closer than 12.5 cm. Seed insertions while Microduck is walking, ahead of it along the body-planned route, at declared distances. | Declared before the frozen run: a development and a held-out seed set. Every insertion the body-aware guard accepts ends `blocked` with no test-block or scene contact; refused insertions are counted. Report the closest stop. |
| C3 | **Multi-goal missions.** Done 2026-12-10 (`missionGoals`; blocked legs named). A sequence of goals with replanning between legs. | A declared three-goal mission on a replay map completes, or reports a blocked leg explicitly. |

### D. Learning infrastructure

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| D1 | **Parallel evaluation.** Done 2026-12-09 (3.26× and 4.05× with 4 workers on a 22-thread machine; not measured on 4 cores). Run episodes across Node worker threads with deterministic per-seed results. | Identical summaries to the single-threaded run on the held-out sets, at least 3× faster on a 4-core machine. |
| D2 | **Gait residual training.** Tooling done 2026-12-09; first run found no improvement. Use the ES trainer to train a residual on the VelStand output. This is one route to A2. | The same pre-declared held-out protocol as objective 6, plus ONNX and browser parity. |
| D3 | **Experiment manifests.** Done 2026-12-11 (15 manifests; all reproduce with `npm run reproduce`; the browser record was regenerated because its checks list had grown). One JSON manifest per experiment listing seeds, contract version, policy hashes and package versions. Criteria declared 2026-12-11 below. | Every committed evidence file is reproducible from its manifest with one command. |

### E. More robots

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| E1 | **Second-robot decision record.** Recorded 2026-12-10 in [second-robot-decision.md](second-robot-decision.md); Unitree Go1 with the Playground ONNX joystick policy, confirmed 2026-12-10. Compare quadruped candidates (a Spot-class model or an openly licensed alternative) on licence, meshes, MJCF quality and available controllers. | A written record in `docs/` with the licence, asset hashes and the chosen controller. No code yet. |
| E2 | **Second robot on `RobotEpisode`.** Done 2026-12-10 with Go1 and the Playground policy, except the held-pose stand, which failed its declared drift limit (5.35 cm against 5 cm); see the validation notes. Load the chosen model through the generic MuJoCo backend and run its controller. | Standing and an episode reset/step test pass in Node, the Rumoca kinematics agree with MuJoCo, and the Edge check covers loading. Declared thresholds below. |
| E4 | **Go1 push testing.** Done 2026-12-13: held-out contract pushes (0.5–2.5 m/s) 100/100 recovered with no limit violations; stress pushes (2.5–4.0 m/s) 92/100; Edge matches Node exactly on three seeds. Criteria declared 2026-12-13 below. New 2026-12-11. Run the Push Lab's seeded pushes on Go1 with its Playground policy, through `RobotEpisode`. | Declared before the frozen run: a held-out seed set and a push range for Go1, with success, fall and settle definitions. Results are recorded whatever they are, and the Edge check covers Go1 pushes. |
| E5 | **Go1 on terrain.** New 2026-12-14. Criteria declared 2026-12-14 below. Done 2026-12-14. Held-out pushes meet the bar on all five terrains (95–100/100, 0 limit steps), and walking meets its bar on all five. Standing misses only on the three slopes (5.8–6.0 cm downhill creep against a 5 cm limit). Load the lab's declared terrains (slopes and near-edge steps from `terrain.ts`) into the Go1 scene, and run standing, walking and E4's pushes on them. | Declared before the frozen run: per-terrain bars for standing, a 0.5 m/s walk, and E4's held-out contract pushes. Results are recorded whatever they are; flat-ground records are unchanged. |
| E6 | **Go1 route following.** New 2026-12-14. Criteria declared 2026-12-14 below. Done 2026-12-14. In the Go1-scale lab, all three fixture routes passed (7.4–8.7 cm true goal error, no body contact), and Edge equals Node exactly. Drive Go1's joystick command from the replay-route follower, so Go1 walks a planned route on a replay map. | Declared before the run: on fixture routes of the lab map, Go1 reaches each goal within a declared tolerance with no scene contact beyond its feet. Checked in Edge. |
| E5a | **Go1 position hold on slopes.** New 2026-12-14 (second re-plan). E5 found Go1 creeping downhill at about 6.4 mm/s under a zero command. Add an outer loop that commands the joystick velocity against measured drift, from a declared sensor (trunk velocity or LiDAR odometry). | E5's standing bar (tilt ≤ 5°, height change ≤ 3 cm, drift ≤ 5 cm in 10 s) on all three slopes; E5's push and walk records unchanged with the loop off; pushes rerun with it on and reported. |
| E7 | **Go1 route plus push.** New 2026-12-14 (second re-plan). C2 for Go1: an E4 contract-range push mid-route on the E6 fixture routes; Go1 recovers under its policy, relocalizes if needed and resumes. | Declared before the frozen run: development seeds, then held-out seeds. At least 95 % of held-out cases reach the goal within E6's tolerance with no body contact; every failure has a mechanism. |
| E8 | **Go1 terrain in the lab.** New 2026-12-14 (second re-plan). A terrain selector on the lab's Go1 card, using E5's terrains, with the push test available on each. | Edge: switching terrain resets cleanly; one held-out push seed per terrain equals the E5 record exactly; flat behaviour unchanged. |
| E3 | **Robot selector in the lab.** Done 2026-12-10 (interactive Go1 in the lab; Microduck restored exactly). Criteria declared 2026-12-10 below. | Switching robots resets cleanly. Existing Microduck checks are unchanged. |

**B6 thresholds (declared 2026-12-14, before implementation).**

- *Model (`DEPTH_NOISE`, assumed, not identified from a camera).* It applies to the 48 × 32 depth image, after self-occlusion when that is on:
  1. **Edge flicker:** an edge pixel is a return whose 4-neighbour has no return or a range more than 5 cm different, judged on the ideal image. Each edge pixel reports no return with probability 0.5.
  2. **Dropout:** every remaining return reports no return with probability 0.02.
  3. **Range noise:** every surviving return gets Gaussian noise along its ray with σ = 1 % of its range, clamped to the sensor's near and maximum range. Its point moves with it.
- Pixels removed by flicker or dropout are listed in `missingRays`, as for the configured LiDAR.
- *Seeding:* each capture draws from `seededRandom` keyed by the noise seed and the capture's control step (simulation time / 20 ms). The same seed and step give the same capture.
- *Off by default:* with it off, every capture, trace and committed record is unchanged.
- *Flat-wall fixture* (Node): a camera facing a large wall squarely at 0.5, 1.0 and 2.0 m, plus a half-view box edge at 1.0 m in front of a wall at 2.0 m. 200 seeded captures each.
  - Normalized residual (noisy − ideal) / (0.01 × ideal) over non-dropped returns: mean within ±0.05 and standard deviation within 0.95–1.05 at each distance.
  - Dropout rate over non-edge pixels within 3 binomial standard errors of 0.02.
  - Missing rate over edge pixels within 3 binomial standard errors of 1 − 0.5 × 0.98 = 0.51.
  - Two runs give identical captures.
- *Lab:* a "Depth noise" option with a seed. Checked in Edge:
  - two captures at the same step with the same seed are identical;
  - turning the option off restores the ideal capture exactly;
  - the status reports how many pixels were dropped.

**E6 thresholds (declared 2026-12-14, before implementation and before any Go1 route run).**

- *Scene: a Go1-scale copy of the lab.*
  - Every lab box except the floor is scaled ×3 about the origin, so the room is 4.68 × 4.08 m inside and block A is 0.45 × 0.6 m.
  - Reason: Go1's collision geometry spans about 0.57 × 0.44 m, so a footprint radius of 0.35 m is needed. In the Microduck-sized room (1.56 × 1.36 m), that footprint leaves Go1 no room to plan around the blocks.
  - The boxes are added to Playground's Go1 scene with the floor's contact settings. The vendored files are unchanged.
- *Contact check:*
  - In Playground's model only the feet collide. Go1's own body collision geometry (33 shapes) is present but disabled.
  - So body contact is measured geometrically: every control step, `mj_geomDistance` from every Go1 collision shape, feet included, to every scaled lab box.
  - Any distance ≤ 0 is a scene contact beyond the feet on the floor. The minimum body clearance is reported.
- *Map:*
  - A level virtual LiDAR at 0.30 m height, 128 rays, 6 m range, scans every 0.2 s while Go1 stands for 1 s, walks forward at 0.3 m/s for 2 s, then stands for 1 s, all from the start pose (0, 0, heading 0).
  - *Amended 2026-12-14, before any route ran:* the first attempt's planner refused the fixtures because start or goal lacked observed clearance.
    - With 128 rays, rays are about 10 cm apart at 2 m, wider than the 5 cm map cells, so distant cells stay unknown.
    - The map sensor is now the lab's configured `VirtualLidar` with 256 rays (the sensor's maximum), at 5 Hz, with no noise, dropout or latency. Height and range are unchanged.
    - The follower's per-step scans use the same 256 rays. The pass bars are unchanged.
  - `replayLidarTrace` builds the replay map, with odometry anchored at the first pose.
  - The robot's body does not occlude these virtual scans.
- *Planning:* `planReplayRoute` from the first pose, with footprint radius 0.35 m, to three fixture goals:
  - `around-block-a` (1.9, −1.0): the straight line passes 0.19 m from block A's corner, so the route must bend;
  - `north-west` (−1.5, 1.2);
  - `south-west` (−0.5, −1.6).
- *Following:*
  - Go1 restarts at the first pose and localizes with the same LiDAR at every control step, through `MappingSession` odometry from the anchored start.
  - The follower is `followWaypoint`'s turn-or-walk law, driving the joystick command: walking 0.4 m/s forward with yaw 1.0 × bearing error; turning in place at 0.8 rad/s.
  - Microduck's tolerances are scaled ×3: waypoint 0.114 m, final approach 0.075 m. After the last waypoint the command is zero.
- *Pass, per route:*
  - Holds for 1 s: tilt below 5° and horizontal speed below 0.05 m/s;
  - true goal error ≤ 0.114 m;
  - no fall (E4's definition);
  - 0 scene contacts beyond the feet on the floor;
  - done within 30 s.
- *Bar:* all three fixture routes pass in Node. The record reproduces exactly.
- *Edge:* the Go1 lab runs `north-west` (map, plan and route). Phase, true goal error and final root position must equal the Node record exactly.
- *Limits:* simulation only; the map, planner and follower are the lab's, sized for Go1 by the declared scale and tolerances.

**E5 thresholds (declared 2026-12-14, before implementation and before any Go1 terrain run).**

- *Terrains* (`GO1_TERRAINS`):
  - The lab's three declared 5° slopes, unchanged: `slope-up-5`, `slope-down-5` and `slope-side-5`. In the Go1 scene the plane floor is tilted about the origin.
  - Two Go1 steps, because Microduck's 1 cm steps with edges 4.3–6 cm from the origin would lie under Go1's feet:
    - `step-up-3cm`: a 3 cm slab whose edge is 0.25 m ahead (+x) of the root at the start, about 4 cm past the front toes;
    - `step-down-3cm`: Go1 starts on the slab, with the edge at the same place.
    - 3 cm is the terrain validator's limit. Each slab extends 10 m, so walks never reach its far end.
  - The slab copies the floor's contact settings.
  - Go1 starts in the `home` pose. On a slope it is rotated to the surface. On each terrain it is placed with its lowest foot 1 mm above the surface, along the normal.
- *Measures:* tilt is the angle between the trunk's up axis and the starting surface's normal. Height is the root's height above the ground directly beneath it. On flat ground both equal E2's and E4's definitions, and the flat path is unchanged.
- *Standing:* E2's policy standing bar on every terrain: zero command for 10 s; tilt ≤ 5°; height change ≤ 3 cm from 0.5 s on; horizontal drift ≤ 5 cm.
- *Walking:* E2's walking bar on every terrain: zero command for 1 s, then 0.5 m/s forward (+x, toward the step edge and up or down the slope) for 5 s.
  - Forward travel 1.25–3.75 m; lateral drift ≤ 0.5 m; heading change ≤ 20°.
  - Tilt ≤ 15° and height ≥ 0.18 m throughout.
- *Pushes:* E4's episode, push definitions and contract range (0.5–2.5 m/s) on every terrain.
  - Development seeds 8,000,000–8,000,099 are run and committed first; held-out seeds 9,000,000–9,000,099 follow.
  - Bar per terrain on held-out seeds: at least 95/100 successes and 0 limit-violation steps, as E4 set on flat ground.
  - The stress range is not run.
- *Recording:* results are recorded whatever they are, with each terrain's outcome against its bars. Records reproduce exactly. Flat-ground records (E2, E4) are unchanged.
- *Limits:* simulation only; Playground's policy was trained on flat ground. The lab does not get terrain for Go1 in this objective.

**B5 thresholds (declared 2026-12-14, before implementation).**

- *Models:* B3a's assumed IMU model (`ASSUMED_IMU`: 20 ms latency, gyro noise and bias, attitude offset and noise) and B3b's LiDAR self-occlusion, both unchanged, applied in the same navigation trial.
- *Where the IMU model applies in navigation:* only to what the robot itself reads:
  - the gait policy's observation;
  - LiDAR levelling;
  - the push-recovery trigger and calm test;
  - the brake-hold and goal-hold stability tests.
- *What stays true:* the fall test uses the true sensor. Positions and linear velocities stay true, because no velocity or position sensor is modelled.
- *Seeds:*
  - Each route-push episode's IMU seed is its frozen C2 seed.
  - Mission *i* (0-based, in the committed order) uses IMU seed 12,000,000 + *i*.
  - The replay trace is recorded walking with both models on, with IMU seed 12,000,100.
- *Off by default:* with both off, every committed record and the fast suite reproduce exactly.
- *Rerun with both on:* all 50 route-push seeds (C2) and the four missions (C3).
  - Compare against the committed nominal runs and the B3b self-occlusion-only runs.
  - List every case whose outcome changed against either.
  - Give each a mechanism, saying whether the IMU model, the occlusion or their combination caused it, using the occlusion-only run and an IMU-only rerun of the changed cases.
- *Bar:* this objective records and explains; it sets no pass threshold. The mission set runs twice with identical results.

**C5 thresholds (declared 2026-12-14, before implementation).**

- *Why a chosen start.* The lab's route preview starts only at the replay trace's first or last estimated pose, which on the reference walk is open floor. There the circle planner never refuses, so a fallback alone could never be exercised. C5 adds a **chosen pose** start: x, y and heading.
- *Preview* (`planLabRoute`, shared by the worker and the Node test):
  - The circle planner runs first, from the trace pose or the chosen position. Trace-pose previews keep exactly today's code path and output.
  - If the circle refuses, `planBodyRoute` runs from the start position and heading: the trace pose's estimated yaw, or the chosen heading.
  - The status names the planner and gives the circle's refusal. Body routes draw the body outline at the start and at each waypoint.
- *Run:*
  - Trace-pose circle routes run exactly as now.
  - Chosen-pose routes and body routes place the robot at the start pose and run `NavigationTrial` with the route, the body outline and the scene-contact audit, without the configured LiDAR, as in the C4 tests. The trial reports its non-sole scene-contact substeps.
- *Determinism.* `body-outline.ts` and `body-planner.ts` switch to `det-math` (B4a) for sin, cos and atan2, so planning is engine-independent. On Node this changes no bit, which the full suite confirms.
- *Node reference* (`docs/evidence/body-planner/lab-reference.json`):
  - The reference walk trace is committed (`docs/evidence/body-planner/reference-walk-trace.json`) and replayed.
  - From it, plan and run with `planLabRoute`: C4 fixtures 1 and 2 as chosen poses, plus one chosen-pose route in open floor where the circle plans.
- *Bar:*
  - In Node, fixtures 1 and 2 are body-planned with C4's waypoints and pass with zero scene-contact substeps, and the open-floor route is circle-planned and passes.
  - In Edge, the lab loads the committed trace and previews the same three routes. The planner and waypoints equal the Node reference exactly.
  - Running fixture 1 in Edge ends `Passed` with zero scene-contact substeps. Its true goal error is within the waypoint tolerance, and its difference from Node is measured and reported (the gait still uses engine `Math`).
  - Every existing Edge check and Node record is unchanged.

**C4b thresholds (declared 2026-12-14, before implementation and before any seeded run).**

- *Routes:* C4's three passing fixtures (`away-west`, `away-then-south`, `away-then-north`), planned with `planBodyRoute` on the reference walk's replay map, exactly as in `tests/robot-body-planner.test.ts`.
- *Insertions* (`bodyWatchCase(seed)`). Each seed picks one of the three routes uniformly, then:
  - an appearance time uniform in 0.3–0.8 s, while the robot is still near its start;
  - a block centre at a fraction of the route's length uniform in 0.5–1.0, measured along the planned polyline from the start;
  - a sideways offset uniform within ±4 cm of the route.
  
  With the 8 cm block, every placement overlaps the route centre line, so it lies inside the swept body of the remaining route as long as the robot has not passed it.
- *Run:* `NavigationTrial` with the body outline, the body-planned route and the test block, with the scene-contact audit on.
- *Seeds:* development 10,000,000–10,000,019, run and committed first; held out 11,000,000–11,000,059.
- *Bar on held-out seeds:*
  - Every insertion the guards accept ends `blocked`, with zero test-block contact frames and substeps and zero non-sole scene-contact substeps.
  - Every accepted block was still ahead of the robot at insertion: its distance along the route exceeds the robot root's projected distance.
  - Insertions refused by the root or body guard are counted and reported, with no bar on their number. If every insertion were refused, the bar would be unmeasured and therefore missed.
  - The record reproduces exactly.
- *Wording.* The C4b row says "every insertion the body-aware guard accepts"; this means insertions accepted by both guards.
- *C4 stays recorded as missed on fixture 5.* C4b tests the same body watch on a seeded set; it does not rerun fixture 5.

**B4a thresholds (declared 2026-12-14, after a comparison probe and before switching any module).**

- *Scope.* The B4 browser path is replay, odometry, localization, loop closure and relocalization (`lidar-replay.ts`, `odometry.ts`, `localization.ts`, `mapping.ts`, `loop-closure.ts`, `relocalization.ts`). Its only transcendental `Math` calls are `sin`, `cos` and `atan2`.
- *Change.* `src/robotics/det-math.ts` ports fdlibm 5.3's `sin`, `cos`, `atan` and `atan2`, using only IEEE double arithmetic. Those six modules call the ports instead of `Math`.
  - Arguments beyond 2^19·π/2 are refused rather than reduced.
- *Probe.* The ports equal Node 24's `Math` bit for bit on 2,000,000 seeded arguments each (from 1e-9 to 8e5 for sin and cos, with mixed scales for atan2) and on signed-zero, infinity and NaN cases.
- *Bar:*
  - B4's Edge check passes with exact equality: zero differing numbers in every closure and relocalization report, on all three committed traces.
  - A fast test fixes the ports against Node's `Math` on a seeded sample and on the special cases.
  - Every Node record is regenerated by the full suite. Any change must be explained, and any change in a discrete outcome (closures, relocalizations, route results) is listed.
  - All other Edge checks are unchanged.
- *Limits.* Other modules (gait, physics glue, the planners) keep `Math` and stay engine-dependent in the last bit. MuJoCo and ONNX run in WebAssembly and are outside this objective.

**E4 thresholds (declared 2026-12-13, after a development probe and before any seeded run).**

- *Episode* (`src/robotics/go1-push.ts`, `GO1_PUSH`):
  - Go1 under Playground's joystick policy with a zero command, through `RobotEpisode`; 4 s long, 20 ms control steps.
  - At 1.0 s a horizontal velocity is added to the trunk (`MujocoArticulatedRobot.pushRoot`), as the Push Lab does for Microduck.
  - The push lands after that step's observation is taken, so the policy first sees it one step (20 ms) later.
- *Pushes:* `go1PushForSeed(seed, range)` gives a speed uniform in the range and a heading uniform over 360°.
  - *Contract range: 0.5–2.5 m/s.* The development probe recovered every push in it (seed 8,000,000; 0–2 m/s at 4 headings, 2.5 m/s at 8).
  - *Stress range: 2.5–4.0 m/s.* The probe began to fall at 3.0 m/s (one of 8 headings) and fell on half the headings at 3.5–4 m/s, with diagonal pushes recovered best.
- *Definitions:*
  - **Fall:** trunk tilt at least 45° or root height below 0.15 m. A fall ends the episode.
  - **Settle time:** the first time after the push from which tilt stays below 5° and horizontal root speed below 0.05 m/s until the end.
  - **Success:** no fall, and settled by 3.5 s, so the final 0.5 s is quiet.
  - **Limit violation:** a step where any measured joint exceeds its limit by more than 0.001 rad.
- *Seeds:*
  - Development: 8,000,000–8,000,099, run first, on both ranges.
  - Held out: 9,000,000–9,000,099, run once the development record is committed. Neither set has been run as of this declaration.
- *Bar on held-out seeds:*
  - Contract range: at least 95/100 successes and 0 limit-violation steps.
  - Stress range: recorded with no bar.
  - Each record reproduces exactly when rerun.
- *Browser:*
  - The Go1 lab gets a seeded push test that plays back the episode.
  - The Edge check runs held-out contract seeds 9,000,000–9,000,002 in the lab. Success, fall and settle time must equal the Node record exactly.
  - Differences in continuous values (peak tilt, drift) are measured and reported. Exact equality is not required, because Edge and Node compute `Math.cos` and `sin` differently (B4).
- *Unchanged:* existing Microduck and Go1 tests and the Edge checks.
- *Claims:* this is the simulated Go1 model with Playground's policy only. Nothing is claimed about hardware, or about the push range the policy was trained on.

**C4 thresholds (declared 2026-12-11, after development probes and before the committed fixture run).**

- *What heading-aware can gain here.* The route follower turns in place through the shorter angle and walks forward along each leg, so a route's heading is fixed by its waypoints and starting yaw. On the 5 cm grid, measured with the C1 outline plus its 2 cm margin:
  - the half-width (9.1 cm), the nose (9.5 cm) and the turn sweep (10.3 cm) all exceed the nearest blocked-cell edge distance a cell-centred route can have, 7.5 cm;
  - only the tail (6.8 cm) is shorter.
  
  So the gain is routes that start with an obstacle close behind, which the circle planner refuses at the start, and that may need to move away before turning.
- *Planner:* `planBodyRoute` (`src/robotics/body-planner.ts`).
  - A Dijkstra search over (map cell, arrival heading). Each move is an in-place turn plus a one-cell forward leg to one of eight neighbours, checked with C1's swept outline and margin. A turn costs 0.05 m per radian.
  - Greedy smoothing uses the same checks.
  - Unknown and occupied cells are blocked, as for the circle.
  - Limits: 0.8 m and at most three waypoints.
- *Execution:*
  - A body-planned route is marked `bodyPlanned`. `NavigationTrial` then skips the circle checks for it and watches live scans with `bodyRouteHit`, which flags hits inside the swept outline plus margin of the remaining route.
  - Requires the body outline.
  - Circle-planned routes take exactly the code paths they took before.
- *Fixtures:* the replay map of the reference walk, recorded as the detour test records it. Starts are 7.5 cm in front of `block_a`'s west face (cell edge x = 0.30 m).
  1. `away-west`: start (0.225, 0.025) facing west, goal (−0.125, 0.025).
  2. `away-then-south`: start (0.225, −0.075) facing west, goal (−0.075, −0.325).
  3. `away-then-north`: start (0.225, 0.025) facing west, goal (−0.075, 0.325).
  4. `facing-north` (negative): start (0.225, 0.025) facing north, goal (−0.125, 0.025). Turning in place would sweep into the block, so both planners must refuse.
  5. `away-west-blocked`: fixture 1 with the test block appearing on the route at 1.5 s. The body watch must stop the robot without contact.
- *Bar:*
  - The circle planner refuses fixtures 1–4.
  - The body planner plans fixtures 1–3 and refuses fixture 4.
  - In the coupled simulation, fixtures 1–3 end `passed`: goal held 2 s within the waypoint tolerance, with zero non-sole scene-contact substeps across every audited substep.
  - Fixture 5 ends `blocked` with no test-block contact.
  - The obstacle, detour, route-push and mission suites, the frozen navigation records and the Edge check are unchanged.
- *Fixture 5 failed as declared (committed run, 2026-12-11).*
  - The test block appeared at 1.5 s with the robot's root 9.3 cm from it, so the root-distance insertion guard (at least 9 cm) allowed it. But the robot's nose and forward foot reach further, and the block appeared touching the robot: `stop-failed`, one contact frame, at the insertion step.
  - That placement could never end `blocked`, so the bar is missed on fixture 5, and the fixture stays in the record as failed.
- *Fixture 5b (declared 2026-12-11 after fixture 5 failed, before running it).* This is supplementary evidence for the body watch, not a replacement for fixture 5.
  - The route of fixture 1, with the test block appearing at (−0.05, 0.025) at 0.5 s, while the robot is still near its start.
  - Expected: `blocked`, with no test-block contact.
- *Body-aware insertion guard (declared 2026-12-11, after fixture 5 failed and before implementing the guard).*
  - When the trial has the body outline, the test block may appear only if the outline, placed at the robot's true pose, is at least `BODY_CLEARANCE_MARGIN` (2 cm) from the block's footprint. The root rule (at least 9 cm) still applies, and runs without the outline are unchanged.
  - The guard's body clearance is reported as `insertionBodyClearanceMetres`.
  - Bar:
    - fixture 5 ends `insertion-rejected` with no test-block contact, instead of `stop-failed`;
    - fixture 5b still ends `blocked` with no contact;
    - fixtures 1–4 are unchanged;
    - every existing obstacle, detour, route-push and mission record is unchanged (including the C1 gated obstacle and detour runs, which have the outline), and so is the Edge check.
  - The guard does not make fixture 5 end `blocked`. C4's fixture 5 bar stays missed as declared; the guard only removes the failure mode behind it.
- *Development probe, before this declaration:* fixtures 1–3 passed in the coupled simulation with 1.8–2.6 cm true goal error and no scene contact. Starts backed against `block_b` were refused by both planners, because the unobserved cells next to `block_a` block every exit. As a circle route, fixture 1 is refused by `NavigationTrial`'s start check.

**B4 thresholds (declared 2026-12-11, before implementation).**

- *Lab:* after a LiDAR replay, the LiDAR replay section offers two actions.
  - **Close loops:** runs `closeReplayLoops` on the same trace in the worker. It draws the corrected path and each accepted closure on the replay map. It reports attempts, accepted closures, and final error with odometry alone and with closures.
  - **Relocalize:** takes a loss-point seed, default 3,000,000, and runs `relocalizeAfterLoss` at `lossPoint(seed, scans)`. It marks the loss point and the relocalized pose against simulation truth, or reports `tracking-lost` with its reasons.
  - Both reports can be exported.
- *Node reference:* a new committed record, `docs/evidence/loop-closure/lab-reference.json`, written by a fast test from the same shared function the lab calls. For the three committed loop traces (`wide-loop`, `tight-loop`, `straight-walk`) it holds:
  - every closure attempt;
  - every corrected pose;
  - the final and mean errors;
  - for `wide-loop` and `tight-loop`, loss-point seeds 3,000,000–3,000,004: lost-at index, gap, status, relocalized pose, error and attempt count. Wall-clock timings are excluded.
  
  The fast test also checks that this record agrees with the frozen B1 and B2 records on every field they share: verdict counts, accepted count, final and mean errors, and each case's status, error and resumed error.
- *Bar, checked in Edge:* loading each committed trace into the lab's file input and running both actions reproduces the Node reference exactly, as parsed JSON with no tolerance. The existing Edge checks pass unchanged.
- *Unchanged:* the B1 and B2 evidence and the existing replay, route and navigation behaviour.

**A2b thresholds (declared 2026-12-11, before implementation).**

- *Brief:* `docs/plans/gait-policy-brief.md`. It states the policy interface as the lab uses it: observation layout, action layout and scale, joint order, reference pose, control period, the pinned MJCF and profile with their SHA-256 hashes, the recovery contract, the stepping trigger and hand-back rules, and what A2 and A5 measure. It also gives the 2026-12-11 deadband finding, so a trainer knows what VelStand v8 does today.
- *Command:* `npm run eval:gait -- <policy.onnx> [--workers N] [--json file]`.
  - *Interface check:* exactly one input and one output; a 61-value observation gives 14 finite actions. Anything else is refused before any episode runs.
  - *Probe:* forward travel over 3 s at commands of 0, +0.5 and −0.5 after 0.5 s standing.
  - *Four sets, each compared with plain VelStand v8:*
    - held-out stepping: seeds 1,000,000–1,000,099;
    - held-out stepping plus hand-back: the same seeds;
    - A2a's development push grid: 16 headings offset 11.25° from A2's grid, 0.475–0.775 m/s, plain stepping;
    - a side-slope development set: the 5° side slope with A5a's stance, stepping plus hand-back, development seeds 7,000,000–7,000,099.
- *Bar for v8 as the candidate:* the outcomes reproduce exactly:
  - the committed held-out stepping record (`stepping-report.json`);
  - the committed held-out hand-back record (`hand-back-report.json`);
  - the zero-command row of `a2a-backward-command-dev.json`.
  
  The side-slope development set is new. Its v8 reference is committed by this objective and must reproduce on a second run. Any mismatch exits with status 1.
- *Frozen sets:* the command never runs A2's `PUSH_SWEEP` grid or A5's frozen side-slope seeds. A fast test checks that the development grid shares no heading with `PUSH_SWEEP` and that the side-slope seeds don't overlap the frozen seeds. Running either frozen set for a candidate stays a separate step, after that candidate's acceptance has been declared.
- *Other policies:* reported against v8, with no pass or fail. For example, Pollen's `alpha_walking`, if run from the scratch copy, is only recorded in the validation notes.

**F4 thresholds (declared 2026-12-11, before implementation).**

- *Measured before this declaration:* `npm run test:robot` took 220–240 s with 2 workers (the repository default, `maxWorkers:2`, inherited from the upstream UAV tests) and 470 s of summed test time. The longest file, `robot-stepping.test.ts`, takes 52 s. Each Microduck scene already compiles once per file (F2), so cutting tests would mainly remove coverage.
- *Lever:* run the robot suites with more vitest workers, set on the robot scripts only, so the upstream test configuration is unchanged. No test is removed, sliced further or moved to full mode.
- *Bar:* `npm run test:robot` under 210 s on the development machine with no game running, in two consecutive runs. The same tests pass as before (103 passed, 1 expected failure, 10 deferred). `npm run test:robot:full` still passes, so every frozen record is still checked. Every manifest still reproduces through `npm run reproduce`.
- *Recorded either way:* the worker count chosen, the runtimes measured at each count tried, and that the budget now assumes a machine with at least that many free cores.

**D3 thresholds (declared 2026-12-11, before implementation).**

- *Scope:* every committed robot-lab evidence file under `docs/evidence/` (push-recovery, terrain, self-occlusion, route-push, missions, relocalization, loop-closure, the navigation benchmark record and the browser model-agreement record). The upstream SLAM Web capture directories (`environment-scale-cpu-r1`, `hallway-baseline-r1`, `laptop-browser-r1`, `office-capture-gpu-preflight-r1`) predate this fork and come from hardware and office captures. They are listed by name as out of scope and are not hidden.
- *Manifest:* one JSON file per experiment in `docs/evidence/manifests/`. Each lists the seeds, the contract version where one applies, SHA-256 hashes of the policies it uses, the versions of the packages that produce results, the one command that regenerates it, and a content hash of each evidence file.
- *One command:* `npm run reproduce -- <manifest>` regenerates the evidence, compares it with the committed files and restores the committed files unless `--keep` is given. JSON is compared as parsed content, so line endings don't matter. Binary files are compared byte for byte. Only fields the manifest names as wall-clock timing may be ignored, and each such field is listed in the manifest.
- *Checked in the fast suite:* every in-scope evidence file belongs to exactly one manifest. Content hashes, policy hashes, package versions and contract versions match the checkout.
- *Bar:* every manifest reproduces its files. A record that no longer reproduces is reported with what differs. If it is then regenerated, the old version stays in git history and the change is explained. A mismatch is never hidden by widening the ignored fields.

**B3b thresholds (declared 2026-12-11, before implementation).**

- *Model:* the robot's visual meshes, placed by the simulated link frames, block sensor rays. The link that carries the sensor is excluded (the trunk for the level LiDAR, the mount link for lab captures), since the sensor looks out of it. A ray is self-occluded when it crosses another link's geometry before its scene hit, or before maximum range when it has none. An occluded ray is self-filtered: it reports no return, as a body-mask filter would. No minimum range, housing radius or angular mask is tuned.
- *Geometry:* exact triangle slices at the level LiDAR plane; 3D ray–triangle tests for depth.
- *Measured before this declaration (exploration, reference walk, 128 rays):* at the default 0.135 m plane, the neck blocks 0–22 rays per scan (mean 1.0). At 0.14 m, it blocks a mean of 21 (max 25). Below 0.10 m, the hips and upper legs block over 80.
- *Off by default:* with it off, every committed fixture and the fast suite reproduce exactly.
- *Rerun with it on* (the replay trace is recorded with occlusion too): the default navigation trial, the detour scenarios and the obstacle scenarios (with and without the swept-body gate), the configured 0.14 m LiDAR route at 10 Hz and 5 Hz, all 50 route-push seeds, and the four missions. Compare against the same runs with it off, and list every case whose outcome changed, with its mechanism.
- *Lab:* a self-occlusion option applies the same model to lab LiDAR and depth captures. It is checked in Edge.
- *Bar:* this objective records and explains; it sets no pass threshold. Reruns are identical.

**B3a thresholds (declared 2026-12-10, before implementation).**

- *IMU model (assumed, not identified from hardware):*
  - 20 ms latency (one control step).
  - Gyro: white noise σ = 0.02 rad/s per axis per sample, plus a constant bias per episode, uniform in ±0.01 rad/s per axis.
  - Orientation: roll and pitch each get a constant offset per episode, uniform in ±0.5°, plus white noise σ = 0.3° per sample.
  - The noise is seeded from the episode seed, so reruns are identical.
- *Where it applies:* only to what controllers read: stance balance, the stepping trigger, the hand-back calm test, the gait policy's observation, the residual policy's observation and LiDAR levelling. Success, falls, the settle test, reward and recorded tilt use the true sensor values.
- *Off by default:* with the model off, every committed fixture and the fast suite reproduce exactly.
- *Rerun:* frozen held-out seeds 1,000,000–1,000,099 on flat ground: stance baseline, residual policy, stepping and hand-back. Report the summary changes against the committed results, and list every episode whose success or fall outcome changed, with its mechanism (trigger timing, hand-back timing or settle).
- *Bar:* this objective records and explains; it sets no success threshold. Two runs give identical results.

**E3 thresholds (declared 2026-12-10, before implementation).**

- *Selector:* the lab offers Microduck (the default) and Unitree Go1. Every existing Microduck assertion in the Edge check passes unchanged before any switch.
- *Go1 in the lab:* selecting Go1 loads the vendored files with their SHA-256 hashes checked, passes E2's Rumoca/MuJoCo geometry gate (1e-6), and shows Go1's meshes in the 3D view, posed from Rumoca frames. Microduck-only sections are hidden, and any open Microduck simulation is closed first.
- *Go1 controls:* play, pause, reset and a velocity command within the policy's range. In Edge, 2 s at zero command keeps tilt ≤ 5° and drift ≤ 5 cm. Then 2 s at 0.5 m/s forward travels 0.5–1.5 m with tilt ≤ 15° and height ≥ 0.18 m.
- *Clean reset:* reset returns Go1 to its exact initial state. Switching back to Microduck frees Go1 in the worker and restores the Microduck joint pose and frames exactly as they were before the switch, and a Microduck simulation then opens normally. Switching Go1 → Microduck → Go1 gives an identical initial Go1 state.
- *Node:* the lab's Go1 session, run with E2's walking schedule, reproduces `runGo1Episode`'s states exactly, and its reset is exact.
- *Limits on claims:* this is a viewer and controller for the simulated Go1, with no Go1 push, terrain or navigation features.

**A5 thresholds (declared 2026-12-10, before any frozen terrain run).** Explored only on development seeds 7,000,000–7,000,019.

- *Controller change, explored before this declaration:* the hand-back calm test measures trunk tilt from the slope's surface normal instead of vertical, because the gait is not slope-aware and stands square to the surface. On flat and step terrain this is the unchanged tilt from vertical. Return-to-start and repeated-push episodes keep the vertical test.
- *Slopes:* `slope-up-5`, `slope-down-5` and `slope-side-5`, each with the A5a level-trunk stance. Frozen seeds 1,000,000–1,000,099 with the contract's pushes (0.10–0.35 m/s, any heading).
  - Standing: the no-push episode succeeds, and the stepping trigger does not fire.
  - Stepping plus hand-back: ≥ 95/100 successes under the hand-back episode's existing success test (contract settle, with ≥ 2 s of stance control after any stepping). 0 limit-violation episodes.
- *Steps:* two new terrains, `step-up-1cm-near` and `step-down-1cm-near`. Each has a 1 cm step whose edge is 4.3 cm ahead of the start, just past the toes; the declared 6 cm edges are left as they are. Pushes are edge-directed: the contract speed for the seed, with the heading drawn uniformly within ±45° of the edge normal (`edgePushForSeed`). The frozen seeds are the same 1,000,000–1,000,099.
  - Standing and stepping plus hand-back: the same bars as the slopes.
  - Validity: in ≥ 30 of the 100 hand-back episodes a sole passes over the edge at some point, otherwise the run does not test the step. On development seeds 14/20 did.
- *Recorded, not criteria:* stance-only success, falls, final drift, final joint error from the stance (the flat bound of 0.01 rad is not applied on slopes: development seeds reached 0.032 rad on the side slope), and how many stepped episodes end with a foot past the edge.
- *Flat unchanged:* the held-out flat hand-back evidence and the fast suite pass unchanged. The development terrain baseline is regenerated because the calm test changes its side-slope rows; every changed row is reported.

**A5a thresholds (declared 2026-12-10, before any slope-stance run).** Terrains: `slope-up-5`, `slope-down-5` and `slope-side-5`.

- *Target:* the flat standing feet, rotated rigidly with the slope about their midpoint, with the trunk upright (planned root orientation level). The trunk may shift laterally and crouch to make the legs reach, since Microduck has no ankle roll.
- *Pose:* Rumoca IK converges for both feet (1 mm, 1°). Placed in MuJoCo with the trunk upright, both soles are within 3 mm of the surface.
- *Margin:* the static centre-of-mass margin is measured with support vertices within 2.5 mm of the terrain surface, projected along gravity. At placement it is within 2 mm of flat's margin.
- *Standing:* under the stance controller, with the slope pose as target and its own static hold torques:
  - the no-push contract episode (2.4 s) succeeds;
  - the stepping trigger does not fire in the no-push stepping episode;
  - a 10 s hold ends without a fall and with tilt under 5°.
- *Reference:* trigger and settle tests are measured against the stance's planned trunk attitude, which is level on every terrain.
- *Flat:* the flat standing pose is the unchanged joint vector. The fast suite passes, and the flat row of the terrain baseline is identical.

**E2 thresholds (declared 2026-12-10, before any Go1 run).** Go1 runs on Playground's flat feet-only scene. Tilt is the angle between the trunk's up axis and vertical. Height is the root height. All runs start from the `home` keyframe pose placed 1 mm above the floor.

- *Loading:* every vendored file matches `public/robots/go1/hashes.json` (SHA-256 and git blob). The assembled scene compiles in the lab's MuJoCo build, with 12 actuated hinges and a 4 ms timestep that divides the 20 ms control step.
- *Kinematics:* Rumoca compiles the Go1 tree in `public/robots/go1.json`, and every link and site frame agrees with MuJoCo to 1e-6 m and 1e-6 per rotation element, root-relative, in the home pose and at 35, 50 and 65 % of every joint range.
- *Standing, held pose:* holding the home pose for 10 s keeps tilt ≤ 5°, height change ≤ 3 cm from 0.5 s onward, and horizontal drift ≤ 5 cm.
- *Standing, policy:* the joystick policy with a zero command meets the same limits for 10 s.
- *Walking, policy:* with zero command for 1 s, then 0.5 m/s forward for 5 s, forward travel in those 5 s is between 1.25 and 3.75 m, lateral drift ≤ 0.5 m, heading change ≤ 20°, tilt ≤ 15° and height ≥ 0.18 m throughout.
- *Turning, policy:* 1 rad/s yaw for 3 s after 1 s at rest turns the heading by 1.5 to 4.5 rad, with tilt ≤ 15° and height ≥ 0.18 m.
- *Episode:* two runs of the same episode give identical records, and a reset returns the initial state.
- *Edge:* the production build fetches the Go1 files in Edge, checks their SHA-256 hashes, passes the kinematics check, and runs 2 s of the policy without falling.
- *Limits on claims:* these show the policy runs in the lab's MuJoCo build. They say nothing about Go1 hardware.

### F. Housekeeping (small, do early)

| ID | Objective | Planned acceptance |
| --- | --- | --- |
| F1 | Refresh `ROBOT-LAB.md` "Fidelity boundaries". Done 2026-12-09. | The text matches the validation notes; no stale claims. |
| F2 | Done 2026-12-10 (194 s default run, 4-minute budget; `test:robot:full` for frozen sweeps). Rebalanced 2026-12-10 after E2 and A5a: 227 s with a compiled-model cache. Keep `npm run test:robot` fast enough to run every time. Measure it, and move long sweeps behind a separate script if needed. | Documented runtime budget, with every evidence fixture still checked by some command. |
| F3 | Point `Handoff.md` at this roadmap and the next objective ID. | Done when this plan is committed. |
| F4 | **Fast-suite headroom.** Done 2026-12-11 (148 s with 4 workers, no test removed). New 2026-12-11. `npm run test:robot` took 240 s after A2a, at its budget. Slice or move to full mode the slowest fast tests, keeping every evidence file checked by some command. | Under 210 s on the development machine with no game running. Every manifest's evidence is still checked by `test:robot`, `test:robot:full` or `npm run reproduce`. |
| F5 | **Fast-suite headroom, again.** Done 2026-12-15: three quiet runs took 121–123 s; no rebalancing needed. New 2026-12-14 (second re-plan). `npm run test:robot` measured 247 s (C5) and 243 s (B6) while games used the CPU, and 158–210 s otherwise. Time it on a quiet machine; if it is above 210 s, move the slowest frozen-record checks to full mode. | Three quiet runs within 210 s, no test removed, and full mode still checks every record. |

### G. Hardware gate (not scheduled)

Claims about the physical Microduck require identified actuator models
(stiffness, force limits and latency measured on hardware), A4 passing on a
variant set built around those measurements, and recorded hardware traces
compared with `scripts/check-robot-model-agreement.mjs`-style tooling. None of
these exists yet, so this track stays a gate, not a plan.

## Suggested order

The original order (F1, A1, A2, C1, A4, D1, B1/B2, E) is complete except A2, which is blocked. See the re-plan below.

## Re-plan 2026-12-11

**What changed.** Everything in the original order is done except A2. A2a showed that the gait can step backward but not fast enough, so A2, A2a and A5's side slope wait on a gait trained outside this lab. The remaining work is grouped so the lab keeps moving without that policy.

**Order.**
1. **F4, fast-suite headroom.** Small, and every later objective adds tests.
2. **A2b, external gait-policy evaluation.** Turns the A2 blocker into a clear handoff: anyone who trains a gait gets the brief and a one-command check.
3. **B4, loop closure and relocalization in the lab.** Done 2026-12-14 with B4a (exact match in Edge).
4. **C4, heading-aware body clearance.** Planner and fixtures done 2026-12-11; bar missed on fixture 5 (block inserted touching the robot).
5. **E4, Go1 push testing.** Done 2026-12-13 (100/100 held out on the contract range).

**Parked.**
- **A2, A2a and A5's side-slope rerun** wait on a trained push-recovery gait. A2b's command is how one gets evaluated.
- **G (hardware)** stays a gate.
- **Ankle-roll stance** is a hardware limit of the Microduck model and is not planned.

Re-plan at the end of each objective if its measurements change the picture.

## Re-plan 2026-12-14

**What changed.**
- Every item in the 2026-12-11 order is done except C4's fixture 5.
- B4a made the mapping path engine-independent, which closed B4.
- E4 showed that Go1 under its Playground policy recovers 100/100 held-out pushes up to 2.5 m/s. That makes Go1 the robot most able to carry further features right now. Microduck's open problems wait on a trained gait.

**Order.**
1. **C4b, body-watch stops on accepted insertions.** Done 2026-12-14 (60/60 held out blocked, no contact).
2. **C5, body planning in the lab.** Done 2026-12-14.
3. **B5, combined sensor realism.** Done 2026-12-14.
4. **E5, Go1 on terrain.** Done 2026-12-14; standing on slopes misses its drift bar.
5. **E6, Go1 route following.** Done 2026-12-14.
6. **B6, depth camera noise.** Done 2026-12-14. Every item of this re-plan is done.

**Parked.**
- **A2, A2a and A5's side-slope rerun** wait on a trained push-recovery gait. `npm run eval:gait` is how one gets evaluated.
- **G (hardware)** stays a gate.
- **Ankle-roll stance** is a hardware limit of the Microduck model.

Each objective declares its criteria in this file before implementation or any frozen run. Re-plan at the end of each objective if its measurements change the picture.

## Re-plan 2026-12-14 (second)

**What changed.**
- Every item of the first 2026-12-14 order is done.
- Two measured gaps are now the most concrete next steps:
  - E5 found Go1 creeping downhill on 5° slopes, missing its standing drift bar.
  - C4b's insertions all came early, so the body watch has not been tested close in front of a walking robot.
- Go1 now has pushes, terrain and route following, but not together, and not in the lab or under sensor realism.
- The fast suite ran over its budget twice under machine load.

**Order.**
1. **F5, fast-suite headroom.** Done 2026-12-15 (121–123 s on a quiet machine).
2. **E5a, Go1 position hold on slopes.** Closes E5's missed bar without changing E5's record.
3. **E7, Go1 route plus push.** Combines E4 and E6, as C2 did for Microduck.
4. **C4c, late insertions ahead of a walking robot.** The open half of C4b.
5. **E8, Go1 terrain in the lab.** Brings E5 to the browser.
6. **B7, IMU realism on Go1.** Carries B3a's model to the second robot.

**Parked.**
- **A2, A2a and A5's side-slope rerun** wait on a trained push-recovery gait. `npm run eval:gait` is how one gets evaluated.
- **G (hardware)** stays a gate.
- **Ankle-roll stance** is a hardware limit of the Microduck model.
- **Depth in navigation** (obstacle detection from the depth camera) is a larger design question; it waits until the order above is done.

Each objective declares its criteria in this file before implementation or any frozen run. Re-plan at the end of each objective if its measurements change the picture.
