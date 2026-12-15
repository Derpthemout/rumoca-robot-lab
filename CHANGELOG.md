# Changelog

## 2026-12-15

- Re-timed the fast robot suite on a quiet machine (roadmap F5): 121–123 s across three runs, within the 240 s budget, with no test moved. The earlier over-budget times came from machine load.

## 2026-12-14

- The lab's depth camera has an optional seeded noise model: edge flicker, 2 % dropout and range noise of 1 % of range (roadmap B6). Flat-wall statistics match the declared model, and with it off captures are unchanged.
- Go1 follows planned routes (roadmap E6): in a ×3 copy of the lab, it maps with a LiDAR walk, plans with a 0.35 m footprint and walks three fixture routes to within 9 cm of each goal without body contact. The lab's Go1 card gains Follow route, which matches Node exactly in Edge.
- Go1 can run on the lab's 5° slopes and on 3 cm steps (roadmap E5). Held-out pushes recover 95–100/100 on every terrain and walking meets its bar on all of them. Standing on slopes creeps downhill about 6 cm in 10 s, missing the 5 cm drift bar.
- The route-push and mission suites were rerun with the assumed IMU model and LiDAR self-occlusion together (roadmap B5). One push seed now falls and one previously refused replan now passes; both changes come from the IMU model. Missions are unchanged.
- The lab's route preview can start from a chosen pose (position and heading). When the circle planner refuses, it falls back to the body planner and draws the robot's outline along the route (roadmap C5). In Edge, plans and a run match Node exactly.
- Tested the body-shaped obstacle watch on seeded test-block insertions along the body-planned routes (roadmap C4b). All 60 held-out insertions stopped the robot with no contact.
- Re-planned the roadmap. The next objectives, in order: C4b (body-watch stops), C5 (body planning in the lab), B5 (combined sensor realism), E5 (Go1 on terrain), E6 (Go1 route following) and B6 (depth camera noise).
- The browser now reproduces loop closure and relocalization exactly. The mapping code uses its own sin, cos and atan2, ported from fdlibm, so every JavaScript engine computes the same bits. Node's results are unchanged, and in Edge every one of the previously differing numbers now matches Node (roadmap B4a, which also closes B4).

## 2026-12-13

- Added seeded push testing for Go1 (roadmap E4). With a zero command, Go1 recovered all 100 held-out pushes from 0.5 to 2.5 m/s and 92 of 100 from 2.5 to 4.0 m/s. The Go1 lab has a "Push test" button that plays a seeded episode back, and the Edge check confirms the browser matches the Node record.
- The test block can no longer appear touching the robot when the route trial knows the robot's body outline. It must be at least 2 cm from the outline as well as 9 cm from the robot's centre. The C4 fixture that failed now refuses the insertion instead of making contact; C4 itself stays open.

## 2026-12-11

- Added heading-aware route planning with the robot's swept body (roadmap C4, still open). With an obstacle close behind its start, the robot can now walk away and turn once its body fits, where the 10 cm planning circle refused. Three such routes ran in the coupled simulation with no scene contact. Routes planned this way are watched for obstacles with the body shape; circle-planned routes behave exactly as before. One declared fixture failed because its test block appeared touching the robot, so C4 is not closed.

- Added loop closure and relocalization to the lab's LiDAR replay (roadmap B4, still open). After replaying a trace, **Close loops** draws the corrected path and the accepted closures. **Relocalize** drops scans at a seeded loss point and shows the recovered pose against simulation truth. Both can be exported. Edge matches Node on every closure, status and index, but poses differ in the last bits (up to 8.9e-15) because Edge rounds `Math.sin`, `cos` and `atan2` differently. The declared exact match therefore isn't met, and B4a was added to fix that.

- Added a way to test walking policies trained outside the lab (roadmap A2b). `docs/plans/gait-policy-brief.md` describes the interface, the pinned robot model and what the push-recovery objectives measure. `npm run eval:gait -- <policy.onnx>` checks a policy's interface, then compares it with VelStand v8 on the held-out pushes, a development push grid and a side-slope development set, in about 50 s. It never runs the frozen push grid. Run on v8 itself, it reproduces the committed results exactly.

- Sped up the robot test suites (roadmap F4) by running them with 4 workers instead of 2. `npm run test:robot` now takes 148 s instead of 220–240 s, with no test removed or moved, and `npm run test:robot:full` takes 519 s.

- Corrected the backward-stepping record (roadmap A2a, still open). VelStand v8 does walk backward, but only for commands of −0.38 or stronger; the earlier probe only tried weaker ones. Commanding backward steps when a push looks backward made recovery worse on the development grid, because the gait walks backward at only 0.1–0.2 m/s. Two other openly licensed Pollen walking policies did no better. A2 and A5 stay blocked on a gait trained to step backward quickly. The stepping recovery now accepts an optional velocity-command hook, which is off by default.

- Added experiment manifests (roadmap D3). Each of the 15 robot-lab experiments has a manifest in `docs/evidence/manifests/` listing its seeds, contract version, policy hashes, package versions and evidence hashes. `npm run reproduce -- <manifest>` regenerates the evidence and compares it with the committed files. All 15 reproduce, including the trained policies byte for byte. The 2026-12-03 browser model-agreement record was regenerated because the Edge check now runs more checks; its agreement values are unchanged. The navigation benchmark record gained a generator. The fast suite runs in 217 s.

- Added LiDAR and depth self-occlusion (roadmap B3b, completing B3). The robot's own meshes block sensor rays, excluding the link the sensor is mounted on, and blocked rays report no return. During the walk, the neck briefly hides a forward sector of the default LiDAR plane. Rerunning every navigation suite with it on changed no outcome: route push stays at 49/50 and missions at 2 passed and 2 blocked. Only end times and goal errors move a little. The lab's sensor card has a "Robot body blocks rays" option for LiDAR and depth captures. With it off, nothing changes.

## 2026-12-10

- Added IMU noise and latency to the coupled Microduck (roadmap B3a, the first half of B3). The assumed model has a 20 ms delay, gyro noise and bias, and roll and pitch offset and noise, seeded per episode. Controllers read the modelled IMU, while scoring uses the true values. With it on, held-out push recovery drops from 27% to 21% for the stance controller and from 50% to 46% for the residual policy. Stepping goes from 100 to 98, because two triggers fired late. Stepping with hand-back stays at 100/100. Every changed episode is listed with its cause. With the model off, nothing changes.

- Added a robot selector to the lab (roadmap E3). Choosing Unitree Go1 loads the vendored model with its hashes checked, verifies Rumoca against MuJoCo, and shows Go1 in the 3D view, posed from Rumoca kinematics. You can play, pause, step and reset it, and steer it with forward, sideways and turn sliders while MuJoCo Playground's policy walks it. In Edge it stood for 2 s with 0.09 cm drift and walked 93 cm in 2 s at 0.5 m/s. Reset is exact. Switching back frees Go1 and leaves the Microduck exactly as it was. Every existing Microduck check passes unchanged.

- Evaluated push recovery on slopes and steps (roadmap A5) on 100 held-out pushes per terrain, against criteria declared beforehand. Stepping with hand-back recovered 100/100 on the 5° uphill and downhill slopes and on 1 cm steps up and down placed just past the toes, with pushes aimed at the edge. On the 5° side slope it recovered 99/100, but the failure, a nearly backward 0.32 m/s push, fell with joints past their limits, so that terrain misses the declared bar of no limit violations. A5 stays open until backward stepping (A2a) exists. To make this work, the hand-back calm test on slopes now measures tilt from the surface normal, because the gait stands square to the slope; on flat and steps nothing changes. New near-edge step terrains and edge-directed pushes make the step tests cross the edge. Push Lab offers the new steps and shows each terrain's held-out result.

- Redesigned the Rumoca Robot Lab page and added push testing to it. The long sidebar is now six tabs: Simulate, Push tests, Navigate, Sensors, Joint lab and More. A heads-up display over the 3D view shows the mode, time, body tilt and which soles touch the ground. The new **Push Lab** runs one push episode in its own simulation and replays it in 3D, with a scrubber, replay speed, a push arrow, a tilt chart and outcome tiles. You choose any of six recovery strategies (stance, trained residual, stepping, hand-back, return to start, two pushes), flat ground or one of the five declared terrains, and either a custom push (direction pad and strength up to 0.8 m/s) or a held-out seed. A seeded episode reproduces the evaluation's outcome exactly. **Live push** shoves the open simulation, relative to where the robot faces, even while it plays. The replay route can now be pushed mid-route, and the held-out comparison shows a results table. Every existing control and ID is kept. The Edge check now opens each control's tab and also checks Push Lab and live push.

- Brought the robot suite back under its 4-minute budget (roadmap F2). Compiling the Microduck model took about 7 s and dominated test time. `CoupledMicroduck.create` now compiles each scene once and gives every simulation an exact copy (12 ms), and the browser loads the model files once. The slope-stance tests share the terrain test's engine. `npm run test:robot` dropped from 305 s to 227 s with no check removed. The full suite still matches every frozen record exactly.

- Added a slope-compensated stance (roadmap A5a). `solveSlopeStance` uses Rumoca IK to rotate the flat standing feet with a declared slope while keeping the trunk level. On the side slope it also shifts the trunk 9 mm sideways, because Microduck has no ankle roll. Placed with a level trunk, the static margin is 10.58, 10.76 and 11.13 mm on the 5° uphill, downhill and side slopes, against 10.73 mm on flat; facing uphill it had been −1.3 mm. The robot stands through the no-push episode and a 10 s hold on each slope without triggering stepping. The flat pose and the terrain baseline are unchanged. The support margin is now measured relative to the terrain surface. The robot suite now takes 300 s, over its 4-minute budget.

- Added the Unitree Go1 as a second robot on `RobotEpisode` (roadmap E2). The Go1 model (MuJoCo Menagerie, BSD-3-Clause) and MuJoCo Playground's ONNX joystick policy (Apache-2.0) are vendored unchanged, with hashes checked in Node and in the browser. They run through the generic MuJoCo backend. Rumoca's kinematics agree with MuJoCo to 5e-16 m. Under the policy, Go1 stands for 10 s with 0.04 cm drift, walks 2.44 m in 5 s at a 0.5 m/s command, and turns 2.55 rad in 3 s at 1 rad/s. A new lab panel loads and checks it in Edge. One declared criterion failed: holding the home pose without the policy drifted 5.35 cm against a 5 cm limit, almost all while settling.

- Added terrain support for the coupled Microduck as groundwork for roadmap A5. `CoupledMicroduck.create` accepts a terrain: a tilted floor or a 1 cm step slab. On a slope the robot starts with its feet flat on the surface, and step slabs count as sole support. A development baseline on five declared terrains shows the existing stance controller falls when facing up a 5° slope, because its static margin is negative. On a 5° side slope the body tilt stays above the 5° settle test. A5 stays open, and a new prerequisite A5a (a slope-compensated stance pose from Rumoca kinematics) was added to the roadmap.

- Recorded the second-robot decision (roadmap E1) in `docs/plans/second-robot-decision.md`. It compares Spot, Go1, Go2, ANYmal C and Barkour vB on licence, assets and controllers. The record recommends the Unitree Go1, the only candidate with a ready ONNX joystick policy, using the Playground policy (Apache-2.0) with the Menagerie model (BSD-3-Clause). It pins every file by hash. E2 waits for the maintainer to confirm the choice.

- Added return to start after stepping recovery (roadmap A3). After the gait recovers from a push, the robot walks back to its pre-push position, estimated by LiDAR odometry, with the route follower and then hands back to stance. On the 100 held-out push seeds, final drift is at most 2.88 cm (median 0.49 cm), down from up to 18.4 cm with plain hand-back. There were no falls, and every episode ends under stance control.

- Added multi-goal missions (roadmap C3). A replay-route navigation trial can take one or two further goals. Each leg is planned on the live observed map, with the same clearance checks, once the previous leg holds. A leg that cannot be planned ends the mission as `leg-blocked`, naming the leg and the reason. Two declared three-goal missions completed with every leg within 2.7 cm of its goal, and missions with a goal inside a block stopped at the named leg.

- Added push recovery during navigation (roadmap C2). A replay-route navigation trial can be pushed mid-route. The robot recovers with the gait, replans to the goal from its odometry estimate on the observed map with the detour clearance checks, and resumes. If odometry lost track during the recovery, it relocalizes from keyframes stored along the route. On 50 frozen route-plus-push seeds, 49 reached the goal within the 3.8 cm tolerance, with no falls or scene contact after resuming. One correctly refused to resume because the push left it without observed clearance.

- Set a runtime budget for the robot suite (roadmap F2). `npm run test:robot` now checks slices of the frozen evaluations and takes 194 s, down from 508 s, against a 4-minute budget. The new `npm run test:robot:full` runs every frozen sweep (473 s). Every committed evidence fixture is still checked by at least one command.

## 2026-12-09

- Added relocalization from the stored replay map (roadmap B2). After a seeded tracking loss, `StoredMapLocalizer` searches the whole stored map for the scan's pose and verifies the winner. It accepts it only if no distinct pose explains the scan nearly as well, refinement is stable around it, and enough points match the map with a small residual; otherwise it reports `tracking-lost`. On 60 frozen loss points it recovered 57 on the first scan after the sensor returned, all within 0.42 cm and 0.43°, and tracking resumed to the end of the trace. The other 3 were reported as `tracking-lost`, with no wrong poses. Mirror-image scans never relocalized.

- Added verified loop closure for LiDAR replay maps (roadmap B1). `closeReplayLoops` picks keyframes from the range-only odometry and matches revisited scans against earlier keyframes. A match becomes a pose-graph constraint only if it passes checks on residual, overlap, geometry, drift and agreement from perturbed starting guesses. It then rebuilds the map from the optimized poses. On a recorded 29 s walking loop, the final position error fell from 3.38 cm to 0.03 cm and the yaw error from 3.18° to 0.20°. The 240 frozen stress runs gave no false closures.

- Added parallel recovery evaluation (roadmap D1). `npm run eval:recovery -- --workers N` runs all 2,420 frozen recovery episodes on Node worker threads and checks the reassembled results against the committed single-threaded evidence. Every run with 1, 4 and 8 workers matched exactly. Four workers ran 3.26× and 4.0× faster than one worker in two paired runs on this 22-thread machine, whose timings varied widely; it was not measured on a 4-core machine.

- Made hand-back to stance tolerate load and stiffness changes (roadmap A4a). After stepping, the stance controller now uses stiffer, better-damped ankle pitch balance (gain 2.5, rate gain 0.2 instead of 1.6 and 0.14). On A4's frozen set of 32 variants, hand-back now recovers 640/640 pushes (was 62.8%), with no falls or limit violations, so A4 now meets its target. Nominal hand-back and repeated-push success, falls and stepping counts are unchanged.

- Added model-variant robustness testing (roadmap A4). `CoupledMicroduck.applyVariant` scales mass, friction, servo stiffness and force limit from the nominal model. On a frozen set of 32 variants, stepping recovered 99.4% of pushes with no falls, but hand-back to stance recovered only 62.8%, below the 90% target. It fails when the robot is heavier relative to its servo stiffness. The target is unmet and recorded; a load-robust hand-back stance is now prerequisite A4a.

- Added swept-body route clearance (roadmap C1). Rumoca places every Microduck visual-mesh vertex in the gait reference pose to build the robot's ground-plane outline (12.3 cm long, 14.2 cm wide, 8.3 cm reach). Replay routes, configured-LiDAR starts and detours must now clear that outline, swept along each leg and through each in-place turn with a 2 cm margin, in addition to the existing circular footprint. Obstacle and detour scenarios still match in Node and Edge.

- Added a gait-residual hook for stepping recovery, a strong-push distribution (0.40–0.80 m/s, any heading) and a `--trainer stepping` option for the evolution-strategies trainer (roadmap D2). The first training run found no improvement over plain stepping. Roadmap A2 (backward-push recovery) is blocked: VelStand does not step backward, and neither velocity commands nor this residual reduced backward falls.

- Added repeated-push recovery (roadmap A1). A second seeded push arrives once the robot has been calm under completed stance control for 1 s, and the stance controller can step again after a hand-back. The IMU trigger now waits for the hand-back ramp to finish, because the ramp's own motion tripped it and caused chatter. All 100 frozen two-push episodes succeeded, with no falls or limit violations.

- Updated the robot lab's fidelity boundaries to describe the configurable LiDAR noise, latency and dropout, the trained and pinned ONNX policies, and what is still missing (roadmap F1).

- Added a robot lab roadmap (`docs/plans/robot-lab-roadmap.md`). It covers seven tracks (balance robustness, perception, navigation, learning infrastructure, more robots, housekeeping and a hardware gate), each objective with planned acceptance criteria, plus a suggested order.

- Added hand-back after stepping recovery. Once the robot has been calm for 0.3 s, a fresh stance controller ramps from the measured joint pose back to the standing pose. All 100 frozen held-out pushes and all 64 grid pushes up to 0.45 m/s recovered, handed back with at least 2 s of stance control and ended within 0.0052 rad of the standing pose, with no falls or limit violations. The browser push-recovery comparison includes hand-back and matches Node.

- Measured the push boundary of stepping recovery on a fixed grid of 16 headings from 0.30 to 1.00 m/s. Every heading recovers without limit violations up to 0.45 m/s, at least half recover up to 0.70 m/s, and forward pushes still recover at 1.00 m/s. The stance controller alone recovers none of the grid.

## 2026-12-08

- Added stepping push recovery. When the IMU detects a push, the pinned VelStand gait policy takes over from the stance controller with a zero velocity command and steps to regain balance. It recovered all 100 frozen held-out pushes, against 50% for the residual policy and 27% for the stance controller, with no falls or limit violations and about 1.8 times the stance controller's effort. The browser push-recovery comparison now includes stepping and matches Node.

- Added browser evaluation of the trained push-recovery policy. **Run push recovery** compares the stance controller with and without the served ONNX policy on ten frozen held-out pushes, in a separate simulation, and exports the report. Edge reproduces the Node outcomes for every push.

- Added a seeded Microduck push-recovery training loop. It has versioned observation and action contracts, a Node evolution-strategies trainer with checkpoints, a dependency-free ONNX export, and a frozen 100-episode held-out evaluation. The trained residual policy raises held-out recovery from 27% to 50% over the verified stance controller and cuts falls from 73 to 50, with no limit violations.

- Added supported stance execution. A controller adapter holds IK foot poses on Microduck's soft position servos by combining static holding-torque feedforward, ankle-strategy balance from the simulated IMU, and a slow joint trim. Ten declared stances settle within 0.41 mm and 0.31° with no forbidden contact at any audited physics substep. The feasibility preview now also rejects stances whose centre of mass is within 5 mm of the support edge, or whose holding torque exceeds half an actuator limit.

- Added two-foot position and orientation targets for stationary Microduck stances. A damped least-squares solver uses Rumoca FK, and a feasibility preview in a separate MuJoCo instance rejects targets that are unreachable, colliding or unsupported, without touching the running episode. Executing these poses in MuJoCo still needs a stance controller and is a separate objective.

- Added a shared robot episode interface (robot description with joint order and sensor/control capabilities, reset, step, observe and export) with controller adapters. Microduck runs its reference walk through it unchanged, and a small synthetic two-skid MuJoCo robot resets, steps, senses and exports through the same loop. Controllers that need a capability the robot lacks are refused before the episode starts.

- Added versioned level LiDAR settings shared by automatic recording, replay, and coupled replay navigation. Exports distinguish capture from delivery time and preserve missing rays through seeded range noise, dropout and latency. A 64-ray, 10 Hz profile with 1 mm noise, 2% dropout and 40 ms latency completes the corner replay route; the same geometry at 5 Hz reports tracking loss and is not supported for navigation.

- Added stop, replan and resume for coupled replay routes. Microduck keeps localizing while braking, can follow one observed detour to the original goal in the same physics episode, and stays stopped when the goal or detour lacks clearance.

- Added an isolated six-case obstacle scenario runner with configurable block schedules, explicit insertion refusal, deterministic reports, and contact evidence from all active MuJoCo physics substeps.

## 2026-12-03

- Added live LiDAR obstacle stopping for coupled replay routes, with a collidable test block, a stable-stop check, and detection and contact evidence in the exported trace.

- Added coupled execution of short routes from level LiDAR replay. The trial checks the previewed path against a fresh scan, follows it with the reference walking policy, and exports the simulated true goal error alongside estimated tracking.

- Added clearance-checked route previews on replayed LiDAR maps, with a zoomed overlay, a configurable footprint, start selection from the estimated trajectory, and waypoint export.

- Distinguished missing LiDAR measurements from valid no-hit rays. Replay and stress tests now leave missing rays out of occupancy updates, and stress exports report their effect on map coverage and agreement with the recorded baseline.

- Added a seeded LiDAR replay stress test with five range-noise and missed-return conditions, side-by-side tracking results, and JSON export. The benchmark reuses the recorded anchor and reports when tracking stopped.

- Added free-root Microduck simulation in MuJoCo WASM with rigid-body coupling, gravity and contacts. Added a standing controller, Pollen Robotics' reference walking and turning policy, and a LiDAR-guided corner route.
- Expanded the Rumoca experiments with free body orientation, contact feedback and short straight route execution. Added a coupled startup check that compares 22 link and site frames against the Rumoca kinematics at three poses.
- Added timestamped simulation trace export, trace comparison and mounted depth and LiDAR recording. The recorder supports manual captures and 5 Hz sampling while stepping or playing.
- Added offline LiDAR replay with an occupancy map, estimated and recorded trajectories, per-scan drift and rejection reasons. Two replays of the same walk produced identical results across 33 scans with 0.23 mm final position error in the ideal lab scene.
- Fixed seeded navigation timeouts by approaching within 2.5 cm before the two-second hold. Preserved the 3.8 cm goal tolerance and 22-second deadline. Seeds 42 and 90210 each finished 20/20 trials.

See [Robot Lab](ROBOT-LAB.md) for reproduction steps and [validation notes](docs/evidence/robot-lab-validation.md) for measurements and simulation assumptions.
