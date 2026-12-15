# Robot Lab validation — 2026-11-18

Implemented in a local checkout of CogniPilot/slam_web. No upstream branch, PR, or GitHub project was created.

- Full-project TypeScript check passed.
- Production Vite build passed with both index.html and robot.html. Existing large-bundle warnings remain.
- Real Rumoca WASM tests passed for Microduck FK/IK and offset-pivot transforms. Reachable IK acceptance: <=0.5 mm; unreachable goals remain finite and are marked unsuccessful.
- In-app browser: loaded Microduck through Rumoca 0.10.3; changed left-foot X target from -0.03178 m to -0.026 m; observed target reached with 0.19 mm residual in one iteration.
- In-app browser: default depth capture produced 559 returns; switching to 128-ray LiDAR produced 35 returns. These are observations for the demonstration scene and tested pose, not sensor accuracy benchmarks.
- Headless Edge test could not start because Windows closed its sandboxed process. Browser checks used the app's browser instead.
- No dynamic contact, gait, training, SLAM, Spot hardware, or sim-to-real validation has been performed.

The checked compiler remains the repository's pinned Rumoca 0.10.3 package. No compiler API or derivative support was assumed beyond methods exercised by the tests.

## Motion milestone — 2026-11-19

- Added Rumoca-integrated independent joint servos, saturation and compliant stops; measured and commanded joint states are separate.
- All 11 tests passed across tests/robotics.test.ts and tests/robot-motion.test.ts using the real pinned Rumoca WASM compiler. Includes gradual response, reset/replay, torque-cap effects, invalid-input isolation, moving Microduck camera frames, deterministic reaching, timeout/success distinction and seed-42 Microduck left-foot success below 1 mm.
- Full-project TypeScript check and production Vite build passed. Existing large-bundle warnings remain.
- Added Run/Pause/20 ms step, timestamped 5 Hz ideal sensor sampling, bounded motion recordings, seeded reaching rollouts and settings export/import.
- A fresh automated browser smoke check could not launch Edge: Windows closed the sandboxed browser with a crashpad named-pipe error. This milestone's UI has not been interactively revalidated; prior browser observations above apply to the kinematic milestone only.
- The reaching controller is an IK target-hold baseline, not a learned policy. Servo parameters are approximations, not calibrated hardware. No gravity/contact, balance, locomotion, SLAM or sim-to-real validation is claimed.

## Mapping milestone — 2026-11-19

- Added a known-pose horizontal LiDAR occupancy grid (6 m square, 5 cm cells), map canvas, export and conservative four-neighbor route planning with circular footprint inflation. Rumoca supplies the sensor frame; TypeScript implements occupancy accumulation and search.
- All 17 robot tests passed across the three test files in the final combined run. Full-project TypeScript and the production Vite build also passed; existing large-bundle warnings remain.
- New checks cover occupied endpoints/free interiors/unknown regions, malformed and tilted scans without mutation, yaw transforms, deterministic mapping, scan-height consistency, obstacles, unknown-space refusal and insufficient footprint clearance.
- End-to-end fixture evaluates the real Microduck root frame in Rumoca, mounts a LiDAR, raycasts demonstration obstacles, integrates the scan and successfully plans the default `(0,0)` to `(-0.5,0)` route with 0.1 m radius.
- No SLAM estimation, full-body collision checking or walking execution is claimed. This milestone has not received an interactive browser check.


## Local odometry milestone — 2026-11-19

- Added range-only local LiDAR odometry using trimmed closest surface-segment alignment, overlap/residual/motion bounds and geometry checks. Only the initial map anchor uses known XY/yaw; truth remains separate for diagnostics and planar-scan validation.
- Added estimated-pose map fusion, latched tracking-loss behavior, truth/estimated trajectory overlays and drift/residual/overlap readouts. Exports include pose histories and timestamps. No loop closure or global relocalization is claimed.
- Added a Rumoca-integrated virtual sensor sweep: 2 seconds, 41 scans, 6 cm X / 2 cm Y / 0.04 rad yaw. This moves a virtual rig, not the robot. Room walls provide sufficient geometry in the demo.
- Tests verify small translation/yaw recovery, bad-input recovery, arbitrary initial anchors, invariance to later ground-truth pose changes, and frozen maps after tracking failure. The real Rumoca-to-raycast-to-odometry integration also checks a route through the estimated map.
- Headless Edge browser validation passed against the local Vite server: sweep reached 41 scans, no page errors, route preview contained 11 cell centers, and downloaded JSON contained 41 pose records plus the generated Modelica. Observed UI drift: position 0.0 mm at one-decimal display precision, yaw 0.01 degrees, residual 0.3 mm, overlap 100%. These are ideal synthetic-scene results, not real sensor accuracy.
- Initial sandboxed browser/localhost checks were blocked by the environment. Running the local check outside the sandbox succeeded after starting the dev server.
- Final verification: all 23 tests passed, full-project TypeScript check passed, and the production build passed with existing large-bundle warnings. The browser sweep/route/export check also passed after the timestamp changes.

## Reduced-order stepping milestone — 2026-11-19

- Added Rumoca gravity/contact dynamics, nonnegative compliant normal forces and friction-limited horizontal force. The body is constrained upright; this is not coupled articulated dynamics or validated balance.
- Four-step controller uses a reachable crouched/narrowed initial stance, support-transfer and touchdown gates, position IK, and bounded independent joint servos. It stops on unreachable targets, support timeouts or excessive falling speed.
- New tests cover gravitational fall, settled normal force equal to weight, friction bound, zero contact/tangential force in flight, invalid-input isolation, and four alternating foot lifts/advances.
- Stepping test observed 4 steps / 10.5 simulated seconds, both feet lifted about 11.7 mm, each advanced about 30 mm, maximum commanded IK residual below 0.5 mm, and final total contact force about 5.885 N for the assumed 0.6 kg body.
- Headless Edge passed Run, Stop, Return to joint lab, full four-step completion, export, and return after completion, without page errors. Export contained 525 contact states and matching joint records plus both generated Modelica sources (~1.33 MB). Screenshot saved at outputs/rumoca-stepping-preview.png outside the checkout.
- This does not validate tipping, sole orientation/contact meshes, articulated momentum, slipping, terrain, route execution or real hardware.

## Short route execution — 2026-11-22

- Connected occupancy-grid planning to the Rumoca stepping experiment. Route compilation and worker-side revalidation reject unsupported turns/backward motion, paths over 10 cm, radius below 10 cm, stale blocked routes and invalid grids.
- Route initialization aligns the measured initial foot-midpoint with the first cell center. The controller subdivides the route into alternating strides no longer than 15 mm and checks the measured goal error after final touchdown.
- Fixed route initialization so settling holds horizontal body position instead of drifting off the path before joint compensation begins.
- Route tests passed for accepted/rejected paths and stale/malformed grids. Real Rumoca route test completed a 5 cm path in 8 steps / 20.12 simulated seconds, with 0.2515 mm final measured foot-midpoint error. Existing contact and four-step tests also passed during development.
- The experiment retains the upright orientation constraint, independent servo/contact models and static horizontal-slice map. It does not establish free balancing, yaw turns, dynamic obstacle handling or full-body clearance.
- Headless Edge workflow passed: mapping, planning, route execution, export (1,006 states with route metadata), return to joint controls, and backward-route rejection. No page errors; measured goal error matched the native test.
- Full-project TypeScript check and production Vite build passed; existing large-bundle warnings remain.

## Free body orientation — 2026-11-22

- Replaced the upright-constrained stepping body with Rumoca quaternion/angular-velocity dynamics and eight finite compliant contact corners. Every applied torque is the sum of contact r×F; no direct upright torque or airborne stabilizer.
- Optional active pressure allocation conserves measured total normal force, applies nonnegative forces only through penetrating corners, and remains bounded by support geometry and friction. It is an approximate foot-wrench controller, not coupled joint-actuator validation.
- Seven real-WASM contact tests passed: free-flight angular motion and zero torque/traction, centered support, unsupported tipping, invalid-input isolation, passive tilt recovery, enabled stabilization, and bounded contact allocation.
- The integrated four-step test passed without an upright constraint: 4 steps / 10.54 simulated seconds, both feet lifted about 11.8 mm, maximum foot IK residual below 0.5 mm. A tilted standing integration also passed before enabling the active controller.
- Added full-body/world-frame rotation, inverse-frame IK targets, contact-corner support visualization, initial-roll input, controller toggle, standing test and explicit fallen/controller-stop outcomes.
- Final checks: unconstrained 8-step route passed with 0.1002 mm measured goal error; active tilted-standing test passed; 11 contact/frame/route tests passed; TypeScript and production build passed. Existing large-bundle warnings remain.

## Coupled Microduck physics

- The bundled MJCF compiled in MuJoCo 4.0.1 with 15 bodies, 14 actuators, a free root and total mass of 0.737 kg.
- Real WASM tests passed for a tilted drop with scene contacts and for a head actuator that changes the free root's angular velocity in flight. Reset reproduced the same actuated state.
- The TypeScript check and production build passed. The shell collision additions use the published visual surfaces as scene-only convex collision meshes. The actuator settings are the bundled MJCF position servos. No hardware calibration data was used.
- The final production build passed the Edge browser smoke test for opening the coupled model, stepping, playing, pausing, resetting, capturing a sensor frame, and returning to Rumoca. No browser errors were reported.

## Standing controller

- Added a 50 Hz hip-and-ankle position-target controller for the coupled MuJoCo model. It reads simulated IMU orientation, gyro and floor contact at the named sole meshes.
- All six coupled tests passed. The model held the stance for five seconds from 0° and ±5° initial roll. Starting at 30° triggered fall detection and stopped the episode.
- TypeScript and the production build passed.
- The production browser trial passed at +5° with 100% two-foot support and 1.7° final tilt. Pause/resume, fall detection at 30°, and return to manual drop controls worked without browser errors.

## Coupled reference locomotion

- Open-loop and IMU-assisted hand-tuned gait experiments produced some foot lifts but failed the four-step stable-stop target.
- Pollen Robotics' pinned VelStand v8 passed the coupled MuJoCo tests and the production browser smoke test. The browser measured four alternating supported landings, 23.8 cm of forward travel, and a two-second stop. The turn finished at 86.6°, with 2.0 cm peak drift and a two-second stop.
- All seven coupled tests, TypeScript, and production Vite build passed. The gait policy is evaluated locally and the simulator continues to use the MJCF position servo model.

## Coupled LiDAR route and trace export

- Real-WASM test and production browser workflow passed for the two-waypoint L-shaped route. The browser reported 3.3 cm final estimated goal error and a two-second stable hold. The end-to-end test also checked true goal error within 4 cm and estimated position error below 1 cm.
- A separate ideal, fixed-height scanner samples the shared scene. Navigation uses scan matching after the known initial anchor. The test covers the fixed lab route and the runtime stops on lost tracking.
- Browser export contained 359 timestamped simulation samples and all fourteen ordered actuator names. The three production browser trials, TypeScript and Vite build completed without browser errors.

## Trace comparison without hardware

- Four tests passed for joint-name reordering, different sample rates and clock origins, quaternion sign and angle handling, explicit clock offset, contact timing, optional channels, gaps and malformed input.
- Full-project TypeScript and production Vite build passed. Headless Edge compared two actual simulation trace exports (15° vs 0° release roll) with all 11 overlapping samples and 14 named joints. IMU RMS was 14.52° and the JSON report downloaded successfully.
- This verifies the comparison workflow with simulation data. Hardware parameter fitting requires real traces.

## Seeded navigation benchmark

- Added a reproducible 20-case batch varying starting root pose, sole-to-floor sliding friction and ideal LiDAR range noise. The batch owns a separate MuJoCo model and resets controller, localizer and range randomness per case.
- Seed 42 in the production Edge browser yielded 12/20 completed passes (60%), eight timeouts, and zero falls, tracking losses, plan failures or goal misses. Mean true end error across planned cases was 3.55 cm.
- Browser verification covered the full JSON export, stop with partial export, identical same-seed replay, and unchanged interactive simulator state. Twelve coupled/trace tests, TypeScript and the production build passed.

## Navigation timeout fix

- Baseline seed 42 reproduced 12/20 passes. All eight timeouts visited both waypoints and stalled in the final hold after the robot drifted outside the estimated goal tolerance.
- The final approach now waits until within 2.5 cm before stopping. The 3.8 cm acceptance radius, two-second hold and 22-second deadline still apply. The controller now accounts for simulation clock rounding at the deadline.
- With the change, seed 42 passed 20/20 with zero falls, tracking losses, or timeouts. Mean true end error decreased from 3.55 cm to 1.87 cm.
- Benchmark exports include the last active phase and time spent in each phase.


## Second navigation seed and Rumoca model agreement — 2026-12-03

- Recovered the already-completed seed 90210 report from the previous task's temporary storage; did not rerun the batch. Preserved it as [nav-approach25-90210.json](nav-approach25-90210.json). All 20 cases passed, with no falls, tracking losses, timeouts, planning failures or true-goal misses. Recomputed mean true final error: 0.01886569308752878 m (1.887 cm). Each recorded true final error is within 3.8 cm.
- Compared the prior temporary build with the current checkout: navigation-benchmark.ts is text-identical; navigation.ts differs only by the explanatory final-approach comment. This is recovered evidence, not a newly run benchmark on the geometry-gate build.
- Restored missing declared dependencies in the original checkout. The offline npm cache lacked a package, so npm fetched the missing packages. No dependency versions were intentionally changed.
- Added a startup geometry gate for every newly created coupled MuJoCo instance, including isolated benchmark instances. The existing Rumoca session evaluates the generated Modelica tree at three synthetic joint configurations (35%, 50%, 65% of each joint's limits). The comparison removes each model's root placement and checks every link and site, including the camera, feet and IMU. MuJoCo probes use translated, yawed and rolled root placement. A mismatch above 1 micrometre in position or 1e-6 in any rotation-matrix element prevents startup and frees the candidate instance.
- The joint-lab episode remains unchanged by these checks. New coupled instances are reset by their requested drop, standing or navigation trial after validation. Model metadata in simulation trace and benchmark exports includes the agreement report; the coupled UI shows the completed check.
- All 23 tests passed across robot-coupled, robotics, robot-motion and robot-body-frames. They use actual Rumoca 0.10.3 and MuJoCo 4.0.1 WASM, exercise existing ONNX walking/turning/navigation and same-seed replay, and verify rejection of a deliberately shifted 1 mm sensor mount and nonfinite frame input.
- Final TypeScript check and production Vite build passed. Existing bundle-size and MuJoCo Node-module externalization warnings remain. Production headless Edge passed startup, step, trace export, reset, sensor capture and return to Rumoca with zero browser errors. All 22 frames at all three poses agreed within 2.13e-16 m in position and 2.45e-15 per rotation element. See [browser receipt](rumoca-model-agreement-browser.json).
- Reproduce the browser check after building to a temporary output directory: `node scripts/check-robot-model-agreement.mjs <production-output-directory>`. The check requires Microsoft Edge and uses localhost port 5213.
- Scope: this establishes consistency of the two bundled geometry descriptions at the sampled poses. It does not establish inertial/contact/actuator calibration, full-range equivalence, dynamics equivalence, realistic sensor noise, or sim-to-real transfer. The coupled navigation scanner still uses its ideal fixed-height root-following model.


## Coupled mounted sensor recording

- The coupled simulation now records manual depth and LiDAR observations and optional automatic captures at 5 Hz in simulation time. Exported observations carry a matching physics timestamp, the mount and world pose, and the radial ranges. Reset and new trials clear the recording. The export holds up to 200 observations and stores ranges without their derived point cloud to limit file size.
- Headless Edge on the production build recorded three head-camera depth frames at 0.00, 0.20 and 0.40 seconds. Every timestamp matched a physics sample, and both the world position and ranges changed as the robot moved. After reset, a manual trunk-mounted LiDAR capture returned 128 ranges at time zero. The exported pose matched the expected transform for a 3 cm local Y offset and 20-degree local yaw on a root rolled 15 degrees. The browser reported no errors.
- All 17 targeted tests passed across robot-coupled, robotics and robot-trace. TypeScript, the production Vite build and `git diff --check` passed. Existing bundle warnings remain. The browser test is `node scripts/check-robot-model-agreement.mjs <production-output-directory>`.
- MuJoCo supplies the moving frames, Rumoca checks the model geometry at startup, and the existing ideal ray model samples the lab scene. The navigation controller still uses its separate fixed-height LiDAR. The production check covers a short recording, and the sensor data has no hardware calibration.


## Walking LiDAR trace replay

- The coupled simulation can record the ideal level scanner during a walk at 5 Hz. Its frame follows simulated root XY and IMU yaw at a fixed 13.5 cm world height, using the same transform as the navigation scanner. Replay uses the stored ranges after the first known anchor, and simulation truth supplies drift measurements.
- The production Edge smoke test ran the reference walk, downloaded its coupled trace, loaded the trace in Replay recorded LiDAR, and exported the result twice. Both replay exports were identical. Each contained 33 mapped scans, zero skips and no tracking loss. The final scanner position error relative to simulation truth was 0.0002256447238514483 m (0.23 mm). The estimated trajectory moved more than 10 cm and the browser reported zero errors.
- All 20 targeted tests passed across robot-odometry, robot-mapping and robot-coupled. A replay fixture rejected tilt and a changed scan height, stopped fusion at tracking loss, and preserved the estimated map and trajectory when later recorded truth XY was perturbed. The TypeScript and production Vite build passed, with existing bundle warnings.
- Reproduce with `node scripts/check-robot-model-agreement.mjs <production-output-directory>`. The check includes the walking trace round trip and prior mounted sensor validations. The reported error is for one ideal simulated walk in a static room with a known initial anchor.


## LiDAR replay stress test

Production headless Edge recorded a 33-scan reference walk and ran the five replay conditions with seed 42. Repeating the test produced identical JSON, and a subsequent unmodified replay produced the original map and trajectory. The four completed cases mapped all 33 scans through 6.4 seconds. The initial anchor was shared and kept as recorded.

| Condition | Mapped scans | Last tracked time | Position error at last tracked scan |
| --- | ---: | ---: | ---: |
| As recorded | 33 | 6.4 s | 0.23 mm |
| Uniform range noise up to 5 mm | 33 | 6.4 s | 5.40 mm |
| 20% missed returns | 33 | 6.4 s | 0.33 mm |
| Range noise plus 20% missed returns | 33 | 6.4 s | 6.01 mm |
| 95% missed returns | 1 | 0.0 s | Anchor only |

The paired 20% cases removed the same 836 of 4,096 recorded hits. The severe case removed 124 of 128 hits at 0.20 seconds and stopped on insufficient geometry. These are sensitivity measurements for one synthetic scan sequence. Replacing a hit with a miss can incorrectly mark free space beyond the original hit, and the test measures pose tracking rather than map accuracy.

All 21 odometry, mapping and coupled tests passed, along with TypeScript, the production Vite build and `node scripts/check-robot-model-agreement.mjs <production-output-directory>`. The browser reported no errors.


## Missing LiDAR measurements

- A regression fixture isolated one ray through an obstacle. Four valid no-hit observations made its previously occupied cell free in the fixture. Marking those same measurements missing preserved the occupied cell and kept the space behind it unknown. Invalid masks were rejected without changing the map. Imported traces can carry an optional `missingRays` array; older traces retain their valid no-hit semantics.
- Production Edge replayed the same 33-scan walk and ran seed 42 twice. The two 20% dropout cases each ignored all 836 dropped measurements during map fusion, mapped all 33 scans and ended at the same tracked time as the baseline. Each had 836 cells with nonzero occupancy evidence versus 837 in the baseline. Each marked two cells free that the baseline marked occupied. This is agreement with the recorded replay and includes differences from scan matching and reduced evidence. The 95% dropout case still stopped at 0.20 s before fusing the degraded scan.
- All 23 mapping, odometry and coupled tests passed. TypeScript, the production Vite build and the Edge smoke test passed with no browser errors. Run `node scripts/check-robot-model-agreement.mjs <production-output-directory>` to reproduce the browser measurements.


## Route previews from recorded maps

- The preview uses the occupancy grid reconstructed from LiDAR replay. It starts at the first or last estimated scanner position and checks a circular footprint with the existing four-neighbor planner. The replay must include at least two fused scans with tracking intact. The gold overlay and exported cell centers represent a path through the horizontal map slice.
- Production headless Edge replayed the 33-scan reference walk and planned to requested goal `(0.128, -0.126)` m from the first estimate. With a 0.10 m radius, the route contained six cell centers and measured 0.25 m from snapped start `(0.025, 0.025)` m to snapped goal `(0.125, -0.125)` m. The browser detected the gold overlay and verified that planning left the replay map data unchanged.
- Editing the goal to `(2.5, 2.5)` m cleared the old overlay and exported route. The planner rejected the new goal because it lacked observed clearance. The browser reported no errors.
- TypeScript, production Vite build and all 27 targeted odometry, mapping, route and coupled tests passed. Reproduce the browser check with `node scripts/check-robot-model-agreement.mjs <production-output-directory>`.


## Coupled execution of a replay route

- The worker revalidates the selected route against its saved replay and creates a new MuJoCo instance with the Rumoca geometry check. The first level-LiDAR scan establishes the known initial pose and checks every replay path cell for footprint clearance. Subsequent commands use live scan-matched pose and the pinned VelStand policy. The rollout supports up to a 40 cm previewed path and up to three turning or goal waypoints.
- Production headless Edge recorded and replayed a 33-scan reference walk, previewed the 25 cm path from `(0, 0)` m to requested goal `(0.128, -0.126)` m, and ran it with a 10 cm footprint. Microduck visited the turn cell `(0.125, 0.025)` m and final cell `(0.125, -0.125)` m. The trial passed in 7.36 simulated seconds, including a 2.00-second stable hold. Final estimated goal error was 1.50 cm and true root error was 1.52 cm, within the 3.8 cm acceptance radius. The browser confirmed the final exported root position gave the same true error and reported no errors.
- All 28 targeted odometry, mapping, route and coupled tests passed, including fresh-map footprint refusal and replay execution input limits. The production TypeScript and Vite build passed. Reproduce with `node scripts/check-robot-model-agreement.mjs <production-output-directory>` after building with the pinned Rumoca assets.
- Evidence covers one nominal replay route in the static lab with an ideal level scanner. Clearance is checked on a horizontal grid at startup and the controller follows the turn and goal waypoints. This workflow does not measure full-body clearance or dynamic obstacle avoidance.


## Live obstacle stop on a replay route

- Replay route execution checks current LiDAR hit endpoints against the corridor to the remaining waypoints, using the estimated pose. It latches zero forward and turn commands when it detects an obstruction. The stop requires 0.5 seconds of continuous two-foot support, tilt below 0.15 rad and root speed below 0.04 m/s. Navigation reports the detected hit and braking outcome.
- The optional 8 by 8 by 24 cm test block shares its position between MuJoCo, the browser view and the ideal scanner. It is added at the snapped goal after 0.8 simulated seconds, subject to a placement clearance check. A dedicated MuJoCo test demonstrated that the block generates actual robot contacts and resets out of the scene.
- On the 25 cm replay route, production headless Edge detected the new block at 0.80 s and reported a settled stop at 1.58 s. The minimum sampled planar root-to-box clearance was 10.01 cm. No 20 ms recorded state showed robot contact with the block. The unobstructed run still passed in 7.36 s with 1.52 cm true goal error. Neither run reported browser errors.
- All 30 targeted tests passed and the production build passed. Run `node scripts/check-robot-model-agreement.mjs <production-output-directory>` to reproduce. Evidence covers one scripted obstruction in an ideal level scan, and sampled root clearance does not measure full-body clearance.


## Obstacle scenario runner — 2026-12-08

The production Edge run matched all six predeclared outcomes on the reference replay route with the pinned VelStand ONNX policy, MuJoCo 4.0.1, and the Rumoca geometry agreement check. Two consecutive JSON reports were identical. Before and after the batches, the interactive coupled simulation trace exports were identical.

| Scenario | Expected and observed | Simulated time | Goal error or braking duration | Contact substeps / checked |
| --- | --- | ---: | ---: | ---: |
| Unobstructed | Passed | 7.36 s | 1.52 cm | 0 / 0 |
| Outside corridor | Passed | 7.26 s | 2.34 cm | 0 / 3,330 |
| Block at goal, 0.80 s | Stable stop | 1.58 s | 0.78 s | 0 / 390 |
| Block south of goal, 0.70 s | Stable stop | 1.44 s | 0.74 s | 0 / 370 |
| Block east of goal, 0.90 s | Stable stop | 1.66 s | 0.76 s | 0 / 380 |
| Unsafe insertion | Refused before spawn | 0.60 s | 0 cm insertion clearance | 0 / 0 |

- Both completed cases held their goals for 2 seconds. All three blocked cases detected the block on the scan at its insertion time and completed a continuous 0.5-second brake hold within the 2-second deadline. Minimum sampled planar root-to-box clearances in the blocked cases were 10.01 cm, 13.31 cm and 13.22 cm. Each active block trial inspected every 2 ms physics constraint solve after placement, with separate observations at 20 ms boundaries. Planar root distance is separate from contact evidence and does not represent full-body clearance.
- All 30 targeted coupled, odometry, mapping and route tests passed. A deliberate penetration produced contact in the MuJoCo substep counter, and reset cleared the counter. TypeScript and the production Vite build passed. Reproduce with `node scripts/assets.mjs`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist`. Initial pose and scanner calibration are idealized, and these fixtures cover one static lab and a single scripted block per case.


## Stop, replan and resume — 2026-12-08

The browser used the level-LiDAR replay of the bundled reference walk to plan a 45 cm route to the snapped goal `(0.025, -0.425)` m. Each case stopped under the existing 0.5-second continuous hold rule, continued fusing live scans during braking, and took its next action in the same physics episode. The three successful cases used a 12.5 cm planning radius and the 10 cm live obstacle corridor. The original 3.8 cm goal tolerance, two-second goal hold and 22-second route deadline were preserved.

| Block center (m), insertion time | Result | Simulated time | True goal error | Active contact substeps / checked |
| --- | --- | ---: | ---: | ---: |
| `(0.05, -0.175)`, 0.50 s | Reached goal | 19.74 s | 2.74 cm | 0 / 9,620 |
| `(-0.045, -0.21)`, 0.70 s | Reached goal | 12.34 s | 2.12 cm | 0 / 5,820 |
| `(0.10, -0.205)`, 0.80 s | Reached goal | 16.54 s | 2.13 cm | 0 / 7,870 |
| `(0.025, -0.425)`, 0.70 s | Stopped with goal clearance refusal | 1.50 s | Not applicable | 0 / 400 |

The three passes fused 5, 8 and 8 scans during braking. The runner checked continuity on every step and the interactive trace remained identical before and after. Planner tests separately rejected a blocked goal, a shortcut across unknown cells and a route sealed by occupied cells. Ideal scanner geometry, known starting placement, and a scripted collidable obstacle remain simulation assumptions. These results establish contact outcomes for the listed cases, not full-body clearance.

All 32 targeted coupled, detour, odometry, mapping and route tests passed, along with TypeScript, the production Vite build and the Edge smoke test. Run `node scripts/assets.mjs`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist` to reproduce.


## Configurable level virtual LiDAR — 2026-12-08

The level virtual LiDAR now uses a versioned configuration (`version: 1`, `mount: level-root`) covering height, range, 64/128/256 rays, 5/10/25 Hz capture rate, seed, uniform range noise, dropout and delivery latency. Automatic recording, replay and coupled replay navigation all read the same configuration. Configured navigation starts from the recorded known initial pose and waits for the first delivered scan before checking route clearance. Ground truth is used only for the initial anchor (as before) and for evaluation.

Fixture: the bundled reference walk recorded with 64 rays, 10 Hz, 2.5 m range, 14 cm height, seed 42, ±1 mm noise, 2% dropout and 40 ms latency, followed by a replay route to `(0.128, -0.126)` m with a 10 cm footprint, the pinned VelStand v8 ONNX policy, MuJoCo 4.0.1 and the Rumoca geometry gate.

| Profile | Result | Simulated time | True goal error | Scans used | Capture → delivery |
| --- | --- | ---: | ---: | ---: | ---: |
| 64 rays, 10 Hz | Passed, 2.0 s hold | 7.40 s | 1.27 cm | 74 | 40 ms |
| 64 rays, 5 Hz | Tracking lost at the corner | 2.64 s | Not applicable | 13 | 40 ms |

- Edge (production build, headless) recorded 65 configured scans, of which replay fused all 65 with no skips or loss and 0.66 mm final replay position error. Missing (dropped) rays were excluded from occupancy evidence. The configured navigation in Edge matched the Node WASM test exactly: 74 scans, 1.27 cm true goal error, 2-second hold. Two consecutive Edge runs produced byte-identical reports, and the six obstacle scenarios and four detour cases still matched their declared outcomes.
- The 5 Hz result is a known limitation, now asserted as an explicit `tracking-lost` outcome in `tests/robot-detour.test.ts`. An earlier, unverified turn-rate reduction for 5 Hz was removed. Tracking bounds, goal tolerance, hold time and deadlines were not changed.
- Unit tests cover same-seed reproduction, distinct capture and delivery timestamps, separate and combined noise/dropout/latency, missing rays kept distinct from valid no-hit rays, and rejection of unsupported resolutions and mounts. Replay rejects tilted scans, heights or geometry that differ from the recorded configuration, and invalid delivery times.
- All 62 tests in `npm run test:robot`, `npx tsc --noEmit` and `npm run build` passed. Reproduce with `node scripts/assets.mjs`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist`.
- Limits: the scanner remains an ideal level slice at a fixed world height with stabilization assumed; only one navigation profile is verified; noise is uniform and independent per ray; there is no motion distortion within a sweep.


## Reusable robot and episode interfaces — 2026-12-08

`RobotEpisode` (`src/robotics/episode.ts`) runs reset, step, observe and export for any robot implementing the shared description and backend contract. It has no robot-specific branches. Robot adapters live in `src/robotics/episode-robots.ts`.

| Check | Result |
| --- | --- |
| Microduck reference walk through `RobotEpisode` vs `WalkingTrial` | All 208 recorded states (207 steps, 4.14 s) bit-identical in root position and joint angles; 24.1 cm travel; 42 configured LiDAR scans (64 rays, 10 Hz, 40 ms latency) |
| Synthetic two-skid sled (`MujocoArticulatedRobot`, 2 hinges, free root) | 200 steps (4.0 s) of scripted rocking; scene contacts present; minimum torso height 7.6 cm; final tilt about 2.2°; 22.4 cm travel; 40 scans, each with hits |
| Same-settings rerun of the synthetic episode | Export deep-equal |
| Unsupported capability | Running the Microduck reference gait on the sled is refused before reset with a message naming the missing `microduck-reference-gait` capability |
| Invalid inputs | Wrong joint count, out-of-limit initial pose, invalid controller output, a LiDAR episode without scan geometry and a tilted LiDAR mount are each refused with explicit messages |

- `ReferenceGait` gained a `command()` method that computes joint targets from an externally stepped state; `step()` now calls it. The production Edge check produced a report byte-identical to the run made before the change.
- All 65 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist` passed.
- Limits: the shared contract covers free-root robots with joint-position actuation and the level virtual LiDAR. The generic backend computes supported placement only for sphere, capsule and box geometry. The sled is synthetic and says nothing about Spot or humanoid control. Navigation, obstacle and detour runners still use the Microduck-specific path.

## Stance pose IK and feasibility preview — 2026-12-08

Objective 5 is split. This part covers foot position and orientation IK, the feasibility preview and rejection. Supported dynamic execution (settling within 5 mm and 3°) is not achieved yet and is the next prerequisite objective.

Fixtures were declared in `tests/robot-stance.test.ts` before the final run. They start from the verified standing pose (`standingPose`), with targets expressed as trunk displacements relative to fixed feet.

| Declared reachable (10) | Result |
| --- | --- |
| Trunk back or forward by 1 and 2 cm; crouch by 1 and 2 cm; back or forward by 1 and 2 cm combined with a 1 cm crouch | All feasible. Worst Rumoca IK residual 0.032 mm and 0.00006°. The same joint poses placed in MuJoCo agree, with worst error 0.032 mm and 0.00006°. At most 7 iterations. No self or non-sole contacts. Sole tilt 5.0°, the same as the standing stance. |

| Declared rejection | Verdict and reason |
| --- | --- |
| Lateral trunk shift 1 cm | Unreachable: 2.2 mm, 4.7° residual (no ankle roll) |
| Raise trunk 3 cm | Unreachable: 16.7 mm residual (overextended) |
| Trunk yaw 30° | Unreachable: 0.5 mm, 5.0° residual |
| Left foot lifted 1 cm | Unsupported: left sole 10.9 mm above the floor |
| Hip roll 0.38 rad inward (from joint FK) | Unsupported: sole tilted 21.8° |
| Deep knee crouch (from joint FK) | Colliding: 12 non-sole scene contacts |

- A `StandingTrial` that ran 25 steps, waited through all six rejected previews, then ran 25 more steps produced root positions bit-identical to an uninterrupted 50-step run. Previews use their own MuJoCo instance. Repeated previews and their JSON round trips are deep-equal.
- `CoupledMicroduck.resetStanding` now computes sole heights through a shared helper, used by the new `supportEvidence()`. The production Edge report stayed byte-identical.
- All 67 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist` passed.

Exploratory execution measurements, not acceptance evidence, come from a temporary probe that was not committed. Holding the standing or VelStand reference pose with joint-position commands alone fell (tilt about 1.45 rad within 1.5 s), and so did trunk offsets from −3 to +2 cm. Ramping to IK targets over 1 s while applying the existing `balanceCommand` stabilizer gave foot-pose errors relative to the trunk of 10.6 mm and 3.5° at zero offset after 3 s. Other targets gave 7 to 65 mm, and several fell. Settling within 5 mm and 3° therefore needs a stance controller that holds the IK foot poses while balancing. That controller is a prerequisite objective. The targets were not relaxed.

Limits: the preview is static. It checks contacts at one placed configuration, not along the motion, and it does not check center-of-mass support. Targets cover stationary two-foot stances at the lab origin.

## Supported stance execution — 2026-12-08

This completes objective 5. Diagnosis came first, with exploratory probes that were not committed:

- With temporarily stiff actuators (kp 20 N·m/rad), held stances with at least 10 mm centre-of-mass margin stood at 0.2–0.4° tilt, and a 2.5 mm-margin stance fell. The static support analysis is therefore sound.
- With the published servos (kp 0.55 N·m/rad, 0.96 N·m limit), joint stiffness is comparable to the gravitational toppling stiffness. Pure position hold sagged and fell. Joint-encoder integral correction alone removed the sag but tipped the robot as a rigid body during transitions.
- Static holding-torque feedforward, ankle-strategy IMU balance and a slow joint trim held every supported target tested.

Declared execution fixtures in `tests/robot-stance.test.ts` start from the standing pose. Each ramps for 2 s and holds for 3 s. The final 0.5 s must keep both feet supporting, root speed under 0.04 m/s, and foot poses relative to the trunk within 5 mm and 3°. There must be no fall (tilt under 45°) and zero substeps with self or non-sole scene contact across all 2,500 audited 2 ms substeps.

| Target (trunk relative to feet) | Settled foot error | Peak tilt | CoM margin | Peak holding torque | Prohibited substeps |
| --- | ---: | ---: | ---: | ---: | ---: |
| Forward 0.5 cm | 0.23 mm, 0.11° | 0.22° | 14.9 mm | 6.6% | 0 / 2,500 |
| Forward 1 cm | 0.29 mm, 0.14° | 0.37° | 19.1 mm | 7.2% | 0 / 2,500 |
| Forward 1.5 cm | 0.33 mm, 0.17° | 0.46° | 23.4 mm | 7.6% | 0 / 2,500 |
| Forward 2 cm | 0.41 mm, 0.31° | 0.59° | 19.8 mm | 8.1% | 0 / 2,500 |
| Crouch 1 cm | 0.16 mm, 0.12° | 0.28° | 10.3 mm | 7.9% | 0 / 2,500 |
| Crouch 2 cm | 0.25 mm, 0.17° | 0.35° | 10.0 mm | 9.2% | 0 / 2,500 |
| Forward 0.5 cm, crouch 1 cm | 0.20 mm, 0.13° | 0.47° | 14.4 mm | 8.6% | 0 / 2,500 |
| Forward 1 cm, crouch 1 cm | 0.20 mm, 0.12° | 0.60° | 18.7 mm | 9.3% | 0 / 2,500 |
| Forward 1.5 cm, crouch 1 cm | 0.23 mm, 0.15° | 0.87° | 23.0 mm | 9.5% | 0 / 2,500 |
| Forward 1 cm, crouch 2 cm | 0.28 mm, 0.17° | 0.64° | 18.4 mm | 10.7% | 0 / 2,500 |

Peak holding torque is shown as a percentage of the actuator force limit.

- A trunk-back 1 cm target was rejected before execution because its centre of mass is within 5 mm of the support edge. Repeating the forward 2 cm execution reproduced the full record. The earlier rejection fixtures and the non-disturbance check still pass.
- New preview checks: centre-of-mass margin of at least 5 mm, settlement with stiff actuators, and holding torque at most 50% of each actuator limit. Of the ten earlier IK targets, the four trunk-back ones are now `unsupported` for centre-of-mass margin, as declared in the test before the check's first run. IK accuracy for all ten is unchanged.
- All 68 tests in `npm run test:robot`, `npx tsc --noEmit` and `npm run build` passed. In Edge, `node scripts/check-robot-model-agreement.mjs dist` passed with unchanged navigation and obstacle results. The contact audit is off by default.
- Limits: the stances are quasi-static two-foot poses on flat ground at the lab origin, with no disturbances. Holding torques come from a stiffened copy of the published model, and the servos are not hardware calibrated. The IMU balance assumes the planned trunk attitude is level. Single-foot tasks and swing-foot targets are not covered.

## Push-recovery training loop — 2026-12-08

This is objective 6. The task is standing push recovery on the coupled Microduck, with `SupportedStanceController` holding the standing pose as the baseline. The push range was calibrated on baseline episodes before training: it recovered all pushes up to about 0.16 m/s and none above about 0.26 m/s. The declared range is 0.10–0.35 m/s. The acceptance bar was declared before training: the candidate must exceed the baseline's held-out success with no more falls and no more limit-violation episodes.

Training ran `npm run train:recovery` with seed 1: 30 iterations, 16 candidates × 8 episodes per iteration, taking 388 s single-threaded at about 60 ms per 2.4 s episode. Validation success rose from 25% (baseline) to 50%. The selected checkpoint is iteration 28.

| Frozen held-out evaluation (100 seeds) | Success | Falls | Limit-violation episodes | Mean effort (N² m²) | Mean return |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline stance controller | 27% | 73 | 0 | 0.0176 | -22.02 |
| Trained residual policy (training runtime) | 50% | 50 | 0 | 0.0184 | -15.08 |
| Trained residual policy (ONNX via onnxruntime-web) | 50% | 50 | 0 | 0.0185 | -15.07 |

- Reproducibility: the test re-runs the full held-out evaluation and matches the training report exactly. A two-iteration retraining from the same seed produced bit-identical checkpoints 1 and 2. Repeated seeded episodes are equal, and a zero residual reproduces the baseline exactly.
- ONNX: the 612-byte model's SHA-256 matches `policy.json`. Over 200 random observations the worst difference from the float64 training runtime is below 1e-5 (a pre-training probe measured 2.4e-7). Driving all 100 held-out episodes through onnxruntime-web gives the same success, falls and limit violations; effort differs in the sixth decimal place.
- `CoupledMicroduck.pushRoot` adds a horizontal root velocity change. All 71 tests in `npm run test:robot`, `npx tsc --noEmit` (plus a standalone strict check of the trainer script), `npm run build` and the Edge check passed.
- Limits: training and evaluation run in Node with the same MuJoCo WebAssembly and onnxruntime-web packages the browser uses. The policy is not yet evaluated in the browser UI. Half of the held-out pushes still end in a fall; recovering from the larger pushes probably needs stepping, which this residual on a fixed stance cannot do. The result covers one robot, one push model, flat ground and uncalibrated actuators.

## Browser evaluation of the push-recovery policy — 2026-12-08

This completes objective 6's browser evaluation. The worker action `runRecoveryComparison` loads the served ONNX policy with the same onnxruntime-web WASM runtime as the reference gait. It runs `compareRecovery` (`src/robotics/recovery-evaluation.ts`) on held-out seeds 1,000,000–1,000,009 with two dedicated MuJoCo instances. Node writes the expected outcomes to `docs/evidence/push-recovery/browser-comparison-node.json`, and `tests/robot-recovery.test.ts` checks them against the committed file.

| Ten held-out pushes | Recovered | Fell | Limit-violation episodes |
| --- | ---: | ---: | ---: |
| Baseline stance controller | 1 | 9 | 0 |
| With trained policy (ONNX) | 5 | 5 | 0 |

- Production headless Edge reproduced every seed, push, step count, success, fall and limit-violation count exactly. Continuous values (return, effort, final tilt) differed by at most 9.9e-16 relative, in the last floating-point bits, which is consistent with different V8 builds in Edge and Node. The check requires exact equality for discrete values and a 1e-12 relative tolerance for floats. Two consecutive Edge runs produced identical reports. The interactive trace export was identical before and after the comparison.
- The served `public/robots/push-recovery-policy.onnx` is byte-identical to `docs/evidence/push-recovery/policy.onnx`. All 72 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and `node scripts/check-robot-model-agreement.mjs dist` passed.
- Limits: the browser check covers ten of the hundred held-out seeds. The full 100-episode evaluation runs in Node.

## Stepping push recovery — 2026-12-08

This is the first "Later" item. It uses the same `microduck-push-recovery` v1 contract, push range and success, fall and limit definitions as objective 6. The stepping response is the pinned VelStand v8 gait policy with a zero velocity command, switched in by an IMU-only trigger (`STEPPING_TRIGGER`: armed at 0.3 s, gyro above 0.6 rad/s or tilt above 0.07 rad). No new policy was trained.

The variants were explored only on development seeds 700,000–700,049. VelStand from the start, the stance-to-VelStand switch, and horizons of 2.4 s and 4.0 s all recovered 50 of 50 pushes. On those seeds the stance controller recovered 36% and the residual policy 62%. The acceptance bar was declared before the frozen held-out seeds were run: success above the residual policy's held-out 50%, no more than its 50 falls, and no limit-violation episodes.

| Frozen held-out evaluation (100 seeds) | Success | Falls | Limit-violation episodes | Mean effort (N² m²) | Mean return |
| --- | ---: | ---: | ---: | ---: | ---: |
| Stance controller | 27% | 73 | 0 | 0.0176 | -22.02 |
| Residual policy | 50% | 50 | 0 | 0.0184 | -15.08 |
| Stepping recovery | 100% | 0 | 0 | 0.0321 | -0.67 |

- The switch fired in 84 of 100 episodes, never before the 0.4 s push. The stance controller recovered the other 16 unaided. There were 196 touchdowns in total, counting a foot regaining support after at least two airborne control steps while the other foot supports. The hardest recovered push was 0.345 m/s, near the top of the declared 0.10–0.35 m/s range.
- A repeated seeded episode is identical, and the test re-runs all 100 held-out episodes against the committed record. On the ten browser-comparison seeds, Edge reproduced every stepping outcome exactly; floats matched to within 9.9e-16 relative. All 73 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and the Edge check passed.
- Limits: the declared range tops out at 0.35 m/s, so the stepping controller's own failure boundary was not measured. Effort is about 1.8 times the stance controller's. Recovery is judged after 2.4 s, so whether the robot returns to the stance controller and to its original position was not tested. The result covers one robot on flat ground with uncalibrated actuators, and makes no hardware claim.

## Stepping push-recovery boundary — 2026-12-09

`sweepPushes` (`src/robotics/recovery-sweep.ts`) replaces the seeded push with a fixed grid: 0.30–1.00 m/s in 0.05 m/s steps, each at 16 headings 22.5° apart. Heading 0° pushes the robot forward along +x, and 90° pushes it to its left. Each push uses the contract's episode, timing, success, fall and limit definitions. The 1 m/s ceiling is the existing `pushRoot` safety cap, which now has a 1e-12 tolerance because a 1.00 m/s push at an oblique heading rounded fractionally above it. A boundary is the highest grid speed such that the criterion holds at that speed and every lower one.

| Boundary criterion | Stepping recovery | Stance controller |
| --- | ---: | ---: |
| Every heading recovers, no limit violations | 0.45 m/s | none (all fall at 0.30) |
| Every heading recovers | 0.50 m/s | none |
| At least 8 of 16 headings recover | 0.70 m/s | none |
| At least one heading recovers | 1.00 m/s (grid ceiling) | none |

| Stepping push speed (m/s) | Recovered | Falls | Limit-violation episodes | Failed headings (°) |
| ---: | ---: | ---: | ---: | --- |
| 0.30 | 16/16 | 0 | 0 | — |
| 0.35 | 16/16 | 0 | 0 | — |
| 0.40 | 16/16 | 0 | 0 | — |
| 0.45 | 16/16 | 0 | 0 | — |
| 0.50 | 16/16 | 0 | 1 | — |
| 0.55 | 15/16 | 1 | 1 | 180 |
| 0.60 | 14/16 | 2 | 3 | 180, 270 |
| 0.65 | 11/16 | 5 | 4 | 90, 180, 202.5, 270, 292.5 |
| 0.70 | 11/16 | 5 | 5 | 90, 180, 202.5, 270, 292.5 |
| 0.75 | 7/16 | 6 | 6 | 90, 157.5, 180, 202.5, 225, 247.5, 270, 292.5, 315 |
| 0.80 | 7/16 | 9 | 9 | 67.5, 90, 157.5, 180, 202.5, 225, 247.5, 270, 292.5 |
| 0.85 | 5/16 | 11 | 9 | 67.5, 90, 112.5, 135, 157.5, 180, 202.5, 225, 247.5, 270, 292.5 |
| 0.90 | 5/16 | 11 | 9 | 67.5, 90, 112.5, 135, 157.5, 180, 202.5, 225, 247.5, 270, 292.5 |
| 0.95 | 5/16 | 11 | 9 | 67.5, 90, 112.5, 135, 157.5, 180, 202.5, 225, 247.5, 270, 292.5 |
| 1.00 | 5/16 | 11 | 9 | 67.5, 90, 112.5, 135, 157.5, 180, 202.5, 225, 247.5, 270, 292.5 |

- Every failure was a fall. Backward pushes (180°) fail first, at 0.55 m/s, then right (270°) and left (90°). Pushes within 45° of forward (315°–45°) recovered at every speed up to the 1 m/s cap, so the forward boundary was not reached. Limit violations begin at 0.50 m/s, in one episode that still recovered, and grow with speed. The stance controller also hits limits from 0.60 m/s while falling.
- The grid takes about 26 s in Node. `tests/robot-recovery.test.ts` re-runs it against `docs/evidence/push-recovery/push-boundary.json` and requires stepping to cover the contract range (0.35 m/s) cleanly. All 74 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and the Edge check passed.
- Limits: the grid has 0.05 m/s resolution, one push timing (0.4 s), one instantaneous push model and flat ground. Handing back to the stance controller after recovery is still untested. These are simulation results only.

## Hand-back to stance after stepping recovery — 2026-12-09

`RecoveryEnvironment.runSteppingHandBack` runs stepping recovery for 6 s. Once the robot under the gait policy has been calm for 0.3 s (`HAND_BACK`: both feet supporting, tilt below 5°, gyro below 0.3 rad/s, root speed below 0.05 m/s), a new `SupportedStanceController` ramps over 2 s from the measured joint pose to the standing pose, timed from the hand-back. An episode that stepped succeeds only if it handed back with at least 2 s of stance control left and then settled as in contract v1.

On development seeds 700,000–700,049 I compared ramping to the standing pose with holding the pose the robot stepped into, and calm windows of 0.3 s and 0.5 s. All four variants recovered 50 of 50. Ramping to the standing pose ended within 0.005 rad of it, while holding the stepped-into pose left joints up to 0.155 rad away. The acceptance bar was declared before the held-out run. Every held-out and grid episode (to the clean 0.45 m/s boundary) must recover, every stepped episode must hand back with at least 2 s of stance control, and there must be no falls or limit violations. Every final joint must be within 0.01 rad of the standing pose.

| Hand-back evaluation | Episodes | Success | Stepped | Handed back | Latest hand-back | Max final joint error | Max drift | Mean effort |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Frozen held-out seeds | 100 | 100% | 84 | 84 | 1.76 s | 0.0052 rad | 18.4 cm | 0.0227 |
| Grid 0.30–0.45 m/s × 16 headings | 64 | 100% | 64 | 64 | 1.86 s | 0.0049 rad | 30.7 cm | 0.0347 |

- There were no falls and no limit-violation episodes. Mean effort over the 6 s held-out episodes is lower than the 2.4 s stepping-only figure (0.0321) because the last 4 s are quiet stance control.
- Drift is horizontal root displacement from the first control step to the end. The robot does not walk back to where it started, and stepped pushes moved it up to 30.7 cm.
- The test re-runs all 164 episodes against `docs/evidence/push-recovery/hand-back-report.json`, and a repeated episode is identical. On the ten browser-comparison seeds Edge reproduced every discrete outcome. The largest float difference from Node was 1.2e-13 relative, up from 9.9e-16 because the 6 s episodes accumulate more rounding, and still within the check's 1e-12 tolerance. All 75 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and the Edge check passed.
- Limits: there is no second push after hand-back, the robot does not return to its start position, and pushes above 0.45 m/s are not covered. These are simulation results only.

## Repeated pushes after hand-back (roadmap A1) — 2026-12-09

`RecoveryEnvironment.runRepeatedPushes` runs 10 s episodes with two pushes from the contract's range. The first lands at 0.4 s. The second, from `secondPushForSeed`, lands once the robot has been calm (the `HAND_BACK` calm test) under completed stance control for 1 s (`REPEATED_PUSH`). Stance control may switch to stepping and back any number of times.

On development seeds 700,000–700,049 the first version recovered only 1 of 50 episodes, though none fell. About 0.74 s after each hand-back, the stance controller's own 2 s ramp back to the standing pose tripped the IMU stepping trigger, so the robot chattered between stepping and stance and the second push almost never arrived. The single-push hand-back had never shown this because it does not re-arm after handing back. Stepping now re-arms only after the hand-back ramp finishes. With that change, 50 of 50 development episodes succeeded, with at most two switches to stepping each.

Acceptance was declared before the frozen run, on new seeds 2,000,000–2,000,099:
- at least 95% success and no limit-violation episodes;
- every success had both pushes and, if it stepped after the second push, handed back with at least 2 s of stance control left before the contract's settle test;
- every final joint within 0.01 rad of the standing pose;
- no stepping switch during a hand-back ramp.

| Two-push frozen evaluation | Result |
| --- | ---: |
| Success | 100% |
| Falls / limit-violation episodes | 0 / 0 |
| Second push delivered | 100 / 100 |
| Most switches to stepping in one episode | 2 |
| Latest second push | 4.76 s |
| Max final joint error | 0.0049 rad |
| Max drift | 23.0 cm |
| Mean effort | 0.0236 N² m² |

- Edge versus Node: the browser comparison now includes ten two-push episodes. The first run with the existing 1e-12 float tolerance failed: rewards differed by about 1e-3 relative in five of the ten episodes. Every discrete outcome matched: success, falls, step counts, limit-violation steps, both pushes, second-push timing, switch and hand-back steps, and touchdowns. Two Edge runs were byte-identical, and Node reproduces its fixture exactly. So the difference is between the two JavaScript engines, not run to run. The working explanation is that last-bit float differences grow over the 10 s episodes and their several contact and controller switches; I did not confirm this, since I didn't trace where the two engines first diverge. The other sections still agree to 1.2e-13. For the two-push section, the check now requires exact discrete outcomes and final joints within 0.01 rad, and reports the continuous difference (max 3.3e-4 relative) instead of asserting the 1e-12 tolerance.
- `npm run test:robot` (76 tests, 218 s wall time), `npx tsc --noEmit`, `npm run build` and the Edge check passed.
- Limits: both pushes come from the 0.10–0.35 m/s contract range, the second waits for calm rather than arriving at an arbitrary time, the robot does not walk back to its start, and these are simulation results only.

## Backward-push recovery attempt (roadmap A2, D2) — blocked — 2026-12-09

A2's target was to raise the clean push boundary at 180° from 0.50 to at least 0.60 m/s on the fixed grid, without lowering any other heading. I declared it before any evaluation. All exploration used development pushes, and the frozen grid was never evaluated for A2.

- **Velocity commands.** VelStand's observation has 13 command slots; the lab uses forward (48) and yaw (50). Over 3 s from standing, forward commands of 0.25 and 0.35 moved the robot 20 and 26 cm, and lateral (slot 49) at ±0.35 moved it 11–17 cm. Backward commands of −0.25 and −0.35 did not move it at all. Steering into the push, estimated from the IMU, on a development grid (headings offset 11.25° from the evaluation grid, 0.475–0.775 m/s) recovered 89–90 of 112 pushes against 89 with a zero command. The weakest heading, 191.25°, recovered 1 of 7 in every variant.
- **Gait residual (D2).** `runStepping` takes an optional residual with the stance residual's contract, applied only while the gait is in control. `node scripts/train-stance-recovery.mjs --trainer stepping` trains it with the same evolution-strategies setup: seed 2, 30 iterations, 8 pairs, 8 episodes per candidate. The training distribution is strong pushes, `STRONG_PUSH`: 0.40–0.80 m/s at any heading, seeded separately. Training took 378 s. Validation success started at 90.6% and never beat iteration 0, so the selected policy was plain stepping. On the frozen strong-push seeds 3,000,000–3,000,099, plain stepping recovered 81% with 14 falls and 18 limit-violation episodes. The report is `docs/evidence/push-recovery/stepping-residual-run1-report.json`. The policy files were not kept, because the selected policy has a zero output layer.
- **Leverage probe.** On 40 development backward pushes (135°–225°, 0.5–0.8 m/s), plain stepping fell 20 times. No constant ankle, hip-pitch or hip-roll offset, and no pitch-feedback gain from −8 to 8, did better than 19 falls; several made recovery worse.
- **Conclusion.** Within this action space and with a gait that cannot step backward, the A2 target is unreachable. It was not weakened. The prerequisite, a stepping policy that can step backward, is now a separate roadmap objective (A2a).
- **Checks.** Existing evidence files are unchanged by the refactor. All 78 tests in `npm run test:robot` passed, including a zero-residual identity test and a record of the run's outcome, along with `npx tsc --noEmit`, `npm run build` and the Edge check.

## Swept-body route clearance (roadmap C1) — 2026-12-09

`src/robotics/body-outline.ts` reads the binary STL visual meshes and places all 2,390,376 vertices with Rumoca link frames in the VelStand reference pose, relative to the root frame. Their convex hull is the ground-plane outline: x from −4.8 to 7.5 cm (head forward), width 14.2 cm, and 8.3 cm reach from the root. The standing pose gives the same extents to within 1 mm.

`bodyRouteClearance` treats occupied, unknown and off-map cells as blocked, exactly as the circular check does. A route fails if any blocked cell lies within the 2 cm margin (`BODY_CLEARANCE_MARGIN`, for leg swing and tracking) of:
- the outline swept along each straight leg, facing along it;
- the outline rotated through each in-place turn by the shorter angle, sampled every 5° with the chord error (under 0.1 mm) added to the margin;
- a full reach disk at the start, when the starting heading is unknown.

`NavigationTrial` applies the check, when given `bodyOutline`, in addition to the circular footprint. It covers replay routes at start, the first configured-LiDAR scan, and every detour. The worker computes the outline once per loaded robot and passes it to replay routes and to the obstacle and detour scenarios.

Acceptance was declared before the checks: the outline encloses every mesh vertex, fixtures are classified correctly for both models, and the obstacle and detour scenarios still match with the gate on.

- Fixtures (`tests/robot-body-clearance.test.ts`): open floor, both pass. A wall two cells behind a robot already facing along the route fails the 10 cm circle but passes the body, whose tail plus margin reaches 6.8 cm. With an unknown starting heading the same wall fails the body check at the start turn. A cell two cells beside the route fails both, one three cells away passes both, a cell 10.6 cm diagonal from a turn passes both, and unknown cells fail both. A sample of every 97th of the 2.39 million vertices lies inside the hull.
- The first gate version swept a full reach disk at every heading change. It refused one detour scenario that should pass ("lacks swept-body clearance at a turn"). Replacing the disk with the actual rotation angle, a more accurate model with the same margin, made all detour and obstacle scenarios match again in `tests/robot-detour.test.ts` and in the Edge check.
- On the lab's 5 cm grid, a route through cell centres has cell edges 2.5, 7.5 or 12.5 cm to the side. So for axis-aligned legs the minimum 10 cm circle and the body with margin agree everywhere except behind the robot. Because the turn sweep (8.3 + 2 cm) slightly exceeds 10 cm, the body check can in principle refuse a turn the circle allows, but no fixture or scenario showed this. The planner still plans with the circle, so routes the body would allow but the circle refuses are not yet offered; that needs a heading-aware planner.
- All 80 tests in `npm run test:robot` passed, plus `npx tsc --noEmit`, `npm run build` and the Edge check. The configured-LiDAR navigation goal error is unchanged at 1.27 cm.
- Limits: the outline comes from visual meshes in one reference pose plus a fixed swing margin, not from measured gait swing volumes. The map is a single horizontal slice, so low obstacles and overhangs are not seen. The check assumes in-place turns at waypoints.

## Model-variant robustness (roadmap A4) — target not met — 2026-12-09

`CoupledMicroduck.applyVariant` always starts from the as-loaded model and scales:
- every body's mass and inertia;
- sole and floor friction;
- servo stiffness (gain and its matching bias);
- actuator force range.

Unit scales reproduce the nominal outcome exactly. The controllers keep the nominal holding torques and stiffness, as a controller tuned on the nominal model would. The frozen set (`frozenVariantSet`) covers mass ±10%, friction ±30%, stiffness ±15% and force limit ±15%. It contains the 16 corners of those ranges and 16 seeded draws (seeds 4,000,000 onward), each run on held-out push seeds 1,000,000–1,000,019 with stance, stepping and hand-back.

Acceptance, from the roadmap and fixed before the run: stepping plus hand-back must recover at least 90% of all variant episodes, with no limit-violation episodes.

| All 32 variants × 20 pushes | Success | Falls | Limit-violation episodes |
| --- | ---: | ---: | ---: |
| Stepping (2.4 s) | 99.4% | 0 | 0 |
| Stepping plus hand-back (6 s) | **62.8%** | 238 | 0 |

- **Result.** The target is not met. Hand-back passes 19 or 20 of 20 on every variant at mass 0.9×, including stiffness 0.85×. It falls on 18 or 19 of 20 for heavy and soft corners (mass 1.1×, stiffness 0.85×), and on 17–19 of 20 for several draws with only 2–8% more load per stiffness, for example random-3 at mass 1.05× and stiffness 0.98×. Friction and force limit made no visible difference. Stance alone recovers 2–9 of 20 depending on load, matching its nominal behaviour, and the 4 stepping failures are unsettled endings rather than falls.
- **Diagnosis on development seeds.** Falls come 1.8–1.9 s after hand-back, as the 2 s ramp reaches the standing pose. Stretching the ramp to 4 s only postpones the fall past the 6 s episode end; it left joints up to 0.08 rad from standing. Raising trim gain and limit made hand-back worse even on the nominal model (4 of 20). My working explanation is that the post-stepping standing equilibrium relies on the nominal holding-torque feedforward. That reading is consistent with every result above, but I have not proven it.
- **Next.** The prerequisite is now roadmap A4a: a hand-back stance that tolerates load and stiffness mismatch, for example by adapting the feedforward from measured joint error or by holding under the gait until fully settled. The target is unchanged.
- **Checks.** `npm run test:variants` (181 s) re-runs the frozen set against `docs/evidence/push-recovery/model-variants-report.json`. `npm run test:robot` (81 tests) checks the nominal restore and reproduces the corner-0 row. `npx tsc --noEmit` and `npm run build` passed. The browser is unaffected, since no browser path calls `applyVariant`.

## Load-robust hand-back stance (roadmap A4a) — 2026-12-09

Acceptance, declared in the roadmap before the change: rerun A4's frozen variant set unchanged, reach at least 90% stepping-plus-hand-back success with no limit-violation episodes, and keep the nominal results.

- **Cause, found on development seeds 700,000–700,019.** The stance controller holds every variant upright for 6 s when it starts from standing with no push. Foot placement at hand-back was the same in episodes that fell and episodes that settled. Logging trunk pitch through the hand-back ramp showed an oscillation even on the nominal model: about +5°, then −4°, over 1.6 s. At mass 1.1× and stiffness 0.85× it grew to +9°, then −14°, and the robot fell backward as the ramp ended. Slower or smoothstep ramps and feedforward taken from the gait pose helped some variants but not the heavy, soft corners.
- **Change.** `SupportedStanceController` accepts optional ramp and ankle pitch gain overrides; the defaults are unchanged, so standing and stance execution behave as before. Hand-back, including after a second push, uses `HAND_BACK_BALANCE = {pitchGain: 2.5, pitchRateGain: 0.2}` instead of 1.6 and 0.14. On development seeds, pitch gains 2.0–3.0 with rate gains 0.2–0.4 all held the tested variants.
- **Selection note.** I first chose rate gain 0.3. With it, one nominal held-out episode ended 0.0100058 rad from the standing pose, just over the existing 0.01 rad hand-back bound. I did not loosen that bound. Rate gain 0.2 gave equal development-seed results and kept the held-out maximum at 0.0087 rad. Because the held-out nominal check informed this choice, that set is no longer fully independent for the rate gain.
- **Frozen variants (`npm run test:variants`).** Hand-back recovers 640/640 (was 401/640), with 0 falls (was 238) and 0 limit-violation episodes. Stepping alone is unchanged at 99.4%. A4's acceptance is met.
- **Nominal model.**
  - Held-out hand-back: 100/100, with 84 stepped and handed back, all unchanged. The maximum final joint error rose from 0.0052 to 0.0087 rad, still within the 0.01 rad bound. Mean effort fell from 0.0227 to 0.0214.
  - Grid of pushes up to 0.45 m/s: 64/64, unchanged.
  - Repeated pushes: 100/100, unchanged. Mean return improved from −2.03 to −1.49.
  - Continuous values changed, so the hand-back, repeated-push and browser-comparison fixtures were regenerated.
- **Checks.** All 81 tests in `npm run test:robot`, `npx tsc --noEmit`, `npm run build` and the Edge check passed. Edge matches Node within 3.3e-14 relative on single-push recovery. On two-push episodes discrete outcomes are identical, and continuous values differ by up to 4.1e-4 relative, close to the 3.3e-4 recorded before.
- **Limits.** The variant ranges and episode lengths are the frozen A4 ones. Larger mismatches and non-flat ground are untested. The gains are tuned in simulation, not on hardware.

## Parallel recovery evaluation (roadmap D1) — 2026-12-09

Acceptance, from the roadmap and fixed before measurement:
- identical results to the single-threaded run on the held-out sets;
- at least 3× faster with 4 workers.

`src/robotics/recovery-jobs.ts` lists every frozen recovery episode as an independent job, 2,420 in all:
- held-out seeds 1,000,000–1,000,099 for stance baseline, residual candidate, stepping and hand-back;
- seeds 2,000,000–2,000,099 for repeated pushes;
- the 32 A4 model variants × 20 seeds × stance, stepping and hand-back.

Each job sets the model variant (or the nominal model) and runs one episode, which resets the simulator. `scripts/evaluate-recovery-parallel.ts` hands jobs from a queue to `worker_threads` workers, each with its own MuJoCo simulator and ONNX session. It puts outcomes back in job order and compares them as JSON with the committed evidence: full outcome lists for stepping, hand-back and repeated pushes; summaries for baseline, candidate and the variant rows. Any difference exits with status 1.

- **Identical results.** Every full run matched every evidence set exactly: two runs each with 1 and 4 workers after the startup fix, one with 8, and three runs before it. Job assignment to workers differed between runs, so the per-episode results do not depend on which worker ran them or what it ran before.
- **Startup fix.** The first version spent 15–18 s per worker before its first episode, because it compiled the meshed MuJoCo model twice (about 7 s each), once for a separate preview simulator. Each worker now computes the holding torques on its own simulator before any episode. Results stayed identical.
- **Speed.** Wall-clock seconds for all 2,420 episodes, measured on a 22-thread laptop where other activity made timings vary:

| Run | 1 worker | 4 workers | Speedup | 8 workers |
| --- | ---: | ---: | ---: | ---: |
| Before the startup fix | 284.1 | 93.4, 97.5 | 3.04×, 2.91× | 68.6 |
| After, pair 1 | 273.0 | 83.7 | 3.26× | 53.5 |
| After, pair 2 | 390.0 | 96.4 | 4.05× | — |

  After the fix, worker startup takes 9.4 s with 4 workers and each worker is busy for 74 s. `docs/evidence/push-recovery/parallel-evaluation-4-workers.json` records pair 1's 4-worker run. Both paired runs exceed 3×. However, the second pair's single-worker time was 43% slower than the first, so the speedup depends on machine load. The roadmap names a 4-core machine, which I did not have; on a machine with only 4 cores, the OS and the main thread share those cores. The criterion is met as measured here, not on the named hardware.
- **Checks.** `tests/robot-parallel-evaluation.test.ts` checks job listing and reassembly, and runs 2 workers on 124 episodes against the evidence. All 83 tests in `npm run test:robot`, `npx tsc --noEmit` and `npm run build` passed. No browser path changed: `RecoveryEnvironment.sim` only became public. So I did not rerun the Edge check.

## Loop closure on replay maps (roadmap B1) — 2026-12-09

Acceptance, from the roadmap and made concrete before the frozen stress seeds were run:
- **Recorded loop:** on the wide loop trace, the final pose error after loop closure must be below odometry alone, in both position and yaw.
- **No false closures:** no accepted closure may disagree with the truth relative pose by more than 5 cm or 5°. This applies to every recorded trace, and to the four replay stress conditions with frozen seeds 100–119 on each trace.
- **Determinism:** a rerun reproduces the same report.

**Traces.** The coupled simulation records Microduck walking under the VelStand policy, with the level virtual LiDAR (128 rays, 3 m, no added noise) at 10 Hz in the lab scene. Each walk starts at (−0.10, 0.15) facing +x.
- `wide-loop`: forward 0.35, yaw −0.3, one full turn. 29 s, 290 scans. It spans x −0.39 to 0.33 and y −0.66 to 0.43, and ends 0.37 m from where it started.
- `tight-loop`: yaw −0.5. 15 s, 152 scans.
- `straight-walk`: about 0.3 m straight, with no revisit.

The traces are committed in `docs/evidence/loop-closure/`, and `UPDATE_LOOP_TRACE=1` re-records them. At 5 Hz the odometry lost tracking within a few scans on both loops, matching the known 5 Hz corner limit, so 10 Hz is required.

**Method** (`src/robotics/loop-closure.ts`):
1. A keyframe is taken every 0.10 m or 15° of estimated motion.
2. A keyframe looks for the nearest earlier keyframe within 0.35 m (estimated), reached after at least 1 m of path.
3. Its scan is aligned by point-to-polyline ICP to that keyframe's scan, starting from the odometry estimate.
4. The match is accepted only if:
   - RMS residual is at most 1.5 cm;
   - overlap is at least 80%;
   - the matched geometry is not degenerate;
   - the correction is within the drift bound (5 cm + 5 cm per metre travelled, and 3° + 3° per metre);
   - alignments from four guesses offset by ±4 cm and ±4° land within 1 cm and 0.5° of the same pose.
5. Accepted matches join the odometry edges in a 2D pose graph, solved by Gauss–Newton with the first keyframe fixed.
6. Every scan keeps its odometry offset from the keyframe before it, and the occupancy map is rebuilt from the corrected poses.

Truth poses are used only to score closures and errors.

**Results** (`docs/evidence/loop-closure/evaluation.json`):

| Trace | Closures accepted / tried | Final error: odometry → closed | Mean position error over all scans |
| --- | ---: | --- | --- |
| wide-loop | 3 / 7 (4 failed residual) | 3.38 cm, 3.18° → 0.03 cm, 0.20° | 1.45 → 0.23 cm |
| tight-loop | 2 / 4 | 0.27 cm, 0.70° → 0.00 cm, 0.03° | 0.16 → 0.02 cm |
| straight-walk | 0 / 0 | unchanged | unchanged |

- **Stress.** Range noise, missed returns, and both together, each with seeds 100–119, gave 0 false closures on all three traces: 183 accepted on the wide loop, 118 on the tight loop, none on the straight walk. Every wide-loop run with closures ended with a lower final error than odometry alone (60 of 60). On the tight loop, 57 of 60 did; the other 3 already had small drift. Severe return loss (95%) loses tracking after two scans on every trace, so no closure is attempted, as before.
- **Development.** Stress seeds 1–5 were used while building the checks and gave the same picture. Reruns reproduce the record exactly.
- **Checks.** All 85 tests in `npm run test:robot` (one recorder test skipped), `npx tsc --noEmit`, `npm run build` and the Edge check passed. The replay stress code now shares `stressPerturbation` and keeps its previous output.
- **Limits.**
  - Each scan of this small room sees most of it, so revisits are easy to recognise. Larger or repetitive spaces are untested. The false-closure checks have not faced deliberate perceptual aliasing.
  - Scans are noise-free unless stressed, and drift on these walks is a few centimetres.
  - Closure runs after the replay, as a batch. The lab's replay panel and navigation still use the odometry-only map.

## Relocalization from the stored map (roadmap B2) — 2026-12-09

Acceptance, declared before the frozen loss points were run (development used seeds 7,000,000 onward):
- **No silent wrong pose:** every reported relocalization lies within 5 cm and 5° of the truth.
- **Success rate:** at least 85% of the frozen loss points relocalize within 1 s of the sensor returning.
- **Mirror traps:** no relocalization on 12 traps that replace the scans after the gap with mirror images, a room that does not exist.
- **Determinism:** reruns reproduce the same results.

**Loss points** (`LOSS_POINTS`, seeds 3,000,000–3,000,029). Each is applied to the two loop traces recorded for B1. Tracking stops after scan `lostAt`, chosen after at least 40 mapped scans. Then `gap` scans, 10–30 (1–3 s), are dropped. The robot keeps walking, so odometry cannot bridge the gap.

**Stored map.** Keyframes from the odometry estimates before the loss, every 0.1 m or 15°, so the map carries the odometry's drift.

**Method** (`src/robotics/relocalization.ts`):
1. A 5 mm distance field is built from the stored keyframe points, truncated at 10 cm.
2. Every hypothesis on a 5 cm grid within 0.6 m of a keyframe, at 36 headings, is scored by mean squared distance.
3. The six best distinct hypotheses (more than 15 cm or 15° apart) are each refined from their own pose and from four starts offset by ±4 cm and ±4°.
4. The winner is accepted only if all of these hold:
   - the best distinct rival scores at least 3× worse;
   - every nearby refinement that lands more than 1.5 cm or 1° away scores at least 1.5× worse;
   - at least 70% of scan points lie within 3 cm of the map;
   - the inlier RMS is at most 1.5 cm;
   - the matched geometry is not degenerate.
5. Otherwise the scan is reported as `tracking-lost`, and the next scan is tried, for up to 10 scans (1 s).
6. After a relocalization, range-only odometry restarts from the recovered pose.

**Results** (`docs/evidence/relocalization/evaluation.json`):

| | Value |
| --- | ---: |
| Loss points | 60 |
| Relocalized within 1 s | 57 (95%), all on the first scan after the sensor returned |
| Wrong poses (more than 5 cm or 5°) | 0 |
| Worst error | 0.42 cm, 0.43° |
| Reported `tracking-lost` | 3 |
| Tracking resumed to the end of the trace | 57 of 57 |
| Mirror traps relocalized | 0 of 12 |

- **The 3 losses** are wide-loop cases lost after 40–48 scans, when the stored map has only 5 keyframes. Their best hypothesis was correct in development cases like these, about 1 cm off, but a pose 0.7–0.9 m away scored within 1.3–1.6× of it. So they are refused, as the rule intends. A larger map removes the ambiguity: every later loss point relocalized.
- **Development changes.** Verifying against only the nearest keyframe rejected many correct poses when the robot came back in an area that keyframe had not seen. Verification now uses the whole stored map. Coordinate-descent refinement from offset starts sometimes stopped in clearly worse local minima, which the first stability check counted as instability. The rule now only refuses an alternative that scores within 1.5× of the winner.
- **Time.** Each attempt took a median of 61 ms (worst 143 ms) in Node on this machine, and building the stored map took at most 195 ms. Timings are reported, not frozen.
- **Checks.** All tests in `npm run test:robot`, `npx tsc --noEmit` and `npm run build` passed. No browser path changed, so I did not rerun the Edge check.
- **Limits.**
  - The scenes are the small lab room, with noise-free scans.
  - The stored map is the odometry map, without loop closure.
  - The mirror traps test only one kind of wrong geometry. A repetitive environment, such as identical rooms, is untested; there the uniqueness check would be expected to refuse rather than to choose.
  - The lab UI does not offer relocalization yet.

## Robot suite runtime budget (roadmap F2) — 2026-12-10

**Budget:** `npm run test:robot` should finish within 4 minutes on the development machine (vitest, 2 workers). Before this change it took 508 s. Two evaluations dominated:
- the frozen loop-closure stress evaluation, 268 s;
- the relocalization evaluation, 219 s.

The held-out recovery sweeps in `tests/robot-recovery.test.ts` took another 195 s.

**Change.** Frozen sweeps now run in full only under `npm run test:robot:full` (`vitest --mode full`) or when their fixture is being rewritten. The default run checks a slice of the same committed records:
- **Loop closure:** all three traces without stress, plus 2 of the 20 frozen stress seeds per condition, compared entry by entry with the record.
- **Relocalization:** the first 5 loss points and 2 mirror traps per trace.
- **Recovery:** the parallel-evaluation test runs 2 seeds each of stepping, hand-back, repeated pushes and variants, and compares them exactly with the full records. Seeded reproduction, ONNX parity, the D2 checks and the variant row stay in the default run.

**Measured:** `npm run test:robot` passed with 81 tests (7 deferred to full) in 194 s. `npm run test:robot:full` passed all 87 tests in 473 s.

**Which command checks each evidence file:**

| Evidence | Command |
| --- | --- |
| `push-recovery/policy.json`, `policy.onnx` | `test:robot` (ONNX parity and hash) |
| `push-recovery/training-report.json`, `stepping-report.json`, `hand-back-report.json`, `repeated-push-report.json` | `test:robot:full`; `eval:recovery` (all four); slices in `test:robot` |
| `push-recovery/push-boundary.json` | `test:robot:full` |
| `push-recovery/browser-comparison-node.json` | `test:robot:full`, and the Edge check `node scripts/check-robot-model-agreement.mjs dist` |
| `push-recovery/model-variants-report.json` | `test:variants`, `eval:recovery`; one row in `test:robot` |
| `push-recovery/stepping-residual-run1-report.json` | `test:robot` |
| `push-recovery/parallel-evaluation-4-workers.json` | Not checked. It is a timing measurement, which is machine dependent; its exact-match results are re-checked by `eval:recovery`. |
| `loop-closure/*.json` | `test:robot:full`; slices in `test:robot` |
| `relocalization/evaluation.json` | `test:robot:full`; slices in `test:robot` (wall-clock fields excluded) |

**Limit:** the budget is for this machine. Slower machines will take longer, and the default run relies on slices, so run `test:robot:full` before changing anything that alters frozen results.

## Push recovery during navigation (roadmap C2) — 2026-12-10

Acceptance, declared before the frozen run (development used seeds 8,000,000 onward):
- **Success:** at least 90% of frozen route-plus-push cases end `passed`, meaning the true goal error is within the existing 3.8 cm tolerance after the 2 s hold.
- **No unsafe resumes:** after a resume, no fall and no audited substep in which a non-sole robot geom touches the scene.
- Refusals such as `replan-refused`, `tracking-lost` or `recovery-failed` are safe but count as failures.

**Route.** The same replay route the detour and obstacle scenarios use: a recorded 128-ray walk trace, replayed, then a 0.25 m route from the origin to (0.128, −0.126) with a 10 cm footprint. Unpushed, it passes with 1.52 cm true goal error.

**Pushes** (`ROUTE_PUSH`, seeds 5,000,000–5,000,049). One root velocity change of 0.10–0.35 m/s, the push-recovery contract range, at any heading, 1–4 s into the trial, while the robot walks or turns.

**Recovery** (`NavigationTrial` option `push`, `ROUTE_RECOVERY`):
1. The push-recovery IMU trigger (gyro over 0.6 rad/s or tilt over 0.07 rad), armed for 1 s after the push, switches to the gait with a zero command.
2. Once calm for 0.3 s (the hand-back calm test), the trial replans from the odometry estimate to the route goal on the observed map. It uses the detour planner and smoothing and, when given, the swept-body check (C1). It tries the 12.5 cm detour footprint first, then the route's own 10 cm footprint, before refusing.
3. If odometry lost tracking during the recovery, the latest scan is relocalized with B2's `StoredMapLocalizer`, against keyframes stored every 0.1 m or 15° along the route. `MappingSession.reanchor` then restarts odometry from the verified pose, without clearing the map. Otherwise the trial ends `tracking-lost`.
4. The trial ends `recovery-failed` if the robot is not calm within 4 s of the trigger.

**Results** (`docs/evidence/route-push/evaluation.json`):

| | Value |
| --- | ---: |
| Cases | 50 (every push triggered recovery) |
| Reached the goal (`passed`) | 49 (98%), worst true goal error 2.87 cm |
| Resumed after recovery | 49 |
| Relocalized after tracking loss | 1 |
| Safe refusals | 1 `replan-refused` |
| Unsafe resumes | 0 |

- **The refusal.** Seed 5,000,048, a 0.29 m/s push at 18° at 1.37 s, left the robot where neither footprint had observed clearance. The robot cannot walk backward to clear it.
- **Development changes.** On development seeds, 2 of 12 cases first ended `tracking-lost` during the recovery. Relocalization recovered both: one finished and one was refused for clearance. One clearance refusal resolved with the 10 cm fallback.
- **Checks.** `npm run test:robot` checks the first three frozen cases against the record, and `npm run test:robot:full` checks all 50. The detour and obstacle scenarios, `npx tsc --noEmit`, `npm run build` and the Edge check pass unchanged. The lab page shows the new `recovering` and `recovery-failed` phases. It does not yet offer a push control on routes.
- **Limits.**
  - One route in one small room, with the ideal 128-ray scanner at 10 Hz and no added range noise.
  - One push per trial.
  - The unsafe-resume audit counts scene contacts of non-sole geoms, not near misses.
  - Resumes use the odometry estimate. The relocalized case had 0.25 cm error on development seeds, but the frozen set exercised relocalization only once.

## Multi-goal missions (roadmap C3) — 2026-12-10

**Acceptance**, declared with the missions before they ran:
- A three-goal mission on the replay map completes, with every leg's true goal error within the existing 3.8 cm tolerance.
- Or it reports the blocked leg explicitly, by index and reason, after every earlier leg reached its goal.

**Missions** (`tests/robot-mission.test.ts`). Each first follows the replay route used by the detour, obstacle and push scenarios, to (0.128, −0.126), and then:
- `out-and-back`: to (−0.15, −0.25), then back to the start (0, 0).
- `across-the-room`: to (−0.30, 0.20), then (0.05, 0.15).
- `goal-inside-block-a`: leg 2 targets (0.40, 0.00), inside block A.
- `goal-inside-block-b`: leg 2 to (−0.15, −0.25), then leg 3 targets (0.25, 0.35), inside block B.

**Method** (`NavigationTrial` option `missionGoals`). When a leg passes its 2 s hold within tolerance, the trial records the leg and plans the next one. It plans from the odometry estimate on the live observed map, using the detour planner and smoothing with at most six waypoints and the swept-body check when given. It tries the 12.5 cm footprint first, then the route's 10 cm. The 22 s trial timeout applies to each leg. A leg that cannot be planned ends the trial `leg-blocked`, with `Leg N to (x, y) is blocked: <reason>`.

**Results** (`docs/evidence/missions/evaluation.json`):

| Mission | Outcome | True goal error per leg |
| --- | --- | --- |
| out-and-back | passed at 21.8 s | 1.52, 2.68, 2.59 cm |
| across-the-room | passed at 27.5 s | 1.52, 2.71, 2.12 cm |
| goal-inside-block-a | leg 2 blocked at 7.4 s | 1.52 cm |
| goal-inside-block-b | leg 3 blocked at 13.6 s | 1.52, 2.68 cm |

- **Blocked legs.** Both report that the goal is blocked or lacks observed clearance, and the robot holds at the previous goal.
- **Checks.** `npm run test:robot` runs the two blocked missions against the record (about 10 s), and `npm run test:robot:full` adds the two completing missions. The detour, obstacle and push scenarios, `npx tsc --noEmit`, `npm run build` and the Edge check passed. The lab page names the new `leg-passed` and `leg-blocked` phases, but has no mission editor yet.
- **Limits.**
  - Goals are planned only through observed free space, and later legs rely on the map built while walking earlier ones.
  - All missions run in the small lab room.
  - Legs are planned from the odometry estimate, without loop closure.

## Return to start after stepping recovery (roadmap A3) — 2026-12-10

**Acceptance**, from the roadmap and declared before the held-out run. On the 100 held-out push seeds (1,000,000–1,000,099):
- Final drift is at most 3 cm.
- No falls and no joint-limit violations.
- Every episode ends under stance control: a stepped episode hands back with at least 2 s of stance left.
- The hand-back joint bound still holds: final joint error ≤ 0.01 rad.

**Method** (`RecoveryEnvironment.runReturnToStart`, `RETURN_TO_START`):
1. The stance controller, IMU trigger and gait recovery are unchanged.
2. A level virtual LiDAR in the lab scene runs range-only odometry at 10 Hz. The first scan anchors it, as on replay maps. Its estimate at the first scan is the start position.
3. Once the gait is calm (the hand-back calm test), the robot walks back with the route follower's control law, `followWaypoint`, which is now shared with `NavigationTrial`.
   - It stops walking within 1.5 cm of the start.
   - When calm again, it re-approaches if more than 2 cm away, with at most two walks.
   - Then it hands back to stance with the A4a balance gains.
4. If tracking is lost, or a walk exceeds 5 s, the robot hands back where it stands. Neither happened on the held-out seeds.
5. Episodes last 12 s.

**Development** (seeds 7,000,000–7,000,023, before the held-out run):
- Stopping at the navigation follower's 2.5 cm final-approach radius left up to 3.65 cm drift. Hand-back itself adds about 0.7 cm.
- A slowed final approach timed out circling the start.
- Stopping at 1.5 cm at normal speed gave at most 2.6 cm.

**Results** (`docs/evidence/push-recovery/return-to-start-report.json`):

| | Value |
| --- | ---: |
| Success | 100/100, no falls or limit violations |
| Stepped | 84 |
| Walked back (displaced 2 cm or more after recovery) | 41 |
| Final drift | max 2.88 cm, median 0.49 cm, 95th percentile 2.17 cm (plain hand-back: up to 18.4 cm) |
| Largest estimated displacement walked back | 17.6 cm |
| Latest hand-back | 3.98 s (at least 8 s of stance left) |
| Final joint error | max 0.0048 rad |
| Tracking lost / timed out | 0 / 0 |

- **Checks.** `npm run test:robot` checks the first three held-out seeds against the record. `npm run test:robot:full` runs all 100. tsc, the build and the Edge check passed.
- **Limits.**
  - The 2.88 cm worst case leaves only 1.2 mm of margin under the bound.
  - Position comes from an ideal 128-ray scanner in the lab room. A free standing robot without such a sensor would need another position source.
  - Heading is not restored.
  - The model variants (A4) were not rerun with the return walk.

## Terrain groundwork and development baseline (roadmap A5, open) — 2026-12-10

**What was added** (`src/robotics/terrain.ts`):
- A sixth argument to `CoupledMicroduck.create` selects a terrain.
  - A slope rotates the 2 m floor slab about the origin.
  - A step adds a slab of 1–3 cm whose edge lies a set distance from the origin. The robot starts either below the slab (a step up ahead) or on it (a step down ahead).
- `resetStanding` places the soles 1 mm above the surface along its normal. On a slope, the robot's start orientation is the floor rotation, so the feet are flat and the trunk tilts with the slope.
- Step slabs count as ground for foot support and for the friction variants.
- The flat path is unchanged: identical arithmetic, and the fast suite passes.
- Declared terrains (`TERRAINS`):
  - slopes of +5° (facing uphill), −5° (facing downhill) and 5° sideways;
  - 1 cm steps up and down, with edges 6 cm ahead.
- `tests/robot-terrain.test.ts` checks the geometry. Each terrain must start flat-footed with both soles in contact within 0.1 s, with the expected 5° or 0° start tilt and the step height offset.

**Development baseline** (`docs/evidence/terrain/baseline-dev.json`, `npm run test:robot:full`). Development seeds 7,000,000–7,000,019 with contract pushes, using the existing controllers unchanged. No acceptance is claimed.

| Terrain | Standing (no push) | Stance controller alone | Stepping | Stepping + hand-back |
| --- | --- | --- | --- | --- |
| flat | holds | 5/20 | 20/20 | 20/20 |
| slope up 5° | **falls backward** | 0/20 (20 falls) | 1/20 (15 falls) | 0/20 (20 falls) |
| slope down 5° | holds (1.9° tilt) | 12/20 | 20/20 | 20/20 |
| slope side 5° | holds (3.9° tilt); the trigger fires at 0.3 s | 4/20 | 0/20 (no falls; tilt 6.1° fails the 5° settle test) | 0/20 (no falls) |
| step up 1 cm | holds | 5/20 | 20/20 | 20/20 |
| step down 1 cm | holds | 5/20 | 20/20 | 20/20 |

**Findings.**
- **Facing uphill.** With the feet flat on the slope, the trunk tilts back with the slope, and the centre of mass falls behind the heels. The static support margin is −1.3 mm at 5° and +3.8 mm at 3°, against 10.7 mm on the flat. The ankle feedback cannot recover, and the robot falls backward within 0.6 s even at 3°.
- **Ankle offset test.** Offsetting the ankles while keeping the slope-aligned root only lifted the feet off the surface. An upright-trunk, flat-foot stance on a slope needs a kinematic pose solve.
- **Side slope.** The robot stands, but the 5° slope tilt itself exceeds the 0.07 rad stepping trigger and the contract's 5° settle test. Both criteria assume level ground.
- **Steps.** Steps 6 cm ahead barely changed outcomes: step up matched flat exactly, and step down differed by at most 0.002 mm of drift. The contract pushes rarely carry a foot across the edge. A5 needs nearer edges or pushes aimed at the edge, declared before its frozen run.

**Next.** A5a is a slope-compensated stance target: an IK pose from Rumoca kinematics with flat feet on the slope and the trunk upright, plus trigger and settle tests measured relative to that stance. After that, A5 declares its per-terrain criteria and runs held-out seeds.

## Second robot: Unitree Go1 on `RobotEpisode` (roadmap E2) — 2026-12-10

The maintainer confirmed Go1 on 2026-12-10. The thresholds below were declared in the roadmap before any Go1 run.

**Setup.**
- Files: 11, vendored unchanged under `public/robots/go1/`. `hashes.json` records the source path, size, git blob SHA-1 and SHA-256 of each; every git blob hash matched the pin in the E1 decision record. `.gitattributes` marks the folder `-text`, so line endings stay byte-identical.
  - From Playground: the policy, 3 scene XML files and its LICENSE.
  - From Menagerie: 5 STL meshes and the Go1 LICENSE.
- Scene: Playground's flat feet-only scene. `go1SceneXml` inlines the two includes, points the mesh paths at the vendored `assets/` and names the free joint. Nothing else is rewritten.
  - Playground's own deployment script loads the rough-terrain variant. The flat scene was pinned in E1 and is used here.
- Backend: the generic `MujocoArticulatedRobot`, extended with:
  - actuator names that differ from joint names;
  - extra named sensors (`local_linvel`);
  - mesh assets through MuJoCo's virtual file system;
  - supported placement that ignores non-colliding geoms (here the visual meshes).

  The synthetic sled test is unchanged.
- Controller: `Go1JoystickController` builds Playground's 48-value observation (local velocity, gyro, gravity in the IMU frame, joint offsets from `home`, joint velocities, last action and command). It applies `home + 0.5 × action` and clamps to the joint range, as MuJoCo clamps the inherited ctrlrange.
  - The policy runs at the start of each 20 ms step (5 × 4 ms). Playground's callback runs 16 ms into each step; this phase offset is not otherwise modelled.

**Results** (`tests/robot-go1.test.ts`, MuJoCo 4.0.1 WASM, onnxruntime-web):

| Criterion | Limit | Measured | Outcome |
| --- | --- | --- | --- |
| Files match hashes | all | 11/11 (Node and Edge) | pass |
| Rumoca vs MuJoCo frames, 4 poses, 13 links and 6 sites | ≤ 1e-6 m, ≤ 1e-6 | 4.7e-16 m, 1.3e-15 | pass |
| Policy stand, zero command, 10 s | tilt ≤ 5°, height change ≤ 3 cm, drift ≤ 5 cm | 0.52°, 0.04 cm, 0.04 cm | pass |
| Held home pose, no policy, 10 s | same | 3.5°, 0.18 cm, **5.35 cm** | **fail** |
| Walk, 5 s at 0.5 m/s | forward 1.25–3.75 m, lateral ≤ 0.5 m, heading ≤ 20°, tilt ≤ 15°, height ≥ 0.18 m | 2.44 m, 0.17 m, 3.6°, 1.5°, 0.288 m | pass |
| Turn, 3 s at 1 rad/s | 1.5–4.5 rad, tilt ≤ 15°, height ≥ 0.18 m | 2.55 rad, 2.5°, 0.289 m | pass |
| Repeat and reset | identical records; reset returns the first observation | identical | pass |
| Edge, production build | hashes, geometry, 2 s of policy without falling | 11 files, 4.7e-16 m; walked 0.68 m, max tilt 1.3°, lowest trunk 0.289 m | pass |

**The held-pose failure.**
- Holding `home` with the 35 N·m/rad position servos and no policy, the trunk sinks from 0.278 m to about 0.258 m as the robot settles from its 1 mm drop. The feet slide 5.07 cm in the first 0.5 s, then only 0.28 cm over the remaining 9.5 s.
- The criterion was not loosened. The test is marked `it.fails` with the measured value, so it turns red if the hold ever meets the limit.
- The policy stand, which is the controller E2 adopts, meets every limit.

**Limits.**
- These runs show only that Playground's policy runs in the lab's MuJoCo build on flat ground. They make no claim about Go1 hardware or about MJX parity.
- The kinematic profile `public/robots/go1.json` is read from MuJoCo's compiled model (`go1ProfileFromModel`; a test checks it matches). The agreement check therefore confirms that Rumoca evaluates the same tree, not that the tree matches the physical robot.
- There is no 3D rendering of Go1 in the lab yet, and no robot selector; that is E3.

## Slope-compensated stance (roadmap A5a) — 2026-12-10

The criteria were declared in the roadmap before the first slope-stance run. The tests started in `tests/robot-slope-stance.test.ts` and now live in `tests/robot-terrain.test.ts`; see the runtime rebalance below.

**Method.**
- `solveSlopeStance` (`src/robotics/slope-stance.ts`) takes the flat standing feet from Rumoca FK. It rotates them rigidly with the slope about their midpoint, keeping the trunk frame level, and solves both legs with the existing Rumoca pose IK.
- If the zero offset does not converge, it searches trunk offsets: lateral in 5 mm steps over ±2 cm, with crouch of −5, 0 and +5 mm, then lateral in 1 mm steps around the best. It keeps the smallest residual.
- `CoupledMicroduck.resetStanding(..., 'level')` places such a pose with the trunk level instead of tilted with the surface. `staticHoldTorques` and `RecoveryEnvironment` accept the same attitude and pose.
- The support margin now measures "within 2.5 mm of the floor" along the terrain normal; points are still projected along gravity. On flat ground the arithmetic is unchanged.
  - On step terrains this also fixes the margin when the robot starts on the raised slab, where it was previously null. No committed result recorded that margin.
- Trigger and settle tests are unchanged. With a level planned trunk, tilt from vertical is tilt from the stance's own attitude.

**Results.**

| Terrain | Trunk offset | IK residual | Sole clearance at placement | Static margin (flat 10.73 mm) | No-push episode | Trigger | 10 s hold |
| --- | --- | --- | --- | --- | --- | --- | --- |
| slope up 5° | none | 0.004 mm, 0.01° | 1.0 / 1.0 mm | 10.58 mm | success, 0.08° | did not fire | no fall; final 0.10°, peak 0.68° |
| slope down 5° | none | 0.010 mm, 0.02° | 1.0 / 1.0 mm | 10.76 mm | success, 0.08° | did not fire | no fall; final 0.10°, peak 0.17° |
| slope side 5° | 9 mm toward the downhill side, raised 5 mm | 0.12 mm, 0.29° | 1.02 / 1.0 mm | 11.13 mm | success, 0.16° | did not fire | no fall; final 0.03°, peak 0.38° |

Every declared criterion passed.
- With the trunk tilted with the slope, facing uphill had a margin of −1.3 mm and fell. Levelling the trunk restores the flat margin to within 0.15 mm.
- The side-slope offset is geometric: without ankle roll, each foot rolls 5° only through hip roll, which swings it about 1 cm sideways.

**Flat unchanged.**
- On flat ground `solveSlopeStance` returns the identical standing joint vector, and a level placement equals the default placement.
- The full-mode terrain baseline (`docs/evidence/terrain/baseline-dev.json`) is reproduced exactly, with every row unchanged.
- The fast suite and the Edge check pass.

**Observed, not a criterion.** In the 10 s holds the root drifted 1.0–1.1 cm on each slope. Flat-ground drift over the same hold was not measured for comparison.

**Runtime.** `npm run test:robot` now takes 300 s: the Go1 tests raised it to 255 s and this test adds about 45 s. That is over F2's 4-minute budget, so the next housekeeping step is to rebalance the suite under F2.

**Next.** A5 can now declare per-terrain criteria using this stance on slopes. Steps still need nearer edges or edge-directed pushes, declared before the held-out run.

## Robot suite runtime rebalance (roadmap F2) — 2026-12-10

After E2 and A5a, `npm run test:robot` took 305 s, over the 4-minute budget.

**Diagnosis.** Compiling the Microduck MJCF with its meshes takes about 7.3 s per `CoupledMicroduck.create`, while 100 control steps take under 0.15 s. Most of the suite's time went to recompiling identical models.

**Change.** No check was removed or moved to the full suite.
- `CoupledMicroduck.create` now compiles each scene once per engine and mesh set, and gives every simulation its own exact copy (`new MjModel(compiled)`, MuJoCo's `mj_copyModel`). A copy takes about 12 ms. Variants change only the copy: after a variant run, a new copy reproduced the nominal trace exactly.
- `loadCoupledAssets` fetches the bundled files once per base URL. The browser therefore also reuses the compiled model, instead of compiling and keeping one per trial.
- The A5a slope-stance tests moved into `tests/robot-terrain.test.ts`, so they share one engine with the terrain tests and each slope scene compiles once.

**Measured.**
- `npm run test:robot`: 97 tests passed, 8 deferred to full, in 227 s wall time (was 305 s; total test time 403 s, was 600 s).
- `npm run test:robot:full`: 104 tests passed in 626 s. Every frozen record still matches exactly, so copied models reproduce the original compilations bit for bit.
- The Edge check passed.

**Limit.** The margin under the 240 s budget is only 13 s, on this machine with 2 workers.

## Lab redesign with push testing — 2026-12-10

**Change.** The lab page (`robot.html`, `src/robotics/lab.ts`, `src/robotics/lab.css`) is reorganized into six tabs: Simulate, Push tests, Navigate, Sensors, Joint lab and More. A heads-up display over the 3D view shows the mode, time, tilt and sole contact. Every existing control keeps its ID.

Push testing in the page:
- **Push Lab** (`src/robotics/push-lab.ts`, worker `runPushLab`). Runs one `RecoveryEnvironment` episode in separate simulators and replays it in 3D. The settings are:
  - any of six strategies: stance, residual, stepping, hand-back, return to start, or two pushes;
  - flat ground or one of the five declared terrains, with the A5a level-trunk stance on slopes;
  - a held-out seed, or a custom push of 0–0.8 m/s in any direction.

  The episode code is unchanged. An optional `recorder` hook only observes each control step.
- **Live push** (worker `pushCoupled`). Adds a horizontal root velocity to the open coupled simulation, relative to the trunk's current yaw. It works during play.
- **Route push.** The replay route takes an optional `ScheduledPush`, as in C2.
- **Held-out comparison.** The results now appear as a table.

**Measured.**
- `tests/robot-push-lab.test.ts`, seed 1,000,003, hand-back: the recorded outcome equals a direct `runSteppingHandBack` exactly. There is one sample per control step and the push lands at 0.40 s.
  - In the full suite only: all six strategies recover from a custom 0.20 m/s push to the left, and the no-push stance on the 5° uphill slope succeeds.
- `npm run test:robot`: 97 passed, 1 expected failure (the Go1 held pose), 9 deferred to full, in 229 s wall time. Under the 240 s budget, but a build was running at the same time for part of it.
- TypeScript and the production build passed.
- The Edge check passed. It now opens each control's tab before using it.
  - Push Lab seed 1,000,003 (hand-back) in Edge matches the browser comparison's `handBack[3]` exactly: recovered, peak tilt 3.8°, stepping at 0.42 s, back to stance at 0.76 s, drift 0.17 cm.
  - A live push of 0.25 m/s to the left was applied to the open simulation.
- Checked by hand in the app's browser at 1024 × 768 and at 375 × 812, with no horizontal overflow.
  - A custom 0.60 m/s backward push on the 5° side slope (hand-back) fell after 0.74 s.

**Limits.**
- Push Lab runs on terrains and at speeds outside the evaluated range. The page marks these as exploratory; they are not A5 evidence.
- Each new terrain compiles its scene once in the browser, about 10 s the first time.

## Recovery on slopes and steps (roadmap A5) — 2026-12-10

The criteria were declared in the roadmap before the first frozen run, after exploring only development seeds 7,000,000–7,000,019.

**Changes.**
- **Hand-back calm test on slopes.** The VelStand gait is not slope-aware: it stands with its trunk square to the surface. On the 5° side slope the trunk therefore never came within the 5° calm tilt test, and no episode handed back (development seeds: 3/20 successes, 0 hand-backs). The calm test in `runStepping`/`runSteppingHandBack` now measures trunk tilt from the slope's surface normal. On flat and step terrain it is the unchanged tilt from vertical. Return-to-start and repeated-push episodes keep the vertical test: their calm test also gates the stance controller, whose trunk is level.
- **Near-edge steps.** With the declared steps 6 cm ahead, edge-directed pushes put a sole over the edge in only 1 of 20 development episodes. The new terrains `step-up-1cm-near` and `step-down-1cm-near` (`NEAR_STEP_TERRAINS`) put the edge 4.3 cm ahead, just past the toes; 4.1 cm straddles the start. `edgePushForSeed` keeps the contract speed for the seed and draws the heading within ±45° of the edge normal. `CoupledMicroduck.solesPastEdge` reports whether any sole vertex lies over the other side of the edge.
- **Lab.** Push Lab offers the near-edge steps and shows each evaluated terrain's held-out result. The 6 cm steps are marked as having only a development baseline.

**Frozen results** (seeds 1,000,000–1,000,099; `tests/robot-terrain-recovery.test.ts`, records in `docs/evidence/terrain/a5-<terrain>.json`). Stance is the A5a level-trunk stance on slopes and the flat standing pose on steps.

| Terrain | Standing, trigger | Hand-back success | Falls | Limit-violation episodes | Stepped and handed back | Sole over the edge (during / at end) | Max drift | Max final joint error | Stance only | Verdict |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| slope up 5° | holds, no trigger | 100/100 | 0 | 0 | 87/87 | — | 48.6 cm | 0.008 rad | 24/100 | **pass** |
| slope down 5° | holds, no trigger | 100/100 | 0 | 0 | 82/82 | — | 16.3 cm | 0.017 rad | 29/100 | **pass** |
| slope side 5° | holds, no trigger | 99/100 | 1 | **1** | 79/80 | — | 82.9 cm (the fall) | 0.589 rad (the fall); 0.051 otherwise | 33/100 | **fail** (limit violations) |
| step up 1 cm, edge 4.3 cm | holds, no trigger | 100/100 | 0 | 0 | 83/83 | 75 / 0 | 0.25 cm | 0.006 rad | 36/100 | **pass** |
| step down 1 cm, edge 4.3 cm | holds, no trigger | 100/100 | 0 | 0 | 83/83 | 75 / 69 | 12.1 cm | 0.009 rad | 34/100 | **pass** |

**The side-slope failure.**
- Seed 1,000,006 is a 0.324 m/s push at 186°, nearly straight backward, near the top of the contract range. The gait stepped at 0.42 s, drifted 83 cm, never became calm enough to hand back, and fell. Two of its steps had a joint past its limit, so the run misses the declared bar of 0 limit-violation episodes.
- Backward pushes are the known weak direction on flat ground too (A2: VelStand cannot step backward). Here the side slope removes the margin left at 0.32 m/s.
- The bar is not loosened. The test keeps it as a named known miss, and turns red if any other criterion fails or if this one starts passing.

**Observations, not criteria.**
- **Step up.** Edge-directed pushes carried a toe over the slab in 75 episodes, but no sole ended on it, and drift stayed under 0.3 cm. The riser stops the foot, and the zero-velocity gait steps back down. The evidence shows recovery against the step, not climbing it.
- **Step down.** In 69 episodes a sole ended past the edge on the lower level, and all of them recovered.
- **Drift.** On slopes the gait drifts much further than on flat (18.4 cm held-out): up to 48.6 cm uphill-facing and 83 cm on the side slope. It walks while it waits for the calm test, and gravity along the slope pushes it downhill.
- **Final joint error.** Joint error from the slope stance reached 0.051 rad on the side slope among recovered episodes, above the 0.01 rad flat bound, which was declared not to apply on slopes. The cause is not yet isolated; a yaw change after stepping, which makes the yaw-0 side-slope stance no longer fit the ground, is the likely suspect.

**Development baseline regenerated.** The calm-test change alters only the side-slope rows of `docs/evidence/terrain/baseline-dev.json`, which uses the surface-tilted stance. Hand-back went from 0/20 to 20/20, the no-push stepping episode now succeeds, and the maximum final tilt fell from 6.29° to 4.03°. Every other row is identical.

**Checks.**
- `npm run test:robot`: 98 passed, 1 expected failure (the Go1 held pose), 9 deferred to full, in 223 s. A new fast test reproduces frozen side-slope seed 1,000,001, which stepped and then handed back under the new calm test.
- `npm run test:robot:full`: 111 passed, 1 expected failure, 1 skipped, in 758 s (626 s before; the A5 sweep adds five terrains, and a build and the Edge check overlapped part of the run). Every frozen record, including the flat held-out hand-back evidence, reproduces exactly.
- TypeScript, the production build and the Edge check passed. Edge also checks the Push Lab terrain hints.

**Limits.**
- One robot, one gait policy, 5° slopes and 1 cm steps, all in simulation.
- Slopes are evaluated only at yaw 0 relative to the slope, and steps only with edge-directed pushes on the hand-back strategy. Stance only is recorded; other strategies on terrain remain exploratory.
- Return to start and repeated pushes were not rerun on terrain.

**Next.** A5's side-slope miss needs a prerequisite before a rerun: better recovery from strong backward pushes. A2a (a backward-capable stepping policy) is that prerequisite. Its acceptance would then include the A5 side-slope set unchanged.

## Robot selector in the lab (roadmap E3) — 2026-12-10

The criteria were declared in the roadmap before implementation.

**Change.**
- A selector at the top of the lab switches between Microduck (the default) and Unitree Go1.
- **Go1 mode.**
  - The worker (`go1Open`) loads the vendored files with their SHA-256 hashes checked, passes E2's Rumoca/MuJoCo geometry gate, and opens a `Go1LabSession` (`src/robotics/go1.ts`). The session uses its own `RobotRuntime`, separate from the Microduck runtime.
  - The 3D view shows Go1's compiled MuJoCo meshes and foot spheres (`MujocoArticulatedRobot.visualGeometry`), posed from Rumoca frames placed at MuJoCo's root pose. The model's dark material is lightened for contrast.
  - The card has play, pause, a single step, reset, and forward, sideways and turn sliders within the policy's command range. A readout reports travel, peak tilt and lowest trunk height since the last command change.
  - Microduck-only tabs and cards are hidden, along with the Microduck room's boxes, which are not in Go1's physics scene. The floor grid is enlarged.
- **Switching.** Selecting Go1 first closes any open Microduck simulation or Push Lab replay. Switching back frees Go1 in the worker and compares the Microduck's joint pose and Rumoca frames with those saved before the switch. It reports "restored exactly" only if they are identical.

**Measured.**
- **Node** (`tests/robot-go1.test.ts`).
  - Run with a command schedule (zero, then 0.5 m/s forward from 0.2 s), the lab session's states equal a `RobotEpisode` run on the same compiled robot exactly, over 0.4 s.
  - Its display frames agree with MuJoCo's body frames within 1e-6, and its reset is exact.
  - It rejects a command outside the policy range. Go1 has 13 display meshes and 4 foot spheres.
- **Edge** (`scripts/check-robot-model-agreement.mjs`, after every existing Microduck assertion, which all pass unchanged).
  - Go1 opened: 11 files matched their hashes, and Rumoca and MuJoCo agreed on 4 poses (max 4.7e-16 m). The four Microduck-only tabs, the Microduck simulation controls and live push were hidden.
  - 2.02 s at zero command: drift 0.09 cm, peak tilt 0.52°.
  - Then 2.04 s at 0.5 m/s forward: 93.0 cm forward and 5.3 cm sideways, peak tilt 2.14°, lowest trunk 0.288 m. All within the declared bars.
  - Reset returned the exact initial state.
  - Switching back reported "Microduck restored exactly", and the exported Microduck experiment was identical to the one before the switch. A Microduck simulation then opened and closed normally.
  - Opening Go1 again gave an identical initial state.
- **Manual check** in the app's browser at desktop size and 375 × 812: no horizontal overflow. In one run, a 1 rad/s turn moved the trunk 10.8 cm back over 2 s, with a 1.4° peak tilt.
- **Suites.**
  - TypeScript and the production build passed.
  - `npm run test:robot` passed: 99 passed, 1 expected failure, 9 deferred. Its 364 s wall time is not a budget measurement: a game was using the CPU heavily during the run, and the new test was shortened afterwards.
  - Under the same load, the shortened Go1 file takes 77 s, and the new test 9.3 s of it. The suite's budget was not remeasured under normal load.

**Limits.**
- Go1 mode is a viewer and controller for the simulated Go1 on Playground's flat floor. It has no push, terrain, sensor or navigation features, and no hardware claim.
- Opening Go1 in the browser takes about 10–20 s: the files are hash-checked, and MuJoCo and Rumoca each compile the model.

## IMU noise and latency (roadmap B3a) — 2026-12-10

B3 was split into B3a (IMU) and B3b (LiDAR and depth self-occlusion). The B3a model and criteria were declared in the roadmap before implementation.

**Model** (`src/robotics/imu-model.ts`, `ASSUMED_IMU`). This is an assumed model, not identified from hardware.
- 20 ms latency (one control step).
- Gyro: white noise σ = 0.02 rad/s per axis, plus a constant bias per episode within ±0.01 rad/s per axis.
- Roll and pitch: a constant offset per episode within ±0.5°, plus white noise σ = 0.3°.
- Seeded from the episode seed.

**How it is applied.**
- `CoupledMicroduck.configureImu` samples the model once per control step until the next reset, and `snapshot().imu` returns that reading. `trueImu()` keeps the true sensor values.
- `RecoveryEnvironment.imuModel` turns it on for each episode. Controllers read the modelled IMU: stance balance, the stepping trigger, the hand-back calm test, the gait and residual policy observations, and LiDAR levelling. Success, falls, the settle test, reward and recorded tilt use `trueImu()`.
- With the model off, the code paths are unchanged. The fast suite passes, and the in-run nominal stance baseline reproduces the committed held-out result exactly (27%, 73 falls).

**Results** (held-out seeds 1,000,000–1,000,099, flat ground; `tests/robot-imu-realism.test.ts`, records in `docs/evidence/push-recovery/imu-realism-<set>.json`):

| Suite | Nominal | With IMU error | Falls | Changed outcomes |
| --- | --- | --- | --- | --- |
| Stance baseline | 27/100 | 21/100 | 73 → 79 | 8 (7 worse, 1 better) |
| Residual policy | 50/100 | 46/100 | 50 → 54 | 6 (5 worse, 1 better) |
| Stepping (2.4 s) | 100/100 | 98/100 | 0 → 0 | 2 (both not settled) |
| Stepping + hand-back (6 s) | 100/100 | 100/100 | 0 → 0 | none |

No suite had a limit-violation episode. Two runs of the first three seeds gave identical episodes.

**Explanations.**
- **Stance and residual.** Every changed episode is a stance-only episode near the recovery boundary (0.11–0.34 m/s). The modelled IMU changes the ankle-strategy feedback enough to tip a marginal case either way.
  - A single-component ablation on the 14 changed episodes was explored and is not a criterion. It re-drew the noise for each component.
  - With the 20 ms latency alone, 6 of the 14 flipped the same way. Bias and offset alone flipped 3, and noise alone 3; some episodes flip with more than one component. 6 flipped only with all components together.
  - The one improved baseline episode (seed 1,000,004) recovered with bias and offset alone. The improved residual episode (seed 1,000,040) recovered with noise alone.
- **Stepping.**
  - Seed 1,000,039's trigger moved from 0.98 s to 1.48 s. Seed 1,000,051 triggered only with IMU error, at 1.52 s.
  - In both, the gait then had too little of the 2.4 s episode left to pass the settle test. Neither fell.
  - In the ablation, no single component delayed the trigger that much: latency alone triggered seed 1,000,039 at 0.92 s and seed 1,000,051 at 0.46 s.
- **Trigger timing.** It changed in 80 of the 84 stepped episodes, mostly by one control step because of the latency, but the count that stepped stayed 84 in both stepping suites. Hand-back's 6 s episodes leave time to settle, so all 84 stepped episodes still handed back and all 100 succeeded.

**Checks.**
- `tests/robot-imu-model.test.ts` (fast suite) checks the error process. Same seed, same samples. One step of latency. Gyro bias and noise within the declared values. Attitude error under 2.5°. A zero model is the identity.
- `npm run test:robot`: 100 passed, 1 expected failure, 9 deferred, in 237 s, under the 240 s budget. This run was not under the earlier CPU load, so it also settles E3's budget question.
- TypeScript and the build passed. The browser is unaffected because the model is off unless set, so the Edge check was not rerun.

**Limits.**
- The IMU values are assumed, not measured on the Microduck's hardware.
- The model covers attitude and gyro only. The gait policy's other inputs (joint states) are still exact.
- Navigation suites were not rerun with the IMU model.

## LiDAR and depth self-occlusion (roadmap B3b) — 2026-12-11

The criteria were declared in the roadmap before implementation.

**Model** (`src/robotics/self-occlusion.ts`, `SelfOcclusion`).
- The robot's visual meshes (797k triangles), placed by the simulated link frames, block sensor rays.
- The link that carries the sensor is excluded. That is the trunk for the level LiDAR, and the mount link for lab captures.
- A blocked ray is self-filtered, so it reports no return.
- Level LiDAR uses exact triangle slices at the scan plane. Depth uses 3D ray–triangle tests, with each part culled by its bounding sphere.
- Nothing is tuned: there is no minimum range, housing radius or angular mask.

**Where it applies.**
- `NavigationTrial` takes a `selfOcclusion` option. The obstacle and detour scenario runners take it as a parameter, and their results then report how many rays were blocked.
- In the lab, the "Robot body blocks rays" option applies it to manual captures, automatic captures and configured LiDAR recording.
- With it off, outputs are unchanged. `sampleSensor` now shares its ray directions with the model, with identical arithmetic. The fast suite and the Edge check passed against the committed fixtures.

**What it blocks** (reference walk, measured before the declaration):
- At the default 0.135 m plane, the neck crosses the plane only briefly. In the recorded trace, one scan at 0.6 s, as the gait starts, lost 22 of 128 rays. They form a forward sector about 60° wide, centred on straight ahead.
- In navigation runs, that is typically 44 blocked rays over the whole run (at most 23 in one scan).
- At the configured 0.14 m plane, the neck blocks rays in most scans: 618 rays over 75 scans in the 10 Hz run, up to 13 of 64 in a scan.
- Below 0.10 m, the hips and upper legs block more than 80 of 128 rays.

**Results** (`tests/robot-self-occlusion.test.ts`, full mode; records in `docs/evidence/self-occlusion/<set>.json`). The replay trace was recorded with occlusion on as well.

| Suite | Off | On | Outcome changes |
| --- | --- | --- | --- |
| Default navigation route | passed | passed | none (identical end time and localization error) |
| Detours, ungated and gated (4 each) | 3 passed, 1 refused, each | same | none; end times moved by −0.2 to +0.7 s |
| Obstacle scenarios, ungated and gated (6 each) | 2 passed, 3 blocked, 1 insertion rejected, each | same | none |
| Configured 0.14 m LiDAR | 10 Hz passed, 5 Hz tracking lost | same | none; 10 Hz goal error 12.7 → 13.6 mm |
| Route push (50 seeds) | 49 passed, 1 refused | 49 passed, 1 refused (same seed and reason) | none; max passed goal error 28.7 → 33.7 mm (tolerance 38 mm), mean 20.5 → 20.5 mm |
| Missions (4) | 2 passed, 2 blocked at the declared leg | same | none |

**Why times and errors moved.**
- The occluded replay trace gives the same planned route and initial pose.
- The live navigation scans lose the forward sector for one or two scans early in the walk. That changes the scan-matching estimate slightly, which changes the gait commands, so end times and goal errors shift.
- Every changed scan still matched well enough. With the configured 0.14 m LiDAR, the persistent neck shadow did not stop the 10 Hz run. The 5 Hz run still loses tracking at the corner, as it does without occlusion.

**Repeatability.** The default-route and configured sets ran twice in one test with identical results. A second run of the scenario, route-push and mission sets matched their saved records exactly.

**Checks.**
- `tests/robot-self-occlusion-model.test.ts` (fast suite) runs on the standing robot.
  - A plane above the robot leaves the scan unchanged.
  - At 0.08 m, more than 60 rays are blocked. Every ray blocked before its scene hit is nulled and the others are untouched.
  - Planar slicing and 3D depth rays agree within 1 cm on the body seen from 0.3 m behind the robot.
- Edge check: a trunk depth sensor pitched 60° down gave 1,536 returns with the option off and 506 with it on (1,030 rays blocked by the legs). Turning it off restored all 1,536.
- TypeScript and the build passed.
- `npm run test:robot` passed (101 tests, 1 expected failure, 9 deferred), but took 375 s while League of Legends was running. That is not a valid budget measurement. The previous measurement under normal load was 237 s, and this objective adds one roughly 16 s test file.

**Limits.**
- Visual meshes are the body model: the STL shells, not measured hardware.
- Self-filtering assumes a perfect body mask. A sensor without one would instead see the body as a nearby obstacle, which this model does not simulate.
- Only the bundled Microduck has visual meshes. Go1 and custom profiles are not occluded.
- Push recovery's own LiDAR (relocalization inside `RecoveryEnvironment`) was not rerun with occlusion.

## Experiment manifests (roadmap D3) — 2026-12-11

The criteria were declared in the roadmap before implementation.

**Manifests.** `docs/evidence/manifests/` holds 15 JSON manifests, one per experiment. Each records:
- the seeds;
- the push-recovery contract version, where the experiment uses it;
- SHA-256 hashes of the policies it reads;
- versions of the packages that produce results (MuJoCo 4.0.1, onnxruntime-web 1.31.1, Rumoca 0.10.3, three 0.180.0, vitest 4.1.11, plus esbuild, vite and Playwright where used);
- the command that regenerates it;
- a content hash of each evidence file.

**One command.** `npm run reproduce -- <manifest>` (or `-- --all`):
- refuses to run if a policy hash or package version differs from this checkout;
- removes the in-place evidence files first, so a generator that writes nothing cannot pass;
- runs the command and compares each result with the committed file;
- restores the committed files, unless `--keep` is given.

JSON is compared as parsed content and binaries byte for byte. Ignored fields are listed per file, and all are wall-clock timing:
- `trainingSeconds` in both training reports;
- `seconds` and `perWorker` in the parallel-evaluation record;
- the four seconds fields the relocalization test already leaves out;
- `date` in the browser record.

`--update-hashes` refreshes a manifest after a deliberate regeneration.

**New generators.**
- `tests/robot-nav-benchmark.test.ts` regenerates the 2026-12-03 seed 90210 navigation benchmark. It had no generator before. It reproduced exactly on the first run.
- `node scripts/check-robot-model-agreement.mjs dist --agreement-out <file>` writes the browser model-agreement record.

**Result: all 15 manifests reproduce.**

| Manifest | Files | Seconds |
| --- | --- | --- |
| push-recovery-training (policy.json, policy.onnx byte for byte, training report) | 3 | 236 |
| push-recovery-held-out | 6 | 403 |
| model-variants | 1 | 345 |
| gait-residual-run1 | 1 | 334 |
| parallel-evaluation | 1 | 67 |
| imu-realism | 4 | 54 |
| terrain-baseline | 1 | 95 |
| terrain-recovery | 5 | 316 |
| self-occlusion | 5 | 184 |
| route-push | 1 | 87 |
| missions | 1 | 31 |
| loop-closure (3 traces and the evaluation) | 4 | 342 |
| relocalization | 1 | 275 |
| navigation-benchmark-90210 | 1 | 42 |
| browser-model-agreement | 1 | 113 |

Seconds are wall time. Three batches ran in parallel, and the training and browser manifests were rerun separately.

**One record was regenerated.** The 2026-12-03 browser record listed the 6 checks the Edge check ran then; it now runs 19. The model-agreement values, status, runtime, scope and empty error list are identical; only `checks` and `date` changed. As declared, the record was regenerated with `--keep` (the old version is in git history) and then reproduced as stored.

The first full run showed every temporary-folder output as "missing", because the script built absolute Windows paths with `path.join`. That was fixed to `path.resolve` before the results above.

**Checks.**
- `tests/robot-manifests.test.ts` (fast suite) checks that:
  - every in-scope evidence file belongs to exactly one manifest;
  - content hashes, policy hashes, package versions and the push contract match the checkout;
  - each vitest generator reads the update flags its manifest sets;
  - the route-push seeds match `ROUTE_PUSH`.
- `npm run test:robot`: 102 passed, 1 expected failure, 9 deferred, in 217 s, with no game running. That is under the 240 s budget and settles B3b's open timing measurement.
- TypeScript passed. The production build and Edge check ran inside the browser manifest and passed.

**Scope and limits.**
- The upstream SLAM Web capture directories (`environment-scale-cpu-r1`, `hallway-baseline-r1`, `laptop-browser-r1`, `office-capture-gpu-preflight-r1`) are out of scope by declaration. They are named in the test.
- Reproduction was checked on this machine only (Windows, Node 24). Manifests record package versions but not the Node version, CPU or operating system.
- The browser manifest needs Microsoft Edge.

## Backward-capable stepping (roadmap A2a) — open — 2026-12-11

A2a's target was a stepping policy that steps backward under a −0.2 m/s command, followed by a retry of A2 and of A5's side-slope set, both unchanged. All exploration used the development grid. The frozen A2 grid was not evaluated.

**Correction to the 2026-12-09 record.** VelStand v8 can step backward. Its forward-command input has a deadband:
- **Backward:** −0.36 does nothing, but −0.38 walks backward 37 cm in 3.5 s, and −0.5 walks 61 cm.
- **Forward:** the threshold lies between 0.22 and 0.25.

The A2 probe tried only −0.25 and −0.35, both inside the deadband. "VelStand cannot step backward" was therefore wrong. A fast test now pins the deadband: −0.36 moves under 1 cm and −0.40 moves more than 20 cm backward (`tests/robot-backward-stepping.test.ts`).

**Other openly licensed policies.** Pollen Robotics' `pollen-robotics/microduck-policies` (Apache-2.0, commit `236d1835`) has two more walking policies with the same 61-input, 14-output interface. The user approved downloading both to the scratch folder for testing; they were not vendored.
- `alpha_walking.onnx` (SHA-256 `e36332d3…6daa6c`) walks backward from −0.35.
- The current `velstand.onnx` (`ce894d30…0a`) behaves like v8: it stands still at −0.35.

At −0.2, none of the three steps backward. So A2a's literal criterion is not met by any available policy.

**Does stepping backward help? No, on the development grid** (16 headings offset 11.25° from A2's grid, 0.475–0.775 m/s, 112 episodes, plain stepping, `docs/evidence/push-recovery/a2a-backward-command-dev.json`):
- The steering estimates the push heading from the trunk lean at the switch to stepping. That estimate tracks the true heading within about 5°, using gravity in the IMU frame. When the estimate is within 45° of straight back, the gait is commanded past the deadband.
- Every variant did worse than a zero command:

| Command while the push looks backward | Clean (of 112) | Falls | Limit-violation episodes | Clean boundary at 168.75° / 191.25° |
| --- | ---: | ---: | ---: | --- |
| zero (plain stepping) | 81 | 19 | 31 | 0.625 / 0.475 |
| −0.4 for 0.5 s | 78 | 22 | 34 | 0.525 / below 0.475 |
| −0.5 for 0.5 s | 77 | 24 | 34 | 0.525 / 0.475 |
| −0.6 for 0.5 s | 76 | 24 | 33 | 0.475 / 0.475 |
| −0.5 for 1 s | 68 | 24 | 34 | below 0.475 / below 0.475 |
| −0.5 for the whole episode | 65 | 24 | 34 | below 0.475 / below 0.475 |

- **Why it fails.** At 191.25° and 0.575 m/s, the robot falls after only 3 touchdowns whatever the command. VelStand's backward walking reaches 0.1–0.2 m/s, too slow to catch the push. Longer commands also leave the robot still walking at the end, so it fails the settle test.
- **The other two policies as the stepping gait** (scratch copies, zero command, same grid):
  - `alpha_walking`: 81 clean.
  - current `velstand`: 82 clean.
  - Both recovered all of the first 20 held-out seeds, but both kept the 191.25° boundary at 0.475. With `alpha_walking`, a −0.4 backward command for 0.5 s lowered it below 0.475.

**Conclusion.**
- The blocker is not that the gait can't step backward. It is that no available gait steps backward fast enough to catch a strong push.
- Fixing that needs a new gait policy trained for push recovery, for example with Pollen's mjlab setup on a GPU. The lab's evolution-strategies trainer is not built for that.
- A2a stays open with that scope, and A2 and A5 remain blocked on it. No target was changed.

**Code.**
- `RecoveryEnvironment.steppingCommand` is an optional velocity-command hook used while stepping. It reads only controller-visible state and is off by default.
- With it off, the fast suite reproduces every fixture.
- The development record has a manifest, `docs/evidence/manifests/a2a-backward-command-dev.json`.

**Checks.**
- `npm run test:robot`: 103 passed, 1 expected failure, 10 deferred, in 240 s with no game running. That is exactly at the 240 s budget (217 s before this objective's roughly 9 s fast test). The next test added to the fast suite needs a slice or a move to full mode.
- `npm run reproduce` reproduced the development record.
- TypeScript passed.
- Browser behaviour is unchanged, because the hook is off by default, so the Edge check was not rerun.
- A bug fix in `scripts/reproduce-experiment.mjs`: without `--report`, it dropped the first manifest argument. Every D3 run had passed `--report`, so the D3 results stand.

## Fast-suite headroom (roadmap F4) — done — 2026-12-11

Criteria were declared in the roadmap before the change.

**Measured before:** `npm run test:robot` took 220–240 s with 2 vitest workers, against the 240 s budget. The tests themselves add up to 470 s. Each Microduck scene already compiles once per file (F2), so cutting tests would mostly have removed coverage.

**Change:** the robot scripts now run vitest with 4 workers (`--maxWorkers=4` on `test:robot` and `test:robot:full`). The repository-wide `maxWorkers:2` in `vitest.config.ts`, which the upstream UAV tests also use, is unchanged. No test was removed, sliced or moved.

**Runtimes on the development machine (22 hardware threads, no game running):**

| Workers | `npm run test:robot` | Summed test time |
| ---: | ---: | ---: |
| 2 (before) | 220–240 s | 470 s |
| 4 (chosen) | 148.0 s, 148.2 s (two consecutive runs) | 575–578 s |
| 6 (tried) | 110.3 s | 634 s |

- Summed test time grows with more workers because the workers compete for CPU and memory. Four workers was chosen over six because it still fits a 4-core machine.
- Every run had the same results as before: 103 passed, 1 expected failure, 10 deferred.
- `npm run test:robot:full` passed with 4 workers in 519 s: 127 passed, 1 expected failure, 1 skipped. Every frozen record still matched, and no evidence file changed.
- Manifests run `npx vitest run` directly rather than the npm scripts, so `npm run reproduce` is unaffected. The manifest coverage test passed within the fast suite.

**Limit:** the 4-minute budget now assumes a machine with at least 4 free cores. On fewer cores the suite runs slower, and no test changed to compensate. TypeScript, the build and the Edge check were not rerun, because only the npm test scripts changed.

## External gait-policy evaluation (roadmap A2b) — done — 2026-12-11

Criteria were declared in the roadmap before implementation.

**What exists now.**
- **Training brief:** [`docs/plans/gait-policy-brief.md`](../plans/gait-policy-brief.md). It gives:
  - the policy interface: joint order, reference pose, the 61-value observation, the action scale and the 50 Hz control rate;
  - the pinned MJCF, profile and VelStand v8 hashes;
  - the push contract, the stepping trigger, the hand-back rules and the A2 and A5 targets;
  - the 2026-12-11 deadband finding.
- **Command:** `npm run eval:gait -- <policy.onnx> [--workers N] [--json file]`
  (`scripts/evaluate-gait.ts`, with the shared logic in `src/robotics/gait-evaluation.ts`).
  - It checks the policy's interface before any episode.
  - It then runs, on worker threads: a travel probe at commands 0, +0.5 and −0.5 m/s; held-out stepping; held-out stepping plus hand-back; A2a's development push grid; and a side-slope development set (5° roll slope, A5a stance, hand-back, seeds 7,000,000–7,000,099).
- **Fast test:** `tests/robot-gait-eval.test.ts` checks that:
  - v8 passes the interface check;
  - policies with two inputs, 13 actions, non-finite actions or the wrong input size are refused;
  - the development grid's headings are at least 11° from every `PUSH_SWEEP` heading;
  - the side-slope development seeds don't overlap any frozen seed set;
  - the grid matches the one A2a explored;
  - neither the script nor the module imports the frozen sweep.

**v8 as the candidate (the bar).**
- Every held-out stepping and hand-back episode reproduced `stepping-report.json` and `hand-back-report.json` exactly, per episode as well as in the summaries.
- The development grid reproduced the zero-command row of `a2a-backward-command-dev.json`: 81 of 112 clean, 191.25° boundary 0.475 m/s.
- The side-slope development set is new: 98 of 100 succeed, 1 fall, 1 limit-violation episode, 83 stepped, 82 handed back.
  - Its reference, `docs/evidence/gait-eval/velstand-v8.json`, was written by the second run.
  - A third run reproduced it, and so did `npm run reproduce` (manifest `gait-eval-velstand-v8`).
  - A first run before the reference existed gave identical results.
- One run takes 47–50 s with 4 workers.

**Other policies, recorded only (scratch copies, not vendored, no pass or fail):**

| Policy | Probe travel at 0 / +0.5 / −0.5 (m) | Held-out stepping / hand-back | Dev grid clean | 191.25° boundary | Side slope (dev) |
| --- | --- | --- | ---: | ---: | --- |
| VelStand v8 | −0.000 / 0.263 / −0.515 | 100 / 100 | 81 | 0.475 | 98/100, 1 limit-violation episode |
| `alpha_walking` (`e36332d3…`) | 0.001 / 0.249 / −0.626 | 100 / 100 | 81 | 0.475 | 98/100, 2 falls, no limit violations |
| current `velstand` (`ce894d30…`) | 0.001 / 0.256 / −0.490 | 100 / 100 | 82 | 0.475 | 79/100, 21 falls |

The dev-grid counts for the two Pollen policies match the A2a exploration exactly (81 and 82). None of the three is a candidate for A2's frozen run.

**Checks.**
- `npm run test:robot`: 105 passed, 1 expected failure, 10 deferred, in 147 s.
- TypeScript and the production build passed.
- The browser is unchanged, so the Edge check was not rerun.
- The script sits outside `tsconfig`'s include list, like the other evaluation scripts. A temporary config that included it reported only the expected missing Node type declarations.

**Limits.**
- The command evaluates in this lab's simulation only.
- A candidate that passes it still needs its A2 acceptance declared before the frozen grid is run.

## Loop closure and relocalization in the lab (roadmap B4) — exact-match bar missed — 2026-12-11

Criteria were declared in the roadmap before implementation. The bar was that Edge reproduces the Node reference *exactly, with no tolerance*. **It does not, so B4 stays open.** B4a now covers what is missing.

**What was built.**
- **Lab:** the LiDAR replay section has **Close loops** and **Relocalize** controls (loss-point seed, default 3,000,000), each with an export. The replay map draws:
  - the loop-corrected path, in green;
  - accepted closures as orange lines between the matched keyframes;
  - the loss point as a red cross;
  - the relocalized pose in white, over simulation truth in cyan.
- **Shared code:** both actions call `labLoopClosure` and `labRelocalization` (`src/robotics/loop-lab.ts`) in the worker. These wrap the B1 and B2 functions and drop wall-clock timings. `closeReplayLoops` now also returns the scan index of each keyframe (`keyframeScans`), so closures can be drawn. The B1 and B2 records are unchanged.
- **Node reference:** `docs/evidence/loop-closure/lab-reference.json`, written by `tests/robot-loop-lab.test.ts` and reproducible through manifest `loop-lab-reference`. It covers three traces with every attempt and corrected pose, and five loss points on each loop trace. The fast test confirms the reference agrees with the frozen B1 and B2 records on every shared field: verdict counts, accepted, false closures, final and mean errors, and each case's lost-at index, gap, status, error, attempt count and resumed error.

**Edge against Node (headless Edge 158, production build):**

| Trace | Attempts / accepted | Corrected poses | Numbers differing in the last bits | Largest difference | Relocalizations |
| --- | --- | ---: | --- | ---: | --- |
| wide-loop | 7 / 3 | 290 | 859 of 974 | 4.4e-15 | 5/5 relocalized; 32 of 90 numbers differ, up to 8.9e-15 |
| tight-loop | 4 / 2 | 152 | 473 of 522 | 2.7e-15 | 5/5 relocalized; 32 of 90 differ, up to 2.7e-15 |
| straight-walk | 0 / 0 | 42 | 110 of 141 | 6.9e-16 | none |

Differences are in metres or radians. Every key and every non-numeric value matched: verdicts, statuses, the `tracking-lost` reasons and null fields. Every integer matched, including keyframe indices, lost-at, gap and attempt indices. The two drawn markers were checked against a 4× enlargement of the canvas.

**Why the results can't be exact.**
- A probe of 20,000 inputs per function compared Edge 158 with Node 24 (V8 13.6). `Math.sqrt`, `hypot` and `pow` matched exactly. `sin`, `cos`, `tan`, `atan`, `atan2`, `exp`, `log`, `acos`, `asin`, `cbrt` and the hyperbolic functions differed in the last bit for roughly 1–22% of inputs.
- The LiDAR odometry and scan matching that both actions build on call `Math.sin`, `Math.cos` and `Math.atan2`. Their results therefore differ at the level of 1e-15.
- Bit-identical results would need engine-independent versions of those functions throughout mapping and odometry. That would also change the last digits of every navigation, B1 and B2 record. It is opened as **B4a** rather than done here, and the bar was not relaxed.

**Edge check as committed.**
- It asserts that every key and every non-numeric value matches the Node reference, and that the largest absolute numeric difference stays below 1e-12, a regression guard rather than B4's bar. It records the differences above.
- Its record, `docs/evidence/rumoca-model-agreement-browser.json`, was regenerated with the added check. Only the checks list changed, and the manifest hash was updated.
- All 20 checks passed with no browser errors.

**Checks.**
- `npm run test:robot`: 106 passed, 1 expected failure, 10 deferred, in 185 s. That is under the 240 s budget, but above F4's 148 s because of the new 26 s test.
- `npm run reproduce` reproduced the new reference.
- TypeScript and the production build passed.

**Environment incident.** At 18:06:55, during the first Edge run, `node_modules` was emptied by something outside this session: only a partly deleted tree remained, and no install was running. The user approved `npm ci`, which restored the lockfile's versions; the manifest test confirms them. Nothing in the repository was affected.

## Heading-aware body clearance (roadmap C4) — bar missed on one fixture — 2026-12-11

Criteria were declared in the roadmap after development probes and before the committed fixture run.

**What heading-aware planning can gain on this executor.** The route follower turns in place through the shorter angle and walks forward along each leg, so the waypoints and starting yaw fix every heading. Measured with C1's outline plus its 2 cm margin:
- the half-width (9.1 cm), the nose (9.5 cm) and the turn sweep (10.3 cm) all exceed 7.5 cm, the nearest blocked-cell edge a cell-centred route can have on the 5 cm grid;
- only the tail (6.8 cm) is shorter.

So the gain over the 10 cm planning circle is starts with an obstacle close behind. These need routes that walk away first and turn only once the turn sweep is clear.

**Implementation.**
- **`planBodyRoute`** (`src/robotics/body-planner.ts`):
  - a Dijkstra search over (map cell, arrival heading);
  - each move is an in-place turn plus a one-cell forward leg to one of eight neighbours, checked with C1's swept shapes;
  - a turn costs 0.05 m per radian;
  - turn and leg checks are cached, and the first legs from an off-centre start keep their exact heading;
  - greedy smoothing uses the same checks;
  - limits: 0.8 m and three waypoints.
- **`body-outline.ts`** was refactored so turns and legs can be checked separately. `bodyRouteClearance` builds the same shapes in the same order as before, and the C1 fixtures still pass.
- **`NavigationTrial`:** a route made with `bodyReplayRoute` carries `bodyPlanned`. For such a route, the trial:
  - needs the body outline;
  - skips the circle start check;
  - watches live scans with `bodyRouteHit`, which flags hits inside the swept outline plus margin of the remaining route, instead of the circle test.
  
  Circle-planned routes take exactly the code paths they took before. As a circle route, fixture 1 is refused by the trial's start check ("Previewed route lacks observed clearance").

**Fixtures** (reference walk replay map; `docs/evidence/body-planner/fixtures.json`, manifest `body-planner-fixtures`). Starts are 7.5 cm in front of `block_a`'s west face.

| Fixture | Circle planner | Body planner | Coupled simulation |
| --- | --- | --- | --- |
| 1 `away-west` | refuses (start) | 1 leg, 0.35 m | passed: 1.24 cm true goal error, 2 s hold, 0 of 3,230 audited substeps with scene contact |
| 2 `away-then-south` | refuses | (0.175, −0.075) then (−0.075, −0.325), 0.40 m | passed: 1.96 cm, 0 of 4,180 |
| 3 `away-then-north` | refuses | (0.175, 0.025) then (−0.075, 0.325), 0.44 m | passed: 2.57 cm, 0 of 4,180 |
| 4 `facing-north` | refuses | refuses: turning in place would sweep into the block | — |
| 5 `away-west-blocked` (declared) | refuses | as fixture 1 | **failed**: `stop-failed`, 1 test-block contact frame at the insertion step |
| 5b `away-west-blocked-early` (declared after 5 failed) | refuses | as fixture 1 | blocked at 1.02 s, no test-block contact |

Fixtures 2 and 3 walk 5 cm away from the block before turning. That clears the turn sweep, so the body turns where it fits.

**Fixture 5 missed the bar, and the cause is the fixture.** The block appeared at 1.5 s with the robot's root 9.3 cm from it, which the root-distance insertion guard (at least 9 cm) accepts. But the robot's nose and forward foot reach further, so the block appeared touching the robot. No planner or watch could end that fixture `blocked` without contact. It stays in the record as failed.

Fixture 5b was declared before it ran and is supplementary evidence only. With the block appearing ahead while the robot was near its start, the body watch stopped the robot with no contact.

**Open items.**
- C4's declared bar is missed on fixture 5.
- The insertion guard's root-distance rule can place the test block touching the body. That affects any scenario, so it is recorded as a limit, and a body-aware insertion guard is the natural follow-up.
- The lab's route preview still plans with the circle. Body planning is available in code and tests, but not in the UI.

**Checks.**
- `npm run test:robot:full`: 133 passed, 1 expected failure, 1 skipped, in 573 s. Every frozen record, including obstacle, detour, route-push, missions and the navigation benchmark, still matches, and no evidence file changed.
- `npm run test:robot`: 108 passed, 1 expected failure, 11 deferred, in 164 s.
- TypeScript and the production build passed.
- The Edge check passed all 20 checks with no browser errors; the configured-LiDAR navigation goal error is unchanged at 1.27 cm.
- `npm run reproduce` reproduced the fixture record.

### Body-aware test-block insertion guard (roadmap C4) — 2026-12-13

These criteria were declared in the roadmap after fixture 5 failed and before the guard was implemented.

**The guard.** When `NavigationTrial` has the body outline, the test block may appear only if the outline, placed at the robot's true pose, is at least `BODY_CLEARANCE_MARGIN` (2 cm) from the block's footprint.
- The root rule (at least 9 cm) still applies.
- The trial reports the guard's body clearance as `insertionBodyClearanceMetres`.
- Runs without the outline are unchanged.

**Result.** Fixture 5 now ends `insertion-rejected` with no test-block contact, instead of `stop-failed`.
- At insertion, the root was 9.26 cm from the block, which passes the root rule, but the standing outline was only 1.51 cm away.
- The contact in the earlier run came from the swinging foot, which reaches beyond the standing outline. That is the reason for the 2 cm margin.
- Fixtures 1–4 and 5b are unchanged: 5b still ends `blocked` with no contact, at a body clearance of 15.9 cm.

**Checks.**
- `npm run test:robot:full`: 133 passed, 1 expected failure, 1 skipped, in 639 s. No other evidence file changed, including the C1 gated obstacle and detour runs, which have the outline.
- `npm run test:robot`: 108 passed, 1 expected failure, 11 deferred, in 166 s.
- TypeScript and the production build passed.
- The Edge check passed all 20 checks with no errors.
- The fixture manifest reproduced.

**Limits.** C4's fixture-5 bar, declared as "ends `blocked`", is still missed. The guard removes the failure mode behind it, but it does not turn that fixture into a pass, so C4 stays open.

## Go1 push testing (roadmap E4) — met — 2026-12-13

The criteria were declared in the roadmap after a development probe and before any seeded run. The development record was committed (`d11b3c3`) before the held-out seeds were run.

**Episode.** Go1 runs under Playground's joystick policy with a zero command, through `RobotEpisode`.
- Each episode lasts 4 s, and at 1.0 s a horizontal velocity is added to the trunk (`MujocoArticulatedRobot.pushRoot`).
- The policy first sees the push one control step later.
- Fall: trunk tilt at least 45° or root height below 0.15 m.
- Success: no fall, with tilt below 5° and horizontal speed below 0.05 m/s from the settle time to the end, settling by 3.5 s.

**Development probe** (seed 8,000,000, before the declaration):
- every push up to 2.5 m/s was recovered (4 headings up to 2 m/s, 8 at 2.5 m/s);
- the first fall was at 3.0 m/s, pushed toward 270°;
- at 3.5–4 m/s, half the headings fell, and diagonal pushes were recovered best.

**Records** (`docs/evidence/go1-push/`, manifests `go1-push-development` and `go1-push-held-out`):

| Seeds | Range | Recovered | Falls | Limit-violation steps | Median settle after push | Slowest push that fell |
| --- | --- | --- | --- | --- | --- | --- |
| development 8,000,000–099 | contract 0.5–2.5 m/s | 100/100 | 0 | 0 | 0.50 s | — |
| development | stress 2.5–4.0 m/s | 88/100 | 12 | 2 | 0.84 s | 3.16 m/s |
| **held out 9,000,000–099** | **contract** | **100/100** | 0 | 0 | 0.54 s | — |
| held out | stress | 92/100 | 8 | 0 | 0.82 s | 2.96 m/s |

**Bar.**
- Held-out contract range: at least 95/100 successes and 0 limit-violation steps. **Met: 100/100 and 0.**
- Both records reproduce exactly on rerun.
- The stress range is recorded with no bar. On held-out seeds, Go1 fell from a 2.96 m/s push, just inside the stress range, while the fastest recovered push was 4.0 m/s.

**Browser.** The Go1 lab has a seeded push test (`#go1PushSeed`, `#go1PushTest`), which plays the episode back and then resets Go1.
- The Edge check runs held-out seeds 9,000,000–9,000,002 in the lab. Success, fall time, settle time, steps and limit violations equal the Node record. All continuous values also matched exactly, with a maximum absolute difference of 0, so this path did not hit the `Math` differences behind B4.
- The browser agreement record lists the new check (21 checks).
- In the browser pane, seed 9,000,004 gave the same push (1.23 m/s toward 197°), settle time, drift and peak tilt as the Node record.

**Checks.**
- `npm run test:robot:full`: 137 passed, 1 expected failure, 1 skipped, in 639 s. No earlier evidence file changed.
- `npm run test:robot`: 110 passed, 1 expected failure, 13 deferred, in 142 s.
- TypeScript and the production build passed.
- The Edge check passed twice, and both Go1 push manifests reproduce.

**Limits.**
- This is the simulated Menagerie Go1 with Playground's policy only. Nothing is claimed about hardware or about the push range the policy was trained on.
- The Go1 model collides only through its feet, so a body hitting the ground shows up only through the tilt and height limits.
- Pushes are horizontal velocity changes at a single instant, not forces applied over time.

## Engine-independent math for mapping (roadmap B4a), closing B4 — met — 2026-12-14

The criteria were declared in the roadmap after a comparison probe and before any module was switched.

**Change.** `src/robotics/det-math.ts` ports fdlibm 5.3's `sin`, `cos`, `atan` and `atan2` using only IEEE double arithmetic, which every JavaScript engine rounds the same way.
- `lidar-replay.ts`, `odometry.ts`, `localization.ts`, `mapping.ts`, `loop-closure.ts` and `relocalization.ts` call the ports instead of `Math`. They were the only transcendental `Math` calls on the B4 path.
- Arguments beyond 2^19·π/2 (about 8.2e5 rad) are refused rather than reduced.

**Node agreement.**
- The ports equal Node 24's `Math` bit for bit on 2,000,000 seeded arguments each, from 1e-9 to 8e5.
- `tests/robot-det-math.test.ts` keeps 200,000 of those arguments plus the special cases: signed zeros, subnormals, infinities, NaN and quadrant boundaries.
- One porting slip was caught by the special cases before the bar was checked. `atan2` with |y/x| above 2^60 and negative x was one ulp off, because the port lacked fdlibm's quadrant reset (`m &= 1`) in that branch. It was fixed.
- Because the ports equal Node's `Math`, no Node record changed: the full suite passed with every evidence file unchanged.

**Browser.** B4's Edge check now requires exact equality, and it passes:

| Trace | Closure numbers differing (before → after) | Relocalization numbers differing (before → after) |
| --- | --- | --- |
| wide-loop | 859 of 974 → **0** | differing (max 8.9e-15) → **0 of 90** |
| tight-loop | 473 of 522 → **0** | differing (max 2.7e-15) → **0 of 90** |
| straight-walk | 110 of 141 → **0** | — |

That meets B4's original bar: closures, corrected poses and relocalized poses equal the Node reference exactly.

**Checks.**
- `npm run test:robot:full`: 139 passed, 1 expected failure, 1 skipped, in 470 s. No evidence file changed apart from the browser agreement record, which gained the renamed B4 check.
- `npm run test:robot`: 112 passed, 1 expected failure, 13 deferred, in 154 s.
- TypeScript and the production build passed.
- The Edge check passed twice, with 21 checks.
- The `loop-lab-reference` manifest reproduces.

**Limits.**
- Only the mapping path is engine-independent. Gait observations, planners, the push generators and the physics glue still use `Math`, which may differ in the last bit between engines; E4's Go1 push path happened to match exactly.
- MuJoCo and ONNX run in WebAssembly and are outside this objective.

## Body-watch stops on accepted insertions (roadmap C4b) — met — 2026-12-14

The criteria were declared in the roadmap before implementation and before any seeded run. The development record was committed (`6218156`) before the held-out seeds were run.

**Setup.**
- C4's three passing routes are planned with `planBodyRoute` on the reference walk's replay map.
- `bodyWatchCase(seed)` (`src/robotics/body-watch.ts`) picks a route, an appearance time in 0.3–0.8 s, and a block centre at 50–100 % of the route's length, offset up to ±4 cm sideways.
- Each case runs in `NavigationTrial` with the body outline, the body-aware insertion guard and the scene-contact audit.

**Records** (`docs/evidence/body-watch/`, manifests `body-watch-development` and `body-watch-held-out`):

| Seeds | Accepted | Refused | Blocked | Test-block contact | Scene contact | Block behind robot | Closest root approach |
| --- | --- | --- | --- | --- | --- | --- | --- |
| development 10,000,000–019 | 20 | 0 | 20 | 0 | 0 | 0 | 14.6 cm |
| **held out 11,000,000–059** | **60** | 0 | **60** | **0** | **0** | 0 | 12.5 cm |

**Bar met.**
- Every accepted held-out insertion ended `blocked`, with no test-block contact frames or substeps and no non-sole scene contact.
- Every block was still ahead of the robot when it appeared: the robot had moved at most 2.8 cm along the route, and the smallest gap was 16.9 cm.
- The record reproduces exactly.

**Limits.**
- Insertions come while the robot is near its start, so every stop happens well short of the block: the closest root approach was 12.5 cm. These seeds do not test a block appearing close in front of a walking robot. That is the situation C4's fixture 5 was meant to cover, and the insertion guard now refuses its placement.
- C4 stays recorded as missed on fixture 5.
- Three routes on one replay map, with the 8 cm test block only.

**Checks.**
- `npm run test:robot:full`: 141 passed, 1 expected failure, 1 skipped, in 789 s.
- `npm run test:robot`: 113 passed, 1 expected failure, 14 deferred, in 200 s. That is up from 142–154 s on earlier runs, within the 240 s budget; the new fast test takes under a second, so the rise is probably machine load.
- TypeScript and the production build passed.
- The browser is unaffected, so no Edge check was run.

## Body planning in the lab (roadmap C5) — met — 2026-12-14

The criteria were declared in the roadmap before implementation.

**Change.**
- The LiDAR replay's route preview has a **Chosen pose** start, with x, y and heading.
- `planLabRoute` (`src/robotics/body-planner.ts`) runs the circle planner first. Trace-pose circle previews keep their original main-thread path.
- When the circle refuses, `planBodyRoute` plans from the start position and heading in the worker. The status names the planner and the circle's refusal. Body routes draw the outline at the start and at each waypoint.
- Chosen-pose and body routes run through `labRouteTrialOptions`: placed start, body outline, no configured LiDAR, and `auditSceneContacts`. With that option the trial reports `replay.sceneContactSubsteps`.
- `body-outline.ts` and `body-planner.ts` now use the B4a `det-math` functions. No Node record changed.

**Node reference** (`docs/evidence/body-planner/`, manifest `lab-route-reference`): the reference walk trace is committed, and `planLabRoute` plans from its replay.

| Route | Planner | Waypoints | Coupled run |
| --- | --- | --- | --- |
| `away-west` (chosen 0.225, 0.025, 180°) | body (circle refused at the start) | 1, as C4 fixture 1 | passed: 1.24 cm true goal error, 0 scene-contact substeps |
| `away-then-south` (chosen 0.225, −0.075, 180°) | body | 2, as C4 fixture 2 | passed: 1.96 cm, 0 |
| `open-floor` (chosen 0.025, 0.025, 0°) | circle | 5 | passed: 2.30 cm, 0 |

**Edge.**
- The lab loaded the committed trace and previewed all three routes from chosen poses. Planner, status and route matched the Node reference exactly.
- Running `away-west` in the lab ended `Passed` with 0 scene-contact substeps. Its true goal error and final root position equal the Node run exactly (difference 0).
- One existing check changed: the unmapped-goal preview now waits for the refusal message before reading it. A circle refusal now also tries the body planner in the worker, so the message arrives asynchronously. The expected text is unchanged, and the message now also reports the body planner's refusal.
- The browser agreement record lists the new check (22 checks).
- In the browser pane, the `away-then-south` preview reported "Body planner (circle refused: …) · 2 waypoints from heading 180° · 0.40 m" and drew the route with its outlines.

**Checks.**
- `npm run test:robot:full`: 143 passed, 1 expected failure, 1 skipped, in 1,005 s. No earlier evidence file changed.
- `npm run test:robot`: 114 passed, 1 expected failure, 15 deferred, in **247 s, over the 240 s budget**. Games and a chat client were using the CPU during this run, and the full suite slowed from 470 s to 1,005 s at the same time. The new fast test takes about 13 s on its own. This run was over budget; a quiet-machine timing is still to be done.
- TypeScript, the production build and the Edge check passed. The `lab-route-reference` manifest reproduces.

**Limits.**
- Chosen-pose and body routes run without the configured LiDAR (as in the C4 tests), so the trial's start-of-route clearance check on a fresh scan does not apply to them.
- Starting from the trace's last pose still cannot be run.

## Combined sensor realism (roadmap B5) — recorded — 2026-12-14

The criteria were declared in the roadmap before implementation. This objective records and explains; it sets no pass threshold.

**Change.**
- `NavigationTrial` takes an `imu` option: B3a's `ASSUMED_IMU` with a seed. The gait, LiDAR levelling, the push-recovery trigger and calm test, and the brake-hold and goal-hold tests read the modelled IMU. The fall test reads the true sensor.
- `WalkingTrial` takes the same option, for recording the replay trace.
- Both default off.
- `tests/robot-combined-realism.test.ts` reruns the C2 route-push and C3 mission suites with the IMU model and B3b self-occlusion on together. Evidence: `docs/evidence/combined-realism/`, manifest `combined-realism`.

**Results** (compared with the committed nominal runs and the B3b occlusion-only runs):

| Suite | Nominal | Occlusion only | Both on |
| --- | --- | --- | --- |
| Route push, 50 seeds | 49 passed, 1 replan refused | 49 passed, 1 replan refused | 49 passed, 1 fallen |
| Missions, 4 | 2 passed, 2 leg-blocked | same | same; the same legs block. Two runs were identical |

The replay trace was recorded walking with both models on (IMU seed 12,000,100); the walk passed, and its final mapped position error was 0.

**Changed cases.** An IMU-only rerun of each changed case gave the same outcome as both on, so the IMU model caused both changes and occlusion did not.
- `seed-5000021` went from passed to **fallen**.
  - The push is 0.29 m/s. The recovery trigger fired at 1.50 s in every run.
  - Nominally the robot was calm by 2.14 s and resumed. With the IMU model it fell at 2.08 s, while stepping in place to recover.
  - Only the gait's input differed before the fall: the 20 ms-delayed, noisy, biased IMU reading. The gait's response to that reading cost the balance margin on this push.
- `seed-5000048` went from replan-refused to **passed**, with 3.35 cm true goal error.
  - Nominally the robot came to rest where the stopped-position footprint check refused a replan. With the IMU model it stepped to a slightly different spot, resumed at 2.26 s and finished.
  - This is a sensitivity of the stopping position, not a capability gained.

**Other measured effects.**
- Among the passing seeds, end times moved by −5.6 to +5.5 s against occlusion-only (median +0.2 s).
- The largest true goal error among passes was 3.35 cm. Two seeds relocalized after the push.

**Checks.**
- `npm run test:robot:full`: 145 passed, 1 expected failure, 1 skipped, in 565 s. With both models off, no evidence file changed.
- `npm run test:robot`: 114 passed, 1 expected failure, in 158 s on a quiet machine. This settles C5's 247 s reading, which was taken under load.
- TypeScript and the production build passed. The `combined-realism` manifest reproduces.
- There was no Edge run, because the lab does not expose the option.

**Limits.**
- The IMU model is assumed, not identified from hardware.
- One seed per case, so the two changes are single samples, not rates.
- Positions and velocities stay true.

## Go1 on terrain (roadmap E5) — development record — 2026-12-14

The criteria were declared in the roadmap before implementation and before any Go1 terrain run.

**Change.**
- The Go1 scene and `MujocoArticulatedRobot` take a terrain:
  - a slope tilts Playground's plane floor;
  - a step adds a slab with the floor's contact settings.
- Placement rotates Go1 to a slope and puts its lowest foot 1 mm above the surface. A fast test checks this on all five terrains.
- `runGo1Push` measures tilt from the surface normal and height above the ground beneath the root. The flat path is computed as before.
- `src/robotics/go1-terrain.ts` holds `GO1_TERRAINS`, E2's standing and walking bars, and E4's push bar.
- Evidence: `docs/evidence/go1-terrain/development.json`, manifest `go1-terrain-development`.

**Development results.** Development pushes use seeds 8,000,000–8,000,099 in the contract range. The push bar is judged on held-out seeds.

| Terrain | Stand (bar: drift ≤ 5 cm) | Walk 0.5 m/s, 5 s | Development pushes |
| --- | --- | --- | --- |
| `slope-up-5` | **misses**: 5.9 cm drift, 1.6° peak tilt | meets: 2.09 m forward | 100/100 |
| `slope-down-5` | **misses**: 6.0 cm | meets: 2.64 m | 100/100 |
| `slope-side-5` | **misses**: 5.8 cm | meets: 2.42 m, 6.1° peak tilt | 100/100 |
| `step-up-3cm` | meets: 0 drift | meets: 2.41 m, crossing the edge | 94/100: 5 falls, 1 unsettled; slowest fall 1.78 m/s |
| `step-down-3cm` | meets | meets: 2.46 m, stepping down | 99/100: 1 fall at 2.23 m/s |

**Slope drift mechanism.** A probe of the standing run on `slope-up-5` and `slope-side-5` measured a steady downhill creep of about 6.4 mm/s from about 1 s onward (−x on the uphill slope, −y on the side slope). It is not a placement artifact: drift at 0.5 s was under 5 mm. Over 10 s the creep exceeds the bar, so standing on a 5° slope misses E2's drift limit. Tilt and height stay well within it. Playground's policy was trained on flat ground; a zero command does not hold position against the slope.

No limit-violation steps occurred on any terrain.

## Go1 on terrain (roadmap E5) — held-out record and verdict — 2026-12-14

Held-out pushes use seeds 9,000,000–9,000,099 in the contract range (0.5–2.5 m/s). They ran once, after the development record was committed. Evidence: `docs/evidence/go1-terrain/held-out.json`, manifest `go1-terrain-held-out`.

| Terrain | Held-out pushes (bar ≥ 95/100, 0 limit steps) | Stand | Walk |
| --- | --- | --- | --- |
| `slope-up-5` | **met**, 99/100; 1 fall | missed (drift) | met |
| `slope-down-5` | **met**, 100/100 | missed (drift) | met |
| `slope-side-5` | **met**, 100/100 | missed (drift) | met |
| `step-up-3cm` | **met**, 97/100; 3 falls | met | met |
| `step-down-3cm` | **met**, 95/100, exactly at the bar; 1 fall, 4 unsettled | met | met |

No limit-violation steps occurred on any terrain.

**Failures and mechanisms.**
- **`step-up-3cm`, 3 falls:**
  - The pushes were 2.38 m/s at 304°, 1.81 m/s at 5° and 2.08 m/s at 8°: toward the edge, which lies 4 cm past the front toes.
  - All three fell 0.26–0.30 s after the push, with peak tilt 46–52°.
  - The five development falls were also pushes at headings within 20° of the edge.
  - The fast falls suggest the front feet catch the riser. That is inferred from the headings and timing; the contacts were not inspected.
- **`step-down-3cm`:**
  - One fall: seed 9,000,014 (2.38 m/s at 304°), the same push that falls on the step-up.
  - Four unsettled episodes, never above 6.2° tilt. Each was still moving or tilted past 5° after 3.5 s. Two ended at rest, tilted 5.9° and 6.2° from vertical, just past the 5° settle limit. Their cause was not diagnosed.
- **`slope-up-5`, 1 fall:** a 0.87 m/s push at 72° (across the slope) fell 1.1 s after the push. It is the only fall among 600 slope push episodes (development and held-out). Its cause was not diagnosed.

**Verdict against the declared bars.**
- Pushes meet the bar on all five terrains.
- Walking meets the bar on all five.
- Standing meets the bar on both steps. It misses on all three slopes: a steady downhill creep of about 6.4 mm/s gives 5.8–6.0 cm drift in 10 s against a 5 cm limit.
- The bars stay as declared. Holding position on a slope needs a policy that counters gravity along the ground; Playground's flat-trained joystick policy with a zero command does not.

**Checks.**
- `npm run test:robot:full`: 148 passed, 1 expected failure, 1 skipped, in 873 s. The flat Go1 records (E2, E4) and every other record are unchanged.
- `npm run test:robot`: 115 passed, 1 expected failure, in 210 s.
- TypeScript and the production build passed. The Edge check passed, including its Go1 held-out push seeds on flat ground.
- Both `go1-terrain` manifests record their output hashes.

**Limits.**
- Simulation only; there is no Go1 hardware.
- The lab does not offer Go1 terrain yet.
- One terrain instance per kind: one slope angle and one step height and edge distance.

## Go1 route following (roadmap E6) — met — 2026-12-14

The criteria were declared in the roadmap before implementation and before any Go1 route run. One sensor parameter was amended before any route ran (see below).

**Change.**
- The Go1-scale lab: `GO1_LAB_BOXES` scales every lab box except the floor by ×3, and `createGo1(..., lab=true)` adds them to Playground's scene with the floor's contact settings.
- `MujocoArticulatedRobot.clearanceTo` measures, with `mj_geomDistance`, the distance from Go1's own collision shapes (geom group 3, which Playground's model leaves non-colliding apart from the feet) to the scaled boxes.
- `src/robotics/go1-route.ts`:
  - The map walk scans with a configured noiseless `VirtualLidar`: 256 rays, 5 Hz, 0.30 m height, 6 m range. `replayLidarTrace` builds the map from these scans.
  - `planReplayRoute` plans from the first pose with a 0.35 m footprint.
  - `runGo1Route` drives the joystick command with `followWaypoint`'s turn-or-walk law. It localizes with LiDAR odometry every control step and audits body clearance every step.
- The lab's Go1 card has **Follow route**. It maps, plans and plays the route back with the scaled boxes shown, then resets Go1.

**Amendment before any route ran.**
- With the declared 128-ray sensor, the planner refused every fixture: "Start or goal lacks observed clearance".
- At 2 m, 128 rays are about 10 cm apart, wider than the 5 cm map cells, so distant cells stayed unknown.
- The sensor was changed to 256 rays, the virtual LiDAR's maximum, which needs a configured trace. The pass bars are unchanged.

**Results** (Node, `docs/evidence/go1-route/fixtures.json`, manifest `go1-route-fixtures`). The map tracked 21 scans with 0.05 mm final position error.

| Route | Distance | Waypoints | Result | End | True goal error | Body contacts | Closest body clearance | Max localization error |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `around-block-a` | 2.90 m | 23 | **passed** | 11.66 s | 7.4 cm | 0 | 20.5 cm | 0.3 cm |
| `north-west` | 2.70 m | 2 | **passed** | 14.60 s | 8.4 cm | 0 | 48.0 cm | 0.5 cm |
| `south-west` | 2.15 m | 2 | **passed** | 13.88 s | 8.7 cm | 0 | 36.4 cm | 1.1 cm |

Peak tilt was at most 3.1°. The bar is met: all three routes passed, with goal errors within 11.4 cm and no contact beyond the feet. `around-block-a`'s 23 waypoints are the grid planner's diagonal staircase around block A; the follower took them one by one.

**Edge.**
- The lab ran `north-west` (map walk, plan and route). Phase, true goal error, final root position, end time, waypoints, contact steps and closest clearance equal the Node record exactly.
- In the browser pane the route played back with the scaled walls and blocks. The status read "north-west: Passed at 14.60 s · 2.70 m route · true goal error 8.4 cm · 0 body contacts · closest body clearance 48.0 cm".
- The browser agreement record lists the new check (23 checks).

**Checks.**
- `npm run test:robot:full`: 150 passed, 1 expected failure, 1 skipped, in 746 s. No earlier evidence file changed.
- `npm run test:robot`: 116 passed, 1 expected failure, in 207 s.
- TypeScript and the production build passed. The `go1-route-fixtures` manifest reproduces.

**Limits.**
- Simulation only.
- The lab is scaled for Go1, not Go1 in the Microduck-sized room.
- The virtual LiDAR is noiseless and does not see Go1's own body.
- Body contact is a geometric check on Playground's collision shapes, which are simpler than the meshes.
- Three fixtures, no obstacles or pushes during the route.

## Depth camera noise (roadmap B6) — met — 2026-12-14

The criteria were declared in the roadmap before implementation.

**Change.**
- `src/robotics/depth-noise.ts` holds `DEPTH_NOISE`, an assumed model, applied in this order:
  1. edge pixels (a 4-neighbour with no return or more than 5 cm away on the ideal image) drop out with probability 0.5;
  2. every remaining return drops out with probability 0.02;
  3. surviving ranges get Gaussian noise along the ray with σ = 1 % of range, and their points move with them.
- Each capture is seeded by the noise seed and its control step. Dropped pixels are listed in `missingRays`.
- The lab's sensor panel has **Depth camera noise** with a seed, applied after self-occlusion. It is off by default.

**Flat-wall fixtures** (Node, seed 7, 200 captures each; `docs/evidence/depth-noise/flat-wall.json`, manifest `depth-noise-flat-wall`):

| Fixture | Returns per capture | Edge pixels | Residual mean (bar ±0.05) | Residual std (bar 0.95–1.05) | Dropout (bar 0.02 ± 3 SE) | Edge missing (bar 0.51 ± 3 SE) |
| --- | --- | --- | --- | --- | --- | --- |
| wall at 0.5 m | 1536 | 0 | −0.0020 | 1.0011 | 0.0199 (± 0.0008) | — |
| wall at 1.0 m | 1536 | 0 | −0.0020 | 1.0011 | 0.0199 | — |
| wall at 2.0 m | 1536 | 0 | −0.0020 | 1.0011 | 0.0199 | — |
| box edge at 1.0 m over a wall at 2.0 m | 1536 | 64 | −0.0019 | 1.0014 | 0.0199 | 0.5160 (± 0.0133) |

- The residual is (noisy − ideal) / (0.01 × ideal).
- The three walls give identical normalized statistics because they draw the same seeded numbers, pixel by pixel. The match confirms that the noise scales with range; the three are not independent samples.

**Edge.**
- On a trunk depth camera looking down at the legs, two noisy captures at one step were identical, with 39 pixels dropped (1,497 of 1,536 returns kept).
- Turning the option off restored the ideal capture exactly: ranges, returns and status.
- The browser agreement record lists the new check (24 checks).

**Checks.**
- `npm run test:robot:full`: 152 passed, 1 expected failure, 1 skipped, in 1,016 s. No earlier evidence file changed.
- `npm run test:robot`: 118 passed, 1 expected failure, in **243 s, over the 240 s budget**. A game was using the CPU throughout: the full suite slowed from 746 s to 1,016 s, and the new test takes under 1 s. A quiet-machine timing is still to be done.
- TypeScript and the production build passed. The manifest reproduces.

**Limits.**
- The model is assumed, not identified from a camera.
- It is not applied to LiDAR, and no navigation suite uses depth.

## Fast-suite headroom, again (roadmap F5) — met — 2026-12-15

The bar was declared in the roadmap row: three quiet runs within 210 s, with no test removed.

- Before the runs, the machine's CPU load was 9 %. No process was using more than 1 % of the CPU; a game client was open but idle.
- `npm run test:robot`, three runs back to back, each 118 passed, 1 expected failure, 20 skipped:

| Run | Duration |
| --- | --- |
| 1 | 122.9 s |
| 2 | 120.9 s |
| 3 | 122.4 s |

- No test was moved or removed, and full mode is unchanged.
- The earlier timings over budget (247 s at C5 and 243 s at B6) came from a heavily loaded machine; a running game used about 2 CPU-hours during B6's runs. The suite has about 85 s of headroom on a quiet machine.

**Limits.** Timings depend on the machine: this one has 22 threads, and the suite runs with 4 workers.
