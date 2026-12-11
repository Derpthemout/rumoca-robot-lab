# Rumoca Robot Lab

An articulated robotics prototype in SLAM Web at `/robot.html`. The original UAV entry point remains at `/`.

## Run locally

```sh
npm ci
node scripts/assets.mjs
npm run dev:robot
```

On Windows PowerShell use `npm.cmd` if script execution policy blocks `npm`. Robot Lab includes its model and needs no Modelica library submodule. The original UAV examples require `npm run models:init`.

## Try the motion workflow

1. Leave **Move through simulated servos** checked. Expand **Joint targets** and move a slider, or select an end effector, edit its XYZ target in metres, and click **Solve IK target**.
2. Click **Run** to follow the target, **Pause** to edit it, or **Step 20 ms** for a single simulation step. Joint readouts show measured angle → commanded angle. The IK residual describes the solved target; the actual robot follows over time.
3. **Reset episode** restores the episode's initial pose, zero velocity and time zero. **Neutral pose** starts again at the bounded zero pose. Applying servo parameters starts a new episode at the current pose.
4. Attach a depth or LiDAR sensor to a link/site. **Capture sensor** samples once; enable **Capture at 5 Hz** before running for timestamped captures. Images retain their capture timestamp between samples.
5. Under **Reaching benchmark & recordings**, leave seed 42 and left_foot selected, then click **Run seeded reach**. This starts at neutral and runs a deterministic IK target-hold baseline. **Export rollout** saves observations, normalized actions, rewards and termination/truncation flags.
6. **Export motion recording** saves manually run steps and live sensor samples. Recording stops at 3,000 steps (60 simulated seconds); export and reset to continue.
7. **Download Modelica** exports the actual generated equations. **Export experiment** saves profile, commands, servo settings and sensor mount. Import restores a bounded pose at time zero with zero velocity; it does not resume a transient or replay sensor images. `measuredQ` preserves any compliant-stop overshoot separately.

Uncheck simulated servos to edit poses instantly using Rumoca forward kinematics.

## What Rumoca does

Rumoca 0.10.3 compiles the generated Modelica and evaluates every forward-kinematics query. In motion mode it also integrates the second-order joint servo equations, torque saturation and compliant joint stops. JavaScript supplies targets and computes bounded position IK using finite differences of Rumoca evaluations; it does not integrate substitute robot dynamics. Compilation and simulation run in a worker.

The generic versioned JSON profile supports revolute trees, offset pivots, frame rotations, sites and visuals. Included Microduck geometry has 14 modeled actuated hinges and published STL meshes. This is not a general URDF/MJCF importer.

`src/robotics/reach-environment.ts` exposes `ReachEnvironment.reset(options)` and `step(action)`. Each action is one absolute target per joint normalized to [-1,1]. Observations include angles, velocities, goal, end-effector position and simulation time. Reward is distance progress minus time-weighted distance and squared actuator torque, plus a success bonus. Success requires <1 mm position error and joint speeds <0.05 rad/s; timeout is reported separately. The baseline uses IK, not a learned policy.

## Fidelity boundaries

In the joint lab, the root is fixed. Each joint has independent, approximate inertia and servo parameters; these are teaching defaults, not identified Microduck motors or coupled rigid-body dynamics. Stops are compliant and may briefly overshoot. Excessive penetration faults the simulation until reset. The joint lab has no gravity or ground contact. The separate reduced-order stepping experiment below adds free translational and rotational body/contact dynamics, but not coupled multibody dynamics, collision-aware IK or orientation IK.

Depth and LiDAR rays intersect a demonstration scene. Ranges are radial metres, with +X forward / +Y left / +Z up. Joint-lab sensors are ideal. In the coupled simulation, the configurable level LiDAR adds seeded range noise, dropout, scan rate and latency. Neither has robot self-occlusion or a calibrated hardware sensor model. Convert radial to axial depth before using an axial-depth SLAM contract.

The reaching reset/step interface and `RobotEpisode` are the episode contracts. A Node evolution-strategies trainer produced the push-recovery residual policy. That policy and the pinned VelStand gait policy run through ONNX in Node and in the browser, and both are evaluated only in simulation. There is no SLAM connection, second real robot (the synthetic sled is a test fixture), or real-robot control. The existing UAV estimator is not connected to this page. Planned work is in [the robot lab roadmap](docs/plans/robot-lab-roadmap.md).

## Validation

`npm run test:robot` is the everyday check, budgeted at 4 minutes on the development machine (148 s measured with 4 vitest workers; it assumes at least 4 free cores). `npm run test:robot:full` adds the frozen held-out sweeps (about 9 minutes; 519 s measured), `npm run test:variants` reruns the model-variant set, and `npm run eval:recovery -- --workers 4` checks every frozen recovery set in parallel, and `npm run eval:gait -- <policy.onnx>` compares a walking policy trained elsewhere with VelStand v8 (see `docs/plans/gait-policy-brief.md`); see the F2 section of `docs/evidence/robot-lab-validation.md` for which command checks each evidence file. `npm run test:robot` covers robot behavior against real Rumoca WASM, covering FK/IK, offset pivots, sensor transforms/ranges, dynamic response, torque caps, reset/replay and reaching episodes. `npx tsc --noEmit` checks the full project. A full production build uses `npm run build` after installing assets and initializing the Modelica submodule.

See `docs/evidence/robot-lab-validation.md` for recorded checks and their limits.

## Sources

- SLAM Web: https://github.com/CogniPilot/slam_web
- Rumoca: https://github.com/CogniPilot/rumoca (pinned 0.10.3)
- Microduck model/meshes: https://github.com/pollen-robotics/microduck_rl
- Microduck runtime: https://github.com/pollen-robotics/microduck

Licenses and content hashes are in `public/robots/`. Upstream XML is preserved unchanged; its inertial and collision semantics are not imported into the simplified servo model.

## Mapping and route planning

1. Open **Mapping & route planning** and click **Set level mapping LiDAR**. This mounts a horizontal LiDAR 0.1 m above the root and clears the previous map.
2. Click **Capture sensor**. The map shows observed free cells in light teal, occupied cells in dark ink and unknown cells in gray. The small cyan marker is world origin. Live 5 Hz captures also accumulate when enabled.
3. Keep start `(0, 0)`, goal `(-0.5, 0)` and footprint radius `0.1 m`, then click **Plan route**. An orange route appears through observed free space. Change the coordinates to explore other goals. Unknown space and insufficient footprint clearance cause a clear failure instead of a speculative route.
4. **Export map** saves the 5 cm, 6 × 6 m grid, bounded evidence scores, scan height, pose-source annotation and planned cell-center route with footprint radius. **Clear map** begins a new mapping session. Importing a robot clears its map.

The ground-truth mode uses sensor transforms from Rumoca; occupancy accumulation and grid search run in TypeScript. The estimated-pose mode below adds local LiDAR odometry, but neither mode closes loops. Depth images are not fused. Tilted LiDAR and scan-height changes are rejected to avoid mixing different horizontal slices. Use **Clear map** before deliberately changing scan height.

The planner uses equal-cost four-neighbor search with circular-footprint inflation and blocked unknown cells. Its result is a grid-center path, not a trajectory, gait or motor command. The scan-height slice can miss low obstacles, overhangs and unsupported ground. There is no full-body collision check. The execution experiment below accepts short forward routes. A single stationary scan has limited coverage; moving a sensor offset adds known-pose observations, not robot locomotion.


## LiDAR odometry and Rumoca sensor sweep

Click **Run Rumoca sensor sweep** under Mapping & route planning. Rumoca integrates a separate virtual sensor rig for 2 seconds (41 samples), moving it 6 cm in X, 2 cm in Y and turning 0.04 radians. The robot remains fixed. Range scans feed a local scan matcher, which estimates motion and builds the occupancy map. Cyan is ground truth; pink is the estimate. Drift, fit residual and matched-return overlap appear below the button. **Plan route** works on the resulting estimated-pose map.

**Export map** includes estimated/truth pose histories, timestamps, drift, residuals, overlap and the sweep's generated Modelica. Clear the map before returning to mounted sensor captures; mixing the two streams is blocked.

For manual experiments, select **LiDAR odometry (first pose anchored)**, set a level mapping LiDAR and capture. Make small sensor-offset or yaw changes and capture again. The first valid scan uses the known Rumoca pose as the map anchor. Later optimizer updates receive only radial ranges, never ground-truth XY/yaw or world hit points. Truth remains available separately for diagnostics. Height and horizontal orientation are validated using the simulation's sensor frame.

The matcher uses iterative closest surface-segment alignment with trimmed correspondences, bounded movement, minimum overlap and residual checks. Tracking failure stops fusion until **Clear map**; it does not silently substitute ground truth. Feature-poor, repetitive or symmetric geometry and large inter-scan motion can fail or yield plausible but incorrect estimates. These heuristic quality checks do not guarantee localization accuracy.

This is local LiDAR odometry plus occupancy mapping, not a complete SLAM backend. There is no loop closure, global relocalization, pose graph, uncertainty propagation, learned policy or walking controller. Rumoca owns the sensor sweep and robot physics; TypeScript implements this scan matcher. The original UAV SLAM pipeline is not reused by this prototype.


## Ground contact and stepping

Click **Try four steps** in **Ground contact & stepping**. Unlike the sensor sweep, this moves the rendered robot: it begins from a crouched, narrowed stance, settles onto the ground, transfers support, and alternates four short steps. **Stop** freezes after the current step. **Return to joint lab** restores the saved normal robot state. **Export stepping** saves the contact/servo Modelica, per-step body and joint states, foot positions and controller phase.

Rumoca integrates gravity, compliant vertical foot forces and a friction-limited horizontal centroidal controller. The joint servos and free rigid body advance as separate models at 5 ms intervals; controls and recordings update at 20 ms. Assumed parameters are 0.6 kg mass, 1500 N/m contact stiffness, 20 Ns/m contact damping and friction coefficient 0.6. They are illustrative, not calibrated Microduck parameters. Each displayed support patch is an approximate 6 × 3.6 cm rectangle that rotates with the body; the margin readout uses the bounding box of active contact corners, not a full support-polygon balance proof.

The controller waits for support before lifting a foot, checks touchdown before changing support, and stops on unreachable targets, support timeout or excessive falling speed. The demonstration requests 15 mm advance and 12 mm lift per step. The tested run completed in 10.5 simulated seconds, lifted both feet about 11.7 mm, advanced each foot about 30 mm over two steps, and held commanded foot IK residual below 0.5 mm.

**This is a reduced-order stepping experiment, not validated free balancing.** Body orientation is now free: Rumoca integrates quaternion orientation and angular velocity from contact torques. A contact-pressure controller provides bounded balance feedback. Contact forces do not feed back into the independent joint torque dynamics; individual sole articulation, full collision meshes and articulated inertia remain unmodeled. Limited straight-route execution is described below; terrain traversal and hardware command output are not implemented. The separate mapping and odometry workflows remain available after returning to the joint lab.


## Follow a short mapped route

1. Click **Set level mapping LiDAR**, then **Capture sensor**.
2. Leave start X/Y at `0, 0`, set goal X/Y to `0.075, 0` (the new default), and keep radius at `0.1 m`.
3. Click **Plan route**, then **Follow short route**. The experiment initializes the robot's foot-midpoint at the first planned cell center, settles vertically, and executes alternating steps along the route. The planner snaps coordinates to 5 cm cell centers; this example is a 5 cm path from (0.025, 0.025) to (0.075, 0.025).
4. Watch goal error and contact forces in **Ground contact & stepping**. **Stop** interrupts after the current step. **Return to joint lab** restores the saved joint-lab state. **Export stepping** includes the accepted route, expected step count and measured goal error for each state.

Execution currently accepts only straight +X paths up to 10 cm, with at least 10 cm footprint clearance in the map. Turns, backward paths, long paths, stale blocked routes and malformed map snapshots are rejected before a new experiment starts. The worker independently validates the received occupancy grid and route. A tracking-corridor guard stops the run if the measured foot-midpoint deviates too far; completion requires both the final touchdown and goal error below 5 mm.

This connects the existing reduced-order free-body gait to a static map. It does not add yaw turning, dynamic replanning, online SLAM feedback or full-body terrain collision checking. The navigation reference is the midpoint between the feet, not the root origin. Route initialization deliberately places the experiment at the route start; it is not navigation from the saved joint-lab pose. The mapped horizontal slice may miss low obstacles and overhangs.

## Free body rotation and balance — current model

The upright constraint has been removed from the stepping experiment. Rumoca integrates body translation, quaternion rotation and angular velocity. Eight compliant foot corners produce nonnegative normal forces, friction-bounded tangential forces and actual lever-arm cross force torques. No orientation reset or airborne restoring torque holds the body upright.

Leave **Contact-pressure balance controller** enabled for stepping. It redistributes the available normal force among contacting corners to pursue a roll/pitch feedback target. It cannot apply forces through airborne feet or supply an arbitrary body torque. Uncheck it to compare passive contact behavior. **Initial body roll** accepts ±30 degrees. **Balance test** runs a two-second standing experiment; **Try four steps** exercises the gait. Falls and controller stops are reported as failures, not successful completion, and the final rotated state remains visible.

The body has assumed isotropic inertia 0.0025 kg m² and mass 0.6 kg. Its fixed COM approximation lies at the initial foot-midpoint XY and root height. All robot and sensor frames use the full rigid-body transform, and IK targets use its inverse. Export version 3 records quaternion, angular velocity, torque, per-corner contact forces, controller settings and the generated Modelica.

This removes the kinematic upright lock, but does not make the simulation a calibrated multibody digital twin. Active pressure allocation assumes foot-wrench authority without proving the joint actuators can supply it. Sole patches rotate with the body rather than individual ankle orientation. Coupled joint reaction forces, full mass distribution, realistic soles and hardware validation remain future work. The simulation stops at a 45-degree tilt or low COM height; this termination condition is not an upright constraint.

## Coupled Microduck physics

With the bundled Microduck loaded, open **Coupled full-body simulation** and click **Open coupled simulation**, then **Play**. The default run releases the robot at 0.22 m with 15° of initial roll. Use **Pause**, **Step 20 ms**, or **Reset drop** to compare runs. While paused, adjust the **Joint targets** sliders or capture a mounted sensor from its current simulated frame. **Return to Rumoca lab** restores the saved Rumoca pose.

MuJoCo 4.0.1 solves Microduck's free root and all 14 actuated hinges together at 2 ms per physics step. The published MJCF provides individual body masses and inertia tensors, hinge and actuator limits, position servos, and collision meshes. This lab adds its shared scene boxes and enables the outer trunk and head meshes for scene contacts. The published self-collision rules remain active. Controls request joint angles. Motion of those joints reacts back on the root, and scene contacts act on the articulated model.

The current actuator model uses the published MJCF position-servo parameters. Hardware calibration still needs measured motor-response and contact traces. The Rumoca experiments remain the entry points for Modelica IK, stepping and short-route following.

### Standing trial

In **Coupled full-body simulation**, open the model and select **Run standing trial**. The default starts from a 5° roll. Each trial resets to a crouched stance with the lowest sole just above the floor, settles for 0.5 simulated seconds, then evaluates a five-second hold. Set the trial roll to 0° for an unperturbed run or to -5° to test the opposite direction.

The controller reads the MJCF IMU orientation and gyro and checks each sole's floor contact. It adjusts the hip and ankle position targets at 50 Hz. A pass requires two-foot support in at least 95% of hold samples, tilt within 10° throughout the hold, and two-foot support with tilt within 5° at the end. A fall stops the trial if tilt reaches 45° or both feet lose floor contact for 0.35 seconds. **Pause** and **Play** suspend and resume the same trial. **Reset drop** restores manual joint control.

The crouch and gains are tuned for the bundled Microduck model on the lab floor. The recovery test varies the starting orientation. It does not model a measured push, uneven terrain, or a hardware-calibrated IMU.

### Reference walking and turning

After opening the coupled simulation, select **Run reference walk** or **Turn 90° left**. Each trial starts near the floor from the published reference pose and settles before issuing a motion command. **Pause** and **Play** suspend and resume. **Reset drop** returns to manual joint targets.

Both trials run Pollen Robotics' pinned VelStand v8 ONNX policy locally at 50 Hz. The policy reads simulated IMU and joint feedback and outputs bounded position targets. MuJoCo computes the physical response. The forward trial checks four alternating supported landings and at least 5 cm of travel. The turn checks a 90° heading within 10° and no more than 5 cm of translation. Both require two consecutive seconds of stable support after the stop. The coupled gait uses the published policy while the separate Rumoca mode provides IK and reduced-order route execution.

The bundled policy, runtime and MuJoCo assets load on the first locomotion trial. After updating the checkout, run `npm ci` to install the pinned inference dependency. [Policy source](https://huggingface.co/pollen-robotics/microduck-policies/blob/v8/velstand.onnx)

### Follow the LiDAR corner

Select **Follow LiDAR corner route** in the coupled simulation. It scans the lab, plans an L-shaped route to the demonstration goal, and gives the reference gait forward and yaw commands based on the scan-matched pose. Passing requires visiting both waypoints, coming within 3.8 cm of the final cell center, and holding a stable stop for two simulated seconds. Lost tracking, a fall or a timeout ends the trial with its outcome visible.

The demonstration uses an ideal level 2D LiDAR at a fixed 13.5 cm height. The simulator places the scanner using the root's XY position and yaw. After the initial known anchor, the navigation commands use estimates from successive scans. Ground truth is used to generate scans and measure localization error. The occupancy planner checks a 10 cm footprint against the observed map before starting. This trial covers one static lab route.

**Export simulation trace** downloads timestamped joint targets, measured positions and velocities, computed actuator torques, IMU orientation and angular velocity, and left/right sole contact flags. The trace starts over with each reset or new trial and retains up to 3,000 samples. Use the ordered joint names and units in the file to line up real recordings for calibration.

### Record observations from a mounted sensor

In the coupled simulation, choose a frame and either depth or LiDAR under **Sensor mount**. Set the local offset in metres and roll, pitch and yaw in degrees. **Capture sensor** records one observation at the current simulation time. Select **Record sensor captures automatically** before playing or stepping to sample as the robot moves. Resetting or starting a new trial clears the previous recording.

**Export simulation trace** includes up to 200 observations in `sensors`. Join an observation's `simulationTime` to `samples[].time` in the same file. Each observation carries its frame name, local mount settings, world position and row-major rotation, sensor mode, ray dimensions and radial ranges in metres. A null range represents a valid no-hit ray by default. An imported LiDAR scan can use the optional `missingRays` array of zero-based indices to identify null ranges that were never measured. The depth model has a 60-degree horizontal field of view. LiDAR uses one 360-degree sweep. Both use +X forward, +Y left, +Z up and a 3 m maximum range. The exported ranges and pose are sufficient to reconstruct the displayed point cloud. Multiple manual observations can share the same physics timestamp.

MuJoCo supplies the moving link and site frames after Rumoca verifies the model geometry at startup. The lab raycasts against the simulated room and floor with ideal rays and scene-only occlusion. Sensor calibration, exposure timing, noise and robot self-occlusion remain outside this model. The LiDAR corner trial uses a separate fixed-height scanner.

### Replay a walking LiDAR trace

Open the coupled simulation and select **LiDAR**, **Use level virtual mount for coupled LiDAR**, and **Record sensor captures automatically**. Run the reference walk and export the simulation trace. In **Replay recorded LiDAR**, select that file and click **Replay LiDAR**. The map shows the recorded scanner trajectory in cyan and the scan-matched trajectory in pink. Export the replay report for the occupancy grid, per-scan errors and reasons for any skipped observations.

The level virtual LiDAR follows simulated root XY and IMU yaw at a fixed 13.5 cm world height. This is an ideal scanner with stabilization and height control assumed. Replay also accepts compatible horizontal mounted LiDAR observations. It uses one scan configuration and a consistent height slice within 5 mm of the first fused scan. The first scan anchors the map to simulation truth. Successive scans supply range-only local odometry. Recorded pose measures drift, and tracking loss freezes the map. Replay operates on the saved observations and has no loop closure or relocalization.

### Configure the level virtual LiDAR

In the coupled lab, select **LiDAR**, **Use level virtual mount for coupled LiDAR**, and **Record sensor captures automatically**. Open **Level LiDAR settings** and enable **Apply settings to automatic recording**. Set the fixed world height, maximum range, ray count (64, 128, or 256), capture rate (5, 10, or 25 Hz), seed, and noise, dropout and latency. Start a new trial to apply the settings. The default recorder still captures at 5 Hz when the settings are off.

Configured captures record separate simulation timestamps for capture and delivery. The seed controls independent uniform range noise and dropped measurements. A dropped hit is listed in `missingRays` and supplies no occupancy evidence. Replay uses the capture time to reconstruct the trajectory from the delivered samples, checks their recorded configuration, and continues to reject tilted or changing-height observations. Coupled replay navigation inherits the configuration from the trace. It waits for the first delivered scan to check clearance and exports the configuration and the latest capture and delivery times it actually consumed. The configurator models only the ideal level virtual mount. Manual and depth captures continue to use their existing controls.

The verified navigation profile is 64 rays at 10 Hz, 2.5 m range and 14 cm height, with 1 mm noise, 2% dropout and 40 ms latency. At 5 Hz the same route loses scan tracking at its corner, and navigation stops with **Tracking lost** rather than continuing on a degraded estimate. Other combinations are untested for navigation.

### Preview a route on the replay map

After replaying a trace, use **Route preview** to choose the first or last estimated scanner position as the start. Set a goal in the replay map's XY coordinates and choose a circular footprint radius from 0.10 to 0.50 m. A valid preview appears in gold on the zoomed map. **Export replay report** includes the requested start and goal, start timestamp, footprint, distance and grid-cell waypoints. The planner uses 5 cm cells and blocks occupied and unknown cells across the entire footprint. A preview requires at least two mapped scans with tracking intact. The path represents clearance in the simulated horizontal slice.

### Run a replay route in the coupled simulation

With the coupled simulation open, replay a recording made with **Use level virtual mount for coupled LiDAR** and preview a route from **First estimated position**. Select **Run coupled route**. The worker rebuilds the preview from its saved replay, places Microduck at the recorded initial pose, and checks the whole grid path for clearance in a fresh scan. The trial supports up to 40 cm of grid path and up to three turning or goal waypoints. After initialization, live LiDAR scan matching supplies the pose estimate, and the same VelStand policy and MuJoCo physics used by the corner trial drive the robot.

A pass requires a stable two-second stop within 3.8 cm of the final grid cell by both the estimate and the simulated root position. The trial stops on lost tracking, a fall, or the 22-second deadline. **Export simulation trace** includes the previewed route, waypoint progress, estimated error, and true final error. The fixed-height scanner, known starting pose, static lab and circular footprint are simulation assumptions. The fresh clearance check covers the horizontal scan slice.

### Test an obstacle stop

Replay routes check live LiDAR hits against the corridor to the remaining waypoints. A hit inside the footprint radius cancels forward and turn commands. Microduck must settle with both feet supported for 0.5 seconds to report **Stopped for obstacle**. Export the simulation trace to see the detected hit and its timestamp.

To reproduce the test, preview the default replay route, enable **Add a test block at the goal after 0.8 s**, and select **Run coupled route**. The 8 by 8 by 24 cm collidable block appears at the snapped goal after 0.8 simulated seconds. This option requires a route at least 20 cm long. The trace records the block position, sampled robot contacts and minimum planar distance from the simulated root to the block. Those measurements describe the simulated test. Obstacle detection relies on the fixed-height virtual LiDAR and the estimated pose. The trial ends at the stop and leaves rerouting for a later objective.

### Run the obstacle scenarios

Record and replay the reference walk from its default starting pose using the level virtual LiDAR. In **Replay recorded LiDAR**, select **Run obstacle scenarios**, then **Export scenario report**. The runner uses the reference 25 cm path and an independent MuJoCo instance. It runs six fixed cases covering an unobstructed route, an off-route block, three on-route blocks at different positions and times, and an unsafe insertion. Each case resets the model and walking controller before the trial.

The report compares the result with the expected outcome and includes goal error, stop and detection times, contact counts for every 2 ms physics substep while the block is active, and sampled minimum root-to-box distance. That distance is a horizontal measure from the root, separate from contact evidence. The fixtures use the ideal level scanner and a static lab with one collidable block per case.

### Stop, replan and resume

Enable **Try one detour if the route becomes blocked** before running a replay route. Microduck brakes with the same stable-stop criteria while LiDAR continues to update its estimated pose and occupancy map. Once stopped, it plans from the latest estimate to the original snapped goal. The planner adds 2.5 cm of footprint margin where possible, checks sampled cells along each shortcut, and caps the grid path at 80 cm and six controller waypoints. The gait and MuJoCo clock continue in the same episode. A blocked or unknown goal, insufficient clearance at the stop, or a missing route leaves the robot stopped with a reason. A second obstruction triggers another stop without another detour.

Use **Run detour scenarios** after replaying the bundled reference walk to try three intermediate block placements and a blocked goal in a separate MuJoCo instance. Export the report for the detour waypoints, stop time, number of scans fused during braking, goal hold, true goal error, and contact substep counts. The reference detour fixture permits an initial path up to 50 cm. It uses the ideal level scanner and the same static lab and walking policy as replay navigation.

### Stress test a LiDAR trace

With the same trace selected under **Replay recorded LiDAR**, choose a seed and select **Run stress test**. The five conditions compare the recording as captured, uniform range noise up to 5 mm in either direction, 20% missed returns, both errors together, and 95% missed returns. Each condition starts with the same recorded anchor scan. Comparing the last tracked time and position error shows whether a condition followed the whole walk or stopped early. Use **Export stress report** for the exact values, range counts and tracking failure details.

The errors are synthetic and independently drawn for each recorded hit. Dropped hits supply no occupancy evidence. A valid ray with no hit still supplies free-space evidence out to maximum range. The report counts how many missing rays the mapper skipped and how many cells it observed. When a condition and the baseline reach the same final scan, the report also counts cells marked free in the condition and occupied in the baseline. This measures the difference between two replay maps. It is not a comparison against surveyed ground truth or a calibrated sensor failure model.

### Compare two Microduck traces

Repeat the same simulation trial twice, or vary one setting such as the initial roll for a quick comparison. After each run, use **Export simulation trace**. Open **Compare Microduck traces**, select the reference and candidate files, then click **Compare traces**. The joint plot shows both runs together, and the results report position, command, IMU orientation and sole-contact differences. **Export report** saves the metrics and input filenames as JSON. Files are read locally in the page.

The comparison uses elapsed time from the first sample in each trace. Set a **Candidate delay** only when you know the time offset. A positive value moves the candidate later. Samples are compared on a 50 Hz grid over the overlap without extrapolation. Measured angles are interpolated linearly and IMU orientations by shortest-arc quaternion interpolation. Commands and contact flags hold their last value between samples. Gaps over 0.25 seconds are skipped and reported in the sample coverage. Contact events pair with nearby events of the same state change within 250 ms. Check command error and event counts before interpreting the response metrics.

When hardware becomes available, convert its recordings to the same version 1 JSON format and set `source` to `hardware`. Include unique `jointNames`, `units` with `time: "s"`, `q: "rad"` and `command: "rad"`, and strictly increasing sample times with one `q` and `command` value per joint. Use the same joint signs and zero offsets as the simulator. Optional `imu.orientation` and `support` must be present throughout their trace or omitted throughout. The IMU must use the simulator's world and body axes and `quaternionOrder: "w,x,y,z"`. If measured contact flags are available, use `supportOrder: ["left", "right"]`. The report leaves metrics blank when either input lacks a channel.

### Seeded navigation benchmark

Open **Seeded navigation benchmark** and click **Run 20 trials**. The benchmark uses a separate MuJoCo instance, so it leaves the interactive trial and its recording intact. **Stop** finishes the current trial before returning partial results. **Export results** saves the seed, model and policy identifiers, tested scenarios, and outcomes.

Each batch tests 20 consecutive seeds with 32-bit wraparound. A seed varies start X/Y by up to 1.5 cm per axis, starting yaw by up to 4°, roll by up to 3°, and sole-to-floor sliding friction from 0.65 to 1.25. The ideal LiDAR uses independent, bounded uniform range error with a per-trial half-width between 0.5 and 4 mm. Scans share a known initial anchor in the map, as in the standard corner trial. All trials use the same goal and static lab scene.

A pass requires the controller to complete its two-second hold and finish within 3.8 cm of the final map cell center in the simulator. The report separates falls, tracking losses, timeouts, planning failures, and cases that pass the controller's estimate but miss the true goal tolerance. The completion rate uses all completed trials as its denominator. Mean end error uses trials with a planned goal. Repeat the same seed and build to compare controller changes.


### Robot episode interface (developers)

`src/robotics/episode.ts` defines the shared contract. A robot provides a `RobotDescription` (name, source, joint order and limits, control step, physics timestep, sensor and control capabilities) and implements `resetSupported`, `setCommand`, `step` and `snapshot`. A controller adapter declares the control capabilities it requires, supplies its initial pose, and maps states to joint-position targets. `RobotEpisode` checks capabilities, joint counts, limits and LiDAR support up front, then runs reset/step/observe with the configured level virtual LiDAR and exports a `robot-episode` v1 record. Root pose in the export is labelled simulation truth for evaluation.

`src/robotics/episode-robots.ts` adapts Microduck (`MicroduckEpisodeRobot`, `MicroduckReferenceGaitController`) and provides a generic free-root MuJoCo backend (`MujocoArticulatedRobot`) used by a synthetic two-skid sled. The sled exists only to exercise shared orchestration; it is not a hardware model. A generic importer and Spot or humanoid models are out of scope.

### Stance pose targets (developers)

`src/robotics/stance.ts` expresses both foot poses in the trunk frame. `offsetStance` builds targets as trunk displacements relative to fixed feet (forward, lateral, crouch, yaw, and an optional left-foot lift). `solveStance` solves each 5-joint leg with `solvePoseIK` from `src/robotics/pose-ik.ts`, using Rumoca FK through `RobotRuntime.framesFor`. `previewStance` in `src/robotics/stance-preview.ts` places the solution in a dedicated MuJoCo instance and returns a `stance-preview` v1 record. Its verdict is `feasible`, `unreachable` (IK residual above 1 mm or 1 degree), `colliding` (any self or non-sole scene contact), or `unsupported` (a sole more than 3 mm above the floor, or a sole tilted more than 6 degrees).

Microduck legs have hip yaw, roll and pitch, knee and ankle pitch, but no ankle roll. A foot that keeps its orientation moves only within its leg plane, so lateral trunk shifts with level feet are unreachable, and crouch targets follow each leg plane. The preview is static and does not execute poses dynamically.

### Supported stance execution (developers)

`executeStance` in `src/robotics/stance-execution.ts` previews a target first. Only a feasible target reaches the live simulator. It then runs `SupportedStanceController` through `RobotEpisode`, ramping from the standing pose over 2 s and holding for 3 s. The controller commands the IK joint targets plus three terms: holding torque divided by servo stiffness, ankle-pitch and hip-roll balance from the simulated IMU (the same gains as `balanceCommand`), and a slow integral trim from joint encoders. The preview obtains holding torques with `CoupledMicroduck.staticHoldTorques`, which settles the pose in the preview instance with temporarily stiffened actuators and then restores the published gains. Execution counts physics substeps with any self or non-sole scene contact through `auditProhibitedContacts`.

### Push-recovery training (developers)

`src/robotics/recovery-environment.ts` defines the `microduck-push-recovery` v1 contract. The robot stands under `SupportedStanceController`, receives a seeded horizontal push of 0.10–0.35 m/s at 0.4 s, and runs for 2.4 s. A policy observes IMU roll, pitch and three gyro rates. Its three outputs in [-1, 1] add up to 0.25 rad of mirrored ankle-pitch, hip-pitch and hip-roll residuals. Success, falls, limit violations, effort and reward are defined in `RECOVERY_CONTRACT`.

`npm run train:recovery -- --out <checkpoint dir> --evidence <dir>` bundles `scripts/train-stance-recovery.ts` with esbuild into a task directory under the system temporary folder. It then trains a 5-8-3 tanh MLP with antithetic evolution strategies (seed 1, 30 iterations, 8 pairs, 8 episodes per candidate). A checkpoint is written after every iteration. The iteration selected on 32 validation seeds is evaluated against the baseline on the frozen held-out seeds 1,000,000–1,000,099 and exported as ONNX opset 13 by `exportMlpOnnx` in `src/robotics/policy-mlp.ts`. The committed policy, ONNX file and training report are in `docs/evidence/push-recovery/`. `--trainer stepping` instead trains a residual on the gait while it is stepping, using strong pushes (`STRONG_PUSH`, 0.40–0.80 m/s).

### Run the push-recovery policy in the browser

Under **Push recovery policy**, **Run push recovery** compares the stance controller with and without the trained residual policy (`public/robots/push-recovery-policy.onnx`, identical to the evidence copy). It uses the first ten frozen held-out pushes and runs them in a separate MuJoCo instance, so the interactive simulation and its recording are unchanged. **Export recovery report** saves the per-push outcomes and summaries.

### Stepping push recovery

`RecoveryEnvironment.runStepping` keeps the stance controller until the IMU reports a disturbance, after 0.3 s: horizontal gyro rate above 0.6 rad/s or tilt above 0.07 rad (`STEPPING_TRIGGER`). The pinned VelStand gait policy then takes over with a zero velocity command for the rest of the episode. The push itself is never given to the controller. **Run push recovery** in the robot lab includes stepping alongside the other two controllers. The held-out record is `docs/evidence/push-recovery/stepping-report.json`. `sweepPushes` in `src/robotics/recovery-sweep.ts` measures a controller's boundary on a fixed grid of push speeds and headings. The measured record is `docs/evidence/push-recovery/push-boundary.json`. `runSteppingHandBack` returns control to a stance controller that ramps back to the standing pose once the robot is calm; its record is `docs/evidence/push-recovery/hand-back-report.json`. `runRepeatedPushes` adds a second push after the robot is calm under stance control again; its record is `docs/evidence/push-recovery/repeated-push-report.json`.

### Swept-body route clearance

Replay routes and detours in the coupled simulation must clear the robot's ground-plane outline as well as the circular footprint. The outline comes from Rumoca placing every visual-mesh vertex (`src/robotics/body-outline.ts`). It is swept along each leg and through each in-place turn with a 2 cm margin. A refused route reports where the body would collide.

### Rumoca geometry check for coupled simulation

Opening a coupled model now checks all 22 link/site frames against the existing Rumoca Modelica tree at three joint configurations. The check accounts for the free root's translation and rotation. The model status shows **Rumoca geometry checked (3 poses)** after success. A position discrepancy over 1 micrometre or a rotation-matrix element discrepancy over 1e-6 blocks that coupled instance with a geometry-mismatch error. Trace and navigation-benchmark exports include `model.modelAgreement`. The checks use a new coupled instance and leave the current joint-lab episode unchanged.

Rumoca compiles and evaluates the profile's forward-kinematics equations; the TypeScript IK solver queries those evaluations. Rumoca also integrates the separate independent-servo and reduced-order contact experiments. MuJoCo handles the coupled model's free-root articulated dynamics, contacts and position actuators; the ONNX VelStand policy supplies walking joint targets. TypeScript handles route control, raycasting, scan matching and occupancy mapping. The geometry check ties the Rumoca modeling workflow to coupled startup; Rumoca does not solve MuJoCo's articulated dynamics. The navigation scanner remains an ideal fixed-height scanner, rather than the physical camera/IMU mount checked here.

The three configurations are simulation consistency checks, not hardware calibration or a full-range geometry proof. Inertia, contacts, motors and sensor assumptions still need real measurements. Run `node scripts/check-robot-model-agreement.mjs <production-output-directory>` after a production build to check startup, exported metadata and basic simulation controls in headless Microsoft Edge.
