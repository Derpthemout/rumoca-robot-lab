# Robot lab demo script

About 8–10 minutes. Everything runs in the browser: Rumoca compiles the Modelica
models to WebAssembly, MuJoCo simulates the physics, and ONNX runs the walking
policies. All results are simulation only; nothing is claimed about real robots.

## Before you start

1. Build and serve the lab (skip the build if `dist` is current):

   ```powershell
   npm run build
   ```

   ```powershell
   npx vite preview --port 4174
   ```

2. Open <http://localhost:4174/robot.html> in Edge or Chrome, full screen.
3. Keep the tab in front. A background tab loads MuJoCo far more slowly.
4. Close games and other heavy programs.
5. Pre-load once before the audience arrives:
   - **Open simulation** on Microduck;
   - switch to **Unitree Go1** and wait for its status line to stop saying
     "Loading Go1 files and checking hashes…";
   - switch back to Microduck.

   Each model takes about 10–20 s to load the first time.

**Camera:** drag to orbit and scroll to zoom. Framing is often off-centre after
a walk, so re-centre with a drag before each step.

## 1. Microduck walks and takes a push (2 min)

1. **Simulate** tab → **Open simulation**. The robot drops from 22 cm with a
   15° roll and settles on its feet.
   - *Say:* "This is full-body MuJoCo physics, with contacts and articulated
     inertia, on a model Rumoca generated and checked."
2. **Reference walk**. About 1.5 s in, click **Push now** in **Live push**
   (forward, 0.25 m/s). The orange arrow shows the push.
   - The status reads "Passed": the walk finished about 24 cm forward and then
     held for 2 s.
   - *Say:* "The walking policy is Pollen Robotics' reference policy running
     in ONNX. The push is added mid-step and it keeps walking."

## 2. Depth camera noise (2 min)

1. **Sensors** tab. Set **Attach to frame** to `trunk_base` and **Pitch °**
   to `60`, so the camera looks down at the floor.
2. **Capture sensor**: an ideal depth image, 1,536 returns. The image is near
   white because the floor is close. The cyan dots on the floor are the returns.
3. Tick **Depth camera noise** (seed 7) → **Capture sensor**.
   - Black squares appear: pixels dropped by the noise model. The status says
     how many (38 when we rehearsed).
   - The cyan points scatter.
4. Capture again: the result is identical, because it's seeded. Change the
   seed and capture: different pixels drop.
5. Untick it and capture: the ideal image is back exactly.
   - *Say:* "The noise model is assumed, not measured from a camera: edge
     flicker, 2 % dropout and range noise of 1 % of range. We checked its
     statistics on flat-wall fixtures, and they match the declared model."

## 3. Go1 under its walking policy (1 min)

1. Click **Unitree Go1** at the top of the panel.
   - *Say:* "The second robot is the MuJoCo Menagerie Go1, driven by MuJoCo
     Playground's joystick policy. Its files are checked against pinned
     hashes, and the 3D view is posed from Rumoca's kinematics."
2. **Play**, then drag **Forward** to 0.5 m/s. It trots forward, about 1.6 m
   in 3.4 s.
3. Try **Turn** if you like. **Stop (zero command)** ends it.

## 4. Go1 push recovery (1 min)

1. **Push test**, with seed 9000000.
   - Go1 stands, is pushed at 1 s with 0.98 m/s, and the 4 s episode plays
     back.
   - The status reads "Recovered: settled 0.56 s after the push, drift 4.2 cm".
2. Change the seed for another direction and strength (0.5–2.5 m/s).
   - *Say:* "On 100 held-out seeds in this range, it recovered every time, and
     the browser gives the same numbers as our Node test harness."

## 5. Go1 maps the lab and follows a route (2 min)

1. **Route**: North-west → **Follow route**. It takes about 30–60 s: it
   records a LiDAR map of the lab (scaled ×3 for Go1), plans a route with a
   0.35 m footprint, walks it and plays it back.
2. Result: "Passed at 14.60 s", 8.4 cm from the goal, no body contacts,
   closest clearance 48.6 cm.
   - *Say:* "Mapping, planning and following are the same code as the Node
     tests, and Edge reproduces them exactly."
3. If time allows, try South-west or Around block A. Each passed in testing,
   8–9 cm from the goal.

## If something goes wrong

- **A button stays grey:** the model is still loading. Wait for the status line.
- **Very slow:** bring the tab to the front, or close other programs.
- **Anything odd:** reload the page; every run is seeded and will repeat.

## Questions to expect

- **"Does this work on the real robot?"** Not claimed. There's no hardware
  calibration yet; hardware testing is a separate, unscheduled gate.
- **"What's next?"** Go1 holding still on slopes (it creeps downhill about
  6 mm/s today), Go1 pushed during a route, and terrain in the browser lab.
