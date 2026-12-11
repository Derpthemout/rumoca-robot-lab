# Training brief: a push-recovery gait for the Microduck

Written 2026-12-11 for roadmap A2b. This is a brief for anyone who trains a
walking policy outside this lab, for example with Pollen Robotics' mjlab setup
on a GPU, so that the lab can evaluate it.

A suitable policy would unblock roadmap objectives:
- **A2a:** backward-capable stepping.
- **A2:** backward-push recovery.
- **A5:** the 5° side-slope set.

The lab cannot train such a policy itself. Its evolution-strategies trainer
fits small residuals, not a whole gait.

Everything here describes simulation in this lab. Nothing in it is a
hardware or sim-to-real claim.

## Why a new gait is needed

The lab's stepping recovery hands control to Pollen's VelStand v8 when the
IMU detects a push, with a zero velocity command. That works well:
- 100 of 100 held-out pushes recover.
- Every heading is clean up to 0.50 m/s.

Strong backward pushes are the exception. On A2's frozen grid, 180° is the
first heading to fail, at 0.55 m/s.

**What was tried on 2026-12-11** (details in the
[validation notes](../evidence/robot-lab-validation.md), "Backward-capable
stepping"):
- **VelStand v8 does step backward, past a command deadband.**
  - −0.36 m/s does nothing.
  - −0.38 m/s walks 37 cm in 3.5 s.
  - Forward motion starts between +0.22 and +0.25 m/s.
- **Commanding backward steps when the push looks backward made recovery
  worse** on the development grid: 65–78 clean episodes of 112, against 81
  with a zero command. Backward walking reaches only about 0.1–0.2 m/s, too
  slow to catch the push. At 191.25° and 0.575 m/s the robot falls after
  three touchdowns whatever the command.
- **Pollen's `alpha_walking` and current `velstand`** did not raise the
  191.25° development boundary either: both stay at 0.475 m/s.

**What a new policy needs to do:** after a strong push in any direction,
especially backward, take fast, long catching steps. It should then come to
rest with both feet down, so the lab can hand back to its stance controller.

## Interface the lab expects

The lab runs the policy exactly as it runs VelStand v8
(`src/robotics/walking.ts`). A policy with a different interface is refused
before any episode runs.

**Model**
- An ONNX file with one float32 input of shape `[1, 61]` and one output of
  14 values.
- The lab runs it with onnxruntime-web 1.31.1, WASM backend, one thread.

**Timing**
- One policy call every 0.02 s (50 Hz).
- MuJoCo 4.0.1 physics at 0.002 s, so 10 substeps per call.

**Joint order** (both observation and action):

| Index | Joint | Reference pose (rad) |
| ---: | --- | ---: |
| 0 | `left_hip_yaw` | 0 |
| 1 | `left_hip_roll` | −0.0873 |
| 2 | `left_hip_pitch` | −0.4579 |
| 3 | `left_knee` | −0.0049 |
| 4 | `left_ankle` | 0.453 |
| 5 | `neck_pitch` | 0.3491 |
| 6 | `head_pitch` | 0.3491 |
| 7 | `head_yaw` | 0 |
| 8 | `head_roll` | 0 |
| 9 | `right_hip_yaw` | 0 |
| 10 | `right_hip_roll` | 0.0873 |
| 11 | `right_hip_pitch` | 0.4579 |
| 12 | `right_knee` | 0.0049 |
| 13 | `right_ankle` | −0.453 |

**Observation (61 values)**

| Slots | Content |
| --- | --- |
| 0–2 | IMU angular velocity (rad/s), IMU frame |
| 3–5 | Gravity in the IMU frame, from the IMU quaternion `(w, x, y, z)`: `[2(wy − zx), −2(wx + zy), 2(x² + y²) − 1]` |
| 6–19 | Joint positions minus the reference pose |
| 20–33 | Joint velocities (rad/s) |
| 34–47 | The previous raw policy output (zeros at the first call) |
| 48 | Forward velocity command (m/s) |
| 49 | Lateral velocity command; the lab always sends 0 |
| 50 | Yaw-rate command; recovery always sends 0 |
| 51–60 | Unused; the lab sends 0 |

During push recovery the lab sends a zero command throughout. A policy that
recovers from pushes on its own with a zero command needs no new lab code.
The optional `RecoveryEnvironment.steppingCommand` hook exists for steering
experiments, but it is off in every evaluation.

**Action:** the joint target is the reference pose plus `0.8 × action`,
clipped to each joint's limits in `public/robots/microduck.json`. The
targets go to the position servos defined in the MJCF.

**Optional realism:** the lab can add its assumed IMU noise and latency
model (`src/robotics/imu-model.ts`), but the evaluation command runs without
it. Training with IMU noise is still a good idea, but is not required.

## Pinned robot model

| File | SHA-256 |
| --- | --- |
| `public/robots/microduck-walk.xml` (Pollen's `robot_walk.xml`, retrieved 2026-11-18) | `07af5e482200dfd2a7bf80ddde371153c88768a3a5aebc2f58ea42136fc7dadb` |
| `public/robots/microduck.json` (kinematic profile) | `2d45cf05d5fd114eebf0cda358d90430fa0ea4ac53dfab9bb41dfe0a7bf131e9` |
| `public/robots/velstand-v8.onnx` (the current gait) | `2fc7f8ee6acd7d0d3f66a99927b5d5a56589aeed02ec714de329b252d5ccf492` |

Mesh hashes are in `public/robots/mesh-hashes.json`.

The lab adds three things to the MJCF:
- the 0.002 s timestep;
- a floor and walls;
- for A5, a tilted floor or a 1 cm step.

Train against the same `robot_walk.xml`. If your training model differs, say
how, because the lab will evaluate on this one.

## How the lab tests recovery

The definitions are in `src/robotics/recovery-environment.ts`, contract
`microduck-push-recovery` version 1.

**Push**
- At 0.4 s, the root's horizontal velocity jumps by the push vector.
- The held-out pushes are 0.10–0.35 m/s at a random heading, from seeds
  1,000,000–1,000,099.
- Heading 0° is +x, which is the robot's forward direction. 180° pushes the
  robot backward.

**Switch to the gait**
- The stance controller holds until the IMU reports a disturbance:
  - the trigger arms after 0.3 s;
  - it fires when the roll-and-pitch gyro magnitude exceeds 0.6 rad/s or
    the tilt exceeds 0.07 rad.
- The gait then takes over. Its first observation sees the robot already
  moving.

**Hand-back episode**
- The episode lasts 6 s.
- Once the robot has been calm for 0.3 s (both feet down, tilt under 5°,
  gyro under 0.3 rad/s, root speed under 0.05 m/s), control returns to the
  stance controller.
- At least 2 s of stance control must remain after the hand-back.

**Outcomes**

| Outcome | Definition |
| --- | --- |
| Success | Not fallen. Over the final 0.5 s: both feet down, tilt under 5°, root speed under 0.04 m/s. |
| Fall | Tilt of 45° or more, or root height below 0.06 m. |
| Limit violation | A step in which any joint is more than 0.001 rad past its limit. |
| Clean | Success with no limit violation. |

## What A2 and A5 measure

**A2 (frozen; declared 2026-12-09)**
- The `PUSH_SWEEP` grid covers 0.30–1.00 m/s in 0.05 steps and 16 headings
  from 0°, with plain stepping.
- **Target:**
  - The clean boundary at 180° rises from 0.50 m/s to at least 0.60 m/s.
  - No other heading's boundary drops.
  - Held-out stepping stays 100 of 100.
- **Rule:** the frozen grid is run for a candidate only after that candidate's
  acceptance has been written into the roadmap.

**A5 side slope (frozen; declared 2026-12-10)**
- 5° roll slope, A5a's level-trunk stance, hand-back on seeds
  1,000,000–1,000,099.
- **Target:** at least 95 of 100 succeed, with no limit violations.
- **Current result:** VelStand v8 succeeds on 99 of 100. Its only failure is
  seed 1,000,006, a 0.324 m/s push at 186°, which falls with two steps past
  a joint limit.

## Evaluating a candidate

Run this command:

```
npm run eval:gait -- path/to/policy.onnx [--workers N] [--json report.json]
```

It takes about 50 s with 4 workers. Before any episode, it checks the
interface. It then reports the following, each against VelStand v8:

| Set | Seeds or grid | v8 today |
| --- | --- | --- |
| Probe: travel over 3 s at commands 0, +0.5, −0.5 m/s | — | −0.0002, +0.263, −0.515 m |
| Held-out stepping | 1,000,000–1,000,099 | 100/100 |
| Held-out stepping plus hand-back | 1,000,000–1,000,099 | 100/100, 84 handed back |
| A2a development push grid, plain stepping | 16 headings offset 11.25° from A2's, 0.475–0.775 m/s | 81/112 clean; 191.25° boundary 0.475 m/s |
| Side-slope development set, hand-back | 7,000,000–7,000,099 | 98/100, 1 limit-violation episode |

The command never runs A2's frozen grid or A5's frozen side-slope seeds.

**A candidate worth a frozen run** would at least:
- keep held-out stepping and hand-back at 100/100;
- raise the 191.25° and 168.75° development boundaries;
- not lower any other heading's boundary;
- have no limit violations on the side-slope development set.

That is guidance, not an acceptance bar. A2's bar is the one above.

**For your report:** say where the policy came from, its licence, its
SHA-256, and how it was trained. The lab can vendor it only if its licence
allows redistribution, as Apache-2.0 does for VelStand.
