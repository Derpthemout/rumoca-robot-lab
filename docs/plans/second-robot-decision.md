# Second robot: decision record (roadmap E1)

Status: **confirmed by the maintainer on 2026-12-10: Unitree Go1 with the Playground joystick policy.** The pinned files below were downloaded on 2026-12-10 with the maintainer's approval. Every git blob hash matched, and they are vendored unchanged in `public/robots/go1/` (see `hashes.json`). Playground's LICENSE, blob `d645695673349e3947e8e5ae42332d0ac3164cd7`, was added to the list. E2's results are in the validation notes.

Date: 2026-12-10. Sources were read through the GitHub API at pinned commits; no files were downloaded or vendored.

- MuJoCo Menagerie `google-deepmind/mujoco_menagerie` @ `526cc497b73413ecd990200b926be9357c6e6b26` (2026-12-03)
- MuJoCo Playground `google-deepmind/mujoco_playground` @ `0f1d65e7c85749809fdaef0fc2ca4d398bd91404` (Apache-2.0)

## What the lab needs from a second robot

1. Redistributable licence for the model and meshes, since the lab serves them to the browser.
2. An MJCF that loads in the MuJoCo 4.0.1 WASM build the lab uses.
3. A working controller that ONNX Runtime Web can execute. The lab's rule is that ONNX executes policies, and E2's acceptance needs standing and an episode test, not a training project.
4. Meshes small enough to serve to a browser.

## Candidates

| Candidate | Model licence | Menagerie assets | Requires | Ready controller |
| --- | --- | --- | --- | --- |
| Boston Dynamics Spot (`boston_dynamics_spot`) | BSD-3-Clause, © 2021 Clearpath Robotics (derived from the public `spot_ros2` URDF) | 54 files, 53.4 MB | MuJoCo ≥ 3.1.3 | Playground has Spot joystick, gait-tracking and getup **training** environments, but no exported policy |
| Unitree Go1 (`unitree_go1`) | BSD-3-Clause, © 2016–2022 Unitree Robotics | 5 STL files, 10.3 MB | MuJoCo ≥ 2.2.2 | **Pretrained joystick policy in ONNX**: Playground `experimental/sim2sim/onnx/go1_policy.onnx`, with a native-MuJoCo deployment script |
| Unitree Go2 (`unitree_go2`) | BSD-3-Clause, © Unitree Robotics | 16 files, 28.4 MB | MuJoCo ≥ 2.2.2 | None in Playground |
| ANYbotics ANYmal C (`anybotics_anymal_c`) | BSD-3-Clause, © 2020 ANYbotics | 43 files, 16.0 MB | MuJoCo ≥ 2.2.2 | None in Playground |
| Google Barkour vB (`google_barkour_vb`) | Apache-2.0 | 12 files, 4.0 MB | MuJoCo ≥ 3.0.0 | Playground training environment, no exported policy |

All five models are openly licensed, so licence does not decide the choice. The controller does: only Go1 ships a ready ONNX policy, and the alternatives would make E2 a training project with JAX/MJX, outside the lab's toolchain.

## Recommendation: Unitree Go1 with the Playground joystick policy

**Model.** Playground's `go1_mjx_feetonly.xml` scene, which the policy was trained and deployed with, includes Menagerie's `unitree_go1` meshes.
- Position actuators with kp 35 and force limits of ±23.7 N·m (hip, thigh) and ±35.55 N·m (knee).
- 4 ms timestep, Euler integrator, and the solver settings `iterations="1" ls_iterations="5"`.
- Feet-only collisions.

**Controller** (from `play_go1_joystick.py`):
- Runs every 20 ms, which is every 5 substeps.
- The ONNX input is `obs`, 48 values: local linear velocity (3), gyro (3), gravity in the IMU frame (3), joint angles minus home (12), joint velocities (12), last action (12), and command (3).
- The output is `continuous_actions` (12). Control is `action × 0.5 + home pose`.
- Command scales are 1.5 m/s forward, 0.8 m/s lateral and 2π rad/s yaw.
- It resets from the `home` keyframe.

**Licences.** The model is BSD-3-Clause, with Unitree's copyright notice. The policy and the Playground scene XML are Apache-2.0. Both permit redistribution with their notices, so E2 must ship both LICENSE texts beside the assets.

**Pinned files** (git blob SHA-1, which hashes the exact file content):

| File | Repository | Blob SHA-1 | Bytes |
| --- | --- | --- | ---: |
| `experimental/sim2sim/onnx/go1_policy.onnx` | Playground | `9169c40b4fb56afddbdea0c79b57231944f3f714` | 772,916 |
| `_src/locomotion/go1/xmls/go1_mjx_feetonly.xml` | Playground | `2c13354eaec1757df343070126ff2a891a426d10` | 12,366 |
| `_src/locomotion/go1/xmls/scene_mjx_feetonly_flat_terrain.xml` | Playground | `890a1436eb83ac1727c523dae60877d21d1e1ad4` | 2,191 |
| `_src/locomotion/go1/xmls/sensor_feet.xml` | Playground | `cbc7233e4f3e2aaaa0181f19fb9556e4b438df4b` | 441 |
| `unitree_go1/LICENSE` | Menagerie | `e472bbd9217c60020b6949b6d8f3b3ede72acb11` | |
| `unitree_go1/assets/trunk.stl` | Menagerie | `2659eb1c0ec2dca8bbbf3907ebaf2a536a1f7bba` | 5,619,284 |
| `unitree_go1/assets/hip.stl` | Menagerie | `ae590bfc874b9c6f65bd0280a33891015175cb65` | 1,505,284 |
| `unitree_go1/assets/thigh.stl` | Menagerie | `353801bb05ff40db35bc93e53e15d510d158960d` | 793,584 |
| `unitree_go1/assets/thigh_mirror.stl` | Menagerie | `11ef770c11e972aedfe15d3a16d0fb740a1da642` | 950,834 |
| `unitree_go1/assets/calf.stl` | Menagerie | `3e8ac94d7e1cd6831fd27facf604b5d832193995` | 1,447,984 |

E2 should verify these hashes on download (`git hash-object`) and record SHA-256 values as well.

## Why not a Spot-class model now

Spot is the best match for "Spot-class" and is openly licensed. But it has no exported policy, and it is the heaviest asset set at 53 MB. Training a Spot joystick policy in Playground and exporting it to ONNX could be a later objective. Go1's E2 work (loader, observation adapter, `RobotEpisode` wiring, Edge loading check) would carry over to it.

## Risks and open questions for E2

- **Sim-to-sim gap.** The policy was trained in MJX with the solver settings above. The lab runs MuJoCo 4.0.1 WASM, and Playground shows only native C MuJoCo deployment. E2 must measure standing and walking against a declared acceptance rather than assume transfer.
- **Rumoca kinematics.** E2's acceptance needs Rumoca kinematics to agree with MuJoCo. A Modelica description of the Go1 leg chains has to be written or generated from the MJCF; none exists in this repository.
- **Asset size.** About 10.3 MB of STL is served to the browser. Decimating the meshes would change visual geometry only, since collisions are feet-only spheres, but it would need its own check.
- **Wording.** No hardware calibration or sim-to-real claim follows from this choice.

## Decision

- [x] Confirmed by the maintainer on 2026-12-10: Unitree Go1 with the Playground joystick policy.
