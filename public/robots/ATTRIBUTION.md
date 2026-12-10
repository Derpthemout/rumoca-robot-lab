# Microduck model attribution

The included `microduck-walk.xml` is from Pollen Robotics' microduck_rl project:
https://github.com/pollen-robotics/microduck_rl/blob/main/src/mjlab_microduck/robot/microduck/robot_walk.xml

Retrieved 2026-11-18. Its SHA-256 is recorded in microduck.json. Original Apache-2.0 license is included as MICRODUCK-LICENSE. microduck.json is a derived kinematic profile containing the body hierarchy, hinge axes/ranges, and site transforms. Visual STL meshes from the same source directory are included for display, with individual SHA-256 hashes in mesh-hashes.json. Actuator dynamics, mass/inertia, contacts, and the floating root are not simulated by this initial fixed-base kinematics lab. The source lists 14 actuated hinges; do not equate that count with the product's total motor count.

## Reference gait

`velstand-v8.onnx` is Pollen Robotics' VelStand walking controller. It is
included under Apache-2.0 (see `MICRODUCK-LICENSE`). The ONNX file is unchanged.

- Source: https://huggingface.co/pollen-robotics/microduck-policies/blob/665ae4eb20bfe13bca1ef4ea6d4bb6b4a096e448/velstand.onnx
- SHA-256: `2fc7f8ee6acd7d0d3f66a99927b5d5a56589aeed02ec714de329b252d5ccf492`
- Observation and reference pose: https://github.com/pollen-robotics/microduck_rl/blob/3750776/scripts/infer_policy.py

## Unitree Go1 (roadmap E2)

`go1/` holds unchanged copies of these files. Their sources, sizes, git blob SHA-1 and SHA-256 hashes are in `go1/hashes.json`.

- From MuJoCo Menagerie, `google-deepmind/mujoco_menagerie` at commit `526cc497b73413ecd990200b926be9357c6e6b26`:
  - The Unitree Go1 meshes, `go1/assets/*.stl`.
  - Licence: BSD-3-Clause, © 2016–2022 Unitree Robotics; see `go1/MENAGERIE-GO1-LICENSE`.
- From MuJoCo Playground, `google-deepmind/mujoco_playground` at commit `0f1d65e7c85749809fdaef0fc2ca4d398bd91404`:
  - The feet-only Go1 scene XML files.
  - The joystick policy `go1_policy.onnx`.
  - Licence: Apache-2.0; see `go1/PLAYGROUND-LICENSE`.
- When the lab loads the scene, it inlines the includes, points the mesh paths at `go1/assets/` and names the free joint. The vendored files themselves are not modified.
- `go1.json` is a kinematic profile derived from MuJoCo's compiled model.
