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
