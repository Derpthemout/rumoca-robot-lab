# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — roadmap objective A4a**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` obstacle scenario runner (1); `0347bc1` stop, replan and resume (2).
- `1c50640` configurable level virtual LiDAR (3); `1949587` robot and episode interfaces (4).
- `fe3439d` stance pose IK and preview; `f311595` supported stance execution (5).
- `7e4bfc5` push-recovery training loop (6): held-out success 27% to 50%, falls 73 to 50.
- The commit after `7e4bfc5` adds browser evaluation of that policy. Edge reproduces the Node outcomes on ten held-out pushes (baseline 1/10, policy 5/10). All 72 `npm run test:robot` tests, TypeScript, the build and Edge passed.

- The commit after `529c144` adds stepping push recovery (first "Later" item). The VelStand gait takes over on an IMU trigger, and held-out success is 100/100 with 0 falls. Edge matches Node, and all 73 tests pass.
- The commit after `98b4284` measures the stepping push boundary: clean at all 16 headings up to 0.45 m/s, half up to 0.70 m/s, with backward pushes failing first; 74 tests pass.
- The commit after `3e88a40` adds hand-back to stance after stepping: 100/100 held-out and 64/64 grid pushes up to 0.45 m/s hand back and end within 0.0052 rad of the standing pose; 75 tests pass.
- Roadmap F1 (fidelity boundaries) and A1 (repeated pushes: 100/100 on frozen seeds 2,000,000–2,000,099) are done. Edge matches Node exactly on discrete two-push outcomes; continuous values differ by up to 3.3e-4 relative.

The six roadmap objectives are complete.

## A4a development notes (not committed code)

- Hand-back falls 1.8-1.9 s after hand-back, as the ramp reaches the standing pose, when load per servo stiffness exceeds nominal by about 5% or more.
- Ramp 3 s or 4 s only postpones the fall past the 6 s episode. Higher trim gain and limit (0.1 / 0.2) dropped even nominal hand-back to 4/20.
- Scaling the feedforward by a load/stiffness ratio estimated from the gait's command-minus-position offsets over the 0.3 s calm window was too noisy: 0.70-1.16 on the nominal model, clamped 0.7-1.5. It improved mass 1.05×/stiffness 0.98× only from 6/20 to 9/20, with no change at 1.1×/0.85×.
- Untried ideas: estimate load from a short stance-only hold after hand-back, using joint sag; hand back to the stepped-into pose and transition slowly; or keep VelStand standing, which was 99.4% stable over 2.4 s across variants, and hand back only after a longer settle.

## Next concrete action

Follow [the robot lab roadmap](docs/plans/robot-lab-roadmap.md). F1 and A1 are done. A2 is blocked (VelStand cannot step backward; see the validation notes), and D2's trainer exists. C1 (swept-body clearance gate) is done. A4 was evaluated and missed its target (hand-back 62.8% across variants; see the validation notes). The next objective is A4a, a load-robust hand-back stance, then D1. Confirm each objective's acceptance with the user before running its frozen seeds.
