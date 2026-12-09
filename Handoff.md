# Rumoca Robot Lab roadmap handoff

Resume phrase: **Resume Rumoca Robot Lab — browser policy evaluation**.

Use the existing Rumoca Robot Lab checkout. Follow [AGENTS.md](AGENTS.md)
for verification and publishing. Preserve unrelated edits, including those
in `models/Libraries/CogniPilot`.

## Completed and pushed to `publish/main`

- `ddb4f9e` obstacle scenario runner (1); `0347bc1` stop, replan and resume (2).
- `1c50640` configurable level virtual LiDAR (3); `1949587` robot and episode interfaces (4).
- `fe3439d` stance pose IK and preview; `f311595` supported stance execution (5).
- The commit after `f311595` adds the push-recovery training loop (6). Held-out success rose from 27% to 50% and falls fell from 73 to 50, with 0 limit violations. ONNX agrees with the training runtime, and evaluation and training reproduce exactly. All 71 `npm run test:robot` tests, TypeScript, the build and Edge passed.

## Not done yet

The roadmap asks for browser evaluation of the trained policy. Training and evaluation currently run in Node, using the same MuJoCo and onnxruntime-web WASM packages as the browser.

## Next concrete action

Add a browser evaluation of `docs/evidence/push-recovery/policy.onnx`. Serve a copy under `public/robots/`, add a robot worker action that runs `RecoveryEnvironment` for a few frozen held-out seeds with baseline and ONNX policies, and show and export the summary. Extend `scripts/check-robot-model-agreement.mjs` to assert that the browser outcomes match the Node outcomes for those seeds. After that, the roadmap's "Later" items begin; choose a Spot model and controller only after vetting licences and assets.
