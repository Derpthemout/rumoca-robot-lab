# Rumoca Robot Lab workflow

Read [Handoff.md](Handoff.md), [CHANGELOG.md](CHANGELOG.md), and the
[validation notes](docs/evidence/robot-lab-validation.md) before continuing a
roadmap objective. Check the working tree and recent commits before choosing
work. Preserve unrelated changes, including edits in Modelica submodules.

- Implement one independently verifiable simulation objective at a time. Run
  targeted tests, TypeScript, the production build, and browser verification
  when the objective affects the browser. Record measured outcomes and limits
  in the validation notes, and update the changelog.
- Keep verified objectives in separate signed-off commits. For this fork,
  inspect the remote and push completed work to `publish/main`. `origin` is
  the upstream SLAM Web repository. Avoid force-pushing or staging unrelated
  changes.
- Keep Rumoca responsible for generated Modelica, kinematics and geometry
  checks. MuJoCo supplies coupled dynamics and contacts. ONNX executes
  policies. Simulation results give evidence for the documented fixtures.
- When pausing, update `Handoff.md` with the latest verified implementation
  commit, publish status, exact tests and failures, and the next action. Keep
  unfinished code local. If the user signals low usage, pause without starting
  another test or build.

# Local build storage

Put temporary builds, build checkouts, dependency caches and regenerable
downloads under a task-specific directory in `/tmp`, for example
`/tmp/slam_web-<task>`. `/tmp` may be wiped periodically: recreate and verify
inputs at the start of each run, and remove the task's `/tmp` files once its
results are sealed. Keep unique data, uncommitted or unpushed work, cited
evidence, results and one-attempt records in persistent storage, never only in
`/tmp`. Check free disk space before heavy jobs.

Many scripts still default to `$HOME/scratch/slam_web`. When running one,
point its output and cache options at the task's `/tmp` directory. Or, once
nothing unique is left in it (move worktrees with unpushed commits to
persistent storage first), replace `$HOME/scratch/slam_web` with a link to it.
Set tool-specific output/cache variables per command or environment. Reuse owned caches; do not move a cache while a
process uses it or delete another task's data. Keep durable review evidence in
this repo. Do not hard-code a username or machine path into portable sources.

# Commits in this checkout

Commit under your own Git identity.
Create every commit with `git commit -s` so it includes the matching DCO
`Signed-off-by` trailer. Do not add AI co-author or AI attribution trailers.
Use neutral branch names and commit messages without assistant or tool branding.
