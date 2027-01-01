# Issue and review workflow (provisional)

Use a **work item** for a deliverable, an **experiment** for a bounded decision, and a **bug** for observed incorrect behavior. Keep one primary outcome per issue. An epic groups related issues; its children hold testable work. For branch implementation, attach commit/CI evidence and keep the issue open until the PR merges. Use `Closes #<number>` in that PR to close it automatically. Close an independent experiment directly only when its accepted deliverable is already available without a pending code merge.

Use `epic`, `experiment`, and `needs-design` for grouping, bounded research, and unresolved decisions. Use existing `bug`, `documentation`, and `enhancement` labels where they fit. Area labels (`simulation`, `camera`, `performance`, `deployment`, `tooling`, `control`) make cross-cutting work findable. Project **Status** tracks workflow; labels do not duplicate it.

Add roadmap issues, including retrospective records, to [EDRA platform](https://github.com/orgs/edra-unb-fga/projects/4). Use Todo until work has actually begun, In progress for qualified branch work awaiting merge, and Done after the deliverable is available on the agreed baseline. Set Team to Engineering for this repository's work. Size is a rough relative estimate for child issues, not a deadline. Leave Estimate, Iteration, and dates empty until scheduling. Do not assign an owner without agreement.

Use sub-issues only for actual parent/child scope. Use a blocking relationship only when downstream work cannot finish before the upstream result. Put uncertain choices in **Dependencies and open decisions** and add `needs-design`; resolve them in discussion before implementation. An experiment is not a blocker merely because its result might be interesting.

For simulation performance, record host CPU/GPU and driver, image digest, scenario/world version, GUI/headless mode, warm-up and sample duration, achieved RTF, Gazebo and ROS camera rates, Docker CPU/RAM, and mission result. Compare one changed variable at a time. Mark throwaway measurements as exploratory until repeated runs reproduce them.

Prefer current stable application dependencies that pass the affected checks, then pin them. Record any coordinated ROS/PX4 baseline or tooling/ABI constraint in `docs/dependencies.md`; an unsuccessful upgrade is evidence for a justified exception. Optional dependencies belong in a derived image or isolated environment when their requirements differ from the core tooling. Issue comments should link the tested commit, evidence, limits and remaining gates; keep Status In progress until acceptance is actually verified.

Before a PR, follow [AGENTS.md](../AGENTS.md) and the relevant guides in `docs/`. The PR template captures applicable verification and unverified paths. This workflow and the forms are an initial version for backlog review.

## Branching and CI tiers

Keep a single always-green `main` branch with short-lived feature, stacked, or wave branches merged via squash merge (no permanent `dev` branch).

- **Tier 0 ([static-checks.yaml](workflows/static-checks.yaml))** runs on GitHub `ubuntu-24.04` for every PR event (`opened`, `synchronize`, `reopened`, `ready_for_review`), push to `main` and manual CI run. CI calls it twice in parallel. `static-checks` checks sources and workflows, verifies the ancestry of ignored revisions and classifies the changes. `host-repo` runs `pytest -q -m repo tests` without ROS. Both install the locked wheels and binaries from `docker/tools/`. The release and manual matrix workflows use the default mode, which still runs all these steps together.
- **Tier 1 ([ci.yaml](workflows/ci.yaml))** runs for ready PRs when `run_docker == 'true'`, pushes to `main` and manual CI runs. Once `static-checks` passes, `build-core`, `arm64` and `build-sim` build [the images for this run](../docs/building.md). The four `core-tests` jobs need the two native core builds. The `repo-in-core` job needs `build-core` and runs the repository tests inside core. The other jobs need both AMD64 builds, including the sim tests: the three desktop jobs fly the scenarios, the three `flight-tests` jobs each run one selection of the [flight tests](../docs/verification.md), and `workspace` checks the separate example workspace. The busiest stage uses twelve runners. Default labels are `ubuntu-24.04` and `ubuntu-24.04-arm`. The Actions variables `CI_DESKTOP_RUNNER` and `CI_ARM64_RUNNER` can select compatible runners. An unavailable label leaves the job queued.
- **Tier 2 ([matrix.yaml](workflows/matrix.yaml), [release.yaml](workflows/release.yaml))** covers the manual four-scenario matrix plus failsafe (`matrix.yaml`, gated by `static-checks`) and `v*` tag release (`release.yaml`, gated by `static-checks` and `verify-release-ref`, which explicitly fetches `origin/main` and requires `GITHUB_SHA` to be reachable from `refs/remotes/origin/main`, the guides to name the version of the tag and the newest `ci-gate` on that commit to have succeeded).
- **Documentation website:** on `main`, `docs-deploy` publishes what `docs-site` built to GitHub Pages. It is not part of `ci-gate`, and it only leaves a notice while Settings > Pages > Source is not "GitHub Actions".
- **After a merge ([arm-flight.yaml](workflows/arm-flight.yaml))** flies the simulator on an ARM machine without a camera, on pushes to `main` that are not docs-only and by hand. The release calls it with a camera, and `publish` waits for it. It is not part of `ci-gate`: check the mark on the commit after merging. See [flights on ARM](../docs/verification.md#flights-on-arm).

For version tags, see [package visibility and retrying a stopped release](../docs/publishing.md).

In Tier 1, `desktop-aruco` flies the [target map example](../docs/target-map.md) at 360p with `tools/demo verify`. In parallel, `desktop-core` runs [`tools/demo failsafe`](../docs/verification.md#loss-of-the-flight-adapter) on a fresh `x500`. Both use the same Docker selection as the other flights and must pass for their jobs to succeed. Their reports are in `desktop-aruco-logs/target_map.log` and `desktop-core-logs/failsafe.log`.

### Draft vs Ready gate (`ci-draft` vs `ci-gate`)

The final `gate` job in [ci.yaml](workflows/ci.yaml) reports **`ci-draft`** on draft PRs and **`ci-gate`** on ready PRs, pushes to `main` and manual runs. A passing draft cannot satisfy the ready check on the same commit. Draft and ready events use separate concurrency groups so a late draft event cannot cancel a ready run. A new PR run cancels older runs in its own group. Runs on `main` remain serialized.

`tools/ci_gate.py` requires `static-checks`, `host-repo` and `docs-site` (the strict build of the documentation website) on every run. All Docker jobs must be skipped for draft or docs-only PRs and succeed otherwise. Missing, failed, cancelled or unexpectedly skipped jobs fail the gate. Repository tests check both axes of the core matrix and the gate's full dependency list, and a core test checks that the `flight-tests` selections take every flight test exactly once.

### Docs-only allowlist (`tools/ci_changes.py`)

For `pull_request` events, `tools/ci_changes.py` inspects `git diff --name-only -z --no-renames "$base...$head"` (disabling rename detection so moving code into `docs/` still reports the deleted code path). Docker CI is skipped only when every changed path matches:

- `docs/**`, except `docs/dependencies.md` (copied into `core` by `docker/Dockerfile`)
- `**/*.md` outside `src/**`, except `docs/dependencies.md`
- `.github/ISSUE_TEMPLATE/**`, `.github/pull_request_template.md`, `.github/WORKFLOW.md`
- `.vscode/**`, `.git-blame-ignore-revs`, `zensical.toml`

Non-PR events, missing or invalid SHAs, git errors, empty diffs, `.github/workflows/**`, `.github/actions/**`, `docs/dependencies.md`, and `src/**` always force `run_docker=true`.

## Local static checks

Use `tools/demo check` to run `tools/check.sh` offline inside a content-addressed `reference-tools:<hash>` container (read-only mount, `--network none`, `--read-only`, `--tmpfs /tmp`). The inputs that determine the tag are listed in `tools/demo` (`check`). It does not run the repository tests (`pytest -q -m repo tests`), the ancestry check of `.git-blame-ignore-revs`, or `tools/ci_changes.py`. Use `tools/demo check --fix` to mount `:rw`, run safe lint fixes (`ruff check --fix`) before final formatting (`ruff format`, `clang-format -i`), and re-run the full verification pass.

## Formatting baseline and rebasing

Enable blame filtering once locally:

```bash
git config blame.ignoreRevsFile .git-blame-ignore-revs
```

To rebase an older branch across a mechanical formatting squash commit `S`:

```bash
git rebase S^
git checkout S -- pyproject.toml .clang-format .shellcheckrc
tools/demo check --fix   # or run the pinned standalone ruff/clang-format versions
git commit -am 'Apply repository formatting'
git rebase S             # resolve any remaining conflicts normally
```
