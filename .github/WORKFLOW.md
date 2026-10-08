# Issue and review workflow (provisional)

Use a **work item** for a deliverable, an **experiment** for a bounded decision, and a **bug** for observed incorrect behavior. Keep one primary outcome per issue. An epic groups related issues; its children hold testable work. For branch implementation, attach commit/CI evidence and keep the issue open until the PR merges. Use `Closes #<number>` in that PR to close it automatically. Close an independent experiment directly only when its accepted deliverable is already available without a pending code merge.

Use `epic`, `experiment`, and `needs-design` for grouping, bounded research, and unresolved decisions. Use existing `bug`, `documentation`, and `enhancement` labels where they fit. Area labels (`simulation`, `camera`, `performance`, `deployment`, `tooling`, `control`) make cross-cutting work findable. Project **Status** tracks workflow; labels do not duplicate it.

Add roadmap issues, including retrospective records, to [Create default workspace](https://github.com/orgs/edra-unb-fga/projects/4). Use Todo until work has actually begun, In progress for qualified branch work awaiting merge, and Done after the deliverable is available on the agreed baseline. Set Team to Engineering for this repository's work. Size is a rough relative estimate for child issues, not a deadline. Leave Estimate, Iteration, and dates empty until scheduling. Do not assign an owner without agreement.

Use sub-issues only for actual parent/child scope. Use a blocking relationship only when downstream work cannot finish before the upstream result. Put uncertain choices in **Open decisions** and add `needs-design`; resolve them in discussion before implementation. An experiment is not a blocker merely because its result might be interesting.

For simulation performance, record host CPU/GPU and driver, image digest, scenario/world version, GUI/headless mode, warm-up and sample duration, achieved RTF, Gazebo and ROS camera rates, Docker CPU/RAM, and mission result. Compare one changed variable at a time. Mark throwaway measurements as exploratory until a repeatable benchmark reproduces them.

Prefer current stable application dependencies that pass the affected checks, then pin them. Record any coordinated ROS/PX4 baseline or tooling/ABI constraint in `docs/dependencies.md`; an unsuccessful upgrade is evidence for a justified exception. Optional dependencies belong in a derived image or isolated environment when their requirements differ from the core tooling. Issue comments should link the tested commit, evidence, limits and remaining gates; keep Status In progress until acceptance is actually verified.

Before a PR, follow [AGENTS.md](../AGENTS.md) and the relevant guides in `docs/`. The PR template captures applicable verification and unverified paths. This workflow and the forms are an initial version for backlog review.
