# Agent entrypoints

Read `README.md` and the relevant guide in `docs/` before changing interfaces, scenarios, control behavior, camera topics, or graphics profiles. The source of truth for selected assets and missions is `scenarios/*.yaml`; keep this file short.

Run `tools/demo check` for static checks or `tools/demo check --fix` to apply fixes and recheck. See [workflow](.github/WORKFLOW.md) for CI tiers.

Use `tools/demo` for build, headless or GUI startup, mission, camera probe, tests, measurement, and cleanup; its usage output lists the commands. Complete changes with unit tests and the default headless flight/camera test; run the four-scenario matrix when touching models or camera mappings, and the failsafe test when touching Offboard ownership. See [verification](docs/verification.md) for flight evidence, ground-only scenarios and cleanup. Record the image digest and remaining unverified paths when preparing a PR.
