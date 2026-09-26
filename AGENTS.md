# Agent entrypoints

Read `README.md` and the relevant guide in `docs/` before changing interfaces, scenarios, control behavior, or camera topics. The source of truth for selected assets and missions is `scenarios/*.yaml`; keep this file short.

Supported entrypoints: `tools/demo build`, `tools/demo up [scenario]`, `tools/demo test`, `tools/demo verify`, `tools/demo failsafe`, and `tools/demo down`. Complete a change with unit tests and the default headless flight/camera test; run the four-scenario matrix when touching models or camera mappings, and the failsafe test when touching Offboard ownership. Record image digest and remaining unverified paths in the PR.
