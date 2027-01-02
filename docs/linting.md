# EDRA architectural checks

From the checkout root, run the same check as CI with Python and PyYAML.
No ROS installation is required.

```sh
PYTHONPATH=tools python3 -m edra_lint --root .
PYTHONPATH=tools python3 -m edra_lint --rules EDRA003,EDRA004 --format json
PYTHONPATH=tools python3 -m edra_lint --list-rules --format md > docs/linting.md
```

The default text output includes the number of applied exemptions. Use `json`
for structured findings, `github` for workflow annotations or `md` for Markdown.
Exit codes are 0 for clean, 1 for findings and 2 for usage or configuration errors.

## Exemptions

Place a comment on the affected line or immediately above it. Explain the safety
property in at least 12 characters. Use the comment syntax of that file.

```text
# edra: allow EDRA004 -- bounded wait on a dedicated worker
// edra: allow EDRA004 -- bounded wait on a dedicated worker
<!-- edra: allow EDRA006 - - isolated migration fixture with no flight authority -->
```

XML forbids `--` inside comments. Use `- -` there so the XML remains valid.
The meta check rejects unknown IDs, short reasons and unused exemptions for
enabled rules. Disabling a rule skips its usage check. Exemption examples in
documentation and strings have no effect.

## Scope and limits

These are trust-based static checks. Review dynamically built topic names,
indirect calls, runtime remaps and generated configuration separately. Python
checks resolve imports and inspect direct callbacks. C++ and shell checks use
source patterns. XML checks cannot prove that plugins load or a tree executes.
Run the [flight and camera checks](verification.md) as well.

Generated build, install and log trees, virtual environments, runtime files,
artifacts, vendored px4_msgs and test fixtures are excluded.
Use `yamlio.load_unique` for one document and `yamlio.load_unique_all` for a
stream. Ruff enforces these entry points in Python, including tests.

## Active rules

### EDRA000 — meta-exemptions

Use a language comment with a known rule ID and a reason of at least 12 characters. Every exemption for an enabled rule must suppress a finding.

### EDRA001 — px4-boundary

Only px4_flight_adapter imports or depends on px4_msgs or owns PX4 inputs. The failsafe probe may subscribe to its specific telemetry types only, and publishes nothing but its MissionProgress.

### EDRA002 — ground-truth-isolation

Keep /evaluation and its descendants, /run/reference/evaluation and scenarios/arenas out of src, including launch remaps, XML and YAML. Only external evaluation tools may consume ground truth.

### EDRA003 — perception-observer-contract

Camera observers use shared topics, sensor QoS, LatestSlot and evaluate_freshness. camera_tools.detector.DetectorNode does all of that. Keep OpenCV work outside image callbacks and flight control outside observers.

### EDRA004 — non-blocking-callbacks

Keep sleeps and blocking spins out of Node methods and nested callbacks. Top-level main loops and bounded C++ future or condition-variable waits are allowed.

### EDRA005 — topic-single-source

Use camera_tools.topics and px4_flight_adapter.topics. Version every PX4 topic and keep each named scenario field and our own RViz views aligned with the camera constants. A team's saved .rviz view may name any camera topic.

### EDRA006 — bt-xml-contract

Use format 4 BehaviorTree XML with unique IDs per package. Mission configs select local tree IDs.

### EDRA007 — yaml-duplicate-keys

Parse every YAML, YML and RViz document safely. Reject duplicate keys before expanding merges, including repeated merge keys. Explicit overrides of inherited values are valid.

### EDRA009 — launch-fault-isolation

Scope OnProcessExit, OnProcessStart and OnProcessIO handlers to a non-None target_action so an observer failure cannot shut down unrelated nodes.

### EDRA012 — package-service-tag

Declare exactly one valid <edra_service> (core, sim, or core-vision) inside <export> in every src/ package.xml.

### EDRA014 — orientation

Keep relative file links in AGENTS.md, README.md and Markdown files in docs/ and its subfolders valid. Document every registered rule in docs/linting.md. List every discovered src/ package and its service in the docs/architecture.md module map. A short AGENTS.md is advisory.

### EDRA015 — private-plugin-classes

In a src/ file that registers BehaviorTree nodes, define every class, helpers included, inside an anonymous namespace. Plugins share one symbol table, so same-named visible classes run each other's code.
