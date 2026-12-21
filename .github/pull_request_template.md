## Outcome and linked issue

Closes #

## Changes and contracts

Describe user-visible behavior and any scenario, camera topic, control-boundary, Docker, or documentation change.

## Verification

- [ ] Static checks (`tools/demo check`, `git diff --check`)
- [ ] Unit tests (including `tools/demo test --platform-only` when touching shared platform contracts)
- [ ] Default headless flight, landing, and actual camera frames
- [ ] Four-scenario matrix when models or camera mappings changed
- [ ] Offboard-loss test when flight ownership or heartbeat changed
- [ ] GUI/graphics check when display behavior changed
- [ ] Perception probe and calibrated truth comparison when observation geometry changed
- [ ] Both CPU inference sizes when optional inference changed
- [ ] Dependency pins and any older-version exceptions documented

Image digest or local image ID and exact source commit tested (identify source-overlay results):

## Evidence and remaining limits

Link logs or measurements, state hardware paths not tested, and record any follow-up issue.
