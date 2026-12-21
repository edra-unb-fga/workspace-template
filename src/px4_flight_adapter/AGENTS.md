# px4_flight_adapter

Sole writer to `/fmu/in/*` and sole owner of `px4_msgs` imports and dependencies (enforced by `EDRA001`). See [control-boundary.md](../../docs/control-boundary.md) and [adapter.py](px4_flight_adapter/adapter.py).

## Safety invariants

- **Heartbeat & authority gating:** publish `OffboardControlMode` and `TrajectorySetpoint` at 10 Hz during active flight and bounded handoff; gate arm/mode/action/handoff via `offboard_stream_ready`, `in_offboard()`, `telemetry_fresh`, `landed_fresh`, `action_live`, and `handoff_live`; trigger `start_recovery()` if Offboard or telemetry is lost.
- **`VehicleCommandAck` boundary:** isolate entry commands with `ENTRY_COMPONENT = 191`, advance `ack_boundary_us` / `boundary_us`, and require `coherent_disarm` before reporting `safe()`.
- **Reset invalidation:** in `_check_execution_locked()`, set `execution_invalid = True` on clock/estimator resets or clock-source changes; avoid unnecessary recovery when already grounded and safe, and call `start_recovery()` when airborne, active, or reserved.

## Verification

- `tools/demo test --dev --platform-only -m core`
- `tools/demo up x500_down --dev && tools/demo verify && tools/demo down`
- Run `tools/demo failsafe` whenever Offboard ownership, heartbeat, or recovery changes.
