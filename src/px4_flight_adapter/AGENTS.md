# px4_flight_adapter

Sole writer to `/fmu/in/*` and sole owner of `px4_msgs` imports and dependencies (enforced by `EDRA001`). [flight-behaviour.md](../../docs/flight-behaviour.md) is the contract, [flight-node.md](../../docs/flight-node.md) describes this package.

## Safety invariants

- **One place decides.** Every flight decision is in [flight_core.py](px4_flight_adapter/flight_core.py). [flight_node.py](px4_flight_adapter/flight_node.py) translates, keeps the time and passes on.
- **Silence is the last guard.** After a takeover, when stopped, when late or when it fails, the node sends nothing to PX4, and PX4 lands.
- **Flight time is PX4's own clock.** Its stamps are never corrected, and every limit counts in it.
- **Sent is not received.** The link to PX4 may lose or swap messages. What is not repeated leaves alone, and its answer is watched. `tests/platform/flight_world.py` checks this in every test flight.
- **A change of behaviour changes the contract first.** Do not choose one in the code.

## Verification

- `python3 -m pytest tests/platform/test_flight_core_*.py` (no ROS needed)
- `tools/demo test --dev --platform-only -m core`
- `tools/demo up x500_down --dev && tools/demo verify && tools/demo down`
- Run `tools/demo failsafe` whenever Offboard ownership, heartbeat, or recovery changes.
