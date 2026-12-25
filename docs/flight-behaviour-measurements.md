# Flight behaviour: measured in simulation (2026-12-23)

The basis for the numbers in the [flight behaviour](flight-behaviour.md) contract. Where the two differ, the contract is what was agreed.

PX4 v1.18 SITL with Gazebo, x500, software rendering, no wind, no camera. Commands came from a script (`OffboardControlMode(position)` + `GotoSetpoint` at 20 Hz); the repository's adapter never ran. Movement, tilt and speed are Gazebo truth unless said. "Runs" is per case.

## Results

| # | Question | Answer | Numbers | Runs | Confidence |
|---|---|---|---|---|---|
| 1 | Can the drone be kept from following a position jump? | **Yes.** At once send `TrajectorySetpoint` with the present state in the new coordinates, then the shifted `GotoSetpoint`. | Worst move, 0.8 m sideways jump: 0.02 m (shift only: 0.27–0.32 m; no shift: 0.93 m, ends 0.78 m off). 0.4 m height jump: 0.02 m (shift only: 0.10–0.14 m). | 3 | High in sim, medium for a real vehicle |
| 1 | Do NaN `GotoSetpoint` messages do the same? | **No, not reliably, and never for heading.** | Sent back to back they are lost (0.27–0.34 m, like shift only). 30 ms gap: 0.03–0.06 m. 200 ms gap: 0.12–0.14 m. 10° heading jump: 4–5° swing with a 30 ms gap. | 3 | High |
| 1 | Heading jump with heading control on | The `TrajectorySetpoint` way also restarts the heading smoother. On a moving leg some sideways error remains with every way. | 10° jump, holding: swing 0.8–1.0° (shift only 5.0–5.2°); sideways ≤0.02 m, except 0.07 m in one reversed run. On a leg: swing ≤1.2° (shift 4.7–5.2°); sideways 0.23–0.25 m. | 3, plus 1–2 with the jump reversed | Medium |
| 1 | One of three messages lost | Still works, a little worse. | Three sent, first left out: ≤0.05 m without a heading jump; heading swing 1.2–1.9°. | 3 | Medium (loss imitated by not sending) |
| 2 | How should it brake from 3 and 5 m/s? | **Zero-velocity `TrajectorySetpoint`, then `GotoSetpoint`** is shortest but tilts most. A stopping point ahead is gentler. The present position swings back. | 3 / 5 m/s: zero velocity 2.1 / 3.6 m, tilt 20 / 31°. Stopping point 3.4 / 7.2 m, tilt 17°. Present position 3.3 / 6.9 m, then back 2.8 / 6.3 m. No way added speed. | 3 | High in sim |
| 3 | Critical battery: does `COM_FAIL_ACT_T` 5 interrupt a landing? Does 0 land directly? | **Yes and yes.** | 5 s: Land → Hold 5.0 s → Land, descent stops; disarm 11.9–12.2 s. 0 s: stays in Land, 6.8–6.9 s. From Offboard hold: 12.2–12.4 s against 7.2–8.1 s. | 3 | High |
| 4 | Silence without GPS | PX4 lands after about 1 s and disarms. Moving, it goes about 3 m and comes back to about 2 m. **A new takeoff works.** | Land at 0.96–1.09 s. Holding: drift ≤0.004 m, disarm 8.8–8.9 s. At 1.95 m/s: 2.9–3.0 m furthest, 1.9–2.0 m final, tilt 17°, disarm 9.1 s. Again: 6/6. | 3 holding, 3 moving | High in sim |
| 5 | When is heading ready at a cold start, and does it reset in the climb? | `cs_yaw_align` before arming. **No reset after arming.** "Heading good" only comes in the air. | `cs_yaw_align` 6.5–7.0 s after PX4 boot, with the only reset (+96°). `heading_good_for_control` 17.8–18.3 s, at 2.18–2.22 m in a 1 m/s climb. | 5 | High |
| 6 (extra) | Land while `GotoSetpoint` keeps coming | **PX4 never reports landed and never disarms.** | On the ground at 4.5–4.8 s, still armed at 30 s, disarms 3.0 s after silence. Heartbeat only, or silent: disarm 7.9–8.0 s. | 3 | High |

## What this means

- **Position jumps:** the drone can be kept from following one. Recipe below.
- **`COM_FAIL_ACT_T` 0:** confirmed.
- **Silence after the landing request:** confirmed, and necessary. The same holds after any PX4 takeover: a `GotoSetpoint` left streaming keeps the drone armed on the ground (battery case: 1 run, about 45 s on the ground until streaming stopped).
- **`cs_yaw_align` instead of "heading good":** confirmed. From PX4 source, not flown: with a compass "heading good" needs more than 1.5 m above ground and then 1 s (`ekf.h` `isYawFinalAlignComplete`, `mag_control.cpp:382`), so a low hover would never get it.
- **Cancel at 3 m/s within 5 m:** met by the stopping point and by zero velocity. Aiming at the present position swings back 2.8 m.
- **Requested heading within 6°:** at risk if a test compares with Gazebo truth. PX4's heading was already 5.6–6.0° off truth here (one place, one direction).
- **After a PX4 landing disarms,** `nav_state` reads Offboard again and the failsafe flag clears. PX4 returning to Offboard must not count as anything.

## Recipe for a jump

In the position callback, when a reset counter changes:

1. Shift the goal by the reported delta, and the heading goal by `delta_heading`.
2. Publish `TrajectorySetpoint`: `position` and `velocity` = present values in the new coordinates; `yaw` = present heading if heading is controlled, else NaN; `acceleration`, `jerk`, `yawspeed` = NaN.
3. Send it three times, 20 ms apart. Send **no** `GotoSetpoint` meanwhile (`GotoControl.cpp:51-54` drops one that lands in the same cycle). Keep the heartbeat unchanged.
4. 20 ms after the last one, resume `GotoSetpoint` with the shifted goal.

One message was as good as three; three cover a loss. **React at once:** 100 ms late gave 0.07–0.10 m, 200 ms late 0.13–0.14 m (2 runs each), so a slow tick is not enough.

Why NaN is weak: the goto queue keeps only the newest message, and NaN restarts only the position smoother, not a heading smoother already in use.

## Braking detail (3 runs each, ranges)

Distances are from where the stop was asked, along the velocity.

| Way | From | Furthest, m | Ends at, m | Swings back, m | Peak tilt, ° | Below 0.3 m/s, s |
|---|---|---|---|---|---|---|
| Goto present position | 3 | 3.20–3.29 | 0.38–0.40 | 2.82–2.89 | 18.5 | 1.4 |
| | 5 | 6.86–6.94 | 0.54–0.59 | 6.33–6.35 | 16.5 | 2.1 |
| Goto stopping point, no speed limit | 3 | 3.37–3.45 | 3.36–3.45 | 0.00 | 17.4 | 1.5 |
| | 5 | 7.08–7.21 | 6.65–6.71 | 0.42–0.50 | 16.8 | 2.1 |
| Goto stopping point, limit kept at cruise | 3 | 3.72–3.76 | 3.02–3.08 | 0.7 | 10.8 | 1.9 |
| | 5 | 7.04–7.09 | 6.55–6.67 | 0.4–0.5 | 16.5 | 2.1 |
| Zero velocity, then goto when slow | 3 | 2.12–2.16 | 2.01–2.11 | ≤0.13 | 20.1 | 1.1 |
| | 5 | 3.54–3.64 | 3.33–3.42 | 0.2 | 31.2 | 1.3 |
| NaN, 30 ms, stopping point | 3 | 3.38–3.43 | 3.08–3.13 | 0.27–0.34 | 18.0 | 1.5 |
| | 5 | 7.13–7.19 | 6.68–6.70 | 0.44–0.49 | 16.7 | 2.1 |

- Stopping point = `p + v * (speed / 6 + 0.4)`.
- Zero velocity changed height by up to 0.09 m (3 m/s) and 0.20 m (5 m/s); the others by about 0.05 m.
- Horizontal speed by PX4's estimator never rose more than 0.02 m/s after the request. Gazebo truth shows a false +0.3–0.45 m/s for zero velocity, because the model origin is about 0.24 m below the centre of mass.

### How far ahead the stopping point lies

The trials above ran while PX4's position was 0.11 s ahead of the true one, because PX4 allowed for a GPS delay of 0.11 s that the simulated GPS does not have (`SENS_GPS0_DELAY`). At 3 m/s that alone put the point 0.33 m further away. With that parameter at 0, the same formula asks the drone to stop shorter than it can. Flown again by the flight node, one cancel in level flight for each line, in metres from the true place at the cancel:

| `p + v * (speed / 6 + ...)` | m/s | Stopping point | Farthest | Back to | Moved after the first moment below 0.3 m/s | Tilt (°) |
| --- | --- | --- | --- | --- | --- | --- |
| 0.4 s | 2.15 | 1.63 | 2.04 | 1.77 | 0.21 | 16 |
| | 3.08 | 2.81 | 3.27 | 2.92 | 0.36 | 18 |
| | 3.09 | 2.83 | 3.37 | 2.98 | 0.38 | 18 |
| | 4.85 | 5.86 | 6.86 | 6.16 | 0.65 | 18 |
| 0.5 s | 2.12 | 1.81 | 2.03 | 1.84 | 0.19 | 15 |
| | 3.11 | 3.16 | 3.47 | 3.21 | 0.24 | 18 |
| | 3.09 | 3.14 | 3.45 | 3.20 | 0.22 | 18 |
| | 4.86 | 6.37 | 6.66 | 6.38 | 0.26 | 18 |
| **0.6 s** | 2.14 | 2.04 | 1.98 | 1.83 | 0.14 | 14 |
| | 3.09 | 3.45 | 3.49 | 3.26 | 0.18 | 17 |
| | 3.10 | 3.47 | 3.50 | 3.30 | 0.15 | 17 |
| | 4.85 | 6.83 | 6.88 | 6.67 | 0.17 | 18 |
| 0.7 s | 3.10 | 3.78 | 3.54 | 3.35 | 0.13 | 16 |

The node uses 0.6 s. At 3 m/s the drone flies 0.1 to 0.2 m further than with 0.4 s, and moves less than half as much afterwards. 0.7 s, flown once, gained little more and puts the point 0.2 m beyond where the drone turns round.

## Limits

- Simulation only. No wind, sensor noise beyond the simulator's, or real visual odometry.
- Jumps were injected by offsetting the vision pose and raising its `reset_counter`. The heading jump turned only the vision orientation. GPS-driven resets were not tried.
- Jumps were not tried during braking, climbing or a commanded turn.
- On a leg with a heading jump, the sideways result depends on the direction of the jump; compare the heading swing, not the sideways figure.
- The silence cases ran in one PX4 boot.
- "Heading good" during a hover below 2 m was not flown.
- No unit tests or `tools/demo check`: no product code changed and none was under test.
- Images were the existing local ones, not rebuilt: sim `sha256:d44d4f3ee0978fff534019097fc24acf6b25185c4165db3c7f0cf8a2396e24af`, core `sha256:319318e7d5de005b7d4e111c54fa673324d23012ea1986db52e1c5614edad466`.

## Settings

- **Without GPS** (`x500_vision`): `EKF2_GPS_CTRL=0`, `SYS_HAS_GPS=0`, `SIM_GPS_USED=0`, `EKF2_EV_CTRL=15`, `EKF2_HGT_REF=3`, `EKF2_MAG_TYPE=5` (compass off). Vision odometry passed through the script, velocity in NED.
- **Silence:** `COM_OF_LOSS_T=1`, `COM_OBL_RC_ACT=4`. **Battery:** `COM_LOW_BAT_ACT=2`, level forced with `SIM_BAT_MIN_PCT` and `SIM_BAT_DRAIN`.

The scripts and raw logs (about 0.7 GB) are kept outside this repository.
