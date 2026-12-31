# First flight of a real drone

From a Raspberry Pi on the table to the first landing on a pad.

> **Nobody has done this with these files on a real drone yet.** Only this was tried, in simulation: `drone/compose.yaml` with the `core` image flew `first_hover` over a simulated serial cable of 921600 baud, also with the cable cut in flight. **Never tried:** a Raspberry Pi, a real serial port, a real camera, the settings file in QGroundControl, a pilot's radio, a motor. What this page says about PX4 comes from the source of v1.18.0, and about the camera from the source of its driver.

The pilot's radio comes before our program, and the first starts are without propellers. The pilot can always take over, and one person does nothing else.

## What you need

| | |
| --- | --- |
| Flight controller | PX4 **v1.18.0**, exactly. Another version may have other messages. The flight node then gets no data and never becomes ready. A Pixhawk 6C has all that is needed in its normal firmware. A Pixhawk 6X needs the build `px4_fmu-v6x_multicopter` for [step 2](#order-of-tests) ([list](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/sim_sih/hardware.md#firmware-builds-with-sih)) |
| Computer | Raspberry Pi 5 with a 64-bit system, Docker Engine 28 or newer and the Compose plugin. It needs [its own supply, not the flight controller's](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/companion_computer/pixhawk_rpi.md). Below 5 A, a Pi 5 gives its USB ports [only 600 mA](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#power-supply) |
| Radio | With a mode switch, an arm switch and a **kill switch** |
| On your own computer | [QGroundControl](https://docs.qgroundcontrol.com/) |

## The cable

[TELEM 2 to the header of the Pi](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/companion_computer/pixhawk_rpi.md): pin 2 (sends) to pin 10, pin 3 (receives) to pin 8, pin 6 (ground) to pin 6. Do not connect the 5 V.

On a Pi 5 these pins are `/dev/ttyAMA0`. `/dev/serial0` is [another connector there](https://www.raspberrypi.com/documentation/computers/configuration.html#uarts). Switch the port on with the line `dtoverlay=uart0-pi5` in `/boot/firmware/config.txt`, and let no login shell use it (on Raspberry Pi OS: `raspi-config`, Interface Options, Serial Port). Restart the Pi.

The speed is 921600 baud on both sides. The messages fill 62 % of that.

## PX4's settings

Calibrate the drone first: frame, sensors, radio, motors, battery. This file comes after that and changes none of it. Print it on the Pi, in the folder `drone/`:

```bash
docker compose run --rm --no-deps -T --entrypoint tools/inside.sh core \
  python3 tools/px4_settings.py file my_drone > px4.params
```

`my_drone` is the name of your [vehicle file](vehicles.md). Each line says what it is for. Then, in QGroundControl:

1. Save the present settings: *Parameters*, *Tools*, *Save to file*.
2. *Tools*, *Load from file for review*. Look at what will change and send it.
3. Restart the flight controller. Several settings count only from then on.
4. Load the file **again**. QGroundControl shows what differs: it must be nothing. PX4 may have changed a value itself, or not have known it.

Nothing on the drone writes or checks these settings, so do step 4 again before each flying day ([#147](https://github.com/edra-unb-fga/workspace-template/issues/147)). The [flight contract](flight-behaviour.md#5-px4-settings-this-depends-on) has the reasons. With PX4's defaults, these go wrong:

| Setting | Needed | With PX4's default |
| --- | --- | --- |
| `UXRCE_DDS_CFG` | 102, TELEM 2 | There is [no link](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/middleware/uxrce_dds.md#starting-the-client). Nothing else may use this port: `MAV_0_CONFIG`, `MAV_1_CONFIG` and `MAV_2_CONFIG` must not be 102 |
| `UXRCE_DDS_SYNCT` | 0 | The flight node never becomes ready |
| `COM_OBL_RC_ACT` | 4, Land | When our node stops, PX4 [does not land](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L211). It changes to Position mode and follows the sticks. A throttle stick left at the bottom then means "descend" |
| `NAV_RCL_ACT` | 3, Land | When the radio is lost, PX4 [flies home](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L416). More than 10 m away it first [climbs to 60 m](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/navigator/rtl.cpp#L613-L635). Our height limit does not count there |
| `COM_RCL_EXCEPT` | 0 | [This is the default](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L437). With the bit for Offboard set, PX4 ignores a lost radio during a mission |
| `COM_FAIL_ACT_T` | 0 s | PX4 [waits 5 s](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L172) before it reacts |

## Start the drone's computer

Copy the folder [`drone/`](../drone) to the Pi. Beside `compose.yaml`, write your choices into a file `.env`; every line has a default and may be left out:

```bash
REFERENCE_CORE_IMAGE=reference-core:local  # see below
PX4_DEVICE=/dev/ttyAMA0
PX4_BAUD=921600
DRONE_SCENARIO=first_hover   # which mission is ready to be started
DRONE_VEHICLE=my_drone       # drone/vehicles/my_drone.yaml; without it, the vehicle of the scenario
COMPOSE_PROFILES=camera      # without this line, no camera
```

The `core` image is the same as for simulation and exists for the Pi's processor. Build it there with `tools/demo build --core` in a checkout, or use the one of a [release](published.md) that has this page. Then:

```bash
echo net.core.rmem_max=4194304 | sudo tee /etc/sysctl.d/60-drone.conf && sudo sysctl --system  # once, for pictures
docker compose up -d  # the first time, this also builds the link and the camera
```

From now on the link, the camera and `core` start by themselves after power-on. **A mission never does.** `docker compose down` ends that.

These commands work in the folder `drone/`, over ssh. Have the first and the last ready in two windows:

| | |
| --- | --- |
| Start the mission | `docker compose exec core tools/inside.sh python3 tools/run_mission.py` |
| Stop it, and land | Ctrl-C in that window, or the same command with `--cancel` |
| Is the drone ready, and why not | `docker compose exec core tools/inside.sh ros2 topic echo --once /flight/state` |
| Which messages come from PX4 and the camera | `docker compose logs link camera core` |
| **Land now** | `docker compose exec core tools/inside.sh python3 tools/land_now.py` |

**When the ssh connection ends, the mission goes on.** Only the window is gone. Connect again and use `--cancel`, or land with the radio. Over a bad Wi-Fi none of these commands may arrive, so the pilot's radio is the way to stop, not ssh.

**When the cable breaks in flight,** PX4 lands by itself after 1 s, wherever it is. After that the link comes back without a restart, and the next mission can start.

## The camera

[`drone/camera.yaml`](../drone/camera.yaml) has its settings, for [camera_ros](https://github.com/christianrauch/camera_ros). The [ROS package](https://github.com/ros2-gbp/libcamera-release) contains the parts for a Pi 5 and its usual cameras, but the driver's guide [warns](https://github.com/christianrauch/camera_ros#readme) that it may not support every Raspberry Pi camera. So try yours first.

1. **Calibrate** at exactly the size in `camera.yaml`, with ROS's [camera_calibration](https://docs.ros.org/en/lyrical/p/camera_calibration/), and save the result as `drone/calibration.yaml`. Without it the driver sends zeros, and every detector refuses the pictures. Lock the focus: a calibration holds for one focus.
2. **Measure where the lens sits** and write it into your vehicle file, as [`drone/vehicles/my_drone.yaml`](../drone/vehicles/my_drone.yaml) shows. Without this `mount`, `core` stops and says so.
3. **Look at what arrives:**

   ```bash
   docker compose exec core tools/inside.sh ros2 run camera_tools camera_probe \
     --camera camera --frame camera_optical_frame --seconds 30
   ```

The driver sends the calibration [after the picture](https://github.com/christianrauch/camera_ros/blob/main/src/CameraNode.cpp). The detectors [allow for that](camera.md).

## The pilot's checklist

Practise each way to take over with the propellers off, and look for `control: 2` (a pilot) in `/flight/state`.

**Radio.** Check that it is connected before each mission. The drone also takes off without one, and PX4 then [ignores the missing radio](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/failsafe/failsafe.cpp#L552-L563) until one connects.

**Mode switch.** PX4 acts only when the switch [*changes* its position](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/manual_control/ManualControl.cpp#L207). Our node selects Offboard by a command, so the switch may still stand on Position from flying by hand, and moving it "to Position" is then impossible. Before a mission, put it on a position that is **not** the mode for taking over.

**Sticks.** They take over too, but only when [moved fast](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/manual_control/manual_control_params.yaml#L43): with `MAN_OVERRIDE_SPD` 1, about half the travel in 0.5 s. A slow push does nothing. -1 turns this off.

**Arm switch.** It also acts only on a change, and PX4 [refuses to disarm](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/Commander.cpp#L757-L771) with it in the air.

**Kill switch.** Leave it on **until the drone is reported disarmed**. It stops the motors at once, but PX4 stays armed and in Offboard [for 5 s](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/Commander.cpp#L2491-L2495), and no message tells our node. Released within that time, the motors start again and the drone flies back to its goal.

**On the ground.** Choosing a mode does not stop a waiting mission: its next `Takeoff` selects Offboard again. Switch kill on before anybody walks up to the drone. PX4 [does not arm](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/HealthAndArmingChecks/checks/manualControlCheck.cpp#L61) with it. To end the mission, use "land now".

## Order of tests

Do not go on before everything in "Must be seen" is true. From step 4 on nobody stands within 10 m, and the kill switch is on before anybody walks up.

| Step | Do | Must be seen |
| --- | --- | --- |
| 0. The pilot alone | Build, calibrate and fly by hand, without the Pi. Before that, propellers off: switch the radio off, use the kill switch | Two minutes of calm hover in Position mode. Lost radio and kill switch do what this page says |
| 1. The Pi on the table | Camera and `core` for 20 minutes, with `DRONE_SCENARIO=aruco_inspection` and a printed marker (`DICT_4X4_50`, ID 7, 0.5 m) at a measured place. No mission | Steady pictures; `/perception/aruco/body` says the measured place within 3 cm; `vcgencmd get_throttled` [says `0x0`](https://www.raspberrypi.com/documentation/computers/os.html) |
| 2. Pi and flight controller, **propellers off** | PX4's [own simulation](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/sim_sih/hardware.md) on the real cable: save the settings, set `SYS_AUTOSTART` 1100, restart, load our file, restart. Fly `first_hover`. Again, and pull the cable. Again, and stop each container. Again, and take over by stick, by switch and by kill | The mission succeeds. Each fault ends in a landing by PX4. Each takeover shows `control: 2`, kill only when PX4 disarms |
| 3. Real sensors, outdoors, **propellers off** | Load the saved settings and then our file, restart, load ours again. Carry the drone 5 m away and back, and turn it above a marker. Tie it down and start `first_hover`: it cannot climb, so expect the motors to speed up to full. Kill after 2 to 3 s | No setting differs. Position and height follow. The marker's place stays within 10 cm while turning. The motors start, and the kill switch stops them |
| 4. The first hover | GPS, light wind, flat ground. `first_hover`: up to 1.5 m, 10 s, down. Three times. Once more, and the pilot takes over in the air | Within 1 m of the start, no warning. The takeover works at once |
| 5. Short legs | A mission of your own: 3 m out and back at 1 m/s. Then over a flat pad at 3 m, only looking | The pad's place stays within 20 cm |
| 6. Down without landing | Toward the flat pad to 1 m, up again, home. Three times | It stays above the pad and climbs by itself |
| 7. The first landing on a pad | One **flat** pad: land and end | Within 30 cm, three times out of three |

- **Indoors without GPS** the flight node stays "not ready" in step 3. That is right.
- **A flow or distance sensor** is only recorded in steps 0 to 4 (`EKF2_OF_CTRL` and `EKF2_RNG_CTRL` 0). Compare it with GPS and a tape measure, then switch it on by itself and repeat step 4.
- **`first_hover`** cannot ask for more than 1 m/s, 3 m from the start or 3 m of height. That is [not a fence](flight-behaviour.md#limits): it does not stop a drone that the wind pushes away. The pilot does.
- **Missions for steps 5 to 7** go into `drone/scenarios/` when they use what the `core` image has. A package of your own must be built into an image for the Pi first. That was not tried.
