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

On a Pi 5 these pins are `/dev/ttyAMA0`. `/dev/serial0` is [another connector there](https://www.raspberrypi.com/documentation/computers/configuration.html#uarts). Switch the port on with the line `dtoverlay=uart0-pi5` in `/boot/firmware/config.txt`, and let no login shell use it. On Raspberry Pi OS, `raspi-config`, Interface Options, Serial Port asks two questions: login shell **No**, serial port hardware **Yes**. Restart the Pi.

The speed is 921600 baud on both sides. The messages fill 62 % of that.

## PX4's settings

Do this **before the pilot tests anything**, or the tests are made with other settings than the flights.

1. **Set up the drone:** frame, sensors, radio, motors, battery. Our file changes none of it.
2. **Write the limits of your frame into your vehicle file.** There is one file for the simulator and the drone: copy the example [`drone/my_drone.yaml`](../drone/my_drone.yaml) into the folder `vehicles/` of your workspace or checkout and change it there. PX4's settings file sets how hard PX4 may accelerate and tilt, and **four of these also count when the pilot flies by hand** in Position or Altitude mode: [`MPC_ACC_HOR`](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/flight_mode_manager/tasks/Utility/StickAccelerationXY.cpp#L98), [`MPC_ACC_UP_MAX`, `MPC_ACC_DOWN_MAX`](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/flight_mode_manager/tasks/ManualAltitudeSmoothVel/FlightTaskManualAltitudeSmoothVel.cpp#L96-L99) and [`MPC_TILTMAX_AIR`](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/mc_pos_control/multicopter_position_control_limits_params.yaml#L48). The values of the `x500` are PX4's defaults, except the climb speed of a mission: 2 m/s instead of 3. If your frame came with gentler ones, the example shows what to write. New limits need [braking numbers](vehicles.md#braking-numbers), measured in simulation.
3. **Print the file,** in the folder `drone/`, which must be beside `vehicles/`. A workspace made from a release has no `drone/`: take it from the source code of the same release, and name that release's `core` image in [`.env`](#start-the-drones-computer) first. Any computer with the `core` image can do it, so the Pi need not be ready:

```bash
docker compose run --rm --no-deps -T --entrypoint tools/inside.sh core \
  python3 tools/px4_settings.py file my_drone > px4.params
```

`my_drone` is the name of your [vehicle file](vehicles.md). Each line says what it is for. Then, in QGroundControl:

1. Save the present settings: *Parameters*, *Tools*, *Save to file*.
2. *Tools*, *Load from file for review*. It shows each present value beside ours. **If one of the `MPC_` values would become larger, stop:** write the smaller one into your vehicle file and print again. Otherwise send it.
3. Restart the flight controller. Several settings count only from then on.
4. Load the file **again**. QGroundControl shows what differs: it must be nothing. PX4 may have changed a value itself, or not have known it.

Nothing on the drone writes or checks these settings, so do step 4 again before each flying day ([#147](https://github.com/edra-unb-fga/workspace-template/issues/147)). The [flight contract](flight-behaviour.md#5-px4-settings-this-depends-on) has the reasons. With PX4's defaults, these go wrong:

| Setting | Needed | With PX4's default |
| --- | --- | --- |
| `UXRCE_DDS_CFG` | 102, TELEM 2 | There is [no link](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/middleware/uxrce_dds.md#starting-the-client). Nothing else may use this port: `MAV_0_CONFIG`, `MAV_1_CONFIG` and `MAV_2_CONFIG` must not be 102. On a flight controller that was used before, `UXRCE_DDS_DOM_ID`, `UXRCE_DDS_PTCFG` and `UXRCE_DDS_FLCTRL` must be 0, as by default |
| `UXRCE_DDS_SYNCT` | 0 | The flight node never becomes ready |
| `COM_OBL_RC_ACT` | 4, Land | When our node stops, PX4 [does not land](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L211). It changes to Position mode and follows the sticks. A throttle stick left at the bottom then means "descend" |
| `NAV_RCL_ACT` | 3, Land | When the radio is lost, PX4 [flies home](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L416). More than 10 m away it first [climbs](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/navigator/rtl.cpp#L613-L635) to [30 m](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/ROMFS/px4fmu_common/init.d/rc.mc_defaults#L18). Our height limit does not count there |
| `COM_RCL_EXCEPT` | 0 | [This is the default](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L437). With the bit for Offboard set, PX4 ignores a lost radio during a mission |
| `COM_LOW_BAT_ACT` | 2, Land | At a critical battery PX4 [only warns](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L156) |

## Start the drone's computer

Copy the folder [`drone/`](../drone) and your folder `vehicles/` to the Pi, side by side, and copy `vehicles/` again after each change. If you build the `core` image from a checkout that has your vehicle file, build it again too: `core` does not start when the image has another version of the file. Beside `compose.yaml`, write your choices into a file `.env`; every line has a default and may be left out:

```bash
REFERENCE_CORE_IMAGE=reference-core:local  # see below
PX4_DEVICE=/dev/ttyAMA0
PX4_BAUD=921600
DRONE_SCENARIO=first_hover   # which mission is ready to be started
DRONE_VEHICLE=my_drone       # vehicles/my_drone.yaml; without it, the vehicle of the scenario
COMPOSE_PROFILES=camera      # without this line, no camera
```

The `core` image is the same as for simulation and exists for the Pi's processor. Build it there with `tools/demo build --core` in a checkout, or use the one of a [release](published.md) that has this page. Then:

```bash
echo net.core.rmem_max=4194304 | sudo tee /etc/sysctl.d/60-drone.conf && sudo sysctl --system  # once, for pictures
docker compose up -d  # the first time, this also builds the link and the camera
```

**Another scenario:** change `DRONE_SCENARIO` in `.env` and repeat `docker compose up -d`. It starts `core` again with the new one. `DRONE_VEHICLE` stays your drone.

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

## Watch a flight

**RViz on a laptop sees nothing, and that is on purpose.** The containers have a network of their own that ends at the Pi (`internal: true` in `compose.yaml`). ROS here has no passwords: in an open ROS network, everybody in the same Wi-Fi can send the drone goals, end its mission, or write directly to PX4, arming included. So there is no switch to open it.

**Record on the Pi and look afterwards.** Start this in another window before the mission. It ends after 5 minutes, or with Ctrl-C:

```bash
docker compose exec core tools/inside.sh timeout --signal=INT 300 ros2 bag record -o /tmp/flight --topics \
  /tf /tf_static /flight/state /flight/odometry /mission/state /mission/transitions /targets \
  /perception/aruco/optical /camera/image_raw /camera/camera_info
docker compose cp core:/tmp/flight .  # then copy the folder to your computer
```

Do the second line before the next `docker compose up -d` or `down`, which may delete the recording. Use a new name for each one. Pictures of the size in `camera.yaml` need 14 MB for each second; without the two camera topics it stays small. On a computer with ROS, RViz and our messages (the `sim` image has them), play it with `ros2 bag play --clock flight`.

## The camera

[`drone/camera.yaml`](../drone/camera.yaml) has its settings, for [camera_ros](https://github.com/christianrauch/camera_ros). The [ROS package](https://github.com/ros2-gbp/libcamera-release) contains the parts for a Pi 5 and its usual cameras, but the driver's guide [warns](https://github.com/christianrauch/camera_ros#readme) that it may not support every Raspberry Pi camera. So try yours first.

1. **Calibrate** at exactly the size in `camera.yaml`, with ROS's [camera_calibration](https://docs.ros.org/en/lyrical/p/camera_calibration/), and save the result as `drone/calibration.yaml`. Its window needs the pictures, which do not leave the Pi: [record](#watch-a-flight) `/camera/image_raw` while you move the chessboard, and play it on your computer. Without the file the driver sends zeros, and every detector refuses the pictures. Lock the focus: a calibration holds for one focus.
2. **Measure where the lens sits** and write it into your vehicle file, as [the example](../drone/my_drone.yaml) shows. Without this `mount`, `core` stops and says so.
3. **Look at what arrives:**

   ```bash
   docker compose exec core tools/inside.sh ros2 run camera_tools camera_probe \
     --camera camera --frame camera_optical_frame --seconds 30
   ```

The driver sends the calibration [after the picture](https://github.com/christianrauch/camera_ros/blob/main/src/CameraNode.cpp). The detectors [allow for that](camera.md).

## The pilot's checklist

Practise each way to take over with the propellers off, and look at `/flight/state`: the mode switch and the sticks show `control: 2` (a pilot). The kill switch never does. With it, `armed: false` and `control: 0` come after about 5 s, and `mission_ending_code: 300` says that a pilot ended the mission. When the mission is released, `last_mission_code` keeps the 300.

**Radio.** Check that it is connected before each mission. The drone also takes off without one, and PX4 then [ignores the missing radio](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/failsafe/failsafe.cpp#L552-L563) until one connects.

**Mode switch.** PX4 acts only when the switch [*changes* its position](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/manual_control/ManualControl.cpp#L207). Our node selects Offboard by a command, so the switch may still stand on Position from flying by hand, and moving it "to Position" is then impossible. Before a mission, put it on a position that is **not** the mode for taking over, best Hold. The mode for taking over is **Position**, never Stabilized: there the throttle stick sets the thrust directly, and no position of it holds the height. Do not leave the switch on Stabilized, Manual or Acro either.

**Throttle stick.** Put it in the **middle** before each mission and leave it there. In Position and Altitude mode the middle [holds the height](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/flight_mode_manager/tasks/ManualAltitude/FlightTaskManualAltitude.cpp#L91-L98). Left at the bottom, as after a landing, a takeover begins with a full descent, 1.5 m/s with PX4's default. Moving it quickly during a mission takes over too.

**Sticks.** They take over too, but only when [moved fast](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/manual_control/manual_control_params.yaml#L43): with `MAN_OVERRIDE_SPD` 1, about half the travel in 0.5 s. A slow push does nothing. -1 turns this off.

**When PX4 acts by itself,** because the radio is lost or the battery is critical, it first [hovers for 5 s](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L172) and then lands. In these 5 s only the mode switch takes over, later the sticks do too. Without a valid position it cannot hover and lands at once. This is `COM_FAIL_ACT_T`. Our file leaves it alone, and so should you: with 0, PX4 lands at once, but the sticks [do not take over](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/failsafe/framework.cpp#L354-L365) during that landing.

**Arm switch.** It also acts only on a change, and PX4 [refuses to disarm](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/Commander.cpp#L757-L771) with it in the air.

**Kill switch.** Leave it on **until the drone is reported disarmed**. It stops the motors at once, but PX4 stays armed and in Offboard [for 5 s](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/Commander.cpp#L2491-L2495), and no message tells our node. Released within that time, the motors start again and the drone flies back to its goal.

**On the ground.** Moving the mode switch to any mode but Land ends the mission, also between two of its flights. The drone then stays on the ground until somebody starts a mission again. Before anybody walks up to the drone, still switch kill on. PX4 [does not arm](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/HealthAndArmingChecks/checks/manualControlCheck.cpp#L61) with it. Without a radio, use "land now".

## Order of tests

Do not go on before everything in "Must be seen" is true. From step 4 on nobody stands within 10 m, and the kill switch is on before anybody walks up.

| Step | Do | Must be seen |
| --- | --- | --- |
| 0. The pilot alone | Set up the drone and load [our settings](#px4s-settings), without the Pi. **Propellers off:** arm in Position mode, switch the radio off; again, and use the kill switch. Then propellers on, and fly by hand | No setting differs. Radio off: PX4 changes to Land by itself, after 5 s in Hold if it has a position. Kill: the motors stop at once. Two minutes of calm hover in Position mode |
| 1. The Pi on the table | Camera and `core` for 20 minutes, with `DRONE_SCENARIO=aruco_inspection` and a printed marker (`DICT_4X4_50`, ID 7, 0.5 m) at a measured place. No mission | Steady pictures; `/perception/aruco/body` says the measured place within 3 cm; `vcgencmd get_throttled` [says `0x0`](https://www.raspberrypi.com/documentation/computers/os.html) |
| 2. Pi and flight controller, **propellers off** | PX4's [own simulation](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/docs/en/sim_sih/hardware.md) on the real cable: **save all settings as `before-simulation.params`**, set `SYS_AUTOSTART` 1100, restart, load our file, restart. Fly `first_hover`. Again, and pull the cable. Again, and stop `link`, then once more `core` (`docker compose stop link`, later `up -d`). Again, and take over by stick, by switch and by kill | The mission succeeds. Each fault ends in a landing by PX4. Stick and switch show `control: 2`, and kill shows `armed: false` after about 5 s |
| 3. Real sensors, outdoors, **propellers and their nuts off** | [End the simulation](#after-the-simulation). Carry the drone 5 m away and back, and turn it above a marker. Put it down, start `first_hover` with a hand on the kill switch, and **kill as soon as the motors turn**. Leave it on until `armed: false` | Nothing of the simulation is left. Position and height follow. The marker's place stays within 10 cm while turning. The motors start, and the kill switch stops them |
| 4. The first hover | GPS, light wind, flat ground. `first_hover`: up to 1.5 m, 10 s, down. Three times. Once more, and the pilot takes over in the air | Within 1 m of the start, no warning. The takeover works at once |
| 5. Short legs | A mission of your own: 3 m out and back at 1 m/s. Then over a flat pad at 3 m, only looking | The pad's place stays within 20 cm |
| 6. Down without landing | Toward the flat pad to 1 m, up again, home. Three times | It stays above the pad and climbs by itself |
| 7. The first landing on a pad | One **flat** pad: land and end | Within 30 cm, three times out of three |

### After the simulation

Airframe 1100 [writes settings](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/ROMFS/px4fmu_common/init.d/airframes/1100_rc_quad_x_sih.hil) that do not belong into a real drone: `SYS_HITL` 2 replaces the real sensors, `CBRK_SUPPLY_CHK` 894281 switches the check of the supply off, `UAVCAN_ENABLE` is 0, and the start script [sets `GPS_1_CONFIG` to 0](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/ROMFS/px4fmu_common/init.d/rcS#L388-L393). So, still without propellers:

1. Load `before-simulation.params`, send it, restart the flight controller.
2. Load it **again**. Nothing may differ, except values that PX4 counts itself, such as flight time. Above all look at `SYS_AUTOSTART`, `SYS_HITL` (0) and `CBRK_SUPPLY_CHK` (0).
3. Load our file once more. Nothing may differ.

**Why kill at once in step 3:** the drone cannot climb without propellers. After [1 s of idling](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/commander/commander_params.yaml#L596) PX4 raises the thrust [for about 3 s](https://github.com/PX4/PX4-Autopilot/blob/v1.18.0/src/modules/mc_pos_control/multicopter_takeoff_land_params.yaml#L5) and then further, up to full speed without a load. That can damage motors. Never do this test with propellers, also not with the drone tied down.

### Notes

- **Indoors without GPS** the flight node stays "not ready" in step 3. That is right.
- **A flow or distance sensor** is only recorded in steps 0 to 4 (`EKF2_OF_CTRL` and `EKF2_RNG_CTRL` 0). Compare it with GPS and a tape measure, then switch it on by itself and repeat step 4.
  **Never let a distance sensor correct the height with PX4's defaults:** over uneven ground the drone follows the
  ground without noticing. [Issue #20](https://github.com/edra-unb-fga/workspace-template/issues/20) has the setting that worked in simulation.
- **`first_hover`** cannot ask for more than 1 m/s, 3 m from the start or 3 m of height. That is [not a fence](flight-behaviour.md#limits): it does not stop a drone that the wind pushes away. The pilot does.
- **Missions for steps 5 to 7** go into `drone/scenarios/` when they use what the `core` image has. A package of your own must be built into an image for the Pi first. That was not tried.
