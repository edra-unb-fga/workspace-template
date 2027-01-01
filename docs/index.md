# EDRA PX4–ROS 2 starter

A forkable starter for drone missions with [PX4](https://px4.io/) and [ROS 2](https://docs.ros.org/), on a simulated drone. It runs in Docker containers, so your computer needs no ROS, PX4 or Gazebo. Real hardware has not been flown.

This is the documentation of the development version (`main`). The source is [on GitHub](https://github.com/edra-unb-fga/workspace-template).

## One flight

You need Linux x86-64 with Docker, the Compose plugin, Python, `xauth` and an X11 desktop; the [walkthrough](walkthrough.md) has the versions and explains each step.

```bash
git clone https://github.com/edra-unb-fga/workspace-template.git && cd workspace-template
tools/demo build             # the first build takes long
tools/demo gui x500_down     # opens Gazebo and RViz
tools/demo mission           # take off, fly to a point, hold, land
tools/demo down
```

## Where to go next

| You want to | Read |
| --- | --- |
| Fly and understand one mission | [Walkthrough](walkthrough.md) |
| Start your own project from published images | [Published images](published.md) |
| Write a mission | [Missions](mission-framework.md) |
| Watch a flight or a recording | [RViz](rviz.md) |
| Change the world or the drone | [Scenarios](scenarios.md), [vehicles](vehicles.md) |
| Fly a real drone | [First flight of a real drone](first-real-flight.md) |
| Change the platform itself | [Architecture](architecture.md), [builds](building.md) |
| Fix a problem | [Troubleshooting](troubleshooting.md) |
