# Roadmap

The goal is a foundation that other workspaces can build missions on: predictable flight, reusable tree parts, clear perception and vehicle interfaces, and working examples of each. [Issue #1](https://github.com/edra-unb-fga/workspace-template/issues/1) holds the plan and its order. This page only says where things stand, without dates. The [decision ledger](decisions/README.md) holds what was decided, what is open and what waits.

## Works today

- Simulated flights in two containers, with takeoff, go-to, hold and land as ROS actions, and missions as behaviour trees. The drone keeps the agreed [flight behaviour](flight-behaviour.md) when something stops, fails or takes over.
- Six vehicle configurations, with and without GPS, worlds and arenas, and scenario files that combine them.
- Calibrated camera images, ArUco markers reported as poses, and a [target map](target-map.md) that remembers them.
- A first mission ([#32](https://github.com/edra-unb-fga/workspace-template/issues/32)): find a marker pad, land on it, take off and fly home.
- [Own workspaces](../example_workspace/README.md) with their own packages, missions, vehicles, worlds and detectors, on images built locally.
- Simulation at up to five times real speed, if the computer can.
- Checks that the drone flew, landed and delivered camera images, also on hosted runners.
- `core` builds and passes its tests on ARM64, and the simulator [flies on ARM](verification.md#flights-on-arm) after each merge that changes more than documentation. No Raspberry Pi, camera or flight controller has been connected.

## v0.2.0: published images

| Issue | What is left |
| --- | --- |
| [#11](https://github.com/edra-unb-fga/workspace-template/issues/11) | Publish the four images and follow the guide on a clean computer without a login. The release workflow is ready and was rehearsed. The only published image is the old one of v0.1.3, and it is private |
| [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) | A trial version used by someone who sees only what is published, short instructions in the example workspace, and an upgrade to v0.2.0 by changing the version |

## v0.2.x: repairs

| Issue | What |
| --- | --- |
| [#162](https://github.com/edra-unb-fga/workspace-template/issues/162) | Checks that can pass without enough proof |
| [#163](https://github.com/edra-unb-fga/workspace-template/issues/163) | Three gaps in the permission to land |
| [#164](https://github.com/edra-unb-fga/workspace-template/issues/164) | Try a simpler last look, and following the marker down |
| [#165](https://github.com/edra-unb-fga/workspace-template/issues/165) | Small gaps for people with their own workspace |
| [#178](https://github.com/edra-unb-fga/workspace-template/issues/178) | The message does not say that a pilot who stays in Hold took over |

What workspaces with their own missions lack comes back as small changes here.

## v0.3.0: architecture review and a trained detector

| Issue | What |
| --- | --- |
| [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) | A trained pad detector with public example pads. A private workspace adds its own |
| [#33](https://github.com/edra-unb-fga/workspace-template/issues/33) | Decide with measurements whether it may lead a landing |
| [#149](https://github.com/edra-unb-fga/workspace-template/issues/149) | Let a few wrong sightings not block the landing |
| [#35](https://github.com/edra-unb-fga/workspace-template/issues/35) | Should some packages or worlds get their own repository? |

## Later

Public parts and a small example for several pads ([#103](https://github.com/edra-unb-fga/workspace-template/issues/103)). Before a real drone flies, the list of [#147](https://github.com/edra-unb-fga/workspace-template/issues/147) must hold.
