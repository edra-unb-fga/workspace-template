# Consume the existing released baseline

The published `v0.1.3` image is the earlier reference: one container with ROS 2 Jazzy,
PX4 v1.17 and Gazebo Harmonic, before the current package names, mission executor and marker detection. Use it with its matching source
snapshot. The current code has to be [built locally](building.md) until a release
of it is published ([#11](https://github.com/edra-unb-fga/workspace-template/issues/11)).

Private GHCR access needs package permission and registry authentication. Follow GitHub's
[Container registry authentication guide](https://docs.github.com/en/packages/working-with-a-github-packages-registry/working-with-the-container-registry#authenticating-with-a-personal-access-token-classic)
for a classic token with `read:packages`; `docker login ghcr.io` accepts it interactively.
Do not put a token in a script or command argument.

From an authenticated clone, create a separate checkout and use the immutable image:

```bash
git fetch origin tag v0.1.3
git worktree add ../reference-v0.1.3 v0.1.3
cd ../reference-v0.1.3
# After docker login ghcr.io:
docker pull ghcr.io/edra-unb-fga/workspace-template@sha256:ff2804e0499f8c64ac709e67634921b80fdf0bc3c3ff968f61268ee2402ed16a
docker tag ghcr.io/edra-unb-fga/workspace-template@sha256:ff2804e0499f8c64ac709e67634921b80fdf0bc3c3ff968f61268ee2402ed16a edra-reference:local
tools/demo up x500_down
tools/demo verify
tools/demo down
```

Stop other reference simulators first. That snapshot uses the old `edra` Compose service,
package names and `/opt/edra` paths, so current-branch commands/resources must not be mixed
with it. Its original walkthrough applies. The [release record](https://github.com/edra-unb-fga/workspace-template/releases/tag/v0.1.3)
contains its verification evidence. Nobody has recorded a fresh download and run of it since.
