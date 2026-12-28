# Graphics setup for the simulator

Gazebo and RViz render **inside** the `sim` container. The Linux host supplies a working graphics driver, device access, and an authenticated X11 display. The image supplies Mesa's Intel `iris` and AMD `radeonsi` drivers; on the tested Intel machine both are present in `/usr/lib/x86_64-linux-gnu/dri/`. A device mapping changes the runtime, not the PX4 or ROS build. Start with [the Compose walkthrough](walkthrough.md) after checking the host below.

Accessible Intel/AMD DRI is selected by default, using the render node's PCI vendor. Use `--software` (or `--no-dri`) to disable access, `--dri` to require an accessible Intel/AMD render node, and `--nvidia` to request the separate NVIDIA path. Explicit `--dri` rejects NVIDIA render nodes and directs them to `--nvidia`, and NVIDIA requires `--nvidia` even if its host has render nodes. A missing or inaccessible supported device produces a warning and software fallback, which can be slow even headless when cameras render. GPU access remains configurable for machines without devices, driver diagnosis, renderer comparisons and restricted deployments.

## Which computers work

| Computer | State |
| --- | --- |
| Linux x86-64 with Docker, Intel graphics built into the processor | **Supported.** Tested without the GUI. The GUI was last tested in December 2026, before the simulator was split into two containers |
| Linux x86-64 with Docker, software rendering | **Supported.** Every CI flight uses it. Slow with cameras |
| Linux x86-64, AMD graphics or an Intel graphics card | **Experimental.** Same path as Intel's built-in graphics; never tried |
| Linux x86-64, NVIDIA graphics card | **Experimental.** The option `--nvidia` exists; never tried |
| Windows with WSL2 | **Not supported.** May work with software rendering; never tried |
| macOS | **Not supported.** The simulator image is x86-64 only, and containers on a Mac cannot use its graphics |

If you try an experimental one, please report what happened in [#18](https://github.com/edra-unb-fga/workspace-template/issues/18), also when it worked. Include the graphics card, the driver version and the output of `tools/demo logs`.

## Choose a runtime

| Host graphics | Host setup | Container command | Image change |
| --- | --- | --- | --- |
| Intel integrated or discrete GPU using Mesa | Working Linux DRM render node and X11 session | `tools/demo gui x500_down --dri` | None for a GPU supported by the image's Mesa version |
| Modern AMD integrated or discrete GPU using Mesa | Working `amdgpu` render node and X11 session | **Same `--dri` command** | None for a GPU supported by the image's Mesa version |
| NVIDIA discrete GPU | Host NVIDIA driver, NVIDIA Container Toolkit configured for Docker, X11 session | `tools/demo gui x500_down --nvidia` | Same image; NVIDIA runtime libraries are supplied by the toolkit. This profile is unverified here. |
| No usable GPU/render node | No hardware acceleration to pass through | Automatic software fallback; start with headless `tools/demo up` | None, but GUI and camera rendering can be slow or fail |

On a hybrid Intel/AMD or AMD/AMD host where the desired Mesa GPU is **not** the display's default, use `REFERENCE_DRI_PRIME=1 tools/demo gui x500_down --dri`; [Mesa's `DRI_PRIME` documentation](https://docs.mesa3d.org/envvars.html#envvar-DRI_PRIME) also describes selecting by PCI address. This selection has not been benchmarked here. `--dri` maps all of `/dev/dri`; it does not itself select one of several GPUs.

## Check an Intel or AMD host

Run these commands on the **host**, before starting Docker:

```bash
lspci -nnk | grep -A4 -Ei 'VGA compatible controller|3D controller|Display controller'
ls -l /dev/dri /dev/dri/renderD*
glxinfo -B                       # optional: supplied by your distribution's mesa-utils package
printf 'DISPLAY=%s\n' "$DISPLAY"
xauth list "$DISPLAY"
```

Look for a `renderD*` node, a kernel driver bound to the GPU (`i915` or `xe` for Intel; `amdgpu` for modern AMD), and a hardware renderer rather than `llvmpipe` or `softpipe`. On the tested desktop these checks showed `/dev/dri/renderD128`, `i915`, and `Mesa Intel(R) Graphics (RPL-S)` with direct rendering. The Linux kernel creates [DRM render nodes](https://docs.kernel.org/gpu/drm-uapi.html#render-nodes), and Mesa uses `iris` for supported Intel GPUs and `radeonsi` for supported AMD GPUs. The [kernel AMDGPU guide](https://docs.kernel.org/gpu/amdgpu/index.html) describes its supported GPU families. A working host renderer does not by itself prove the container is using that GPU; check the runtime as described below.

If `/dev/dri` is absent, first establish whether the host actually exposes a GPU. A VM, remote Docker daemon, or cloud runner may have no passed-through graphics device; adding `--dri` cannot create one. On a physical Linux host with an Intel/AMD GPU, inspect the bound driver in `lspci -nnk` and the kernel's graphics errors with `journalctl -k -b | grep -Ei 'drm|i915|xe|amdgpu|firmware'` (some hosts require elevated access to kernel logs). Repair the host driver/firmware through your distribution's supported packages, then reboot and repeat the checks. For a newer GPU on Ubuntu 24.04, Ubuntu's [hardware-enablement instructions](https://ubuntu.com/kernel/lifecycle) provide `sudo apt-get install --install-recommends linux-generic-hwe-24.04`; use that when the existing kernel lacks support for the hardware. On Linux Mint, select a supported kernel series through its [kernel manager](https://linuxmint-user-guide.readthedocs.io/en/latest/mintupdate.html). If the host already renders through `llvmpipe`, fix that before debugging the container. The container cannot load the host kernel driver for you.

If the render node exists but the container gets `Permission denied`, inspect `ls -l /dev/dri/renderD*` and `docker info` for rootless mode. The current image runs as root with the usual rootful Docker daemon; `--dri` adds the render node's numeric group automatically. A rootless daemon may still need access to the host node's `render` group. Follow your distribution's group/device policy and [Docker's rootless guidance](https://docs.docker.com/engine/security/rootless/) rather than making the device world-writable.

With the host ready, `--dri` adds [`compose.dri.yaml`](../compose.dri.yaml), which maps `/dev/dri` into the container. It is the **same flag and image** for Intel and AMD, and can be used with either `tools/demo gui` or headless `tools/demo up` for camera rendering. The corresponding Docker-only option is `--device /dev/dri:/dev/dri` in the [manual walkthrough](docker-only-walkthrough.md).

## Check an NVIDIA host

Run `nvidia-smi` on the host first. Install the host driver and configure the [NVIDIA Container Toolkit for Docker](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), then verify GPU access with NVIDIA's [sample workload](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/sample-workload.html):

```bash
docker run --rm --runtime=nvidia --gpus all ubuntu nvidia-smi
```

The [`--nvidia` overlay](../compose.nvidia.yaml) requests an NVIDIA GPU and exposes the `graphics`, `display`, and `utility` driver capabilities needed for OpenGL/X11 and diagnostics; these are additional to Docker Compose's [GPU reservation](https://docs.docker.com/compose/how-tos/gpu-support/). The image is the one from `tools/demo build`; no CUDA build is needed for this OpenGL workload. See NVIDIA's [driver-capability reference](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/docker-specialized.html).

```bash
tools/demo build
tools/demo gui x500_down --nvidia
# On a hybrid laptop whose X11 display is driven by an iGPU, try:
# REFERENCE_NVIDIA_OFFLOAD=1 tools/demo gui x500_down --nvidia
```

The offload setting follows NVIDIA's [PRIME render-offload guidance](https://download.nvidia.com/XFree86/Linux-x86_64/550.78/README/primerenderoffload.html). `--dri` and `--nvidia` choose different renderer paths and cannot be combined. NVIDIA hardware is unavailable on this test host and the CI runners, so this profile is a documented experiment until its Gazebo renderer, RViz, camera frames, mission, and real-time factor pass on an NVIDIA machine. A host running XWayland or multiple NVIDIA GPUs may need display-specific setup beyond these commands.

## Confirm what actually works

After a GPU-backed GUI start, run `tools/demo logs` and check that Gazebo opens and RViz paints. In another terminal, use `tools/demo camera`, fly with `tools/demo mission`, and measure with `tools/demo measure`. The [performance guide](performance.md) shows the tested Intel comparison and longer Gazebo RTF sampling. A present topic or window is insufficient evidence of a useful camera frame; [check the RViz image during takeoff](camera.md#what-should-be-visible). If the container logs Mesa DRI errors or RTF collapses, verify the host renderer and selected runtime flag before changing Gazebo physics or imposing a CPU quota.
