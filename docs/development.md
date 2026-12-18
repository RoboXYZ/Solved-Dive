# Running and extending Solved-Dive

## Environment

Tested on Linux x86-64 with Python 3.11, MuJoCo 3.4.0 and NVIDIA EGL. The Python dependencies include PyTorch and can take several GB. EGL requires a working driver, libEGL and GL libraries. On headless Linux, install the distribution's GL, GLib and OpenMP runtimes if imports report missing shared libraries.

- Run on another GPU with `MUJOCO_EGL_DEVICE_ID=1 python dive.py`. Numbering follows EGL.
- Forward the loopback port with `ssh -N -L 8805:127.0.0.1:8805 user@host`. Keep the server private. Anyone who can reach it can operate the simulation.
- The launcher creates a LIBERO config in `.tmp/libero` unless `LIBERO_CONFIG_PATH` points elsewhere. Set that variable to a directory containing a valid config to reuse one. Use a new directory after moving the environment.
- The [hf-libero](https://pypi.org/project/hf-libero/0.1.3/) package uses local assets when available and otherwise fetches the scene assets from Hugging Face. The test machine reused a populated cache and existing drivers.
- Speed controls simulation pacing. A slow network can reduce the displayed frame rate. The diagnostic overlay reports decoded updates per motion, not monitor refresh rate.

## Tests

From the project root run `python -m unittest discover -s tests` to test tool direction, signed roll and invalid targets without a GPU.

For the browser test, start a dedicated default instance with `python dive.py --port 8812`. The test resets its scene. In another shell with Node.js and npm installed, run the following commands. Reuse Playwright and Chromium if they are already installed.

```bash
npm install --prefix .tmp/browser playwright@1.66.0
.tmp/browser/node_modules/.bin/playwright install chromium
NODE_PATH="$PWD/.tmp/browser/node_modules" PORT=8812 node tests/drawer.cjs
```

The test uses a 1600 × 1000 Chromium viewport and a fixed layout. It exercises point-and-go, both wrist pivots and four gripper toggles with mouse events. It checks the visible angle errors and gripper status. Inspect `.tmp/gui/drawer-result.png` for the cheese inside the drawer. Pixel coordinates are specific to seed 41 and may need adjustment if camera calibration, fonts, physics or layout change.

## How a click becomes a movement

| Module | Interface and responsibility |
| --- | --- |
| [Browser](../index.html) | Projects the two clicks into a world point, edits waypoints, draws the arm preview and submits versioned actions. |
| [Wrist](../wrist.py) | `aim_target` returns a rotation given the initial orientation, position, target ray and signed roll. The ray fixes two degrees of freedom. Roll fixes the third. |
| [Controller](../arm.py) | `Arm.action` drives the simulation. A pivot checks both measured angle and displacement and reports loss of progress. |
| [RGB adapter](../rgb_server.py) | Serves the local UI, validates commands and sends synchronized updates. Slow viewers skip intermediate frames. |
| [Camera](../rgb_camera.py) | `CameraStream.submit` queues an RGB snapshot. Rendering and WebP encoding run off the control loop. The final stationary snapshot is synchronized. |

The RGB adapter uses perspective calibration shared with the browser. Both camera panels use world Y for the horizontal coordinate. The side camera is elevated by 15°. Changing the camera geometry requires updating the corresponding projection functions in the browser.

## Optional Skydive-RUA experiment

The depth-enabled bowl scene has separate controls and state, including simulator success. Run `python dive.py --depth` and open http://127.0.0.1:8791/. In a second shell in the same environment, run `python agent.py --replay` from a reset bowl scene for a predefined click sequence. This adapter targets the bowl task only.

Live use requires compatible provider access, FFmpeg and the RUA worker. Read the [upstream instructions](https://github.com/Roboparty/skydive-RUA) first. On supported systems, `python -m rua.cli setup` installs the pinned worker and `python -m rua.cli doctor` checks it. Only run `python agent.py --live` if you want to transmit the simulated camera views and instructions to the provider. The RGB demo never requires this step. Live model access was not tested for this release.

The earlier pad prototype is available in [dual.py](../dual.py) and [motion.py](../motion.py). Its waypoint input is in millimeters. The LIBERO controller uses meters internally.
