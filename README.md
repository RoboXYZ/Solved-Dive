# Solved-Dive

**From Computer Use to Robot Use · CUA → RUA**

[中文说明](docs/README.zh-CN.md) · [Quick start](#quick-start) · [Controls](#controls) · [Skydive integration](docs/development.md) · [GPL-3.0-only](LICENSE)

Solved-Dive gives computer-use agents a new way to control a simulated robot arm through the same browser interface people use. The agent sees two RGB views and acts with familiar gestures. Solved-Dive turns those gestures into 3D motion and shows the result in the next camera frames.

**Two clicks place a 3D waypoint.** Click the handle from above, then set its height from the side. Drag the path to clear the drawer lip. Double-click the dial to turn the wrist in place, or the gripper to grasp.

[![Skydive retries its grip, opens the middle drawer, places the cream cheese inside and withdraws.](docs/assets/drawer.gif)](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/skydive-drawer.mp4)

**Skydive opens the drawer and puts the cream cheese inside** · [Download the full 89-second recording](https://github.com/RoboXYZ/Solved-Dive/releases/download/v0.1.0/skydive-drawer.mp4)

The first pull missed. Skydive tried again, opened the drawer and moved the cheese inside using **30 clicks and 8 double-clicks** across the full task. It chose each gesture from the browser view and on-screen guidance.

The GIF and video play at 1×, including planning time and the retry. The simulator ran at maximum speed. We verified the final placement visually in this single run on a custom LIBERO task.

## Quick start

Use Linux, Python 3.11, an NVIDIA GPU with EGL, and a browser with WebGL 2. The default console runs locally without an API key, a headset or a physical arm. The controls are in Chinese. A fresh install including PyTorch can take several GB.

```bash
git clone https://github.com/RoboXYZ/Solved-Dive.git
cd Solved-Dive
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python dive.py
```

Open **[localhost:8805](http://127.0.0.1:8805/)** after the terminal prints `RGB ready`. The first run may download [LIBERO scene assets](https://huggingface.co/datasets/lerobot/libero-assets). No demonstration datasets are needed. See [setup and troubleshooting](docs/development.md) for remote GPUs, dependencies and tests.

**Try your first move.** Leave automatic motion off. Click an open patch of table in the left image, then click above the tabletop in the right image. Check the blue preview and press Enter. Double-click the white gripper center to close it, then double-click again to release.

## Controls

| Goal | Gesture |
| --- | --- |
| Place the gripper · 点选 | Choose XY on the left and height on the right. Use the right view alone for a vertical move. |
| Route around an obstacle · 画轨迹 | Sketch the tabletop path on the left, then drag the blue path on the right to edit its height. Inspect both projections before execution. |
| Aim in place · 指向 | The inner disk controls direction. Double-click to turn, or double-click its center to point down. Drag the outer ring for roll. |
| Refine the pose · 手腕姿态 | Fine-tune Rx, Ry or Rz around the tool axes. Each slider spans ±90° with finer control near zero. |
| Grab and release | With no pending path, double-click the white center in point or draw mode. |
| Skip confirmation · 点完即走 | Enable automatic movement once you are comfortable with the two views. |

The default RGB console uses two calibrated perspective views, a third overview and robot state. Ghost previews use the robot model. They do not check for collisions. The browser receives no scene depth, object poses, contact labels or reward in this mode.

## Try another scene

Stop the running process with Ctrl+C before reusing its port.

```bash
python dive.py --task drawer --speed 1
python dive.py --task cheese --seed 41
python dive.py --help
```

Available scenes include `drawer_cheese` (default), `drawer`, `cheese`, `bowl`, `plate` and `stove`. Use [the diagnostics view](http://127.0.0.1:8805/?stats=1) to see the browser's applied frame rate after each movement.

## Build on Solved-Dive

| To change | Start here |
| --- | --- |
| Clicks, paths, wrist dial and previews | [Browser modules](src/solved_dive/web) |
| Target orientation and roll | [Control](src/solved_dive/control) |
| LIBERO tasks, arm execution and camera rendering | [Simulation](src/solved_dive/sim) |
| RGB and depth transports | [Serving](src/solved_dive/serving) |
| Optional RUA policy and Go worker | [RUA package](packages/rua) |
| Agent experiments and regression tests | [Examples](examples) · [Tests](tests) |

Read the [architecture, tests and optional RUA adapter](docs/development.md). The separate depth-enabled bowl experiment supports local replay and an opt-in Skydive backend. The video above uses only the RGB console.

Built on [RoboParty's skydive-RUA](https://github.com/Roboparty/skydive-RUA), [LIBERO](https://github.com/Lifelong-Robot-Learning/LIBERO) and [MuJoCo](https://github.com/google-deepmind/mujoco). Independent simulation project by RoboXYZ. See [NOTICE](NOTICE) and [third-party credits](THIRD_PARTY_NOTICES.md).
