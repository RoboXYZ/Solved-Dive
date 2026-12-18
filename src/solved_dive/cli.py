# SPDX-License-Identifier: GPL-3.0-only
"""Launch the local browser console or the optional depth experiment."""

import argparse
import os
from pathlib import Path
import sys

from .sim.tasks import DEFAULT_TASK, TASK_NAMES


def configure_libero():
    """Initialize a project-local config without LIBERO's interactive prompt."""
    import importlib.util
    import json

    folder = Path(os.environ["LIBERO_CONFIG_PATH"])
    config = folder / "config.yaml"
    if config.exists():
        return
    package = importlib.util.find_spec("libero")
    if package is None:
        raise SystemExit("Install requirements.txt before starting Solved-Dive.")
    root = Path(next(iter(package.submodule_search_locations))) / "libero"
    paths = dict(benchmark_root=root, bddl_files=root / "bddl_files",
                 init_states=root / "init_files", datasets=root.parent / "datasets",
                 assets=root / "assets")
    folder.mkdir(parents=True, exist_ok=True)
    with config.open("x") as stream:
        json.dump(paths, stream, default=str, indent=2)


def main():
    parser = argparse.ArgumentParser(prog="solved-dive", description=__doc__)
    parser.add_argument(
        "--task",
        choices=TASK_NAMES,
        default=DEFAULT_TASK,
    )
    parser.add_argument(
        "--speed", type=int, choices=[1, 2], default=2, help="RGB simulation pacing"
    )
    parser.add_argument("--port", type=int, help="Defaults to 8805 for RGB or 8791 for depth")
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument(
        "--depth",
        action="store_true",
        help="Separate bowl experiment with fixed seed and timing",
    )
    args = parser.parse_args()
    if args.port is None:
        args.port = 8791 if args.depth else 8805
    if not 1 <= args.port <= 65535 or not 0 <= args.seed < 2**32:
        parser.error("invalid port or seed")
    os.environ.setdefault("MUJOCO_EGL_DEVICE_ID", "0")
    os.environ.update(
        MUJOCO_GL="egl",
        PYOPENGL_PLATFORM="egl",
        OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1",
        OPENBLAS_NUM_THREADS="1",
    )
    os.environ.setdefault("LIBERO_CONFIG_PATH", str(Path(".tmp/libero").resolve()))
    configure_libero()
    if args.depth:
        os.environ["DEPTH_PORT"] = str(args.port)
    else:
        os.environ.update(
            RGB_PORT=str(args.port),
            SKY_SIM_SPEED=str(args.speed),
            SKY_SEED=str(args.seed),
            SKY_TASK="" if args.task == "bowl" else args.task,
        )
    print(
        f"Open http://127.0.0.1:{args.port}/ after startup",
        flush=True,
    )
    module = "solved_dive.serving.depth" if args.depth else "solved_dive.serving.rgb"
    os.execv(sys.executable, [sys.executable, "-u", "-m", module])


if __name__ == "__main__":
    main()
