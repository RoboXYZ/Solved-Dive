# SPDX-License-Identifier: GPL-3.0-only
"""Launch the local browser console or the optional depth experiment."""

import argparse
import os
from pathlib import Path
import sys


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
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--task",
        choices=["drawer_cheese", "drawer", "cheese", "plate", "stove", "bowl"],
        default="drawer_cheese",
    )
    parser.add_argument(
        "--speed", type=int, choices=[1, 2], default=2, help="RGB simulation pacing"
    )
    parser.add_argument("--port", type=int, default=8805)
    parser.add_argument("--seed", type=int, default=41)
    parser.add_argument(
        "--depth",
        action="store_true",
        help="Separate bowl experiment on port 8791, fixed seed and timing",
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not 0 <= args.seed < 2**32:
        parser.error("invalid port or seed")
    os.chdir(Path(__file__).resolve().parent)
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
    if not args.depth:
        os.environ.update(
            RGB_PORT=str(args.port),
            SKY_SIM_SPEED=str(args.speed),
            SKY_SEED=str(args.seed),
            SKY_TASK="" if args.task == "bowl" else args.task,
        )
    print(
        f"Open http://127.0.0.1:{8791 if args.depth else args.port}/ after startup",
        flush=True,
    )
    script = "server.py" if args.depth else "rgb_server.py"
    os.execv(sys.executable, [sys.executable, "-u", script])


if __name__ == "__main__":
    main()
