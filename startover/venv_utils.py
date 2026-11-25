"""Helpers for locating Python virtual environment packages inside ROS 2 nodes."""

import glob
import os
import sys


def ensure_venv_site_packages():
    """Append available pyenv/venv site-packages directories to sys.path."""
    home = os.path.expanduser("~")
    candidates = [
        os.path.join(home, ".pyenv/versions/ros-venv/lib/python3.11/site-packages"),
        os.path.join(home, ".pyenv/versions/3.11.0/envs/ros-venv/lib/python3.11/site-packages"),
        os.path.join(home, ".pyenv/versions/webots-venv/lib/python3.11/site-packages"),
    ]
    candidates.extend(
        sorted(glob.glob(os.path.join(home, ".pyenv/versions/*/envs/*/lib/python*/site-packages")))
    )
    candidates.extend(
        sorted(glob.glob(os.path.join(home, ".pyenv/versions/*/lib/python*/site-packages")))
    )

    for path in candidates:
        real_path = os.path.realpath(path)
        if os.path.isdir(real_path) and real_path not in sys.path:
            sys.path.append(real_path)
