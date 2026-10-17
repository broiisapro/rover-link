"""Filesystem locations for Rover Link configuration."""

import os
from pathlib import Path


def config_dir() -> Path:
    """Directory holding topics.yaml and the per-profile configs."""
    return Path(os.environ.get("RL_CONFIG_DIR", "/opt/rl/configs"))
