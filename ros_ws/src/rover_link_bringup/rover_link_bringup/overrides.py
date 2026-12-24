"""Settings that apply to one run only.

``RL_PARAMS_OVERRIDE`` names a ROS 2 parameters file that every node loads after
its own ``config/params.yaml``. Results are labelled with the settings that file
asks for, so anything that would quietly leave the defaults in place is an error
here. ROS itself only logs a warning about a missing file and carries on.
"""

from __future__ import annotations

import os
from collections.abc import Iterator, Mapping
from typing import Any

import yaml

ENV_VAR = "RL_PARAMS_OVERRIDE"
PARAMS_KEY = "ros__parameters"


class ParamsOverrideError(RuntimeError):
    """The settings file for this run cannot be used."""


def _sections(tree: Mapping[str, Any], path: str = "") -> Iterator[tuple[str, Any]]:
    """Yield every ``(node, settings)`` pair, however deep its namespace is."""
    for key, value in tree.items():
        if key == PARAMS_KEY:
            yield path, value
        elif isinstance(value, Mapping):
            yield from _sections(value, f"{path}/{str(key).strip('/')}")


def override_file(environ: Mapping[str, str] | None = None) -> str | None:
    """Return the path of this run's settings file, or None when there is none."""
    path = (os.environ if environ is None else environ).get(ENV_VAR, "")
    if not path:
        return None
    if not os.path.isfile(path):
        raise ParamsOverrideError(f"{ENV_VAR} is set but there is no such file: {path}")

    with open(path, encoding="utf-8") as handle:
        tree = yaml.safe_load(handle)
    sections = list(_sections(tree)) if isinstance(tree, Mapping) else []
    if not sections:
        raise ParamsOverrideError(
            f"{ENV_VAR} file {path} sets nothing; expected '<node name>: {{{PARAMS_KEY}: ...}}'"
        )
    for node, settings in sections:
        # Each launch file fixes the side of its link monitor. A setting keyed
        # by node name would beat that value, so it is refused.
        if isinstance(settings, Mapping) and "side" in settings:
            raise ParamsOverrideError(
                f"{ENV_VAR} file {path} sets 'side' for {node}; the launch files set it"
            )
    return path
