"""Which settings file a run uses, and the ones that are refused."""

from __future__ import annotations

import pytest
from rover_link_bringup.overrides import ParamsOverrideError, override_file

KNOWN = {"encoder_node", "driver_node", "link_monitor_rover", "link_monitor_base"}


def _file(tmp_path, text: str) -> dict[str, str]:
    path = tmp_path / "params_override.yaml"
    path.write_text(text, encoding="utf-8")
    return {"RL_PARAMS_OVERRIDE": str(path)}


@pytest.mark.parametrize("environ", [{}, {"RL_PARAMS_OVERRIDE": ""}])
def test_no_file_when_unset_or_empty(environ):
    assert override_file(environ, known=KNOWN) is None


def test_file_named_by_the_variable(tmp_path):
    environ = _file(tmp_path, "encoder_node: {ros__parameters: {key_int_max: 7}}\n")
    assert override_file(environ, known=KNOWN) == environ["RL_PARAMS_OVERRIDE"]


def test_missing_file_is_an_error_that_names_it(tmp_path):
    path = tmp_path / "gone.yaml"
    with pytest.raises(ParamsOverrideError, match="RL_PARAMS_OVERRIDE.*gone.yaml"):
        override_file({"RL_PARAMS_OVERRIDE": str(path)}, known=KNOWN)


@pytest.mark.parametrize(
    "text", ["", "# nothing\n", "encoder_node: {key_int_max: 7}\n", "[1, 2]\n"]
)
def test_file_that_sets_nothing_is_an_error(tmp_path, text):
    with pytest.raises(ParamsOverrideError, match="sets nothing"):
        override_file(_file(tmp_path, text), known=KNOWN)


@pytest.mark.parametrize("settings", ["{}", "", "7"])
def test_empty_section_is_an_error_even_beside_a_good_one(tmp_path, settings):
    good = "driver_node: {ros__parameters: {rate_hz: 5}}\n"
    empty = f"encoder_node:\n  ros__parameters: {settings}\n"
    with pytest.raises(ParamsOverrideError, match="sets nothing for encoder_node"):
        override_file(_file(tmp_path, good + empty), known=KNOWN)


@pytest.mark.parametrize("node", ["encoder", "/encoder", "rover/encoder_node"])
def test_a_node_that_does_not_exist_is_an_error(tmp_path, node):
    text = f"{node}: {{ros__parameters: {{key_int_max: 7}}}}\n"
    with pytest.raises(ParamsOverrideError, match="no such node.*encoder_node"):
        override_file(_file(tmp_path, text), known=KNOWN)


@pytest.mark.parametrize("node", ["/encoder_node", "/**"])
def test_a_leading_slash_and_a_wildcard_are_fine(tmp_path, node):
    text = f"{node}: {{ros__parameters: {{key_int_max: 7}}}}\n"
    assert override_file(_file(tmp_path, text), known=KNOWN)


@pytest.mark.parametrize("node", ["link_monitor_rover", "/link_monitor_base", "/**"])
def test_side_cannot_be_overridden(tmp_path, node):
    text = f"{node}: {{ros__parameters: {{side: base}}}}\n"
    with pytest.raises(ParamsOverrideError, match="side"):
        override_file(_file(tmp_path, text), known=KNOWN)
