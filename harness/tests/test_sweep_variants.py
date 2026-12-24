"""Sweeps that compare settings: variants of a profile (configs/sweeps/*.yaml)."""

from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import pytest
import yaml
from rover_link_harness import sweep
from rover_link_harness.metrics import summarize_cell
from rover_link_harness.sweep import expand_cells, load_matrix, run_cells
from test_sweep import ContextFactory, FakeClock

MATRIX = """\
duration_s: 8
warmup_s: 0
conditions:
  - {id: a, loss_pct: 5, delay_ms: 100}
  - {id: b, loss_pct: 10, delay_ms: 100}
profiles: [baseline, tuned]
variants:
  - {name: key3, profile: tuned, params: {encoder_node: {key_int_max: 3}}}
  - name: careful
    profile: tuned
    params:
      governor_node: {loss_aware: true, reliable_headroom_frac: 0.2}
      link_monitor_base: {rssi_source: legacy}
"""


# The Zenoh session prints its warnings to stdout, before the settings.
ZENOH_WARNING = (
    "\x1b[2m2026-12-24T05:39:39.892879Z\x1b[0m \x1b[33m WARN\x1b[0m ThreadId(01) "
    "\x1b[2mzenoh_config\x1b[0m\x1b[2m:\x1b[0m `routing.router.peers_failover_brokering` is "
    "deprecated and has no effect; please remove it from your configuration\n"
)


class ParamRun:
    """Adds ``ros2 param dump`` to the fake stack.

    By default every node reports the settings it was started with, which is
    what a real node does. ``reported`` replaces that for one node.
    """

    def __init__(self, factory, reported=None, missing_first=0) -> None:
        self.factory = factory
        self.inner = factory.runner
        self.reported = reported or {}
        self.missing = missing_first
        self.dumps: list[tuple[str, str]] = []
        self.override = ""
        self.ups: list[str] = []

    def __call__(self, cmd, env=None):
        args = list(cmd)[6:]
        if args[:2] == ["up", "-d"]:
            self.override = env["RL_PARAMS_OVERRIDE"]
            self.ups.append(self.override)
        if args[3:6] != ["ros2", "param", "dump"]:
            return self.inner(cmd, env)
        side, node = args[2], args[-1]
        assert "--no-daemon" in args, "a daemon would keep running beside the measured stack"
        self.dumps.append((side, node))
        if self.missing:
            self.missing -= 1
            return subprocess.CompletedProcess(cmd, 1, stdout="", stderr="Node not found\n")
        path = self.factory.repo / self.override.removeprefix("/")
        settings = yaml.safe_load(path.read_text())[node.strip("/")]["ros__parameters"]
        settings = {"use_sim_time": False, **settings, **self.reported.get(node.strip("/"), {})}
        out = yaml.safe_dump({node: {"ros__parameters": settings}})
        return subprocess.CompletedProcess(cmd, 0, stdout=ZENOH_WARNING + out + "\n", stderr="")


@pytest.fixture
def matrix(tmp_path):
    path = tmp_path / "matrix.yaml"
    path.write_text(MATRIX)
    return load_matrix(path)


@pytest.fixture
def setup(tmp_path):
    def build(**kwargs):
        factory = ContextFactory(tmp_path)
        ctx = factory.context()
        ctx.duration_s, ctx.warmup_s = 8, 0.0
        ctx.compose.run = ParamRun(factory, **kwargs)
        return factory, ctx

    return build


def write_matrix(tmp_path, **changes) -> Path:
    data = yaml.safe_load(MATRIX) | changes
    path = tmp_path / "changed.yaml"
    path.write_text(yaml.safe_dump({key: value for key, value in data.items() if value != "drop"}))
    return path


def test_variants_run_next_to_the_profiles_in_every_condition(matrix):
    """Repeats alternate: a slow change of the machine must not look like a setting."""
    labels = [cell.label() for cell in expand_cells(matrix, reps=2)]
    assert labels[:8] == [
        "a baseline rep01",
        "a tuned rep01",
        "a tuned:key3 rep01",
        "a tuned:careful rep01",
        "a baseline rep02",
        "a tuned rep02",
        "a tuned:key3 rep02",
        "a tuned:careful rep02",
    ]
    assert len(labels) == 16


def test_a_sweep_can_hold_only_variants(tmp_path):
    cells = expand_cells(load_matrix(write_matrix(tmp_path, profiles="drop")))
    assert {cell.profile_label() for cell in cells} == {"tuned:key3", "tuned:careful"}


def test_folders_of_variants_have_no_colon(matrix):
    # Build artifacts with a colon in the path cannot be uploaded or unpacked everywhere.
    paths = [cell.relpath().as_posix() for cell in expand_cells(matrix)]
    assert "a/tuned--key3/rep01" in paths
    assert len(set(paths)) == len(paths)
    assert not any(":" in path for path in paths)


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"variants": [{"name": "x", "profile": "tuned", "params": {}}]}, "params"),
        ({"variants": [{"name": "x", "profile": "tuned", "params": {"n": {}}}]}, "params"),
        ({"variants": [{"name": "a:b", "profile": "tuned", "params": {"n": {"p": 1}}}]}, "name"),
        ({"variants": [{"name": "x", "profile": "fast", "params": {"n": {"p": 1}}}]}, "profile"),
        ({"variants": [{"name": "x", "profile": "tuned", "param": {"n": {"p": 1}}}]}, "param"),
        ({"variants": [{"name": "x", "profile": "tuned", "params": {"n": {"p": 1}}}] * 2}, "twice"),
        ({"variants": "drop", "profiles": "drop"}, "profiles"),
    ],
)
def test_a_bad_variant_is_refused(tmp_path, changes, message):
    with pytest.raises(ValueError, match=message):
        load_matrix(write_matrix(tmp_path, **changes))


def test_the_settings_file_is_a_ros_file_and_only_its_cell_uses_it(setup, matrix):
    factory, ctx = setup()
    cells = expand_cells(matrix)[:4]
    assert run_cells(ctx, cells) == 4

    assert ctx.compose.run.ups == [
        "",
        "",
        "/runs/test-run/a/tuned--key3/rep01/params_override.yaml",
        "/runs/test-run/a/tuned--careful/rep01/params_override.yaml",
    ]
    out = factory.out_root / "a"
    assert yaml.safe_load((out / "tuned--careful/rep01/params_override.yaml").read_text()) == {
        "governor_node": {
            "ros__parameters": {"loss_aware": True, "reliable_headroom_frac": 0.2},
        },
        "link_monitor_base": {"ros__parameters": {"rssi_source": "legacy"}},
    }
    assert not (out / "tuned/rep01/params_override.yaml").exists()


def test_a_setting_from_the_shell_does_not_reach_plain_cells(setup, matrix):
    _, ctx = setup()
    ctx.compose.env["RL_PARAMS_OVERRIDE"] = "/runs/dev/forgotten.yaml"
    assert run_cells(ctx, expand_cells(matrix)[:1]) == 1
    assert ctx.compose.run.ups == [""]


def test_the_cell_records_the_variant_and_what_the_nodes_reported(setup, matrix):
    factory, ctx = setup()
    assert run_cells(ctx, expand_cells(matrix)[2:3]) == 1
    cell = factory.out_root / "a/tuned--key3/rep01"
    condition = json.loads((cell / "condition.json").read_text())
    assert (condition["profile"], condition["variant"]) == ("tuned", "key3")
    assert condition["params_override"] == {"encoder_node": {"key_int_max": 3}}
    assert json.loads((cell / "params_readback.json").read_text()) == {
        "encoder_node": {"key_int_max": 3}
    }


@pytest.mark.parametrize(
    ("reported", "message"),
    [
        ({"encoder_node": {"key_int_max": 15}}, "key_int_max is 15, asked for 3"),
        ({"encoder_node": {"key_int_max": True}}, "key_int_max is True, asked for 3"),
    ],
)
def test_a_setting_that_did_not_arrive_fails_the_cell(setup, matrix, reported, message, capsys):
    factory, ctx = setup(reported=reported)
    assert run_cells(ctx, expand_cells(matrix)[2:3]) == 0
    assert message in capsys.readouterr().err
    assert factory.backend.applied == [], "nothing may be measured with the wrong settings"
    assert not (factory.out_root / "a/tuned--key3/rep01/done.marker").exists()


def test_a_misspelt_setting_fails_the_cell(setup, matrix, capsys, monkeypatch):
    _, ctx = setup()
    inner = ctx.compose.run

    def without_it(cmd, env=None):
        result = inner(cmd, env)
        if list(cmd)[9:12] == ["ros2", "param", "dump"]:
            result.stdout = (
                ZENOH_WARNING + "/encoder_node:\n  ros__parameters:\n    key_int_maximum: 15\n"
            )
        return result

    ctx.compose.run = without_it
    assert run_cells(ctx, expand_cells(matrix)[2:3]) == 0
    assert "encoder_node has no setting key_int_max" in capsys.readouterr().err


def test_a_node_that_is_slow_to_appear_is_asked_again(setup, matrix):
    _, ctx = setup(missing_first=2)
    assert run_cells(ctx, expand_cells(matrix)[2:3]) == 1


def test_a_node_that_never_appears_fails_the_cell(setup, matrix, capsys):
    _, ctx = setup(missing_first=99)
    assert run_cells(ctx, expand_cells(matrix)[2:3]) == 0
    assert "could not read the settings of encoder_node" in capsys.readouterr().err


def test_resume_runs_a_variant_again_when_its_settings_changed(setup, matrix, tmp_path):
    factory, ctx = setup()
    cell = expand_cells(matrix)[2]
    assert run_cells(ctx, [cell]) == 1
    factory.backend.applied.clear()
    ctx.run_id = "second-run"
    assert run_cells(ctx, [cell], resume=True) == 1
    assert factory.backend.applied == []

    changed = yaml.safe_load(MATRIX)["variants"]
    changed[0]["params"]["encoder_node"]["key_int_max"] = 5
    cell = expand_cells(load_matrix(write_matrix(tmp_path, variants=changed)))[2]
    ctx.run_id = "third-run"
    assert run_cells(ctx, [cell], resume=True) == 1
    assert len(factory.backend.applied) == 1


def test_summary_rows_carry_the_variant_in_the_profile_column(setup, matrix):
    factory, ctx = setup()
    assert run_cells(ctx, expand_cells(matrix)[1:3]) == 2
    plain = summarize_cell(factory.out_root / "a/tuned/rep01")
    variant = summarize_cell(factory.out_root / "a/tuned--key3/rep01")
    assert (plain.profile, variant.profile) == ("tuned", "tuned:key3")
    assert math.isclose(variant.loss_pct, 5.0)


def test_run_condition_picks_the_plain_profile(tmp_path, capsys):
    factory = ContextFactory(tmp_path)
    path = tmp_path / "matrix.yaml"
    path.write_text(MATRIX)
    code = sweep.main(
        action="run-condition",
        run=ParamRun(factory),
        repo_root=factory.repo,
        env=factory.compose.env,
        clock=FakeClock(),
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        image_id="sha256:image",
        matrix=str(path),
        condition="a",
        profile="tuned",
        out=str(factory.out_root),
    )
    assert code == 0
    assert "CONDITION COMPLETE: a tuned rep01" in capsys.readouterr().out
