"""Sweeps that wait for a quiet machine before each cell (RL_WAIT_QUIET)."""

from __future__ import annotations

import subprocess

import pytest
from rover_link_harness import sweep
from rover_link_harness.sweep import QuietWait, expand_cells, load_matrix, run_cells
from test_sweep import QUICK, ContextFactory


class LoadRun:
    """Answers ``uptime`` from a list of loads (the last one repeats)."""

    def __init__(self, inner, loads) -> None:
        self.inner = inner
        self.loads = list(loads)
        self.asked = 0

    def __call__(self, cmd, env=None):
        if list(cmd) != ["uptime"]:
            return self.inner(cmd, env)
        load = self.loads[min(self.asked, len(self.loads) - 1)]
        self.asked += 1
        if load is None:
            return subprocess.CompletedProcess(["uptime"], 1, stdout="", stderr="no")
        out = f"14:28  up 5 days, load averages: {load:.2f} 9.00 9.00\n"
        return subprocess.CompletedProcess(["uptime"], 0, stdout=out, stderr="")


def quiet_context(tmp_path, loads, wait):
    factory = ContextFactory(tmp_path)
    ctx = factory.context()
    ctx.compose.run = LoadRun(factory.runner, loads)
    ctx.quiet = wait
    return factory, ctx


@pytest.fixture
def one_cell():
    return expand_cells(load_matrix(QUICK), reps=1)[:1]


def test_waits_until_the_load_is_below_the_limit(tmp_path, one_cell, capsys):
    factory, ctx = quiet_context(tmp_path, [9.0, 4.0, 3.99], QuietWait(max_load=4.0))
    assert run_cells(ctx, one_cell) == 1
    # Two checks at or above the limit, 30 s apart, then the cell itself.
    assert factory.clock.sleeps[:3] == [30.0, 30.0, 5]
    out = capsys.readouterr().out
    assert "WAIT: c00_clean_d50 baseline rep01: load 9.00, needs below 4.00 (0 s so far)" in out
    assert "WAIT: c00_clean_d50 baseline rep01: load 4.00, needs below 4.00 (30 s so far)" in out
    assert "QUIET: c00_clean_d50 baseline rep01: load 3.99 after 60 s" in out


def test_runs_anyway_after_the_longest_wait(tmp_path, one_cell, capsys):
    factory, ctx = quiet_context(tmp_path, [9.0], QuietWait(max_load=4.0, max_wait_s=70.0))
    assert run_cells(ctx, one_cell) == 1
    assert factory.clock.sleeps[:4] == [30.0, 30.0, 10.0, 5]
    assert "NOT QUIET: c00_clean_d50 baseline rep01: load 9.00 after 70 s" in (
        capsys.readouterr().out
    )


def test_an_unknown_load_is_not_quiet(tmp_path, one_cell, capsys):
    _, ctx = quiet_context(tmp_path, [None, 1.0], QuietWait(max_load=4.0))
    assert run_cells(ctx, one_cell) == 1
    assert "load unknown" in capsys.readouterr().out


def test_every_cell_waits_but_finished_ones_do_not(tmp_path, capsys):
    cells = expand_cells(load_matrix(QUICK), reps=1)[:3]
    factory, ctx = quiet_context(tmp_path, [1.0], QuietWait(max_load=4.0))
    assert run_cells(ctx, cells[:1]) == 1
    capsys.readouterr()
    ctx.run_id = "second-run"
    assert run_cells(ctx, cells, resume=True) == 3
    lines = [line for line in capsys.readouterr().out.splitlines() if line.startswith("QUIET")]
    assert len(lines) == 2


def test_settings_come_from_the_environment():
    assert QuietWait.from_env({}) is None
    assert QuietWait.from_env({"RL_WAIT_QUIET": ""}) is None
    assert QuietWait.from_env({"RL_WAIT_QUIET": "4"}) == QuietWait(max_load=4.0, max_wait_s=1800.0)
    assert QuietWait.from_env({"RL_WAIT_QUIET": "4.5", "RL_WAIT_QUIET_MAX_S": "60"}) == QuietWait(
        max_load=4.5, max_wait_s=60.0
    )


@pytest.mark.parametrize(
    "env",
    [
        {"RL_WAIT_QUIET": "quiet"},
        {"RL_WAIT_QUIET": "0"},
        {"RL_WAIT_QUIET": "nan"},
        {"RL_WAIT_QUIET": "4", "RL_WAIT_QUIET_MAX_S": "-1"},
        {"RL_WAIT_QUIET": "4", "RL_WAIT_QUIET_MAX_S": "soon"},
    ],
)
def test_a_bad_setting_stops_the_sweep_before_any_cell(tmp_path, env):
    factory = ContextFactory(tmp_path)
    with pytest.raises(ValueError, match="RL_WAIT_QUIET"):
        sweep.main(
            action="sweep",
            run=factory.runner,
            repo_root=factory.repo,
            env={**factory.compose.env, **env},
            clock=factory.clock,
            backend=factory.backend,
            collector_factory=factory.collector_factory,
            git_sha="deadbeef",
            image_id="sha256:image",
            matrix=str(QUICK),
            out=str(factory.out_root),
        )
    assert factory.backend.applied == []


def test_main_waits_when_asked(tmp_path, capsys):
    factory = ContextFactory(tmp_path)
    code = sweep.main(
        action="sweep",
        run=LoadRun(factory.runner, [6.0, 1.0]),
        repo_root=factory.repo,
        env={**factory.compose.env, "RL_WAIT_QUIET": "4"},
        clock=factory.clock,
        backend=factory.backend,
        collector_factory=factory.collector_factory,
        git_sha="deadbeef",
        image_id="sha256:image",
        matrix=str(QUICK),
        out=str(factory.out_root),
    )
    assert code == 0
    assert "WAIT: c00_clean_d50 baseline rep01: load 6.00" in capsys.readouterr().out
