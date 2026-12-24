"""Long sweeps that are interrupted: what --resume keeps and what it runs again."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

import pytest
from rover_link_harness.analysis import find_cells
from rover_link_harness.sweep import expand_cells, load_matrix, run_cell, run_cells
from test_sweep import QUICK, ContextFactory, FakeClock, finish_cell


class InterruptingClock(FakeClock):
    """Stands for Ctrl-C while the harness sleeps for the n-th time."""

    def __init__(self, at_sleep: int) -> None:
        super().__init__()
        self.at_sleep = at_sleep

    def sleep(self, seconds: float) -> None:
        super().sleep(seconds)
        if len(self.sleeps) == self.at_sleep:
            raise KeyboardInterrupt


@pytest.fixture
def factory(tmp_path):
    return ContextFactory(tmp_path)


@pytest.fixture
def cells():
    return expand_cells(load_matrix(QUICK), reps=1)[:3]


def next_run(factory, run_id="second-run"):
    """The context of a sweep started again later, which gets a new run id."""
    factory.clock = FakeClock()
    factory.backend.applied.clear()
    ctx = factory.context()
    ctx.run_id = run_id
    return ctx


# Sleeps of one cell: warm-up, measurement, grace period.
@pytest.mark.parametrize("at_sleep", [1, 2, 3])
def test_a_cell_stopped_inside_is_not_done(factory, cells, at_sleep):
    factory.clock = InterruptingClock(at_sleep)
    with pytest.raises(KeyboardInterrupt):
        run_cells(factory.context(), cells)

    assert find_cells(factory.out_root) == []
    assert factory.backend.cleared == 1

    assert run_cells(next_run(factory), cells, resume=True) == 3
    assert len(factory.backend.applied) == 3


def test_stopped_between_cells_keeps_the_finished_one(factory, cells):
    # The fourth sleep is the second cell's warm-up.
    factory.clock = InterruptingClock(4)
    with pytest.raises(KeyboardInterrupt):
        run_cells(factory.context(), cells)
    first = factory.out_root / cells[0].relpath()
    before = (first / "condition.json").read_bytes()

    assert run_cells(next_run(factory), cells, resume=True) == 3
    assert (first / "condition.json").read_bytes() == before
    assert [cond.delay_ms for cond in factory.backend.applied] == [
        cell.params.delay_ms for cell in cells[1:]
    ]


def test_a_partial_cell_starts_again_from_nothing(factory, cells):
    out_dir = factory.out_root / cells[0].relpath()
    out_dir.mkdir(parents=True)
    (out_dir / "left-over.jsonl").write_text("{}\n")

    assert run_cells(next_run(factory), cells[:1], resume=True) == 1
    assert not (out_dir / "left-over.jsonl").exists()
    assert (out_dir / "done.marker").is_file()


@pytest.mark.parametrize("damage", ["", "don", "\x00\x00\x00\x00\x00"])
def test_a_damaged_marker_runs_the_cell_again(factory, cells, damage, capsys):
    out_dir = finish_cell(factory.context(), cells[0])
    (out_dir / "done.marker").write_text(damage)

    assert run_cells(next_run(factory), cells[:1], resume=True) == 1
    assert len(factory.backend.applied) == 1
    assert (out_dir / "done.marker").read_text() == "done\n"
    assert "REDO: c00_clean_d50 baseline rep01: damaged done.marker" in capsys.readouterr().out


@pytest.mark.parametrize("content", [None, "", '{"condition_id": "c00_cl'])
def test_a_marker_without_a_readable_condition_runs_again(factory, cells, content):
    out_dir = finish_cell(factory.context(), cells[0])
    (out_dir / "condition.json").unlink()
    if content is not None:
        (out_dir / "condition.json").write_text(content)

    assert run_cells(next_run(factory), cells[:1], resume=True) == 1
    assert len(factory.backend.applied) == 1


def test_a_cell_measured_with_other_settings_runs_again(factory, cells, capsys):
    out_dir = finish_cell(factory.context(), cells[0])
    condition = json.loads((out_dir / "condition.json").read_text())
    condition["params"]["loss_pct"] = 33.0
    (out_dir / "condition.json").write_text(json.dumps(condition))

    assert run_cells(next_run(factory), cells[:1], resume=True) == 1
    assert len(factory.backend.applied) == 1
    assert "different settings" in capsys.readouterr().out


def test_a_cell_measured_for_another_duration_runs_again(factory, cells):
    finish_cell(factory.context(), cells[0])
    ctx = next_run(factory)
    ctx.duration_s = 60
    assert run_cells(ctx, cells[:1], resume=True) == 1
    assert len(factory.backend.applied) == 1


def test_a_copy_that_stops_half_way_leaves_no_finished_cell(factory, cells, monkeypatch):
    real_copytree = shutil.copytree

    def stops_half_way(source, target, **kwargs):
        Path(target).mkdir(parents=True)
        (Path(target) / "condition.json").write_text("{")
        raise KeyboardInterrupt

    monkeypatch.setattr(shutil, "copytree", stops_half_way)
    with pytest.raises(KeyboardInterrupt):
        run_cells(factory.context(), cells[:1])
    assert find_cells(factory.out_root) == []

    monkeypatch.setattr(shutil, "copytree", real_copytree)
    assert run_cells(next_run(factory), cells[:1], resume=True) == 1
    out_dir = factory.out_root / cells[0].relpath()
    assert json.loads((out_dir / "condition.json").read_text())["condition_id"] == "c00_clean_d50"
    assert [path.name for path in out_dir.parent.iterdir()] == ["rep01"]


def test_old_files_that_cannot_be_removed_fail_the_cell(factory, cells, monkeypatch, capsys):
    out_dir = finish_cell(factory.context(), cells[0])
    real_rmtree = shutil.rmtree

    def refuses(path, *args, **kwargs):
        if Path(path) == out_dir and not kwargs.get("ignore_errors"):
            raise PermissionError(f"cannot remove {path}")
        if Path(path) != out_dir:
            real_rmtree(path, *args, **kwargs)

    monkeypatch.setattr(shutil, "rmtree", refuses)
    assert run_cells(next_run(factory), cells[:1]) == 0
    assert "cannot remove" in capsys.readouterr().err


def test_a_run_folder_is_never_used_twice(factory, cells):
    finish_cell(factory.context(), cells[0])
    runs = factory.repo / "runs/test-run"
    (runs / "cell001/of_the_first_run").touch()

    out_dir = finish_cell(factory.context(), cells[0])
    assert sorted(path.name for path in runs.iterdir()) == ["cell001", "cell002"]
    assert not (out_dir / "of_the_first_run").exists()

    # With a folder missing in between, the next number is taken: no mixing either.
    (runs / "cell001/of_the_first_run").unlink()
    shutil.rmtree(runs / "cell001")
    ok, reason = run_cell(factory.context(), cells[0])
    assert not ok
    assert "could not make a run folder" in reason


def test_old_results_are_gone_while_the_cell_runs_again(factory, cells):
    # A killed process stores nothing. The old cell, measured with other
    # settings, must not be left there for the analysis to pick up.
    out_dir = finish_cell(factory.context(), cells[0])
    ctx = next_run(factory)
    ctx.duration_s = 60
    seen = []
    sleep = ctx.clock.sleep
    ctx.clock.sleep = lambda seconds: (seen.append(out_dir.exists()), sleep(seconds))

    assert run_cells(ctx, cells[:1], resume=True) == 1
    assert seen == [False, False, False]
    assert (out_dir / "done.marker").is_file()
