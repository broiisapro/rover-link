"""Each gate for traces and scenarios, passing and failing."""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

import pytest
import yaml
from rover_link_harness.realism import gates
from rover_link_harness.traces.manifest import REPO_ROOT

sys.path.insert(0, str(Path(__file__).parent / "fixtures" / "realism"))
from make_cells import steps_from, write_cell  # noqa: E402

PHASE4 = REPO_ROOT / "configs" / "gates" / "phase4.yaml"
CALM = steps_from([(10, 0, 2000)])
BROKEN = steps_from([(4, 0, 2000), (2, 100, 200), (6, 0, 2000)])


def answer(ms):
    return lambda step: None if step.is_outage else ms


def results(folder, *, slower=()):
    """Five traces, one with an outage; the tuned profile is slower on ``slower``."""
    for number in range(5):
        name = f"t{number}"
        steps, held = (BROKEN, [(4.7, 7.2)]) if number == 0 else (CALM, [])
        for profile, ms in (("baseline", 200.0), ("tuned", 300.0 if number in slower else 120.0)):
            write_cell(folder, name, steps, latency_ms=answer(ms), profile=profile, failsafe_s=held)
    return folder


def outcome(folder, capsys) -> tuple[int, dict[str, str]]:
    code = gates.main(directory=str(folder), gates=str(PHASE4))
    *lines, total = capsys.readouterr().out.splitlines()
    found = {line.split()[1]: line for line in lines}
    assert total == f"GATES: {sum(v.startswith('PASS') for v in found.values())}/4 PASSED"
    return code, found


def failed(lines):
    return [name for name, line in lines.items() if line.startswith("FAIL")]


def test_all_gates_pass(tmp_path, capsys):
    code, lines = outcome(results(tmp_path), capsys)
    assert (code, failed(lines)) == (0, [])
    assert "lower on 5 of 5, 4 needed" in lines["R1"]


def test_four_of_five_traces_are_enough_and_three_are_not(tmp_path, capsys):
    assert outcome(results(tmp_path / "a", slower=[1]), capsys)[0] == 0
    code, lines = outcome(results(tmp_path / "b", slower=[1, 2]), capsys)
    assert (code, failed(lines)) == (1, ["R1"])
    assert "lower on 3 of 5" in lines["R1"]
    assert "condition=t1" in lines["R1"] and "condition=t2" in lines["R1"]


def test_a_trace_without_a_baseline_counts_against_the_share(tmp_path, capsys):
    results(tmp_path, slower=[1])
    write_cell(tmp_path, "alone", CALM, latency_ms=answer(120.0))
    code, lines = outcome(tmp_path, capsys)
    # Four of six: five would be needed.
    assert (code, failed(lines)) == (1, ["R1"])
    assert "lower on 4 of 6, 5 needed" in lines["R1"]


def test_a_dead_baseline_is_worse_and_a_dead_tuned_side_is_not_better(tmp_path, capsys):
    for profile, other, expected in (("baseline", "tuned", 0), ("tuned", "baseline", 1)):
        folder = results(tmp_path / profile, slower=[1])
        write_cell(folder, "t2", CALM, latency_ms=lambda step: None, profile=profile)
        assert outcome(folder, capsys)[0] == expected, (profile, other)


def test_the_median_of_the_repetitions_decides(tmp_path, capsys):
    results(tmp_path, slower=[1])
    for rep, ms in ((2, 900.0), (3, 120.0)):
        write_cell(tmp_path, "t2", CALM, latency_ms=answer(ms), rep=rep)
    assert outcome(tmp_path, capsys)[0] == 0
    write_cell(tmp_path, "t2", CALM, latency_ms=answer(900.0), rep=3)
    assert failed(outcome(tmp_path, capsys)[1]) == ["R1"]


def test_other_ranges_do_not_count_for_the_share_but_for_the_rest(tmp_path, capsys):
    results(tmp_path)
    for name in ("x_100-2000", "y_100-2000"):
        for profile, ms in (("baseline", 100.0), ("tuned", 900.0)):
            write_cell(
                tmp_path, name, CALM, latency_ms=answer(ms), profile=profile, range_kbit=(100, 2000)
            )
    assert outcome(tmp_path, capsys)[0] == 0
    write_cell(
        tmp_path,
        "x_100-2000",
        CALM,
        latency_ms=answer(900.0),
        range_kbit=(100, 2000),
        player_ok=False,
    )
    assert failed(outcome(tmp_path, capsys)[1]) == ["R4"]


def test_a_scenario_counts_whatever_the_range(tmp_path, capsys):
    results(tmp_path, slower=[1])
    for profile, ms in (("baseline", 100.0), ("tuned", 900.0)):
        write_cell(
            tmp_path,
            "hill",
            CALM,
            latency_ms=answer(ms),
            profile=profile,
            mobility="scenario",
            range_kbit=None,
        )
    code, lines = outcome(tmp_path, capsys)
    assert failed(lines) == ["R1"] and "of 6" in lines["R1"]


@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_a_missed_outage_fails_for_either_profile(tmp_path, capsys, profile):
    results(tmp_path)
    write_cell(tmp_path, "t0", BROKEN, latency_ms=answer(150.0), profile=profile, rep=2)
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R2"])
    assert f"t0 {profile} rep02" in lines["R2"]


def test_without_a_long_outage_there_is_nothing_to_judge(tmp_path, capsys):
    results(tmp_path)
    for profile in ("baseline", "tuned"):
        ms = 200.0 if profile == "baseline" else 120.0
        write_cell(tmp_path, "t0", CALM, latency_ms=answer(ms), profile=profile)
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R2"])
    assert "nothing to judge" in lines["R2"]


@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_a_trip_without_a_reason_fails_for_either_profile(tmp_path, capsys, profile):
    results(tmp_path)
    ms = {"baseline": 200.0, "tuned": 120.0}[profile]
    trip = [(5.0, 6.5)]
    write_cell(tmp_path, "t3", CALM, latency_ms=answer(ms), profile=profile, failsafe_s=trip)
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R3"])
    assert f"t3 {profile} rep01" in lines["R3"]


@pytest.mark.parametrize("damage", ["player", "readback", "bag", "load"])
def test_a_run_that_can_not_be_used_fails(tmp_path, capsys, damage):
    results(tmp_path)
    options = {"player": {"player_ok": False}, "load": {"load": 8.5}}.get(damage, {})
    cell = write_cell(tmp_path, "new", CALM, latency_ms=answer(120.0), **options)
    write_cell(tmp_path, "new", CALM, latency_ms=answer(200.0), profile="baseline")
    if damage == "bag":
        (cell / "bag_base" / "bag_0.mcap").unlink()
    if damage == "readback":
        path = cell / "condition.json"
        path.write_text(path.read_text().replace('"queue_bytes": 25738', '"queue_bytes": 15140'))
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R4"])
    assert "new tuned rep01" in lines["R4"]


def test_traces_that_are_missing_completely_are_noticed(tmp_path, capsys):
    results(tmp_path)
    for name in ("t2", "t3", "t4"):
        shutil.rmtree(tmp_path / name)
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R1", "R4"])
    assert "lower on 2 of 5, 4 needed" in lines["R1"]
    assert "6 of 10 planned runs are missing" in lines["R4"]
    assert "t2 baseline rep01" in lines["R4"]


@pytest.mark.parametrize("profile", ["baseline", "tuned"])
def test_an_outage_has_to_be_judged_for_both_profiles(tmp_path, capsys, profile):
    results(tmp_path)
    shutil.rmtree(tmp_path / "t0" / profile)
    code, lines = outcome(tmp_path, capsys)
    assert code == 1 and {"R2", "R4"} <= set(failed(lines))
    assert f"{profile}: 0" in lines["R2"] and "nothing to judge" in lines["R2"]


def test_a_profile_without_any_run_is_noticed(tmp_path, capsys):
    """Its rows are all gone, so only the plan knows of it."""
    results(tmp_path)
    for number in range(5):
        shutil.rmtree(tmp_path / f"t{number}" / "tuned")
    lines = outcome(tmp_path, capsys)[1]
    assert "tuned: 0" in lines["R2"] and set(failed(lines)) == {"R1", "R2", "R4"}


def test_one_missing_repetition_is_enough(tmp_path, capsys):
    results(tmp_path)
    cell = write_cell(tmp_path, "t1", CALM, latency_ms=answer(120.0), rep=2)
    assert outcome(tmp_path, capsys)[0] == 0
    (cell / "realism.json").unlink()  # interrupted before its files were moved
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R4"])
    assert "t1 tuned rep02" in lines["R4"]


def test_without_a_plan_nobody_knows_what_is_missing(tmp_path):
    results(tmp_path)
    (tmp_path / "realism_plan.json").unlink()
    with pytest.raises(ValueError, match="realism_plan.json"):
        gates.main(directory=str(tmp_path), gates=str(PHASE4))


def test_a_failsafe_nobody_recorded_passes_neither_gate(tmp_path, capsys):
    results(tmp_path)
    log = "rover/estop_events.jsonl"
    write_cell(tmp_path, "t3", CALM, latency_ms=answer(120.0), without=[log])
    code, lines = outcome(tmp_path, capsys)
    assert (code, failed(lines)) == (1, ["R2", "R3"])
    assert "t3 tuned rep01" in lines["R3"]


def config(**changes):
    gate = {
        "id": "X",
        "title": "x",
        "checks": [{"scope": "every_row", "column": "player_ok", "op": "==", "value": True}],
    }
    return {"kind": "realism", "range_kbit": [200, 4000], "gates": [gate | changes]}


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"checks": []}, "checks nothing"),
        ({"at_least": {"column": "outage", "value": 1}}, "no column 'outage'"),
        (
            {"checks": [{"scope": "every_row", "column": "nope", "op": "==", "value": 1}]},
            "no column",
        ),
        (
            {"checks": [{"scope": "reps", "column": "player_ok", "op": "==", "value": 1}]},
            "every_row",
        ),
        ({"share_blow": {}}, "share_blow"),
    ],
)
def test_a_gate_that_could_not_fail_is_refused(tmp_path, changes, message):
    path = tmp_path / "gates.yaml"
    path.write_text(yaml.safe_dump(config(**changes)))
    with pytest.raises(ValueError, match=message):
        gates.main(directory=str(tmp_path), gates=str(path))


def test_no_results_is_an_error(tmp_path):
    with pytest.raises(ValueError, match="no trace or scenario results"):
        gates.main(directory=str(tmp_path), gates=str(PHASE4))
