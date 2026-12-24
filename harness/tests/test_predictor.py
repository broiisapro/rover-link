"""Predicting a run with a changing link from the static sweep."""

import math

import pytest
import yaml
from rover_link_harness.analysis import write_summary
from rover_link_harness.realism.predictor import (
    Metrics,
    StaticCondition,
    Window,
    distance,
    load_static,
    mean_error,
    nearest,
    predict,
    windows,
)
from rover_link_harness.schemas import SummaryRow
from rover_link_harness.traces.manifest import REPO_ROOT
from rover_link_harness.traces.schedule import Step

FULL_SWEEP = REPO_ROOT / "configs" / "sweeps" / "full.yaml"
NAN = float("nan")
BURST = {"p": 0.0278, "r": 0.25, "h": 0.0, "k": 0.999}


def sweep_conditions() -> list[StaticCondition]:
    """The 17 conditions of the full sweep; metrics are made up and all differ."""
    return [
        StaticCondition(
            condition_id=entry["id"],
            loss_pct=entry["loss_pct"],
            bursty=entry.get("loss_model") == "gemodel",
            delay_ms=entry["delay_ms"],
            rate_kbit=entry.get("rate_kbit"),
            metrics=Metrics(teleop_p95_ms=100.0 + number, video_stall_pct=float(number)),
        )
        for number, entry in enumerate(yaml.safe_load(FULL_SWEEP.read_text())["conditions"])
    ]


def window(loss_pct=5.0, delay_ms=100.0, rate_kbit=2000.0, bursty=False) -> Window:
    return Window(0, 10_000, loss_pct, delay_ms, rate_kbit, bursty, outage_share=0.0)


def step(number, loss_pct=5.0, rate_kbit=2000, step_ms=1000, **changes) -> Step:
    fields = {"delay_ms": 100, "loss_pct": loss_pct, "rate_kbit": rate_kbit, **changes}
    return Step(t_ms=number * step_ms, **fields)


@pytest.mark.parametrize(
    ("given", "expected"),
    [
        (window(), "l5_d100_r2000"),
        (window(loss_pct=1), "l0_d100_r2000"),
        (window(loss_pct=17), "l20_d100_r2000"),
        (window(loss_pct=100), "l40_d100_r2000"),
        (window(delay_ms=450), "l5_d500_r2000"),
        (window(rate_kbit=700), "l5_d100_r800"),
        (window(rate_kbit=200), "l5_d100_r500"),
        # Half-way between 1000 and 2000 counted in doublings is about 1414.
        (window(rate_kbit=1380), "l5_d100_r1000"),
        (window(rate_kbit=1450), "l5_d100_r2000"),
        # A slow link with little loss is a slow link, not a clean fast one.
        (window(loss_pct=1, rate_kbit=750), "l5_d100_r800"),
        (window(rate_kbit=4000), "l5_d100_r4000"),
        # The same for delay: half-way between 100 and 200 ms is about 141.
        (window(delay_ms=137), "l5_d100_r2000"),
        (window(delay_ms=145), "l5_d200_r2000"),
        # One doubling of the rate weighs as much as 10 points of loss.
        (window(loss_pct=20, rate_kbit=1000), "l20_d100_r2000"),
        (window(loss_pct=11, rate_kbit=1000), "l5_d100_r1000"),
        (window(loss_pct=10.1), "l10_d100_r2000"),
        (window(loss_pct=10.1, bursty=True), "ge10_b4_d100_r2000"),
    ],
)
def test_predictor_nearest_condition(given, expected):
    conditions = sweep_conditions()
    assert nearest(given, conditions).condition_id == expected
    # The order of the rows in the summary doesn't matter.
    assert nearest(given, conditions[::-1]).condition_id == expected


def test_each_static_condition_is_nearest_to_itself():
    conditions = sweep_conditions()
    for condition in conditions:
        if condition.rate_kbit is None or condition.condition_id.startswith("ge10_b8"):
            continue  # no schedule has an unlimited rate; for the bursty ones see below
        itself = window(
            condition.loss_pct, condition.delay_ms, condition.rate_kbit, condition.bursty
        )
        assert nearest(itself, conditions) == condition


def test_burst_length_is_not_part_of_the_distance():
    """A known limit: the two bursty conditions tie, and the first id is used."""
    by_id = {condition.condition_id: condition for condition in sweep_conditions()}
    b4, b8 = by_id["ge10_b4_d100_r2000"], by_id["ge10_b8_d100_r2000"]
    itself = window(b8.loss_pct, b8.delay_ms, b8.rate_kbit, bursty=True)
    assert distance(itself, b4) == distance(itself, b8) == 0
    assert nearest(itself, [b8, b4]) == b4


@pytest.mark.parametrize(
    ("given", "expected"),
    [
        (window(), 0),
        (window(loss_pct=15), 1),
        (window(rate_kbit=1000), 1),
        (window(rate_kbit=8000), 2),
        (window(delay_ms=200), 1),
        (window(delay_ms=25), 2),
        # A straight line, not the sum of the three.
        (window(loss_pct=15, rate_kbit=1000, delay_ms=200), math.sqrt(3)),
        (window(loss_pct=35, rate_kbit=250, delay_ms=100), math.sqrt(18)),
    ],
)
def test_distance_in_steps_of_the_sweep(given, expected):
    condition = StaticCondition("c", 5.0, False, 100.0, 2000.0, Metrics(100.0, 1.0))
    assert distance(given, condition) == pytest.approx(expected)


def test_unlimited_rate_is_one_doubling_above_the_fastest():
    unlimited = StaticCondition("c", 5.0, False, 100.0, None, Metrics(100.0, 1.0))
    assert distance(window(rate_kbit=4000), unlimited) == pytest.approx(1)
    assert distance(window(rate_kbit=2000), unlimited) == pytest.approx(2)


def test_bursty_window_without_bursty_conditions_uses_the_others():
    conditions = [c for c in sweep_conditions() if not c.bursty]
    assert nearest(window(loss_pct=10, bursty=True), conditions).condition_id == "l10_d100_r2000"
    with pytest.raises(ValueError, match="no static conditions"):
        nearest(window(), [])


def test_windows_average_the_steps():
    steps = [step(n, loss_pct=0 if n < 5 else 20, rate_kbit=1000 + 200 * n) for n in range(10)]
    [only] = windows(steps, duration_s=10)
    assert (only.start_ms, only.end_ms) == (0, 10_000)
    assert only.loss_pct == pytest.approx(10)
    assert only.rate_kbit == pytest.approx(1900)
    assert only.delay_ms == 100 and not only.bursty and only.outage_share == 0


def test_windows_weigh_steps_by_the_time_they_are_in_force():
    steps = [step(0, loss_pct=0), step(8, loss_pct=50)]
    [only] = windows(steps, duration_s=10)
    assert only.loss_pct == pytest.approx(10)
    first, second = windows(steps, duration_s=10, window_s=5)
    assert first.loss_pct == 0
    assert second.loss_pct == pytest.approx(20)


def test_every_average_is_weighed_by_time():
    slow = step(0, loss_pct=100, rate_kbit=500, delay_ms=400)
    first = step(1, loss_pct=0, rate_kbit=1000, delay_ms=200)
    last = step(4, loss_pct=0, rate_kbit=3000, delay_ms=100)
    [only] = windows([slow, first, last], duration_s=10)
    assert only.outage_share == pytest.approx(0.1)
    assert only.delay_ms == pytest.approx((1 * 400 + 3 * 200 + 6 * 100) / 10)
    assert only.rate_kbit == pytest.approx((3 * 1000 + 6 * 3000) / 9)


@pytest.mark.parametrize(("bursty_s", "bursty"), [(4, False), (6, True)])
def test_a_window_is_bursty_when_most_of_it_is(bursty_s, bursty):
    [only] = windows([step(0, loss_pct=None, ge_params=BURST), step(bursty_s)], duration_s=10)
    assert only.bursty is bursty


def test_outage_counts_as_loss_and_its_rate_is_left_out():
    steps = [step(n, rate_kbit=2000, loss_pct=0) for n in range(8)]
    steps += [step(n, rate_kbit=200, loss_pct=100) for n in (8, 9)]
    [only] = windows(steps, duration_s=10)
    assert only.loss_pct == pytest.approx(20)
    assert only.outage_share == pytest.approx(0.2)
    assert only.rate_kbit == 2000
    [dead] = windows(steps[8:9], duration_s=10)
    assert dead.outage_share == 1 and dead.rate_kbit == 200


@pytest.mark.parametrize(("duration_s", "count"), [(120, 12), (86, 9), (4, 1), (316, 32)])
def test_windows_are_equal_and_cover_the_run(duration_s, count):
    found = windows([step(0)], duration_s=duration_s)
    assert len(found) == count
    assert found[0].start_ms == 0 and found[-1].end_ms == duration_s * 1000
    assert all(a.end_ms == b.start_ms for a, b in zip(found, found[1:], strict=False))
    lengths = [w.end_ms - w.start_ms for w in found]
    assert max(lengths) - min(lengths) <= 1


def test_bursty_steps_use_their_long_run_loss():
    steps = [step(0, loss_pct=None, ge_params=BURST)]
    [only] = windows(steps, duration_s=10)
    assert only.bursty
    # 0.0278 / 0.2778 of the packets are in the bad state and all of them are lost.
    assert only.loss_pct == pytest.approx(10.097, abs=0.01)


def test_prediction_follows_the_schedule():
    steps = [step(n, rate_kbit=4000 if n < 10 else 500) for n in range(20)]
    static = sweep_conditions()
    by_id = {condition.condition_id: condition.metrics for condition in static}
    found = predict(steps, 20, static)
    assert [prediction.condition_id for prediction in found] == ["l5_d100_r4000", "l5_d100_r500"]
    assert [prediction.metrics for prediction in found] == [
        by_id["l5_d100_r4000"],
        by_id["l5_d100_r500"],
    ]


def test_prediction_says_how_far_its_condition_was():
    static = sweep_conditions()
    [found] = predict([step(0, loss_pct=80)], 10, static)
    assert found.condition_id == "l40_d100_r2000"
    assert found.distance == pytest.approx(4)


def _row(condition_id, profile, rep, p95, stall, **changes) -> SummaryRow:
    fields = dict.fromkeys(SummaryRow.model_fields, 0)
    fields |= {
        "condition_id": condition_id,
        "profile": profile,
        "rep": rep,
        "loss_model": "bernoulli",
        "delay_ms": 100,
        "rate_kbit": 2000,
        "teleop_p95_ms": p95,
        "video_stall_pct": stall,
        "backend": "netem",
        "readback_ok": True,
    }
    return SummaryRow(**(fields | changes))


def test_static_conditions_come_from_the_summary(tmp_path):
    rows = [
        _row("a", "tuned", rep, p95, stall, rate_kbit=None)
        for rep, p95, stall in ((1, 100, 1), (2, 900, 3), (3, 110, 2))
    ]
    b_link = {"loss_model": "gemodel", "loss_pct": 10.1, "delay_ms": 200, "jitter_ms": 30}
    rows += [_row("b", "tuned", 1, 120, 4, **b_link)]
    rows += [_row("a", "baseline", 1, 500, 50)]
    write_summary(tmp_path / "summary.csv", rows)

    a, b = load_static(tmp_path, "tuned")

    assert (a.condition_id, a.rate_kbit, a.bursty) == ("a", None, False)
    assert a.metrics == Metrics(teleop_p95_ms=110, video_stall_pct=2)
    assert (b.loss_pct, b.rate_kbit, b.bursty) == (10.1, 2000, True)
    assert (a.delay_ms, b.delay_ms) == (100, 200)
    with pytest.raises(ValueError, match="no 'other' rows"):
        load_static(tmp_path, "other")


@pytest.mark.parametrize("bad", [{"readback_ok": False}, {"contended": True}])
def test_a_repetition_that_does_not_count_is_refused(tmp_path, bad):
    rows = [_row("a", "tuned", 1, 110, 1), _row("a", "tuned", 2, 900, 1, **bad)]
    rows += [_row("a", "baseline", 1, 500, 50)]
    write_summary(tmp_path / "summary.csv", rows)
    with pytest.raises(ValueError, match="a rep 2$"):
        load_static(tmp_path, "tuned")
    # The other profile was measured properly.
    assert load_static(tmp_path, "baseline")[0].metrics.teleop_p95_ms == 500


def test_repetition_that_delivered_nothing_counts_as_the_worst(tmp_path):
    rows = [_row("a", "tuned", rep, p95, NAN) for rep, p95 in ((1, NAN), (2, 100), (3, 300))]
    rows += [_row("b", "tuned", rep, p95, 5) for rep, p95 in ((1, NAN), (2, NAN), (3, 300))]
    write_summary(tmp_path / "summary.csv", rows)
    a, b = load_static(tmp_path, "tuned")
    assert a.metrics.teleop_p95_ms == 300
    assert math.isnan(b.metrics.teleop_p95_ms)
    # The receivers logged nothing, so nobody knows how the video was.
    assert math.isnan(a.metrics.video_stall_pct)


def test_mean_error():
    pairs = [
        (Metrics(120, 10), Metrics(100, 20)),  # 20 % and 50 %, 10 points
        (Metrics(90, 5), Metrics(100, 0)),  # 10 %, no relative stall error, 5 points
        (Metrics(NAN, 100), Metrics(400, 100)),  # no latency error, stall exact
        (Metrics(100, 10), Metrics(NAN, NAN)),  # nothing was logged: counts nowhere
    ]
    error = mean_error(pairs)
    assert error.windows == 4
    assert error.video_stall_compared == 3
    assert error.teleop_p95_mape_pct == pytest.approx(15)
    assert error.teleop_p95_scored == 2
    assert error.video_stall_mape_pct == pytest.approx(25)
    assert error.video_stall_scored == 2
    assert error.video_stall_mae_points == pytest.approx(5)


def test_stall_error_is_relative_to_what_was_observed():
    error = mean_error([(Metrics(100, 30), Metrics(100, 10))])
    assert error.video_stall_mape_pct == pytest.approx(200)


def test_mean_error_of_nothing_is_not_zero():
    error = mean_error([(Metrics(NAN, 0), Metrics(NAN, 0))])
    assert math.isnan(error.teleop_p95_mape_pct) and math.isnan(error.video_stall_mape_pct)
    assert error.video_stall_mae_points == 0
    assert math.isnan(mean_error([]).video_stall_mae_points)


@pytest.mark.parametrize(("observed", "scored"), [(0.0, 0), (3e-9, 0), (0.9, 0), (1.3, 1)])
def test_the_edge_of_a_stall_has_no_relative_error(observed, scored):
    error = mean_error([(Metrics(100.0, 10.0), Metrics(100.0, observed))])
    assert error.video_stall_scored == scored
    assert math.isnan(error.video_stall_mape_pct) is (scored == 0)
    assert error.video_stall_mae_points == pytest.approx(10.0 - observed)
