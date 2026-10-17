"""Bandwidth allocator and token-bucket limiter (FR-1.9)."""

import pytest
from rover_link_common.budget import (
    BudgetConfig,
    ClassBudget,
    ClassRateLimiter,
    allocate,
    load_budget,
)
from rover_link_common.classes import TopicClass


def _config(
    *,
    estop: tuple[float, float] = (10.0, 20.0),
    teleop: tuple[float, float] = (20.0, 50.0),
    link: tuple[float, float] = (30.0, 60.0),
    telemetry: tuple[float, float] = (40.0, 80.0),
    science: tuple[float, float] = (50.0, 100.0),
    video: tuple[float, float] = (0.0, 400.0),
    video_min_kbps: float = 20.0,
    video_max_kbps: float = 400.0,
) -> BudgetConfig:
    return BudgetConfig(
        enabled=True,
        classes={
            TopicClass.ESTOP: ClassBudget(*estop),
            TopicClass.TELEOP: ClassBudget(*teleop),
            TopicClass.LINK: ClassBudget(*link),
            TopicClass.TELEMETRY: ClassBudget(*telemetry),
            TopicClass.SCIENCE: ClassBudget(*science),
            TopicClass.VIDEO: ClassBudget(*video),
        },
        video_min_kbps=video_min_kbps,
        video_max_kbps=video_max_kbps,
        telemetry_tiers=[(40.0, 10.0), (20.0, 5.0), (0.0, 2.0)],
    )


class _FakeClock:
    def __init__(self, start: float = 0.0) -> None:
        self.now = start

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


def test_priority_order_under_scarcity():
    cfg = _config()
    # Sum of reserves is 150. At 70 kbit/s, estop/teleop/link are met, telemetry
    # is partially met and science plus video are cut to zero.
    allocation = allocate(70.0, cfg)
    assert allocation[TopicClass.ESTOP] == 10.0
    assert allocation[TopicClass.TELEOP] == 20.0
    assert allocation[TopicClass.LINK] == 30.0
    assert allocation[TopicClass.TELEMETRY] == 10.0
    assert allocation[TopicClass.SCIENCE] == 0.0
    assert allocation[TopicClass.VIDEO] == 0.0

    # At 45 kbit/s, the cut moves up one class: telemetry and science are
    # zero, and only link is partially satisfied.
    scarcer = allocate(45.0, cfg)
    assert scarcer[TopicClass.ESTOP] == 10.0
    assert scarcer[TopicClass.TELEOP] == 20.0
    assert scarcer[TopicClass.LINK] == 15.0
    assert scarcer[TopicClass.TELEMETRY] == 0.0
    assert scarcer[TopicClass.SCIENCE] == 0.0
    assert scarcer[TopicClass.VIDEO] == 0.0
    assert sum(scarcer.values()) == pytest.approx(45.0)


def test_video_gets_remainder():
    cfg = _config()
    allocation = allocate(500.0, cfg)
    assert allocation[TopicClass.VIDEO] == 350.0
    assert sum(allocation.values()) == pytest.approx(500.0)

    # Video is capped at its maximum, leaving the rest unused.
    capped = allocate(2000.0, cfg)
    assert capped[TopicClass.VIDEO] == 400.0
    assert sum(capped.values()) == pytest.approx(550.0)

    # A remainder below video_min_kbps is not spent on video: a sub-minimum
    # stream would only add overhead. The leftover stays unallocated.
    too_small = allocate(160.0, cfg)
    assert too_small[TopicClass.VIDEO] == 0.0
    assert sum(too_small.values()) == pytest.approx(150.0)

    exactly_min = allocate(170.0, cfg)
    assert exactly_min[TopicClass.VIDEO] == 20.0


def test_never_cuts_estop_teleop():
    cfg = _config()
    allocation = allocate(30.0, cfg)
    assert allocation[TopicClass.ESTOP] == 10.0
    assert allocation[TopicClass.TELEOP] == 20.0
    assert allocation[TopicClass.LINK] == 0.0
    assert allocation[TopicClass.TELEMETRY] == 0.0
    assert allocation[TopicClass.SCIENCE] == 0.0
    assert allocation[TopicClass.VIDEO] == 0.0

    # Even when capacity cannot cover estop plus teleop, neither is cut to
    # zero; estop keeps its full reserve and teleop gets what is left.
    starved = allocate(15.0, cfg)
    assert starved[TopicClass.ESTOP] == 10.0
    assert starved[TopicClass.TELEOP] == 5.0
    assert all(
        starved[cls] == 0.0
        for cls in (TopicClass.LINK, TopicClass.TELEMETRY, TopicClass.SCIENCE, TopicClass.VIDEO)
    )


def test_token_bucket_rate():
    clock = _FakeClock()
    rate_kbps = 200.0
    limiter = ClassRateLimiter(rate_kbps, burst_bytes=2500, clock=clock)

    delivered = 0
    for _ in range(1000):  # 10 s in 10 ms steps
        clock.advance(0.01)
        while limiter.try_consume(1000):
            delivered += 1000

    target = rate_kbps * 1000.0 / 8.0 * 10.0
    assert abs(delivered - target) <= 0.02 * target


def test_token_bucket_unlimited_and_set_rate_keep_tokens():
    clock = _FakeClock()
    unlimited = ClassRateLimiter(0.0, burst_bytes=1000, clock=clock)
    for _ in range(10):
        assert unlimited.try_consume(10_000)

    limiter = ClassRateLimiter(1000.0, burst_bytes=10_000, clock=clock)
    assert limiter.try_consume(10_000)  # drains the initial burst
    assert not limiter.try_consume(1)
    clock.advance(0.008)  # 1000 kbit/s for 8 ms -> 1000 bytes
    limiter.set_rate(2000.0)
    clock.advance(0.002)  # 2000 kbit/s for 2 ms -> 500 bytes
    assert limiter.try_consume(1500)
    assert not limiter.try_consume(1)


def test_token_bucket_cannot_send_more_than_burst():
    clock = _FakeClock()
    limiter = ClassRateLimiter(1000.0, burst_bytes=1000, clock=clock)
    clock.advance(10.0)
    assert not limiter.try_consume(1001)
    assert limiter.try_consume(1000)


def test_tuned_budget_fits_a_typical_link():
    cfg = load_budget("tuned")
    assert cfg.enabled is True
    allocation = allocate(2000.0, cfg)
    reserve_total = sum(
        cfg.classes[cls].reserve_kbps
        for cls in (
            TopicClass.ESTOP,
            TopicClass.TELEOP,
            TopicClass.LINK,
            TopicClass.TELEMETRY,
            TopicClass.SCIENCE,
        )
    )
    assert reserve_total == pytest.approx(345.0)
    assert allocation[TopicClass.SCIENCE] == pytest.approx(275.0)
    assert allocation[TopicClass.VIDEO] == pytest.approx(1655.0)
    assert sum(allocation.values()) <= 2000.0
