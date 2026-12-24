"""Bandwidth allocator and token-bucket limiter (FR-1.9)."""

import pytest
import yaml
from rover_link_common import budget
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

    # When capacity cannot cover estop plus teleop, estop keeps its full
    # reserve and teleop gets what is left.
    starved = allocate(15.0, cfg)
    assert starved[TopicClass.ESTOP] == 10.0
    assert starved[TopicClass.TELEOP] == 5.0
    assert all(
        starved[cls] == 0.0
        for cls in (TopicClass.LINK, TopicClass.TELEMETRY, TopicClass.SCIENCE, TopicClass.VIDEO)
    )

    # Estop goes first: what covers only its reserve leaves teleop nothing.
    lowest = allocate(10.0, cfg)
    assert lowest[TopicClass.ESTOP] == 10.0
    assert lowest[TopicClass.TELEOP] == 0.0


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


# (capacity, estop, teleop, link, telemetry, science, video), worked out by the
# allocator as it was before a profile could have two radios.
ONE_RADIO_ALLOCATIONS = [
    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    (15.0, 10.0, 5.0, 0.0, 0.0, 0.0, 0.0),
    (40.0, 10.0, 20.0, 10.0, 0.0, 0.0, 0.0),
    (69.0, 10.0, 20.0, 25.0, 14.0, 0.0, 0.0),
    (200.0, 10.0, 20.0, 25.0, 15.0, 130.0, 0.0),
    (344.0, 10.0, 20.0, 25.0, 15.0, 274.0, 0.0),
    (345.0, 10.0, 20.0, 25.0, 15.0, 275.0, 0.0),
    (494.0, 10.0, 20.0, 25.0, 15.0, 275.0, 0.0),
    (495.0, 10.0, 20.0, 25.0, 15.0, 275.0, 150.0),
    (800.0, 10.0, 20.0, 25.0, 15.0, 275.0, 455.0),
    (2000.0, 10.0, 20.0, 25.0, 15.0, 275.0, 1655.0),
    (2845.0, 10.0, 20.0, 25.0, 15.0, 275.0, 2500.0),
    (5000.0, 10.0, 20.0, 25.0, 15.0, 275.0, 2500.0),
]
CONTROL_KBPS = {"estop": 10.0, "teleop": 20.0, "telemetry": 15.0, "link": 40.0, "video_thumb": 60.0}


@pytest.mark.parametrize("profile", ["tuned", "baseline"])
def test_one_radio_profiles_allocate_as_before(profile):
    cfg = load_budget(profile)
    assert cfg.radios == {}
    assert cfg.sharing_with(TopicClass.VIDEO) == tuple(TopicClass)
    for capacity, *expected in ONE_RADIO_ALLOCATIONS:
        allocation = allocate(capacity, cfg)
        assert allocation.pop(TopicClass.VIDEO_THUMB) == 0.0
        order = ("estop", "teleop", "link", "telemetry", "science", "video")
        assert [allocation[TopicClass(name)] for name in order] == expected, capacity


@pytest.mark.parametrize(
    ("capacity", "science", "video"),
    [
        # The video radio is dead, nearly dead, short, just enough, wide open.
        (0.0, 0.0, 0.0),
        (100.0, 100.0, 0.0),
        (424.0, 275.0, 0.0),
        (425.0, 275.0, 150.0),
        (2775.0, 275.0, 2500.0),
        (9000.0, 275.0, 2500.0),
    ],
)
def test_control_classes_do_not_depend_on_the_video_radio(capacity, science, video):
    allocation = allocate(capacity, load_budget("tuned-dual"))
    assert allocation == {**CONTROL_KBPS, "science": science, "video": video}


def test_two_radio_budget_fits_the_slow_radio():
    cfg = load_budget("tuned-dual")
    slow, fast = cfg.radios["radio900"], cfg.radios["radio24"]
    assert [cls.value for cls in slow.classes] == list(CONTROL_KBPS)
    assert (slow.limit_kbps, fast.limit_kbps) == (250.0, None)
    assert sum(cfg.classes[cls].reserve_kbps for cls in slow.classes) <= 0.6 * 250.0
    assert cfg.classes[TopicClass.VIDEO_THUMB].max_kbps == 60.0
    assert cfg.sharing_with(TopicClass.VIDEO) == (TopicClass.SCIENCE, TopicClass.VIDEO)
    assert cfg.radio_of(TopicClass.VIDEO) == "radio24"
    assert cfg.radio_of(TopicClass.ESTOP) == "radio900"
    assert load_budget("tuned").radio_of(TopicClass.VIDEO) is None


def test_a_radio_cuts_its_classes_from_the_end_of_its_list():
    cfg = load_budget("tuned-dual")
    cfg.radios["radio900"].limit_kbps = 60.0
    allocation = allocate(2000.0, cfg)
    assert [allocation[TopicClass(name)] for name in CONTROL_KBPS] == [10.0, 20.0, 15.0, 15.0, 0.0]
    assert allocation[TopicClass.VIDEO] == 1725.0


def _set(data, radio, key, value):
    data["radios"][radio][key] = value


@pytest.mark.parametrize(
    ("change", "message"),
    [
        (lambda data: data["radios"].pop("radio24"), "exactly radio900, radio24"),
        (lambda data: data["radios"].update(radio5=data["radios"]["radio24"]), "exactly radio900"),
        (lambda data: _set(data, "radio900", "speed", 1), "exactly limit_kbps and classes"),
        (lambda data: _set(data, "radio900", "classes", []), "list of classes"),
        (lambda data: _set(data, "radio24", "classes", ["science", "video", "x"]), "'x'"),
        (lambda data: _set(data, "radio24", "classes", ["video"]), "exactly one radio"),
        (
            lambda data: _set(data, "radio24", "classes", ["science", "video", "estop"]),
            "exactly one radio",
        ),
        (lambda data: _set(data, "radio24", "limit_kbps", 900.0), "must be null"),
        (lambda data: _set(data, "radio900", "limit_kbps", None), "above 0"),
        (lambda data: _set(data, "radio900", "limit_kbps", True), "above 0"),
        (
            lambda data: _set(data, "radio900", "limit_kbps", 100.0),
            "reserves 145 kbit/s of its 100",
        ),
    ],
)
def test_a_bad_radio_section_is_refused(tmp_path, monkeypatch, change, message):
    source = budget.config_dir() / "profiles" / "tuned-dual" / "budget.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    change(data)
    target = tmp_path / "profiles" / "broken" / "budget.yaml"
    target.parent.mkdir(parents=True)
    target.write_text(yaml.safe_dump(data), encoding="utf-8")
    monkeypatch.setattr(budget, "config_dir", lambda: tmp_path)
    with pytest.raises(ValueError, match=message):
        load_budget("broken")
