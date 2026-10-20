"""Watchdog state machine: link-loss failsafe and operator e-stop."""

from rover_sim.watchdog import (
    ARMED,
    FAILSAFE_ENGAGED,
    FAILSAFE_REARMED,
    LINK_LOSS,
    OPERATOR,
    OPERATOR_CLEAR,
    OPERATOR_ESTOP,
    Watchdog,
)

TIMEOUT_NS = 500_000_000
REARM_NS = 1_000_000_000


def test_failsafe_after_500ms_silence():
    watchdog = Watchdog()
    t0 = 1_000_000_000
    watchdog.on_heartbeat(t0)

    watchdog.update(t0 + TIMEOUT_NS - 1)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []

    watchdog.update(t0 + TIMEOUT_NS)
    assert watchdog.state == ARMED

    watchdog.update(t0 + TIMEOUT_NS + 1)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [(FAILSAFE_ENGAGED, t0 + TIMEOUT_NS + 1)]

    # A second update while engaged must not log the engagement twice.
    watchdog.update(t0 + 2 * TIMEOUT_NS)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == []


def test_engages_when_no_heartbeat_ever_arrives():
    start = 1_000_000_000
    watchdog = Watchdog(start_ns=start)

    for tick in range(1, 5):
        watchdog.update(start + tick * 100_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []

    watchdog.update(start + TIMEOUT_NS)
    assert watchdog.state == ARMED

    watchdog.update(start + TIMEOUT_NS + 1)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [(FAILSAFE_ENGAGED, start + TIMEOUT_NS + 1)]


def test_heartbeat_before_timeout_prevents_startup_engagement():
    watchdog = Watchdog(start_ns=0)
    watchdog.on_heartbeat(300_000_000)
    watchdog.update(400_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []


def test_rearms_after_a_startup_engagement():
    watchdog = Watchdog(start_ns=0)
    watchdog.update(TIMEOUT_NS + 1)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [(FAILSAFE_ENGAGED, TIMEOUT_NS + 1)]

    t = 1_000_000_000
    for i in range(11):
        watchdog.on_heartbeat(t + i * 100_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [(FAILSAFE_REARMED, t + REARM_NS)]


def test_rearm_after_one_second_of_continuous_heartbeats():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.update(600_000_000)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [(FAILSAFE_ENGAGED, 600_000_000)]

    t = 1_000_000_000
    for i in range(10):
        watchdog.on_heartbeat(t + i * 100_000_000)
        assert watchdog.state == LINK_LOSS

    watchdog.on_heartbeat(t + 1_000_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [(FAILSAFE_REARMED, t + 1_000_000_000)]


def test_rearm_window_restarts_after_a_gap():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.update(600_000_000)
    watchdog.drain_events()

    t = 1_000_000_000
    watchdog.on_heartbeat(t)
    watchdog.on_heartbeat(t + 100_000_000)
    watchdog.on_heartbeat(t + 700_000_000)
    watchdog.on_heartbeat(t + 800_000_000)
    watchdog.on_heartbeat(t + 900_000_000)
    watchdog.on_heartbeat(t + 1_000_000_000)
    assert watchdog.state == LINK_LOSS

    for i in range(11, 18):
        watchdog.on_heartbeat(t + i * 100_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [(FAILSAFE_REARMED, t + 1_700_000_000)]


def test_explicit_estop_not_auto_cleared():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.on_estop(10_000_000, engaged=True)
    assert watchdog.state == OPERATOR
    assert watchdog.drain_events() == [(OPERATOR_ESTOP, 10_000_000)]

    for i in range(1, 40):
        watchdog.on_heartbeat(i * 100_000_000)
        watchdog.update(i * 100_000_000)
    assert watchdog.state == OPERATOR
    assert watchdog.drain_events() == []

    watchdog.on_estop(4_000_000_000, engaged=False)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [(OPERATOR_CLEAR, 4_000_000_000)]


def test_operator_estop_wins_over_link_loss():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.update(600_000_000)
    assert watchdog.state == LINK_LOSS

    watchdog.on_estop(700_000_000, engaged=True)
    assert watchdog.state == OPERATOR
    assert watchdog.drain_events() == [
        (FAILSAFE_ENGAGED, 600_000_000),
        (OPERATOR_ESTOP, 700_000_000),
    ]


def test_operator_clear_rechecks_the_link_on_the_next_tick():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.on_estop(100_000_000, engaged=True)
    watchdog.on_estop(200_000_000, engaged=False)
    assert watchdog.state == ARMED

    watchdog.update(600_000_001)
    assert watchdog.state == LINK_LOSS
    assert watchdog.drain_events() == [
        (OPERATOR_ESTOP, 100_000_000),
        (OPERATOR_CLEAR, 200_000_000),
        (FAILSAFE_ENGAGED, 600_000_001),
    ]


def test_repeated_estop_state_is_a_no_op():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.on_estop(100_000_000, engaged=True)
    assert watchdog.drain_events() == [(OPERATOR_ESTOP, 100_000_000)]

    watchdog.on_estop(200_000_000, engaged=True)
    assert watchdog.state == OPERATOR
    assert watchdog.drain_events() == []

    watchdog.on_estop(300_000_000, engaged=False)
    assert watchdog.drain_events() == [(OPERATOR_CLEAR, 300_000_000)]

    watchdog.on_estop(400_000_000, engaged=False)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []


def test_clear_without_engagement_is_a_no_op():
    watchdog = Watchdog()
    watchdog.on_heartbeat(0)
    watchdog.on_estop(100_000_000, engaged=False)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == []


def test_auto_rearm_off_requires_explicit_rearm():
    watchdog = Watchdog(auto_rearm=False)
    watchdog.on_heartbeat(0)
    watchdog.update(600_000_000)
    assert watchdog.state == LINK_LOSS

    for i in range(1, 20):
        watchdog.on_heartbeat(600_000_000 + i * 100_000_000)
    assert watchdog.state == LINK_LOSS

    watchdog.rearm(3_000_000_000)
    assert watchdog.state == ARMED
    assert watchdog.drain_events() == [
        (FAILSAFE_ENGAGED, 600_000_000),
        (FAILSAFE_REARMED, 3_000_000_000),
    ]
