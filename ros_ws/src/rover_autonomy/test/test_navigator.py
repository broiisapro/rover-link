"""Sending one goal to Nav2 and hearing how it ended, with a fake client."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from rover_autonomy.navigator import SUCCEEDED, Navigator

MS = 1_000_000


class Future:
    def __init__(self) -> None:
        self._callbacks = []
        self._result = None

    def add_done_callback(self, callback) -> None:
        self._callbacks.append(callback)

    def result(self):
        if isinstance(self._result, Exception):
            raise self._result
        return self._result

    def finish(self, result) -> None:
        self._result = result
        for callback in self._callbacks:
            callback(self)


class Handle:
    def __init__(self, accepted: bool = True) -> None:
        self.accepted = accepted
        self.cancelled = 0
        self.outcome = Future()

    def get_result_async(self) -> Future:
        return self.outcome

    def cancel_goal_async(self) -> None:
        self.cancelled += 1


class Client:
    def __init__(self, ready: bool = True) -> None:
        self.ready = ready
        self.sent: list[tuple[object, Future]] = []

    def server_is_ready(self) -> bool:
        return self.ready

    def send_goal_async(self, goal) -> Future:
        self.sent.append((goal, Future()))
        return self.sent[-1][1]


@pytest.fixture
def nav():
    client, results = Client(), []
    navigator = Navigator(client, lambda x, y: (x, y), lambda ok, why: results.append((ok, why)))
    return SimpleNamespace(client=client, results=results, it=navigator)


def test_goal_is_sent_once_and_success_reported(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    nav.it.update(100 * MS)
    nav.it.update(200 * MS)
    assert [goal for goal, _ in nav.client.sent] == [(4.0, -1.0)]

    handle = Handle()
    nav.client.sent[0][1].finish(handle)
    handle.outcome.finish(SimpleNamespace(status=SUCCEEDED))
    nav.it.update(60_000 * MS)
    assert nav.results == [(True, "")]


def test_failure_is_reported(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    handle = Handle()
    nav.client.sent[0][1].finish(handle)
    handle.outcome.finish(SimpleNamespace(status=6))
    assert nav.results == [(False, "navigation ended with status 6")]


def test_waits_five_seconds_for_nav2(nav) -> None:
    nav.client.ready = False
    nav.it.go(0, 4.0, -1.0)
    nav.it.update(4900 * MS)
    assert nav.results == []
    nav.it.update(5000 * MS)
    nav.it.update(5100 * MS)
    assert nav.results == [(False, "navigation is not running")]


def test_a_refused_goal_is_sent_again_until_the_limit(nav) -> None:
    """Nav2 refuses goals while it is still starting."""
    nav.it.go(0, 4.0, -1.0)
    nav.client.sent[0][1].finish(Handle(accepted=False))
    nav.it.update(1000 * MS)
    assert len(nav.client.sent) == 2
    nav.client.sent[1][1].finish(Handle(accepted=False))
    nav.it.update(5000 * MS)
    assert nav.results == [(False, "navigation refused the goal")]


def test_an_error_from_the_client_is_a_failure(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    nav.client.sent[0][1].finish(RuntimeError("gone"))
    assert nav.results == [(False, "navigation failed: gone")]


def test_no_answer_to_the_goal_is_a_failure(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    nav.it.update(5000 * MS)
    assert nav.results == [(False, "navigation did not answer")]


def test_cancel_stops_the_goal_and_reports_nothing(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    handle = Handle()
    nav.client.sent[0][1].finish(handle)
    nav.it.cancel()
    handle.outcome.finish(SimpleNamespace(status=5))
    nav.it.update(60_000 * MS)
    assert handle.cancelled == 1
    assert nav.results == []


def test_a_goal_accepted_after_the_cancel_is_cancelled(nav) -> None:
    nav.it.go(0, 4.0, -1.0)
    nav.it.cancel()
    handle = Handle()
    nav.client.sent[0][1].finish(handle)
    assert handle.cancelled == 1
    assert nav.results == []


def test_without_a_client_the_return_fails_at_once() -> None:
    """The image without Nav2."""
    results = []
    navigator = Navigator(None, None, lambda ok, why: results.append((ok, why)))
    navigator.go(0, 1.0, 1.0)
    assert results == [(False, "navigation is not installed")]
