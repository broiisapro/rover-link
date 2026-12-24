"""Repeated e-stop state filtering at the rover: a repeat is not a new event."""

from __future__ import annotations

from rover_sim.estop_gate import EstopGate


def test_first_value_is_accepted() -> None:
    assert EstopGate().accept(False) is True
    assert EstopGate().accept(True) is True


def test_repeated_value_is_a_no_op() -> None:
    gate = EstopGate()
    assert gate.accept(True) is True

    assert gate.accept(True) is False
    assert gate.accept(True) is False


def test_change_is_accepted() -> None:
    gate = EstopGate()
    assert gate.accept(True) is True
    assert gate.accept(False) is True
    assert gate.accept(True) is True
