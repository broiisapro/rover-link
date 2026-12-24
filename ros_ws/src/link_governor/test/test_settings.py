"""Governor settings: defaults and validation."""

from __future__ import annotations

import pytest
from link_governor.settings import GovernorSettings


def test_loss_aware_is_off_by_default():
    settings = GovernorSettings()
    assert settings.loss_aware is False
    assert settings.reliable_headroom_frac == 0.15


@pytest.mark.parametrize("value", ["true", 1, 0.0, None])
def test_loss_aware_must_be_a_boolean(value):
    with pytest.raises(ValueError, match="loss_aware must be true or false"):
        GovernorSettings(loss_aware=value)


@pytest.mark.parametrize(
    "value", [-0.01, 1.0, 15.0, float("nan"), float("inf"), "0.15", True, None]
)
def test_headroom_must_be_a_fraction_below_one(value):
    with pytest.raises(ValueError, match="reliable_headroom_frac must be a number"):
        GovernorSettings(reliable_headroom_frac=value)


@pytest.mark.parametrize("value", [0.0, 0.15, 0.99])
def test_headroom_accepts_the_whole_valid_range(value):
    assert GovernorSettings(reliable_headroom_frac=value).reliable_headroom_frac == value
