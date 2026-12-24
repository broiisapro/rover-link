"""The baseline profile is what the installed rmw_zenoh ships."""

from __future__ import annotations

from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from rover_link_common.paths import config_dir


@pytest.mark.parametrize("kind", ["router", "session"])
def test_baseline_equals_the_installed_stock_config(kind):
    share = Path(get_package_share_directory("rmw_zenoh_cpp"))
    stock = share / "config" / f"DEFAULT_RMW_ZENOH_{kind.upper()}_CONFIG.json5"
    baseline = config_dir() / "profiles" / "baseline" / f"zenoh_{kind}.json5"
    assert baseline.read_bytes() == stock.read_bytes(), (
        "the baseline profile and the installed rmw_zenoh are different versions"
    )
