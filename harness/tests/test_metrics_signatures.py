import inspect
from pathlib import Path

import numpy as np
import pytest
from rover_link_harness import metrics
from rover_link_harness.metrics import StallStats
from rover_link_harness.schemas import SummaryRow

EXPECTED_SIGNATURES = {
    "window": (["records", "t_lo_ns", "t_hi_ns", "key"], {"key": "t_sent_ns"}),
    "latency_ms": (["tx", "rx", "t_lo_ns", "t_hi_ns"], {}),
    "delivery_ratio": (["tx", "rx", "t_lo_ns", "t_hi_ns"], {}),
    "percentile": (["x", "q"], {}),
    "stall_stats": (["video_rx", "t_lo_ns", "t_hi_ns", "fps", "k"], {"fps": 15.0, "k": 3.0}),
    "summarize_cell": (["cell_dir"], {}),
}

EXPECTED_RETURNS = {
    "window": list[dict],
    "latency_ms": np.ndarray,
    "delivery_ratio": float,
    "percentile": float,
    "stall_stats": StallStats,
    "summarize_cell": SummaryRow,
}


@pytest.mark.parametrize("name", list(EXPECTED_SIGNATURES))
def test_signature_matches_contract(name: str) -> None:
    signature = inspect.signature(getattr(metrics, name))
    names, defaults = EXPECTED_SIGNATURES[name]

    assert list(signature.parameters) == names
    for parameter_name, default in defaults.items():
        assert signature.parameters[parameter_name].default == default
    assert signature.return_annotation == EXPECTED_RETURNS[name]


def test_window_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.window([], 0, 1)


def test_latency_ms_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.latency_ms([], [], 0, 1)


def test_delivery_ratio_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.delivery_ratio([], [], 0, 1)


def test_percentile_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.percentile(np.array([]), 50.0)


def test_stall_stats_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.stall_stats([], 0, 1)


def test_summarize_cell_not_implemented() -> None:
    with pytest.raises(NotImplementedError):
        metrics.summarize_cell(Path("."))
