import inspect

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
