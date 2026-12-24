"""Reading Mahimahi traces: one line is one 1500-byte chance to send."""

import numpy as np
import pytest
from rover_link_harness.traces import mahimahi
from rover_link_harness.traces.manifest import load_manifest
from rover_link_harness.traces.synthetic import generate


def write(tmp_path, stamps):
    path = tmp_path / "trace.down"
    path.write_text("".join(f"{ms}\n" for ms in stamps))
    return path


def bin_bytes(series) -> np.ndarray:
    """Bytes per bin, worked back from kbit/s: kbit/s x ms = bits."""
    return series.kbps * series.bin_ms / 8


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_mahimahi_bins_bytes_conserved(tmp_path, seed):
    data = generate(seed, 37, True)
    path = tmp_path / "trace.down"
    path.write_bytes(data)
    lines = data.count(b"\n")

    series = mahimahi.load(path)

    assert bin_bytes(series).sum() == pytest.approx(1500 * lines)
    # Recount every bin from the file, so a bin edge can't move unnoticed.
    stamps = [int(line) for line in data.split()]
    expected = [0] * len(series.kbps)
    for ms in stamps:
        expected[ms // 100] += 1500
    assert bin_bytes(series).tolist() == pytest.approx(expected)


def test_known_rate_in_kbit_per_s(tmp_path):
    # One 1500-byte packet every millisecond is 12 Mbit/s.
    series = mahimahi.load(write(tmp_path, range(0, 1001)))
    assert series.kbps[:10].tolist() == [12000.0] * 10


def test_bin_edges(tmp_path):
    series = mahimahi.load(write(tmp_path, [0, 99, 100, 199, 200, 200, 300]))
    assert series.kbps.tolist() == [240.0, 240.0, 240.0, 120.0]


def test_empty_bins_stay_in_the_middle(tmp_path):
    series = mahimahi.load(write(tmp_path, [50, 350, 400]))
    assert series.kbps.tolist() == [120.0, 0.0, 0.0, 120.0, 120.0]


def test_last_timestamp_is_the_period(tmp_path):
    # The last bin holds only the 2 ms before the trace starts again.
    series = mahimahi.load(write(tmp_path, [0, 150, 202]))
    assert series.period_ms == 202
    assert series.full_bins.tolist() == [120.0, 120.0]


def test_pinned_synthetic_trace_loads(tmp_path):
    entry = load_manifest().get("synthetic-outages")
    path = tmp_path / entry.filename
    path.write_bytes(generate(entry.seed, entry.duration_s, entry.outages))
    series = mahimahi.load(path)
    assert series.period_ms == 180_000
    assert len(series.full_bins) == 1800
    assert (series.full_bins == 0).any()


@pytest.mark.parametrize(
    ("text", "message"),
    [
        ("", "empty"),
        ("1\n2\nx\n", "line 3"),
        ("1\n\n2\n", "line 2"),
        ("5\n4\n", "line 2.*backwards"),
        ("-1\n4\n", "line 1"),
        ("0\n0\n", "last timestamp"),
    ],
)
def test_bad_files_are_refused(tmp_path, text, message):
    path = tmp_path / "bad.down"
    path.write_text(text)
    with pytest.raises(ValueError, match=message):
        mahimahi.load(path)
