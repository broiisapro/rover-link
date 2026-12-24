"""Reading Raca et al. 4G traces: about one sample a second, with gaps."""

import numpy as np
import pytest
from rover_link_harness.traces import raca4g
from rover_link_harness.traces.manifest import load_manifest

HEADER = (
    "Timestamp,Longitude,Latitude,Speed,Operatorname,CellID,NetworkMode,RSRP,RSRQ,SNR,CQI,RSSI,"
    "DL_bitrate,UL_bitrate,State,NRxRSRP,NRxRSRQ,ServingCell_Lon,ServingCell_Lat,"
    "ServingCell_Distance"
)
SAMPLES = [trace for trace in load_manifest().traces if trace.kind == "raca4g"]


def row(second, dl=1000, ul=100, snr="5", rsrp="-100", mode="LTE"):
    stamp = f"2018.01.27_13.58.{second:02d}"
    return f"{stamp},-8.4,51.9,0,A,1,{mode},{rsrp},-9,{snr},9,-90,{dl},{ul},D,-,-,-,-,-"


def load(tmp_path, *rows, mobility="car", header=HEADER):
    path = tmp_path / "trace.csv"
    path.write_text("\n".join([header, *rows]) + "\n")
    return raca4g.load(path, mobility)


def test_raca_missing_values_nan(tmp_path):
    series = load(tmp_path, row(0, snr="-", rsrp="-"), row(1, snr="7", rsrp="-101"))
    assert np.isnan(series.snr_db[0]) and np.isnan(series.rsrp_dbm[0])
    assert series.snr_db[1] == 7.0
    assert series.rsrp_dbm[1] == -101.0
    # A missing signal value doesn't touch the throughput beside it.
    assert series.dl_kbps.tolist() == [1000.0, 1000.0]


def test_columns_are_not_mixed_up(tmp_path):
    series = load(tmp_path, row(0, dl=11877, ul=239, snr="7", rsrp="-110"))
    assert series.dl_kbps.tolist() == [11877.0]
    assert series.ul_kbps.tolist() == [239.0]
    assert series.rsrp_dbm.tolist() == [-110.0]
    assert series.rsrq_db.tolist() == [-9.0]
    assert series.snr_db.tolist() == [7.0]
    assert series.mobility == "car"


def test_time_comes_from_the_timestamps(tmp_path):
    # Samples are often 2 s apart. Counting rows would play the trace too fast.
    series = load(tmp_path, row(10, dl=100), row(11, dl=200), row(14, dl=300), row(15, dl=400))
    assert series.dl_kbps.tolist() == [100, 200, 200, 200, 300, 400]
    assert series.held.tolist() == [False, False, True, True, False, False]


def test_a_long_gap_is_not_filled_in(tmp_path):
    assert len(load(tmp_path, row(0), row(30)).dl_kbps) == 31
    with pytest.raises(ValueError, match="line 3: no samples for 31 s"):
        load(tmp_path, row(0), row(31))


def test_two_samples_in_one_second_are_averaged(tmp_path):
    series = load(tmp_path, row(0, dl=100, snr="-"), row(0, dl=300, snr="4"), row(1, dl=500))
    assert series.dl_kbps.tolist() == [200.0, 500.0]
    assert series.snr_db[0] == 4.0


def test_zero_throughput_is_kept(tmp_path):
    series = load(tmp_path, row(0, dl=0), row(1, dl=50))
    assert series.dl_kbps.tolist() == [0.0, 50.0]


@pytest.mark.parametrize("trace", SAMPLES, ids=lambda trace: trace.id)
def test_committed_samples_load(trace):
    series = raca4g.load(trace.sample_path, trace.mobility)
    rows = trace.sample_path.read_text().splitlines()[1:]
    first, last = rows[0].split(",")[0], rows[-1].split(",")[0]

    def seconds(stamp):
        hours, minutes, secs = stamp.split("_")[1].split(".")
        return int(hours) * 3600 + int(minutes) * 60 + int(secs)

    assert len(series.dl_kbps) == seconds(last) - seconds(first) + 1
    assert len(series.dl_kbps) > 400
    assert not np.isnan(series.dl_kbps).any()
    assert series.dl_kbps.max() <= max(float(line.split(",")[12]) for line in rows)
    assert series.mobility == trace.mobility


@pytest.mark.parametrize(
    ("rows", "message"),
    [
        ([], "no samples"),
        ([row(5), row(4)], "line 3.*backwards"),
        ([row(0, dl="-")], "line 2.*DL_bitrate"),
        ([row(0, dl="-5")], "line 2.*DL_bitrate"),
        ([row(0, snr="abc")], "line 2.*SNR"),
        (["yesterday" + row(0)[19:]], "line 2.*Timestamp"),
    ],
)
def test_bad_files_are_refused(tmp_path, rows, message):
    with pytest.raises(ValueError, match=message):
        load(tmp_path, *rows)


def test_missing_column_is_refused(tmp_path):
    with pytest.raises(ValueError, match="DL_bitrate"):
        load(tmp_path, row(0), header=HEADER.replace("DL_bitrate", "Download"))
