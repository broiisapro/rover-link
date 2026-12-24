"""End-to-end sweep cell on the real stack.

One short cell through ``run-condition`` must produce the full cell layout
(condition metadata, both sides' event streams, readable MCAP bags in both
containers, readback for both sides) and leave no stack running. The
measurement window is 8 s so the whole test stays well inside the 3 minute
budget for Docker-backed tests.
"""

from __future__ import annotations

import json
import os
import random
import re
from itertools import pairwise
from pathlib import Path

import pytest
import yaml
from mcap.reader import make_reader
from rover_link_harness import conditions, sweep
from rover_link_harness.compose import Compose
from rover_link_harness.impair.dual import DualNetemBackend
from rover_link_harness.impair.netem import parse_readback
from rover_link_harness.metrics import BAG_REQUIRED_TOPICS, summarize_cell
from rover_link_harness.schemas import ConditionParams
from rover_link_harness.sweep import BLACKOUT, Impairment

REPO_ROOT = Path(__file__).resolve().parents[2]
CONDITION_ID = "smoke_d100"

MATRIX = """\
# Temporary one-cell matrix for the sweep smoke test.
duration_s: 8
warmup_s: 5
conditions:
  - id: smoke_d100
    loss_pct: 0
    delay_ms: 100
    rate_kbit: 2000
profiles: [tuned]
"""


VARIANT_MATRIX = """\
# One variant cell: a keyframe every 3 frames instead of the default 15. The
# second node shows that settings on the base side can be read back too.
duration_s: 8
warmup_s: 2
conditions:
  - {id: smoke_clean, loss_pct: 0, delay_ms: 20}
variants:
  - name: key3
    profile: tuned
    params:
      encoder_node: {key_int_max: 3}
      heartbeat_node: {estop_engaged: false}
"""


def _bag_messages(bag_dir: Path) -> tuple[int, set[str]]:
    mcap_files = sorted(bag_dir.glob("*.mcap"))
    assert mcap_files, f"no .mcap file in {bag_dir}"
    total = 0
    topics: set[str] = set()
    for path in mcap_files:
        with open(path, "rb") as handle:
            reader = make_reader(handle)
            for _schema, channel, _message in reader.iter_messages():
                total += 1
                topics.add(channel.topic)
    return total, topics


def _non_empty_files(directory: Path) -> list[Path]:
    return [path for path in directory.iterdir() if path.is_file() and path.stat().st_size > 0]


@pytest.mark.docker
def test_run_condition_produces_full_cell(stack, tmp_path):
    matrix = tmp_path / "matrix.yaml"
    matrix.write_text(MATRIX, encoding="utf-8")
    out = tmp_path / "out"

    code = sweep.main(
        action="run-condition",
        repo_root=REPO_ROOT,
        env=stack.env,
        matrix=str(matrix),
        condition=CONDITION_ID,
        profile="tuned",
        out=str(out),
        rep=1,
    )
    assert code == 0

    cell = out / CONDITION_ID / "tuned" / "rep01"
    for name in ("condition.json", "host_stats.json", "done.marker"):
        assert (cell / name).is_file(), f"missing {name}"
    for name in ("rover", "base", "bag_rover", "bag_base"):
        assert (cell / name).is_dir(), f"missing {name}/"

    condition = json.loads((cell / "condition.json").read_text())
    assert condition["condition_id"] == CONDITION_ID
    assert condition["profile"] == "tuned"
    assert condition["rep"] == 1
    assert condition["backend"] == "netem"
    assert condition["params"]["delay_ms"] == 100
    assert condition["params"]["rate_kbit"] == 2000
    assert condition["readback"]["rover"]
    assert condition["readback"]["base"]
    assert any(entry.get("kind") == "netem" for entry in condition["readback"]["rover"])
    assert any(entry.get("kind") == "netem" for entry in condition["readback"]["base"])
    assert condition["t_warm_ns"] - condition["t_start_ns"] == 5_000_000_000
    assert condition["t_end_ns"] - condition["t_warm_ns"] == 8_000_000_000

    host_stats = json.loads((cell / "host_stats.json").read_text())
    assert host_stats["load_avg_samples"]
    assert host_stats["t_start_ns"] == condition["t_start_ns"]
    assert host_stats["t_end_ns"] == condition["t_end_ns"]

    for side in ("rover", "base"):
        assert _non_empty_files(cell / side), f"no non-empty stream under {side}/"
        assert any(path.suffix == ".jsonl" for path in _non_empty_files(cell / side))
        total, topics = _bag_messages(cell / f"bag_{side}")
        assert total > 0, f"bag_{side} has no messages"
        assert any(topic.startswith("/rl/") for topic in topics), topics
        # Recording anything else would pull it over the link being measured.
        unused = {
            spec["name"]
            for spec in yaml.safe_load((REPO_ROOT / "configs" / "topics.yaml").read_text())[
                "topics"
            ]
            if side != spec["pub"] and side not in spec["sub"]
        }
        assert not topics & unused
        assert set(BAG_REQUIRED_TOPICS) <= topics

    remaining = stack.compose("ps", "-q", timeout=30.0)
    assert remaining.returncode == 0, remaining.stderr
    assert remaining.stdout.strip() == "", f"stack left running: {remaining.stdout}"


@pytest.mark.docker
def test_variant_changes_the_running_node(stack, tmp_path):
    matrix = tmp_path / "variants.yaml"
    matrix.write_text(VARIANT_MATRIX, encoding="utf-8")
    out = tmp_path / "out"

    code = sweep.main(
        action="sweep", repo_root=REPO_ROOT, env=stack.env, matrix=str(matrix), out=str(out)
    )
    assert code == 0

    cell = out / "smoke_clean" / "tuned--key3" / "rep01"
    assert json.loads((cell / "params_readback.json").read_text()) == {
        "encoder_node": {"key_int_max": 3},
        "heartbeat_node": {"estop_engaged": False},
    }
    assert summarize_cell(cell).profile == "tuned:key3"

    # The setting is not only reported: the recorded video has the keyframes.
    frames = [json.loads(line) for line in (cell / "rover" / "video_tx.jsonl").open()]
    keyframes = [frame["frame_seq"] for frame in frames if frame["keyframe"]]
    gaps = [later - earlier for earlier, later in pairwise(keyframes)]
    assert len(gaps) >= 20, keyframes
    assert max(gaps) <= 3, gaps


@pytest.mark.docker
def test_two_radios_are_impaired_separately() -> None:
    """Different loss on each radio, on both sides, and an outage of one of them."""
    run_name = f"it-two-radios-{random.randrange(0, 1 << 32):08x}"
    (REPO_ROOT / "runs" / run_name).mkdir(parents=True)
    env = dict(os.environ)
    env.update(COMPOSE_PROJECT_NAME=f"rl-{run_name}", RL_RERUN_MODE="off")
    stack = Compose(repo_root=REPO_ROOT, env=env, compose_files=["docker/compose.dual.yaml"])
    backend = DualNetemBackend(stack.exec_in, stack.radio_interfaces)

    def received(radio: str) -> int:
        ping = ["ping", "-q", "-c", "20", "-i", "0.05", "-W", "1", f"base-{radio}"]
        output = stack.exec_in("rover", ping).stdout
        return int(re.search(r"(\d+) received", output).group(1))

    def link(loss: float, delay: int, rate: int) -> ConditionParams:
        return Impairment(loss_pct=loss, delay_ms=delay, rate_kbit=rate).to_params()

    try:
        stack.up(profile="tuned", run_dir=f"/runs/{run_name}")
        networks = {"radio900": link(1, 30, 250), "radio24": link(5, 5, 10_000)}
        readback = backend.apply(networks)
        for side in ("rover", "base"):
            shown = getattr(readback, side)
            loss = {radio: parse_readback(shown[radio])["loss_pct"] for radio in networks}
            assert loss == {"radio900": pytest.approx(1), "radio24": pytest.approx(5)}, side

        backend.change("radio24", BLACKOUT)
        assert received("radio24") == 0
        assert received("radio900") > 10
        backend.change("radio24", networks["radio24"])
        assert received("radio24") > 10

        assert conditions.main(action="clear", repo_root=REPO_ROOT, env=env) == 0
        for side in ("rover", "base"):
            assert "netem" not in stack.exec_in(side, ["tc", "qdisc", "show"]).stdout, side
    finally:
        stack.down()
