"""QoS matrix compatibility and the single-construction-point rule."""

from pathlib import Path

import pytest
import rclpy.qos
from rover_link_common import topics
from rover_link_common.classes import TopicClass
from rover_link_common.qos import profile_for

PROFILES = ("baseline", "tuned")


def _deadline_ok(pub_ns: int, sub_ns: int) -> bool:
    if sub_ns == 0:
        return True
    if pub_ns == 0:
        return False
    return sub_ns >= pub_ns


def _problems(pub: rclpy.qos.QoSProfile, sub: rclpy.qos.QoSProfile, where: str) -> list[str]:
    problems = []
    if (
        sub.reliability == rclpy.qos.ReliabilityPolicy.RELIABLE
        and pub.reliability == rclpy.qos.ReliabilityPolicy.BEST_EFFORT
    ):
        problems.append(f"{where}: RELIABLE subscription paired with BEST_EFFORT publisher")
    if (
        sub.durability == rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        and pub.durability != rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
    ):
        problems.append(
            f"{where}: TRANSIENT_LOCAL subscription paired with non-TRANSIENT_LOCAL publisher"
        )
    if not _deadline_ok(pub.deadline.nanoseconds, sub.deadline.nanoseconds):
        problems.append(
            f"{where}: subscriber deadline {sub.deadline.nanoseconds} ns shorter than "
            f"publisher deadline {pub.deadline.nanoseconds} ns"
        )
    return problems


def test_qos_matrix_compatible():
    specs = topics.load()
    assert {spec.cls for spec in specs} == set(TopicClass), "a class has no topic to check"

    for profile in PROFILES:
        for spec in specs:
            pub = profile_for(spec.cls, profile, spec.name)
            sub = profile_for(spec.cls, profile, spec.name)
            problems = _problems(pub, sub, f"{profile}/{spec.name}")
            assert not problems, "; ".join(problems)

        for cls in TopicClass:
            qos_profile = profile_for(cls, profile)
            assert isinstance(qos_profile, rclpy.qos.QoSProfile)


def test_tuned_override_wins_over_class():
    estop_class = profile_for(TopicClass.ESTOP, "tuned")
    assert estop_class.reliability == rclpy.qos.ReliabilityPolicy.RELIABLE
    assert estop_class.durability == rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL

    heartbeat = profile_for(TopicClass.ESTOP, "tuned", "/rl/estop/heartbeat")
    assert heartbeat.reliability == rclpy.qos.ReliabilityPolicy.BEST_EFFORT
    assert heartbeat.durability == rclpy.qos.DurabilityPolicy.VOLATILE

    estop_cmd = profile_for(TopicClass.ESTOP, "tuned", "/rl/estop/cmd")
    assert estop_cmd.reliability == rclpy.qos.ReliabilityPolicy.RELIABLE
    assert estop_cmd.durability == rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL


@pytest.mark.parametrize("profile", PROFILES)
def test_an_old_resume_is_never_replayed(profile):
    # Latched, it would reach a node that starts or reconnects later and hand
    # control back to the operator without a new decision.
    resume = profile_for(TopicClass.ESTOP, profile, "/rl/autonomy/resume")
    assert resume.durability == rclpy.qos.DurabilityPolicy.VOLATILE
    assert resume.reliability == rclpy.qos.ReliabilityPolicy.RELIABLE


@pytest.mark.parametrize("profile", PROFILES)
def test_thumbnails_keep_only_the_newest_frame(profile):
    # A late thumbnail is worthless, so nothing may be resent or queued.
    qos_profile = profile_for(TopicClass.VIDEO_THUMB, profile, "/rl/video/thumb_stream")
    assert qos_profile.reliability == rclpy.qos.ReliabilityPolicy.BEST_EFFORT
    assert qos_profile.history == rclpy.qos.HistoryPolicy.KEEP_LAST
    assert qos_profile.depth == 1


def test_no_inline_qosprofile():
    src_dir = Path(__file__).resolve().parents[2]
    assert src_dir.name == "src", f"unexpected source root {src_dir}"

    offenders = []
    for path in sorted(src_dir.rglob("*.py")):
        if "rover_link_common" in path.parts:
            continue
        if "QoSProfile(" in path.read_text(encoding="utf-8"):
            offenders.append(str(path))
    assert not offenders, f"QoSProfile constructed outside rover_link_common: {offenders}"


def _write_profile(tmp_path: Path, body: str) -> None:
    profile_dir = tmp_path / "profiles" / "broken"
    profile_dir.mkdir(parents=True)
    (profile_dir / "qos_profiles.yaml").write_text(body, encoding="utf-8")


def test_unknown_profile_raises(monkeypatch, tmp_path):
    monkeypatch.setenv("RL_CONFIG_DIR", str(tmp_path))
    with pytest.raises(ValueError, match="unknown profile"):
        profile_for(TopicClass.ESTOP, "missing")


def test_unknown_field_raises(monkeypatch, tmp_path):
    _write_profile(
        tmp_path,
        "classes:\n"
        "  estop:\n"
        "    reliability: reliable\n"
        "    history: keep_last\n"
        "    depth: 1\n"
        "    durability: volatile\n"
        "    surprise: 1\n",
    )
    monkeypatch.setenv("RL_CONFIG_DIR", str(tmp_path))
    with pytest.raises(ValueError, match="unknown field"):
        profile_for(TopicClass.ESTOP, "broken")


def test_unknown_class_in_file_raises(monkeypatch, tmp_path):
    _write_profile(
        tmp_path,
        "classes:\n"
        "  teleop2:\n"
        "    reliability: reliable\n"
        "    history: keep_last\n"
        "    depth: 1\n"
        "    durability: volatile\n",
    )
    monkeypatch.setenv("RL_CONFIG_DIR", str(tmp_path))
    with pytest.raises(ValueError, match="unknown class"):
        profile_for(TopicClass.ESTOP, "broken")


def test_deadline_ms_becomes_duration(monkeypatch, tmp_path):
    _write_profile(
        tmp_path,
        "classes:\n"
        "  estop:\n"
        "    reliability: reliable\n"
        "    history: keep_last\n"
        "    depth: 1\n"
        "    durability: volatile\n"
        "    deadline_ms: 100\n",
    )
    monkeypatch.setenv("RL_CONFIG_DIR", str(tmp_path))
    assert profile_for(TopicClass.ESTOP, "broken").deadline.nanoseconds == 100_000_000
