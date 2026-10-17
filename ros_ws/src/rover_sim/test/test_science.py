"""Science payload determinism, CRC round-trip and gating tests."""

import zlib

from rover_link_common.budget import ClassRateLimiter
from rover_sim.science import PAYLOAD_BYTES, ScienceSource, crc32, payload_for


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class FakeLimiter:
    """Allows the first ``allowed`` calls, denies everything after."""

    def __init__(self, allowed: int) -> None:
        self.allowed = allowed
        self.calls = 0
        self.charged: list[int] = []

    def try_consume(self, nbytes: int) -> bool:
        self.calls += 1
        self.charged.append(nbytes)
        return self.calls <= self.allowed


def test_science_crc_roundtrip():
    payload = payload_for(42, 7)
    assert len(payload) == PAYLOAD_BYTES
    assert payload == payload_for(42, 7)
    assert payload != payload_for(42, 8)
    assert payload != payload_for(43, 7)

    checksum = crc32(payload)
    assert checksum == zlib.crc32(payload) & 0xFFFFFFFF

    damaged = bytearray(payload)
    damaged[12_345] ^= 0xFF
    assert crc32(bytes(damaged)) != checksum

    source = ScienceSource(seed=42)
    sample = source.next_sample(0)
    assert sample is not None
    sample_payload, sample_crc = sample
    assert sample_payload == payload_for(42, 0)
    assert sample_crc == crc32(sample_payload)


def test_limiter_gates_science_publishing():
    limiter = FakeLimiter(allowed=2)
    source = ScienceSource(seed=42, limiter=limiter)

    first = source.next_sample(0)
    second = source.next_sample(1)
    assert first is not None
    assert second is not None
    assert limiter.charged == [PAYLOAD_BYTES, PAYLOAD_BYTES]

    assert source.next_sample(2) is None
    assert limiter.calls == 3


def test_denied_sample_is_identical_on_retry():
    limiter = FakeLimiter(allowed=0)
    source = ScienceSource(seed=42, limiter=limiter)
    assert source.next_sample(5) is None

    generous = ScienceSource(seed=42)
    retry = generous.next_sample(5)
    assert retry == (payload_for(42, 5), crc32(payload_for(42, 5)))


def test_class_rate_limiter_paces_samples_at_64_kbps():
    clock = FakeClock()
    limiter = ClassRateLimiter(64.0, PAYLOAD_BYTES, clock=clock)
    source = ScienceSource(seed=7, limiter=limiter)

    # The bucket starts full: exactly one 32 KiB sample fits at t=0.
    assert source.next_sample(0) is not None
    assert source.next_sample(1) is None

    # 64 kbit/s refills 8000 bytes per second.
    clock.advance(4.0)
    assert source.next_sample(1) is None
    clock.advance(0.1)
    assert source.next_sample(1) is not None


def test_unlimited_rate_is_not_gated():
    limiter = ClassRateLimiter(0.0, PAYLOAD_BYTES)
    source = ScienceSource(seed=7, limiter=limiter)
    for seq in range(5):
        assert source.next_sample(seq) is not None
