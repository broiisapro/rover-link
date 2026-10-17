"""Science payload generation and the budget-gated sample source (FR-1.8).

The payload of sample ``seq`` is a deterministic 32 KiB block derived from
``RL_SEED`` and the sequence number, so the same run reproduces the same
bytes and successive samples differ. The CRC-32 is computed over the payload
and travels in the message so the base side can verify it.

:class:`ScienceSource` is the publish gate: it asks an injected limiter for
the payload's bytes and returns ``None`` when the sample must wait, rather
than queueing it. The payload for a sequence number is regenerated
identically on every retry.
"""

from __future__ import annotations

import random
import zlib
from typing import Protocol

PAYLOAD_BYTES = 32_768


class Limiter(Protocol):
    """The one method :class:`ScienceSource` needs (see ClassRateLimiter)."""

    def try_consume(self, nbytes: int) -> bool: ...


def payload_for(seed: int, seq: int) -> bytes:
    """The deterministic 32 KiB payload of one sample."""
    rng = random.Random((seed << 32) ^ seq)
    return rng.randbytes(PAYLOAD_BYTES)


def crc32(payload: bytes) -> int:
    """CRC-32 of a payload, as stored in ScienceSample.crc32."""
    return zlib.crc32(payload) & 0xFFFFFFFF


class ScienceSource:
    """Sample generator with an optional per-sample rate gate."""

    def __init__(self, seed: int, limiter: Limiter | None = None) -> None:
        self.seed = int(seed)
        self.limiter = limiter

    def next_sample(self, seq: int) -> tuple[bytes, int] | None:
        """Return ``(payload, crc32)`` or ``None`` when the limiter denies it.

        The limiter is charged the payload size; when it denies, the sample
        is not produced and the caller retries the same ``seq`` later.
        """
        payload = payload_for(self.seed, seq)
        if self.limiter is not None and not self.limiter.try_consume(len(payload)):
            return None
        return payload, crc32(payload)
