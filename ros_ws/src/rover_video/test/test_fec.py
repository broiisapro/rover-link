"""Splitting a frame into shards and rebuilding it from what arrives."""

from __future__ import annotations

import random
from itertools import combinations

import pytest
from rover_video.fec import decode, encode

K = 8


def _arrived(shards: list[bytes], lost: set[int]) -> dict[int, bytes]:
    return {index: shard for index, shard in enumerate(shards) if index not in lost}


@pytest.mark.parametrize("m", range(5))
def test_fec_recovers_any_m_losses(m: int) -> None:
    """Every way to lose shards, then many random frame sizes and losses."""
    rng = random.Random(m)
    frame = rng.randbytes(1499)
    shards = encode(frame, K, m)
    assert len(shards) == K + m
    for count in range(m + 1):
        for lost in combinations(range(K + m), count):
            assert decode(_arrived(shards, set(lost)), K, m, len(frame)) == frame, lost
    for lost in combinations(range(K + m), m + 1):
        assert decode(_arrived(shards, set(lost)), K, m, len(frame)) is None, lost

    for _ in range(300):
        frame = rng.randbytes(rng.choice((rng.randint(1, 64), rng.randint(1, 60_000))))
        shards = encode(frame, K, m)
        order = rng.sample(range(K + m), K + m)
        lost_count = rng.randint(0, m)
        arrived = {index: shards[index] for index in order[lost_count:]}
        assert decode(arrived, K, m, len(frame)) == frame, (len(frame), lost_count)
        too_few = {index: shards[index] for index in order[m + 1 :]}
        assert decode(too_few, K, m, len(frame)) is None, len(frame)


@pytest.mark.parametrize("size", [1, 2, 3, 4, 11, 12, 13, 27, 28, 29])
def test_small_and_uneven_frames_survive(size: int) -> None:
    frame = bytes(range(1, size + 1))
    shards = encode(frame, K, 2)
    assert len({len(shard) for shard in shards}) == 1
    assert decode(_arrived(shards, {0, 7}), K, 2, size) == frame


@pytest.mark.parametrize("m", [0, 2])
@pytest.mark.parametrize("damaged", range(K))
def test_a_damaged_shard_never_gives_a_wrong_frame(m: int, damaged: int) -> None:
    frame = random.Random(1).randbytes(4000)
    shards = encode(frame, K, m)
    shard = bytearray(shards[damaged])
    shard[len(shard) // 2] ^= 0x01
    shards[damaged] = bytes(shard)

    assert decode(_arrived(shards, set()), K, m, len(frame)) is None
    if m:
        # The damage also spreads into a shard that has to be rebuilt.
        lost = (damaged + 1) % K
        assert decode(_arrived(shards, {lost}), K, m, len(frame)) is None


def test_shards_of_two_frames_never_mix_into_one() -> None:
    rng = random.Random(2)
    first, second = rng.randbytes(4000), rng.randbytes(4000)
    mixed = _arrived(encode(first, K, 2), {3})
    mixed[3] = encode(second, K, 2)[3]
    assert decode(mixed, K, 2, 4000) is None


@pytest.mark.parametrize(
    ("k", "m", "frame_bytes"),
    [(0, 2, 4000), (-1, 2, 4000), (K, -1, 4000), (K, 2, 0), (K, 2, 3900), (K, 2, 2**32 - 1)],
)
def test_a_header_that_does_not_fit_the_shards_gives_nothing(
    k: int, m: int, frame_bytes: int
) -> None:
    """These numbers arrive over the network, so they must not raise."""
    shards = encode(random.Random(3).randbytes(4000), K, 2)
    assert decode(_arrived(shards, set()), k, m, frame_bytes) is None


def test_shards_of_the_wrong_length_or_number_give_nothing() -> None:
    frame = random.Random(4).randbytes(4000)
    shards = encode(frame, K, 2)
    short = _arrived(shards, {1})
    short[0] = short[0][:-2]
    assert decode(short, K, 2, 4000) is None
    unknown = _arrived(shards, {0, 1, 2})
    unknown[10] = shards[0]
    assert decode(unknown, K, 2, 4000) is None
    assert decode({}, K, 2, 4000) is None


@pytest.mark.parametrize(("frame", "k", "m"), [(b"", 8, 2), (b"x", 0, 2), (b"x", 8, -1)])
def test_encode_refuses_what_it_cannot_protect(frame: bytes, k: int, m: int) -> None:
    with pytest.raises(ValueError):
        encode(frame, k, m)
