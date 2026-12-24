"""Seeded synthetic capacity traces in the Mahimahi format.

They let every test and the offline mode run without the network. They aren't
modelled on any real link: capacity takes random steps up and down a ladder of
rates, with an occasional outage.

Only ``random.Random.random`` and integer arithmetic are used. Python keeps
that generator's sequence the same across versions and machines, so the output
is identical everywhere and its SHA-256 can be pinned.
"""

from __future__ import annotations

import random

OPPORTUNITY_BITS = 1500 * 8
STEP_MS = 100
LADDER_KBIT = (400, 800, 1500, 2500, 4000, 6000, 9000)

P_MOVE = 0.15
P_OUTAGE = 0.004
OUTAGE_STEPS = (10, 40)


def generate(seed: int, duration_s: int, outages: bool) -> bytes:
    """One integer millisecond per line, one line per 1500-byte opportunity.

    The last line is always at ``duration_s``, because the last timestamp is
    also the period after which such a trace repeats.
    """
    rng = random.Random(seed)
    level = len(LADDER_KBIT) // 2
    outage_left = 0
    credit_bits = 0
    lines: list[int] = []
    for step in range(duration_s * 1000 // STEP_MS):
        if outages and outage_left == 0 and rng.random() < P_OUTAGE:
            low, high = OUTAGE_STEPS
            outage_left = low + int(rng.random() * (high - low + 1))
        if outage_left > 0:
            outage_left -= 1
            credit_bits = 0
            continue
        if rng.random() < P_MOVE:
            level += 1 if rng.random() < 0.5 else -1
            level = min(max(level, 0), len(LADDER_KBIT) - 1)
        for ms in range(step * STEP_MS, (step + 1) * STEP_MS):
            credit_bits += LADDER_KBIT[level]  # kbit/s is bits per millisecond
            while credit_bits >= OPPORTUNITY_BITS:
                credit_bits -= OPPORTUNITY_BITS
                lines.append(ms)
    lines.append(duration_s * 1000)
    return "".join(f"{ms}\n" for ms in lines).encode("ascii")
