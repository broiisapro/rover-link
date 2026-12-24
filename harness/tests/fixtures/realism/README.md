# Recorded trajectory

`out_and_back_600m_seed42.csv` is the rover's own position while it drove
`out_and_back_600m` in the two-container stack on 24 December 2026, with
`RL_SEED=42`, the tuned profile and no impairment. It's the only drive with a
turn, and the longest. The image was built before the named drives existed; the
three files that add them were mounted into it.

The columns come from `/rl/rover/state` (`t_sent_ns`, `x`, `y`, `yaw`), recorded
with `ros2 bag` on the rover and thinned to one row every 0.5 s. Time zero is
the release of the drive. The drive opens with a stop, so that moment can't be
seen in the commands: it is the first moving command minus the length of the
stop for this seed.

The failsafe never engaged during the drive.

# Sample cells

`make_cells.py` writes result folders of trace and scenario cells for the tests
of the analysis, the gates and the report. Nothing in them was measured: when a
command arrives is a formula chosen by each test, so the right answers are known.
