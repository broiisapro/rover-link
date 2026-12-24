# Rover Link ROS 2 image: ROS 2 Jazzy with rmw_zenoh, GStreamer, the ROS
# workspace and the Rover Link configs.
#
# Base image is pinned by digest (pinned 2026-10-16):
#   multi-arch index digest: sha256:066420e07f60aa18262f2479981def87ebcfcec42eefb0c0c57c4a46098348ca
#   linux/arm64/v8 manifest: sha256:ec00a06df4f573a86e4336c4585940f7f614646ef22675ace1b3e14ee0a82cb3
FROM --platform=linux/arm64 ros:jazzy-ros-base-noble@sha256:ec00a06df4f573a86e4336c4585940f7f614646ef22675ace1b3e14ee0a82cb3

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# --- apt packages ----------------------------------------------------------
# The two Zenoh packages are pinned: the baseline profile is a copy of their
# stock configs, and results from different versions cannot be compared. The
# ROS repository keeps only its newest version, so this step fails once a newer
# one is out. docs/architecture.md says what to do then.
COPY docker/apt-packages.txt /opt/rl/apt-packages.txt
RUN apt-get update \
 && xargs -a /opt/rl/apt-packages.txt apt-get install -y --no-install-recommends \
 && rm -rf /var/lib/apt/lists/*

# --- container Python dependencies (system interpreter) --------------------
# uv pinned by tag and digest. The digest below is the multi-arch OCI index;
# the linux/arm64 manifest is
# sha256:0c5ad5d5fefaa496b053f5d8dbdff7b04824808948c9fb18fb7bfeadc8c8aa89.
COPY --from=ghcr.io/astral-sh/uv:0.11.26@sha256:3d868e555f8f1dbc324afa005066cd11e1053fc4743b9808ca8025283e65efa5 /uv /uvx /usr/local/bin/
COPY docker/requirements-ros.txt /opt/rl/requirements-ros.txt
RUN uv pip install --system --break-system-packages -r /opt/rl/requirements-ros.txt

# Record installed versions for the run metadata (all apt versions but the two
# Zenoh ones drift with ROS syncs, so they are recorded rather than pinned).
RUN dpkg -l > /opt/rl/dpkg.txt && uv pip list --system > /opt/rl/pip.txt

# --- ROS workspace ---------------------------------------------------------
COPY ros_ws/src /opt/rl/ros_ws/src
RUN source /opt/ros/jazzy/setup.bash \
 && cd /opt/rl/ros_ws \
 && colcon build --event-handlers console_cohesion+

# --- configs and scripts ---------------------------------------------------
COPY configs /opt/rl/configs
COPY docker/env.sh /opt/rl/env.sh
COPY docker/ros2-wrapper.sh /usr/local/bin/ros2
COPY docker/test-ros.sh /opt/rl/test-ros.sh
COPY docker/entrypoint.sh /opt/rl/entrypoint.sh
COPY docker/ready.py /opt/rl/ready.py
COPY docker/ready.sh /opt/rl/ready.sh
COPY docker/trace_player /opt/rl/trace_player
COPY docker/rl-trace-player.sh /usr/local/bin/rl-trace-player

RUN chmod +x /opt/rl/env.sh /usr/local/bin/ros2 /opt/rl/test-ros.sh /opt/rl/entrypoint.sh /opt/rl/ready.py /opt/rl/ready.sh \
    /usr/local/bin/rl-trace-player

ENV RMW_IMPLEMENTATION=rmw_zenoh_cpp \
    RL_CONFIG_DIR=/opt/rl/configs

ENTRYPOINT ["/opt/rl/entrypoint.sh"]
