# Surgical Robot Testbed (IROS 2026) - headless replication image.
#
# Builds the Pixi "ros2" environment (ROS 2 Jazzy from RoboStack, locked by
# pixi.lock), the ROS-free rcm_solvers core with Python bindings, and the
# colcon workspace (messages, RCM controller, broadcaster, launchers, input
# devices). The default command runs docker/run_demo.sh: it starts the
# hardware-free mock UR5e (ros2_control GenericSystem), sends delta tip-pose
# commands to the joint RCM controller and checks that the tip follows them
# while the remote centre of motion (RCM) stays fixed.
#
# Build (at most 3 parallel jobs):
#   docker build --progress=plain -t osrr/nct-tso-robotics__surgical-robot-testbed:demo .
# Run (CPU only):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=9 \
#     --name osrr_srt osrr/nct-tso-robotics__surgical-robot-testbed:demo
# Interactive shell in the ROS environment:
#   docker run --rm -it --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     osrr/nct-tso-robotics__surgical-robot-testbed:demo pixi shell --locked -e ros2

FROM ghcr.io/prefix-dev/pixi:0.86.0-noble

RUN apt-get update \
 && apt-get install -y --no-install-recommends git ca-certificates \
 && rm -rf /var/lib/apt/lists/* \
 && useradd -m -s /bin/bash testbed \
 && mkdir -p /ws && chown testbed:testbed /ws

USER testbed
WORKDIR /ws
ENV TESTBED_BUILD_JOBS=3 \
    MAKEFLAGS=-j3 \
    CMAKE_BUILD_PARALLEL_LEVEL=3

COPY --chown=testbed:testbed pixi.toml pixi.lock sources.repos /ws/
COPY --chown=testbed:testbed tools /ws/tools
COPY --chown=testbed:testbed configs /ws/configs
COPY --chown=testbed:testbed src /ws/src

# Public companion repositories pinned in sources.repos.
RUN pixi exec --spec vcstool --spec pyyaml bash tools/fetch_sources.sh

RUN pixi install --locked -e ros2

# Builds rcm_solvers (core) first, then the colcon workspace.
RUN pixi run --locked -e ros2 build

COPY --chown=testbed:testbed docker /ws/docker

ENV ROS_DOMAIN_ID=9 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

CMD ["bash", "docker/run_demo.sh"]
