# syntax=docker/dockerfile:1
#
# Multi-stage, multi-architecture image for robot_mission_link.
#
#   docker build -t robot_mission_link .                              # native arch
#   docker build --build-arg RUN_TESTS=true -t robot_mission_link .   # + full test suite
#   docker buildx build --platform linux/amd64,linux/arm64 -t robot_mission_link .
#
# The official ros:<distro> images are published for amd64 and arm64, and all
# code generation (protoc) runs inside the target-platform build stage, so the
# same Dockerfile produces native images for x86-64 PCs and ARM robot computers
# (Jetson, Raspberry Pi 5, ...).

ARG ROS_DISTRO=jazzy

# --- Stage 1: system + ROS dependencies (cached until a package.xml changes) --
FROM ros:${ROS_DISTRO}-ros-base AS deps
ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /ws

COPY mission_link_core/package.xml   src/robot_mission_link/mission_link_core/package.xml
COPY mission_link_server/package.xml src/robot_mission_link/mission_link_server/package.xml
COPY mission_link_bridge/package.xml src/robot_mission_link/mission_link_bridge/package.xml

RUN apt-get update \
 && rosdep update --rosdistro "${ROS_DISTRO}" \
 && rosdep install --from-paths src --ignore-src -y --rosdistro "${ROS_DISTRO}" \
 && apt-get install -y --no-install-recommends \
      "ros-${ROS_DISTRO}-rosbag2-storage-mcap" \
      "ros-${ROS_DISTRO}-novatel-oem7-msgs" \
 && rm -rf /var/lib/apt/lists/*

# --- Stage 2: build (and optionally test) -----------------------------------
FROM deps AS build
ARG BUILD_TYPE=Release
ARG RUN_TESTS=false
COPY . src/robot_mission_link
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
 && colcon build \
      --event-handlers console_cohesion+ \
      --cmake-args \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
        -DMISSION_LINK_WERROR=ON \
        -DBUILD_TESTING="$([[ "${RUN_TESTS}" == "true" ]] && echo ON || echo OFF)" \
 && if [[ "${RUN_TESTS}" == "true" ]]; then \
      source install/setup.bash \
      && colcon test --event-handlers console_cohesion+ \
      && colcon test-result --verbose; \
    fi

# --- Stage 3: runtime ---------------------------------------------------------
FROM deps AS runtime
ARG ROS_DISTRO
ENV ROS_DISTRO=${ROS_DISTRO}
COPY --from=build /ws/install /ws/install
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
 && useradd --create-home --uid 1000 --shell /bin/bash robot 2>/dev/null \
    || useradd --create-home --shell /bin/bash robot
USER robot
WORKDIR /home/robot

# Mission Planner server port.
EXPOSE 9750

ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "mission_link_bridge", "bridge.launch.py"]
