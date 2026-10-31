# ips_ros2_bridge image: ROS 2 Jazzy + zenoh + protobuf, running the `bridge`
# executable of ips_ros2_bridge. The build context is the repository root
# (compose.yaml: context .), so every COPY path below is repo-relative:
#
#   docker compose build    # or: docker build -t ips_ros2_bridge:latest .
#
# Layout: /app/gen (protobuf Python modules from messages/), /app/ros2_ws
# (colcon workspace: ips_msgs, ips_ros2_bridge). PYTHONPATH holds /app/gen;
# entrypoint.sh sources ROS and /app/ros2_ws/install.

# ---------------------------------------------------------------------------
# deps: Python packages and the protobuf modules. Changes only when messages/
# or the pins below change.
# ---------------------------------------------------------------------------
FROM ubicoders/ros2:jazzy_uxrcedds_aarch64 AS deps

# The base image runs as `ubuntu` (uid 2002) and ships without pip.
USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pip \
 && rm -rf /var/lib/apt/lists/*

# The base image has Debian's python3-protobuf 4.21 (pulled in by
# ros-jazzy-gz-msgs-vendor). Install protobuf 5.29 into /usr/local first with
# --ignore-installed: it shadows the Debian copy on sys.path instead of pip
# deleting dpkg-owned files. The second call then finds protobuf satisfied.
# eclipse-zenoh 1.10.1 talks to the server's 1.9.0 router. grpcio-tools 1.71 is
# the last release on protobuf 5.x, so its bundled protoc emits code that the
# protobuf 5.29 runtime accepts. pytest is already a Debian package here.
RUN pip3 install --no-cache-dir --break-system-packages --ignore-installed \
        'protobuf==5.29.*' \
 && pip3 install --no-cache-dir --break-system-packages \
        eclipse-zenoh==1.10.1 \
        'protobuf==5.29.*' \
        'grpcio-tools==1.71.*' \
        pytest

WORKDIR /app

# Every .proto under messages/, include root messages/, so
# custom/CubePoses.proto -> /app/gen/custom/CubePoses_pb2.py (custom.CubePoses_pb2).
COPY messages/ /app/messages/
RUN mkdir -p /app/gen \
 && cd /app/messages \
 && find . -name '*.proto' -printf '%P\n' | sort \
  | xargs python3 -m grpc_tools.protoc -I . --python_out=/app/gen \
 && find /app/gen -name '*_pb2.py' | sort

# ---------------------------------------------------------------------------
# final: the colcon workspace (ips_msgs, ips_ros2_bridge) and the entrypoint.
# ---------------------------------------------------------------------------
FROM deps

COPY ros2_ws/src/ /app/ros2_ws/src/
RUN cd /app/ros2_ws \
 && source /opt/ros/jazzy/setup.bash \
 && colcon build --event-handlers console_cohesion+ \
 && rm -rf build log

COPY --chmod=0755 entrypoint.sh /app/entrypoint.sh

ENV PYTHONPATH=/app/gen \
    PYTHONUNBUFFERED=1

# Back to the base image's user, the same uid as the Jetson's login user, so
# DDS shared-memory segments are usable by ROS 2 processes on the host.
USER ubuntu
ENTRYPOINT ["/app/entrypoint.sh"]
CMD []
