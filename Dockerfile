# ips_ros1_bridge image: ROS 1 Noetic + mavros + zenoh + protobuf, running the
# `bridge` script of the catkin package ips_ros1_bridge, or (compose services
# onboard / mavros) a roslaunch file of ips_mavros_link. The build context is the
# repository root (compose.yaml: context .), so every COPY path below is
# repo-relative:
#
#   docker compose build    # or: docker build -t ips_ros1_bridge:latest .
#
# Stage `deps`: Python deps and the protobuf modules generated from messages/.
# Final stage:  the catkin workspace (ips_msgs, ips_ros1_bridge, ips_mavros_link),
#               the entrypoint.

FROM ubicoders/ros1:noetic_mavros_aarch64 AS deps

USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pip \
 && rm -rf /var/lib/apt/lists/*

# Focal's pip (20.0) predates manylinux_2_28, the tag of the eclipse-zenoh wheel,
# so upgrade pip first. Every pin is the last line that still supports Python 3.8:
# eclipse-zenoh 1.5.1, grpcio-tools 1.70.0 (bundles protoc 29.x, so its generated
# code needs a protobuf 5.29+ runtime), protobuf 5.29.x, pytest 8.3.x.
# --only-binary: fail fast instead of compiling from source on the Jetson.
RUN python3 -m pip install --no-cache-dir --upgrade pip==24.3.1 \
 && python3 -m pip install --no-cache-dir --only-binary=:all: \
      eclipse-zenoh==1.5.1 \
      protobuf==5.29.6 \
      grpcio-tools==1.70.0 \
      pytest==8.3.5

# /app belongs to the image's runtime user (ubuntu), so the final stage can
# build the catkin workspace without root.
RUN install -d -o ubuntu -g ubuntu /app

# Every .proto under messages/, include root messages/:
# messages/custom/CubePoses.proto -> /app/gen/custom/CubePoses_pb2.py (custom.CubePoses_pb2).
# The __init__.py files make each directory a regular package, so nothing else
# on sys.path can shadow it.
COPY messages/ /app/messages/
RUN mkdir -p /app/gen \
 && find /app/messages -name '*.proto' -print0 \
    | xargs -0 python3 -m grpc_tools.protoc -I /app/messages --python_out=/app/gen \
 && find /app/gen -mindepth 1 -type d -exec touch {}/__init__.py \;

FROM deps

USER ubuntu
WORKDIR /app

# catkin_make builds every package under catkin_ws/src into the devel space:
# the ips_msgs Python classes; the ips_ros1_bridge package (catkin_python_setup)
# and its `bridge` script under devel/lib/ips_ros1_bridge (catkin_install_python),
# which is what `rosrun ips_ros1_bridge bridge` finds; likewise ips_mavros_link
# and its `ips_to_mavros` script. roslaunch finds ips_mavros_link/launch/*.launch
# in the source tree (ROS_PACKAGE_PATH from devel/setup.bash). mavros itself
# comes with the base image.
COPY --chown=ubuntu:ubuntu catkin_ws/src /app/catkin_ws/src
RUN source /opt/ros/noetic/setup.bash \
 && cd /app/catkin_ws \
 && catkin_make

COPY --chmod=755 entrypoint.sh /app/entrypoint.sh

# The protobuf modules; ips_msgs and the two Python packages come from the devel space
# that the entrypoint sources. Unbuffered: rospy writes its log to stdout
# without flushing, so without a TTY (`run -T`, `up -d`, `docker logs`) the
# lines would only show up at exit.
ENV PYTHONPATH=/app/gen \
    PYTHONUNBUFFERED=1

# compose.yaml sets the same entrypoint; repeating it here makes a plain
# `docker run ips_ros1_bridge:latest [--device ...]` behave the same way.
ENTRYPOINT ["/app/entrypoint.sh"]
