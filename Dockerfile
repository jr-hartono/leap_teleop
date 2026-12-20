# syntax=docker/dockerfile:1.7
# Targets: leapd (Ultraleap service with the freeze fix) and demos (workspace with the demos)

ARG UBUNTU=ubuntu:24.04
ARG ROS=ros:jazzy

# Download the service package, from the Internet Archive since Ultraleap's apt repository is gone
FROM ${UBUNTU} AS ultraleap-deb
ADD --checksum=sha256:9d9162e4d133acf7f430c0e8127cc33c82da2cbb700f1ee04edeff5fab98e0e4 \
  https://web.archive.org/web/20260124060130id_/https://repo.ultraleap.com/apt/pool/main/u/ultraleap-hand-tracking-service/ultraleap-hand-tracking-service_5.17.1.0-a9f25232-1.0_amd64.deb \
  /ultraleap.deb

# Build the freeze fix in its own stage to keep gcc out of the leapd image
FROM ${UBUNTU} AS leapd-fix
RUN apt-get update && apt-get install -y --no-install-recommends gcc libc6-dev \
  && rm -rf /var/lib/apt/lists/*
COPY tools/leapd_fix/leapd_fix.c /src/
RUN gcc -O2 -Wall -shared -fPIC -o /leapd_fix.so /src/leapd_fix.c -ldl -lpthread

# Keep only the package manifests, so rosdep reruns only when they change
FROM ${UBUNTU} AS manifests
COPY . /src
RUN find /src -type f ! -name package.xml -delete

FROM ${UBUNTU} AS leapd

# Install the service, with adduser for the package's install scripts
RUN --mount=type=bind,from=ultraleap-deb,source=/ultraleap.deb,target=/tmp/ultraleap.deb \
  apt-get update \
  && apt-get install -y --no-install-recommends adduser \
  && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends /tmp/ultraleap.deb \
  && rm -rf /var/lib/apt/lists/*

# Load the freeze fix into the service
COPY --from=leapd-fix /leapd_fix.so /usr/local/lib/leapd_fix.so
ENV LIBTRACK_IS_SERVICE=1 \
  LD_PRELOAD=/usr/local/lib/leapd_fix.so

# Run the service in the foreground, stopped like the systemd unit does
STOPSIGNAL SIGINT
CMD ["/usr/bin/leapd"]

FROM ${ROS} AS demos
SHELL ["/bin/bash", "-c"]

# Copy the LeapC client library and its CMake config from the service for building leap_driver
COPY --from=leapd /usr/include/LeapC.h /usr/include/
COPY --from=leapd /usr/lib/ultraleap-hand-tracking-service/ /usr/lib/ultraleap-hand-tracking-service/
COPY --from=leapd /usr/lib/x86_64-linux-gnu/cmake/LeapSDK/ /usr/lib/x86_64-linux-gnu/cmake/LeapSDK/
RUN ln -s /usr/lib/ultraleap-hand-tracking-service/libLeapC.so.5 /usr/lib/x86_64-linux-gnu/libLeapC.so.5 \
  && ln -s /usr/lib/ultraleap-hand-tracking-service/libLeapC.so /usr/lib/x86_64-linux-gnu/libLeapC.so

# Install the rosdep dependencies
WORKDIR /ws
COPY --from=manifests /src src/leap_teleop
RUN apt-get update \
  && rosdep update --rosdistro "$ROS_DISTRO" \
  && rosdep install --from-paths src --ignore-src -y \
  && rm -rf /var/lib/apt/lists/*

# Copy the source code and build the workspace
COPY . src/leap_teleop
RUN source /opt/ros/$ROS_DISTRO/setup.bash && colcon build

# Source the workspace in the entrypoint and in interactive shells
COPY --chmod=755 <<'EOF' /ros_entrypoint.sh
#!/bin/bash
set -e
source /ws/install/setup.bash
exec "$@"
EOF
RUN echo "source /ws/install/setup.bash" >> ~/.bashrc

CMD ["bash"]
