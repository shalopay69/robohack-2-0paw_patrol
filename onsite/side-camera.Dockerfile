ARG BASE_IMAGE
FROM ${BASE_IMAGE}
USER root
ARG UNITREE_CAMERA_REF=ecd2058ba3f033af11c2d2a0306b44cc8d819332
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake curl libopencv-dev libudev-dev python3-colcon-common-extensions \
      ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p /opt/UnitreecameraSDK && \
    curl -fsSL --retry 3 "https://codeload.github.com/unitreerobotics/UnitreecameraSDK/tar.gz/${UNITREE_CAMERA_REF}" \
      | tar -xz --strip-components=1 -C /opt/UnitreecameraSDK
COPY onsite/side-camera/ /src/side-camera/
RUN bash -c 'source /opt/ros/humble/setup.sh && \
    colcon build --base-paths /src/side-camera --merge-install --install-base /opt/side-camera \
      --packages-select paw_patrol_side_camera --cmake-args -DCMAKE_BUILD_TYPE=Release'
COPY --chmod=0755 onsite/side-camera/entrypoint.sh /side-camera-entrypoint
COPY onsite/task2_dds.sh /opt/task2-dds.sh
ENTRYPOINT ["/side-camera-entrypoint"]
