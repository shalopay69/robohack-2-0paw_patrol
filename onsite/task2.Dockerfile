ARG BASE_IMAGE=go1-onsite-telemetry:latest
FROM ${BASE_IMAGE} AS runtime
USER root
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-numpy python3-pip ros-humble-rosbag2 ros-humble-rosbag2-storage-default-plugins \
      ros-humble-nav2-bringup ros-humble-nav2-theta-star-planner \
      ros-humble-nav2-navfn-planner ros-humble-dwb-core ros-humble-dwb-critics ros-humble-dwb-plugins \
      ros-humble-nav2-regulated-pure-pursuit-controller \
      ros-humble-slam-toolbox ros-humble-realsense2-camera \
      ros-humble-compressed-image-transport ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m pip install --no-deps --no-cache-dir --target /opt/task2-python \
       opencv-contrib-python-headless==4.10.0.84

FROM runtime AS lidar-build
ARG LDLIDAR_REF=bf668a89baf722a787dadc442860dcbf33a82f5a
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake curl python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p /src/ldlidar && \
    curl -fsSL --retry 3 "https://codeload.github.com/ldrobotSensorTeam/ldlidar_stl_ros2/tar.gz/${LDLIDAR_REF}" \
      | tar -xz --strip-components=1 -C /src/ldlidar
RUN bash -c 'source /opt/ros/humble/setup.sh && \
    colcon build --base-paths /src/ldlidar --merge-install --install-base /opt/ldlidar \
      --packages-select ldlidar_stl_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release'

FROM runtime
COPY --from=lidar-build /opt/ldlidar /opt/ldlidar
WORKDIR /opt/task2
COPY t4_node.py t4_odometry.py t5_aruco.py t5_goal.py t5_frontier.py t5_nav2.yaml \
     t5_navigate.xml t5_navigate_through.xml t5_explore.xml ./
COPY onsite/task2.launch.py onsite/task2_highlevel.py onsite/task2_contract.py onsite/task2_record.py ./onsite/
COPY onsite/task2_dds.sh /opt/task2-dds.sh
COPY --chmod=0755 onsite/task2_entrypoint.sh /task2-entrypoint
ENTRYPOINT ["/task2-entrypoint"]
CMD ["launch", "mode:=sensors"]
