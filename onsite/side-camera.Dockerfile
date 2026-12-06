ARG BASE_IMAGE=registry.cookcloud.ru/unitree_go1_hackathon/extra-humble-jetson-camera:v1.0.0
FROM ${BASE_IMAGE}
USER root
WORKDIR /src
COPY onsite/side-camera/ /src/side-camera/
RUN bash -c 'source /opt/ros/humble/install/setup.bash && \
    colcon build --base-paths /src/side-camera --merge-install --install-base /opt/side-camera \
      --packages-select paw_patrol_side_camera --cmake-args -DCMAKE_BUILD_TYPE=Release \
      -DOpenCV_DIR=/opt/opencv-4.1.1/lib/cmake/opencv4'
COPY --chmod=0755 onsite/side-camera/entrypoint.sh /side-camera-entrypoint
COPY onsite/task2_dds.sh /opt/task2-dds.sh
ENTRYPOINT ["/side-camera-entrypoint"]
CMD []
