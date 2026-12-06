FROM go1-onsite-telemetry:latest

ENV MUJOCO_GL=disable \
    OPENBLAS_NUM_THREADS=1 \
    PYTHONPATH=/opt/go1:/opt/go1/deps

COPY wheelhouse/ /tmp/gait-wheels/
RUN PYTHONPATH=/tmp/gait-wheels/pip-25.3-py3-none-any.whl \
        python3 -m pip --isolated --disable-pip-version-check install \
        --no-index --no-cache-dir --only-binary=:all: --ignore-installed --no-deps \
        --find-links=/tmp/gait-wheels --target=/opt/go1/deps \
        mujoco==3.3.7 absl-py etils glfw pyopengl fsspec importlib-resources typing-extensions zipp \
    && rm -rf /tmp/gait-wheels

COPY project/ /opt/go1/
WORKDIR /opt/go1
RUN sha256sum -c SHA256SUMS \
    && python3 -c 'from onsite.gait_driver import collision_model; collision_model("model")'

ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && exec python3 -m onsite.gait_driver \"$@\"", "--"]
