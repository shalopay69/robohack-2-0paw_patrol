ARG BASE_IMAGE=go1-onsite-telemetry:latest
FROM ${BASE_IMAGE}
USER root
ARG SIMULATOR_REVISION=abce1d8afe39e72f5287318e0e538b1cdfd909a8
RUN apt-get update && apt-get install -y --no-install-recommends curl python3-pip \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p /opt/go1/model /opt/go1/onsite && \
    curl -fsSL --retry 3 "https://codeload.github.com/Urika000/go1-simulator-public/tar.gz/${SIMULATOR_REVISION}" \
      | tar -xz --strip-components=4 -C /opt/go1/model \
        "go1-simulator-public-${SIMULATOR_REVISION}/models/mujoco/unitree_go1" \
    && curl -fsSL --retry 3 \
      https://raw.githubusercontent.com/Urika000/free-dog-unitree-safety/v0.1.0-beta.3/examples/low_startup.py \
      -o /opt/go1/low_startup.py \
    && python3 -m pip install --no-deps --only-binary=:all: --no-cache-dir --target /opt/go1/deps \
      mujoco==3.3.7 absl-py etils glfw pyopengl fsspec importlib-resources typing-extensions zipp
ENV MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
WORKDIR /opt/go1
COPY t2_safety.py t3_policy.py t3_weights.npz LICENSE-WALK-THESE-WAYS ./
COPY onsite/gait_driver.py onsite/replay.py onsite/telemetry.py ./onsite/
COPY onsite/weights/actor-overlay.npz onsite/weights/SHA256SUMS onsite/weights/restore.py ./weights/
RUN (cd weights && sha256sum -c SHA256SUMS) && \
    python3 weights/restore.py t3_weights.npz weights/actor-overlay.npz onsite-gait.npz && \
    PYTHONPATH=/opt/go1/deps python3 -c 'from onsite.gait_driver import collision_model; collision_model("model")'
ENTRYPOINT ["/bin/bash", "-c", "source /opt/ros/humble/setup.bash && export PYTHONPATH=/opt/go1:/opt/go1/deps:$PYTHONPATH && exec python3 -m onsite.gait_driver \"$@\"", "--"]
