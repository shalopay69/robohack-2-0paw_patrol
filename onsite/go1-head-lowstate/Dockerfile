ARG BASE
FROM ${BASE} AS builder
USER root
COPY patch_protocol.py /tmp/patch_protocol.py
COPY test_lowstate_820.cpp /tmp/test_lowstate_820.cpp
RUN python3 /tmp/patch_protocol.py /opt/go1_ws/src/go1_driver/src/protocol.cpp
RUN g++ -std=c++17 -Wall -Wextra -Wpedantic -I/opt/go1_ws/src/go1_driver/include \
    /tmp/test_lowstate_820.cpp /opt/go1_ws/src/go1_driver/src/protocol.cpp -o /tmp/test-lowstate && \
    /tmp/test-lowstate
RUN bash -c 'source /opt/go1/setup.sh && \
    cmake -S /opt/go1_ws/src/go1_driver -B /tmp/go1-driver-build \
      -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON && \
    cmake --build /tmp/go1-driver-build --parallel 1 --target lowlevel_driver test_protocol test_safety && \
    (cd /tmp/go1-driver-build && ctest --output-on-failure)'

FROM ${BASE}
COPY --from=builder /tmp/go1-driver-build/lowlevel_driver /opt/go1_ws/install/lib/go1_driver/lowlevel_driver
