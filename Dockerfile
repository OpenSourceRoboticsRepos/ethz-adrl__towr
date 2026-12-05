# Replication Dockerfile for TOWR (Winkler et al., "Gait and Trajectory Optimization
# for Legged Systems Through Phase-Based End-Effector Parameterization", RA-L 2018).
#
# Builds the pure-CMake core library (towr/) against ifopt 2.0.7 + IPOPT 3.11.9 (MUMPS)
# on Ubuntu 20.04, plus the upstream hopper example, the upstream gtest unit tests and
# a headless multi-robot demo (docker/towr_demo.cc). The ROS/rviz wrapper (towr_ros/)
# is not built (it needs an interactive xterm keyboard UI and rviz).
#
# Usage (from the repo root):
#   docker build --progress=plain -t osrr/ethz-adrl__towr:demo .
#   docker run --rm --name osrr_towr osrr/ethz-adrl__towr:demo
# Ends with "[demo] OVERALL RESULT: PASS|FAIL". CPU only, no data needed.
FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates pkg-config \
      libeigen3-dev coinor-libipopt-dev libgtest-dev \
    && rm -rf /var/lib/apt/lists/*

# ifopt (NLP modelling layer + IPOPT interface); 2.0.7 is the release contemporary with towr 1.x
RUN git clone --depth 1 -b 2.0.7 https://github.com/ethz-adrl/ifopt.git /opt/ifopt \
    && cmake -S /opt/ifopt -B /opt/ifopt/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/ifopt/build -j"$(nproc)" && cmake --install /opt/ifopt/build \
    && ldconfig

COPY towr /opt/towr_src/towr
COPY docker /opt/towr_src/docker

# Upstream library, example and tests (unmodified CMakeLists), then install
RUN cmake -S /opt/towr_src/towr -B /opt/towr_build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/towr_build -j"$(nproc)" \
    && cmake --install /opt/towr_build && ldconfig

# Replication demo, built against the installed towr::towr package via find_package
RUN cmake -S /opt/towr_src/docker -B /opt/demo_build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /opt/demo_build && cp /opt/demo_build/towr-demo /opt/towr_build/towr-demo

CMD ["/opt/towr_src/docker/run_demo.sh"]
