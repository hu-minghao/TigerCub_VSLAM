# TigerVSLAM runtime image
#
# Build:
#   docker build -t tiger-vslam .
#
# Headless run (mount the dataset read-only):
#   mkdir -p results
#   docker run --rm -v /path/to/MH_01_easy:/data/MH_01_easy:ro \
#     -v "$PWD/results:/results" \
#     tiger-vslam --euroc-dir /data/MH_01_easy/mav0 \
#     --output /results/mh01 --image-mode rectified --stereo-cycle --no-gui

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git pkg-config ca-certificates \
      libeigen3-dev \
      libopencv-dev libopencv-contrib-dev libfreetype-dev libharfbuzz-dev \
      libceres-dev \
      libyaml-cpp-dev \
      qtbase5-dev \
      libgl1 libglx-mesa0 libxkbcommon-x11-0 \
      libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-render-util0 \
      libxcb-xinerama0 libxcb-xkb1 libsm6 libice6 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/tiger_vslam
ARG BUILD_JOBS=2
COPY scripts/install_fbow.sh scripts/install_fbow.sh
RUN CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS}" bash scripts/install_fbow.sh /usr/local \
    && ldconfig

COPY . .

RUN cmake -S . -B build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTING=OFF \
      -DVSLAM_ENABLE_ROS=OFF \
      -DVSLAM_ENABLE_LEGACY=OFF \
      -DVSLAM_ENABLE_QT_GUI=ON \
    && cmake --build build --target tiger_vslam -j"${BUILD_JOBS}"

ENV VSLAM_LOOP_VOCABULARY=/opt/tiger_vslam/data/vocabulary/orb_vocab.fbow
ENV XDG_RUNTIME_DIR=/tmp/runtime-root
RUN mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root
WORKDIR /opt/tiger_vslam/build

ENTRYPOINT ["/opt/tiger_vslam/build/extras/tiger_vslam"]
CMD ["--help"]
