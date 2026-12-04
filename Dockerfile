# TigerVSLAM runtime image
#
# Build:
#   docker build -t tiger-vslam .
#
# Headless run (mount the dataset read-only):
#   docker run --rm -v /path/to/MH_01_easy:/data/MH_01_easy:ro \
#     tiger-vslam --euroc-dir /data/MH_01_easy/mav0 \
#     --output /tmp/mh01 --image-mode rectified --stereo-cycle --no-gui
#
# GUI run on a Linux host (X11 socket forwarding):
#   xhost +local:docker
#   docker run --rm -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
#     -v /path/to/MH_01_easy:/data/MH_01_easy:ro \
#     tiger-vslam --euroc-dir /data/MH_01_easy/mav0 \
#     --output /tmp/mh01 --image-mode rectified --stereo-cycle --gui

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

# FBoW 0.0.1 (MIT) provides the loop-closure vocabulary backend.
# Use the OpenVSLAM-Community fork, which exports the fbow::fbow CMake target
# expected by TigerVSLAM; the upstream repository does not.
ENV FBOW_COMMIT=c6e3c29e3332a0b0834021797e2aa4e8eb66a3c1
RUN git init -q /tmp/fbow \
    && cd /tmp/fbow \
    && git remote add origin https://github.com/OpenVSLAM-Community/FBoW.git \
    && git fetch -q --depth 1 origin "${FBOW_COMMIT}" \
    && git checkout -q FETCH_HEAD \
    && cmake -S . -B build \
         -DCMAKE_BUILD_TYPE=Release \
         -DCMAKE_INSTALL_PREFIX=/usr/local \
         -DBUILD_UTILS=OFF \
         -DBUILD_SHARED_LIBS=ON \
    && cmake --build build -j"$(nproc)" \
    && cmake --install build \
    && cd / \
    && rm -rf /tmp/fbow

WORKDIR /opt/tiger_vslam
COPY . .

RUN cmake -S . -B build \
      -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_TESTING=OFF \
      -DVSLAM_ENABLE_ROS=OFF \
      -DVSLAM_ENABLE_LEGACY=OFF \
      -DVSLAM_ENABLE_QT_GUI=ON \
    && cmake --build build --target tiger_vslam -j"$(nproc)"

ENV VSLAM_LOOP_VOCABULARY=/opt/tiger_vslam/data/vocabulary/orb_vocab.fbow
ENV XDG_RUNTIME_DIR=/tmp/runtime-root
RUN mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root
WORKDIR /opt/tiger_vslam/build

ENTRYPOINT ["/opt/tiger_vslam/build/extras/tiger_vslam"]
CMD ["--help"]
