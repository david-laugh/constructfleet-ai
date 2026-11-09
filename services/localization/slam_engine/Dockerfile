# Dogistics — SLAM engine (stella_vslam, monocular, headless)
#
# Builds stella_vslam at a pinned commit and `dogistics_slam_server`, a small headless TCP server that
# accepts JPEG frames and streams back only what stella_vslam itself reports (tracking state, camera
# pose, keyframes, landmarks = 3D map points, loop edges). No Pangolin / X11 / socket.io / Node.js.
# Visualisation is done in the browser by the Python bridge (localization.slam), see README §14.
#
# Build (from the repository root):
#   docker build -t dogistics-slam-engine services/localization/slam_engine
# Run (host Python bridge connects to 127.0.0.1:7100):
#   docker run --rm -p 127.0.0.1:7100:7100 dogistics-slam-engine
#
# Licenses: stella_vslam BSD-2-Clause (+ BSD-3 parts derived from OpenVSLAM, see /opt/licenses),
# g2o BSD (core), FBoW BSD-3, Eigen MPL2, OpenCV Apache-2 (Ubuntu package), yaml-cpp MIT.

FROM ubuntu:22.04 AS build
ENV DEBIAN_FRONTEND=noninteractive DEBCONF_NOWARNINGS=yes
RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends \
      build-essential pkg-config cmake git wget ca-certificates \
      libsuitesparse-dev libyaml-cpp-dev libsqlite3-dev sqlite3 \
      libopencv-dev \
    && rm -rf /var/lib/apt/lists/*

ARG NUM_THREADS=8
ARG PREFIX=/usr/local

# Eigen 3.3.7 (same version as the upstream stella_vslam Dockerfiles)
WORKDIR /tmp
RUN wget -q https://gitlab.com/libeigen/eigen/-/archive/3.3.7/eigen-3.3.7.tar.bz2 \
    && tar xf eigen-3.3.7.tar.bz2 && cd eigen-3.3.7 && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=${PREFIX} .. >/dev/null \
    && make install >/dev/null && cd /tmp && rm -rf /tmp/*

# g2o (same commit as upstream)
RUN git clone -q https://github.com/RainerKuemmerle/g2o.git && cd g2o && git checkout -q 20230223_git \
    && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=${PREFIX} -DBUILD_SHARED_LIBS=ON \
       -DBUILD_UNITTESTS=OFF -DG2O_USE_CHOLMOD=OFF -DG2O_USE_CSPARSE=ON -DG2O_USE_OPENGL=OFF \
       -DG2O_USE_OPENMP=OFF -DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF -DG2O_BUILD_LINKED_APPS=OFF .. \
    && make -j${NUM_THREADS} && make install && cd /tmp && rm -rf /tmp/*

# g2oConfig.cmake calls find_dependency(OpenGL) even with G2O_USE_OPENGL=OFF (upstream installs libglew-dev too)
RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends libglew-dev && rm -rf /var/lib/apt/lists/*

# stella_vslam (pinned: main @ 2026-08-26)
ARG STELLA_COMMIT=e445b5452535e781fdf6777ec33a06f5f8f5e416
RUN git clone -q https://github.com/stella-cv/stella_vslam.git /opt/stella_vslam_src \
    && cd /opt/stella_vslam_src && git checkout -q ${STELLA_COMMIT} \
    && git submodule update -q --init --recursive \
    && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=${PREFIX} -DBUILD_TESTS=OFF .. \
    && make -j${NUM_THREADS} && make install \
    && mkdir -p /opt/licenses && cp ../LICENSE* /opt/licenses/ \
    && echo "${STELLA_COMMIT}" > /opt/licenses/STELLA_COMMIT

# ORB vocabulary (FBoW format, from stella-cv/FBoW_orb_vocab)
RUN mkdir -p /opt/vocab && wget -q -O /opt/vocab/orb_vocab.fbow \
    https://github.com/stella-cv/FBoW_orb_vocab/raw/main/orb_vocab.fbow

# dogistics_slam_server
COPY CMakeLists.txt /opt/server/
COPY src/ /opt/server/src/
RUN cd /opt/server && mkdir build && cd build && cmake -DCMAKE_BUILD_TYPE=Release .. \
    && make -j${NUM_THREADS} && cp dogistics_slam_server ${PREFIX}/bin/

# ---------------------------------------------------------------------------
FROM ubuntu:22.04 AS runtime
ENV DEBIAN_FRONTEND=noninteractive DEBCONF_NOWARNINGS=yes
RUN apt-get update -qq && apt-get install -y -qq --no-install-recommends \
      libcxsparse3 libyaml-cpp0.7 libsqlite3-0 libgomp1 \
      libopencv-core4.5d libopencv-imgproc4.5d libopencv-imgcodecs4.5d libopencv-features2d4.5d \
      libopencv-calib3d4.5d libopencv-video4.5d libopencv-contrib4.5d \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /usr/local/lib/ /usr/local/lib/
COPY --from=build /usr/local/bin/dogistics_slam_server /usr/local/bin/
COPY --from=build /opt/vocab/ /opt/vocab/
COPY --from=build /opt/licenses/ /opt/licenses/
# fail the build if any shared library is missing in the slim runtime
RUN ldconfig && ! (ldd /usr/local/bin/dogistics_slam_server | grep "not found")
LABEL org.opencontainers.image.title="dogistics-slam-engine" \
      org.opencontainers.image.description="stella_vslam monocular headless TCP engine for Dogistics localization" \
      org.opencontainers.image.licenses="BSD-2-Clause"
EXPOSE 7100
ENTRYPOINT ["dogistics_slam_server"]
CMD ["--port", "7100", "--vocab", "/opt/vocab/orb_vocab.fbow"]
