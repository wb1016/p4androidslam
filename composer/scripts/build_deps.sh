#!/usr/bin/env bash
# Fetch and build the pinned C++ dependencies under composer/deps/.
#
# Eigen is header-only. OpenCV is built with only the modules p4-vio and
# p4-calib use; video decoding is done by the ffmpeg executable, so OpenCV's
# video I/O backend is not needed.
#
# Set P4VIO_SKIP_OPENCV=1 to install only Eigen and use a system OpenCV.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEPS="$ROOT/deps"
EIGEN_VERSION=3.4.0
OPENCV_VERSION=4.10.0

mkdir -p "$DEPS"
cd "$DEPS"

download() {
    local url="$1"
    local output="$2"
    if command -v curl >/dev/null 2>&1; then
        curl -L --fail --silent --show-error "$url" -o "$output"
    else
        wget -q "$url" -O "$output"
    fi
}

if [ ! -d "eigen-${EIGEN_VERSION}" ]; then
    echo "== Eigen ${EIGEN_VERSION}"
    download "https://gitlab.com/libeigen/eigen/-/archive/${EIGEN_VERSION}/eigen-${EIGEN_VERSION}.tar.gz" \
             "eigen-${EIGEN_VERSION}.tar.gz"
    tar xzf "eigen-${EIGEN_VERSION}.tar.gz"
fi

if [ "${P4VIO_SKIP_OPENCV:-0}" = "1" ]; then
    echo "== skipping OpenCV (P4VIO_SKIP_OPENCV=1)"
    exit 0
fi

if [ ! -d "opencv-install" ]; then
    if [ ! -d "opencv-${OPENCV_VERSION}" ]; then
        echo "== OpenCV ${OPENCV_VERSION}"
        download "https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz" \
                 "opencv-${OPENCV_VERSION}.tar.gz"
        tar xzf "opencv-${OPENCV_VERSION}.tar.gz"
    fi

    echo "== configure OpenCV"
    cmake -S "opencv-${OPENCV_VERSION}" -B opencv-build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$DEPS/opencv-install" \
        -DBUILD_LIST=core,imgproc,features2d,calib3d \
        -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_opencv_apps=OFF -DBUILD_JAVA=OFF -DBUILD_opencv_python3=OFF \
        -DBUILD_SHARED_LIBS=ON \
        -DWITH_FFMPEG=OFF -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_IPP=OFF \
        -DWITH_ITT=OFF -DWITH_OPENEXR=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF \
        -DWITH_OPENJPEG=OFF -DWITH_JASPER=OFF -DWITH_OPENCL=OFF

    echo "== build OpenCV"
    cmake --build opencv-build -j"$(nproc)"
    cmake --install opencv-build
fi

echo "== dependencies ready in $DEPS"
