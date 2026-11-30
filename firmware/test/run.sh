#!/usr/bin/env bash
# Host-side tests for the pure firmware logic. No ESP-IDF or hardware needed.
set -euo pipefail
cd "$(dirname "$0")"

CXX="${CXX:-g++}"
FLAGS=(-std=gnu++17 -O2 -Wall -Wextra -Werror)
mkdir -p build

build_and_run() {
    local name="$1"
    shift
    "$CXX" "${FLAGS[@]}" -o "build/$name" "$@" -I../main
    "./build/$name"
}

build_and_run test_sample_grid test_sample_grid.cpp
build_and_run test_fifo_count test_fifo_count.cpp
build_and_run test_imu_calibration test_imu_calibration.cpp ../main/imu/imu_calibration.cpp
build_and_run test_morse_decoder test_morse_decoder.cpp ../main/audio/morse_decoder.cpp
build_and_run test_sd_test_plan test_sd_test_plan.cpp
build_and_run test_sntp_packet test_sntp_packet.cpp ../main/sync/sntp_packet.cpp

echo "firmware host tests passed"
