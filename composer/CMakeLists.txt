cmake_minimum_required(VERSION 3.16)
project(p4-vio LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Dependencies fetched by scripts/build_deps.sh are preferred, but a system
# OpenCV/Eigen installation works as well.
set(P4VIO_DEPS_DIR "${CMAKE_CURRENT_LIST_DIR}/deps" CACHE PATH
    "Directory containing Eigen and the optional OpenCV install")
if(EXISTS "${P4VIO_DEPS_DIR}/opencv-install/lib/cmake/opencv4")
    list(APPEND CMAKE_PREFIX_PATH "${P4VIO_DEPS_DIR}/opencv-install")
endif()

find_package(OpenCV REQUIRED)

if(NOT EIGEN3_INCLUDE_DIR)
    find_path(EIGEN3_INCLUDE_DIR Eigen/Core
        PATHS "${P4VIO_DEPS_DIR}/eigen-3.4.0" /usr/include/eigen3
        DOC "Eigen 3 headers")
endif()
if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen 3 not found; run scripts/build_deps.sh")
endif()

add_library(rvio2_core STATIC
    src/rvio2/System.cc
    src/rvio2/Ransac.cc
    src/rvio2/Tracker.cc
    src/rvio2/Updater.cc
    src/rvio2/Propagator.cc
    src/rvio2/InputBuffer.cc
    src/rvio2/Feature.cc
    src/rvio2/FeatureDetector.cc)
target_include_directories(rvio2_core PUBLIC
    src
    ${EIGEN3_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rvio2_core PUBLIC ${OpenCV_LIBS})

add_executable(p4-vio
    src/main.cpp
    src/io/session_io.cpp
    src/front/rvio_runner.cc
    src/front/video_time.cpp)
target_include_directories(p4-vio PRIVATE src)
target_link_libraries(p4-vio PRIVATE rvio2_core)
target_compile_options(p4-vio PRIVATE -Wall -Wextra)

add_executable(p4-calib src/tools/calibrate_camera.cc)
target_include_directories(p4-calib PRIVATE src)
target_link_libraries(p4-calib PRIVATE rvio2_core)
target_compile_options(p4-calib PRIVATE -Wall -Wextra)

include(CTest)
if(BUILD_TESTING)
    foreach(header_test
            static_init update_guard extrinsic_report calibration_pinning)
        add_executable(p4-vio-${header_test}-test
            tests/test_${header_test}.cpp)
        target_include_directories(p4-vio-${header_test}-test PRIVATE src)
        target_compile_options(p4-vio-${header_test}-test PRIVATE -Wall -Wextra)
        add_test(NAME p4-vio-${header_test}
                 COMMAND p4-vio-${header_test}-test)
    endforeach()

    add_executable(p4-vio-frame-anchor-test
        tests/test_frame_anchor.cpp
        src/front/video_time.cpp)
    target_include_directories(p4-vio-frame-anchor-test PRIVATE src)
    target_compile_options(p4-vio-frame-anchor-test PRIVATE -Wall -Wextra)
    add_test(NAME p4-vio-frame-anchor COMMAND p4-vio-frame-anchor-test)
endif()
