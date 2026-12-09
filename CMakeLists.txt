cmake_minimum_required(VERSION 3.18)
project(lidar_cam_fusion LANGUAGES CXX CUDA)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CUDA_STANDARD 17)
set(CMAKE_CUDA_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Turing / A100 / Orin / Ada. Override per board: -DCMAKE_CUDA_ARCHITECTURES=87.
if(NOT CMAKE_CUDA_ARCHITECTURES)
    set(CMAKE_CUDA_ARCHITECTURES "75;80;86;87" CACHE STRING "CUDA architectures" FORCE)
endif()

option(BUILD_TESTS "Build the offline logic self-check" OFF)

add_compile_options(-Wall -Wextra)

find_package(Threads REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(Eigen3 QUIET)
find_package(nlohmann_json QUIET)
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs videoio highgui)
find_package(PCL QUIET COMPONENTS common io filters segmentation search)

# Dependencies may be missing a CMake package file even when the headers exist,
# so every fallback below keeps the build possible instead of stopping at a
# "package not found" that says nothing about the real state of the machine.
if(NOT Eigen3_FOUND)
    find_path(EIGEN3_INCLUDE_DIR NAMES Eigen/Core HINTS /usr/include/eigen3
                                                          /usr/local/include/eigen3)
    if(NOT EIGEN3_INCLUDE_DIR)
        message(FATAL_ERROR "Eigen3 not found. Install it: sudo apt install libeigen3-dev")
    endif()
    message(STATUS "Eigen3 package config missing, using headers at ${EIGEN3_INCLUDE_DIR}")
    add_library(Eigen3::Eigen INTERFACE IMPORTED)
    set_target_properties(Eigen3::Eigen PROPERTIES INTERFACE_INCLUDE_DIRECTORIES
                                                  "${EIGEN3_INCLUDE_DIR}")
endif()

if(NOT nlohmann_json_FOUND)
    # The single header is vendored, so this dependency never blocks a build.
    add_library(nlohmann_json_vendored INTERFACE)
    target_include_directories(nlohmann_json_vendored INTERFACE
        ${PROJECT_SOURCE_DIR}/third_party)
    add_library(nlohmann_json::nlohmann_json ALIAS nlohmann_json_vendored)
    message(STATUS "nlohmann_json package not found, using third_party/nlohmann/json.hpp")
endif()

if(NOT OpenCV_FOUND)
    message(FATAL_ERROR
        "OpenCV (core imgproc imgcodecs videoio highgui) not found. "
        "Install it: sudo apt install libopencv-dev")
endif()

if(NOT PCL_FOUND)
    message(FATAL_ERROR
        "PCL (common io filters segmentation search) not found. "
        "Install it: sudo apt install libpcl-dev")
endif()

# TensorRT is mandatory: the camera chain has no fallback detector, so a build
# without it could not honour a camera-enabled configuration.
if(NOT TENSORRT_ROOT AND DEFINED ENV{TENSORRT_ROOT})
    set(TENSORRT_ROOT $ENV{TENSORRT_ROOT})
endif()
file(GLOB TRT_OPTIONAL_DIRS /opt/TensorRT-* /usr/local/TensorRT-*)
set(TRT_HINTS ${TENSORRT_ROOT} ${TRT_OPTIONAL_DIRS} /usr /usr/local)

find_path(NVINFER_INCLUDE_DIR
    NAMES NvInfer.h
    HINTS ${TRT_HINTS}
    PATH_SUFFIXES include include/aarch64-linux-gnu)
find_library(NVINFER_LIBRARY
    NAMES nvinfer
    HINTS ${TRT_HINTS}
    PATH_SUFFIXES lib lib64 lib/x86_64-linux-gnu lib/aarch64-linux-gnu)

if(NOT NVINFER_LIBRARY)
    # TensorRT tarballs do not always ship the unversioned libnvinfer.so symlink,
    # so an extracted tar must work without a manual ln -s.
    foreach(_trt_hint IN LISTS TRT_HINTS)
        file(GLOB _trt_sonames "${_trt_hint}/lib/libnvinfer.so.*")
        if(_trt_sonames)
            list(GET _trt_sonames 0 NVINFER_LIBRARY)
            break()
        endif()
    endforeach()
endif()

if(NOT NVINFER_INCLUDE_DIR OR NOT NVINFER_LIBRARY)
    message(FATAL_ERROR
        "TensorRT not found. Install TensorRT >= 8.5 and pass -DTENSORRT_ROOT=/path/to/TensorRT")
endif()

# ---------------------------------------------------------------------------
# One target per business layer: the link graph mirrors the data flow, so an
# illegal dependency (e.g. lidar code reaching into the camera module) fails to
# link instead of hiding in a monolith.
# ---------------------------------------------------------------------------

add_library(lcf_common STATIC
    common/infrastructure/log.cpp
    common/infrastructure/metrics.cpp
    common/infrastructure/signal_handler.cpp
    common/infrastructure/time_util.cpp)
target_include_directories(lcf_common PUBLIC ${PROJECT_SOURCE_DIR})
target_link_libraries(lcf_common PUBLIC Threads::Threads nlohmann_json::nlohmann_json)

add_library(lcf_camera STATIC
    camera/config/camera_config.cpp
    camera/database/camera_frame.cpp
    camera/database/camera_result.cpp
    camera/device/camera_device.cpp
    camera/infer/camera_infer.cpp
    camera/infer/preprocess.cu
    camera/infer/yolo_engine.cpp
    camera/channel/camera_channel.cpp
    camera/manager/camera_manager.cpp
    camera/publish/camera_publisher.cpp)
target_include_directories(lcf_camera PUBLIC ${PROJECT_SOURCE_DIR} ${OpenCV_INCLUDE_DIRS})
# TensorRT and CUDA headers are third-party and self-deprecating: marking them
# SYSTEM keeps -Wall -Wextra focused on our own code.
target_include_directories(lcf_camera SYSTEM PUBLIC ${NVINFER_INCLUDE_DIR}
                                                    ${CUDAToolkit_INCLUDE_DIRS})
target_link_libraries(lcf_camera PUBLIC lcf_common ${OpenCV_LIBS} CUDA::cudart
                                         ${NVINFER_LIBRARY})

add_library(lcf_lidar STATIC
    lidar/config/lidar_config.cpp
    lidar/database/lidar_frame.cpp
    lidar/database/lidar_result.cpp
    lidar/device/lidar_device.cpp
    lidar/device/velodyne_decoder.cpp
    lidar/infer/cloud_processor.cpp
    lidar/infer/hungarian.cpp
    lidar/infer/lidar_infer.cpp
    lidar/infer/tracker.cpp
    lidar/channel/lidar_channel.cpp
    lidar/manager/lidar_manager.cpp
    lidar/publish/lidar_publisher.cpp)
target_include_directories(lcf_lidar PUBLIC ${PROJECT_SOURCE_DIR} ${PCL_INCLUDE_DIRS})
target_compile_definitions(lcf_lidar PUBLIC ${PCL_DEFINITIONS})
target_link_directories(lcf_lidar PUBLIC ${PCL_LIBRARY_DIRS})
target_link_libraries(lcf_lidar PUBLIC lcf_common ${PCL_LIBRARIES} Eigen3::Eigen)

add_library(lcf_fusion STATIC
    fusion/config/fusion_config.cpp
    fusion/database/fusion_types.cpp
    fusion/infer/fusion_infer.cpp
    fusion/infer/projection.cpp
    fusion/infer/alarm_filter.cpp
    fusion/channel/pair_channel.cpp
    fusion/manager/mode_controller.cpp
    fusion/manager/fusion_manager.cpp
    fusion/publish/alarm_publisher.cpp
    fusion/publish/visual_publisher.cpp)
target_link_libraries(lcf_fusion PUBLIC lcf_camera lcf_lidar)

add_executable(lidar_cam_fusion
    main.cpp
    app/app_config.cpp
    app/application.cpp)
target_link_libraries(lidar_cam_fusion PRIVATE lcf_fusion)

if(BUILD_TESTS)
    add_executable(logic_selftest tests/logic_selftest.cpp)
    target_link_libraries(logic_selftest PRIVATE lcf_common lcf_camera lcf_lidar lcf_fusion)
    enable_testing()
    add_test(NAME logic_selftest COMMAND logic_selftest)
endif()
