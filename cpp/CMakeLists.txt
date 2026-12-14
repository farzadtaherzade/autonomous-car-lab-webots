cmake_minimum_required(VERSION 3.28)
project(autonomous_car_lab_cpp LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(LAB_BUILD_TESTS "Build C++ parity tests" OFF)
option(LAB_BUILD_TOOLS "Build C++ versions of the core tools" OFF)
option(LAB_BUILD_RUN_REPORT "Build the stdlib-only run_report tool" OFF)
option(LAB_BUILD_YOLO "Build the ONNX/OpenCV DNN YOLO path" OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(WebotsController)
include(FetchContent)

# Prefer vcpkg packages when a toolchain is supplied; otherwise fetch the two
# small header-only dependencies. OpenCV is only needed for YOLO/tools.
find_package(Eigen3 CONFIG QUIET)
find_package(nlohmann_json CONFIG QUIET)

set(LAB_EIGEN_INCLUDE "")
set(LAB_EIGEN_TARGET "")
if(Eigen3_FOUND)
  set(LAB_EIGEN_TARGET Eigen3::Eigen)
else()
  FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://github.com/eigenteam/eigen-git-mirror.git
    GIT_TAG 3.3.7
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(eigen)
  set(LAB_EIGEN_INCLUDE "${eigen_SOURCE_DIR}")
endif()

if(NOT nlohmann_json_FOUND)
  FetchContent_Declare(
    json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.12.0
    GIT_SHALLOW TRUE)
  FetchContent_MakeAvailable(json)
endif()

if(LAB_BUILD_TOOLS)
  find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgproc imgcodecs highgui dnn)
  set(LAB_OPENCV_INCLUDE_DIRS ${OpenCV_INCLUDE_DIRS})
  set(LAB_OPENCV_LIBS ${OpenCV_LIBS})
endif()

if(LAB_BUILD_YOLO)
  # ONNX Runtime is the inference backend. Its C API links cleanly from
  # MinGW; the official Windows OpenCV build does not (MSVC-mangled symbols),
  # so the YOLO path deliberately has no OpenCV dependency.
  find_path(LAB_ORT_INCLUDE_DIR onnxruntime_c_api.h
    HINTS "$ENV{ONNXRUNTIME_DIR}/include"
          "${CMAKE_SOURCE_DIR}/../build_tools/onnxruntime-win-x64-1.19.2/include"
          "C:/tools/onnxruntime/include" "C:/onnxruntime/include"
          "/usr/local/include/onnxruntime")
  find_library(LAB_ORT_LIB onnxruntime
    HINTS "$ENV{ONNXRUNTIME_DIR}/lib"
          "${CMAKE_SOURCE_DIR}/../build_tools/onnxruntime-win-x64-1.19.2/lib"
          "C:/tools/onnxruntime/lib" "C:/onnxruntime/lib" "/usr/local/lib")
  if(NOT LAB_ORT_INCLUDE_DIR OR NOT LAB_ORT_LIB)
    message(FATAL_ERROR
      "ONNX Runtime not found (needed for LAB_BUILD_YOLO=ON). Download the "
      "official Windows package from microsoft/onnxruntime releases, put it "
      "under build_tools/, set ONNXRUNTIME_DIR, or build with "
      "-DLAB_BUILD_YOLO=OFF.")
  endif()
  set(LAB_HAS_ONNXRUNTIME TRUE)
  message(STATUS "ONNX Runtime found: ${LAB_ORT_LIB}")
  option(LAB_YOLO_DEBUG "Print ORT backend diagnostics to stderr" OFF)
  # The ORT header spells the calling convention as MSVC's _stdcall; MinGW
  # GCC wants __stdcall. This define must reach every TU that includes it.
  set(LAB_ORT_COMPILE_DEFS "LAB_HAS_ONNXRUNTIME=1" "_stdcall=__stdcall")
endif()

set(LAB_CORE_SOURCES
  src/config.cpp
  src/camera_enhance.cpp
  src/params.cpp
  src/track.cpp
  src/birdseye.cpp
  src/segmentation.cpp
  src/fit.cpp
  src/perception.cpp
  src/control.cpp
  src/calibration.cpp
  src/logger.cpp
  src/report.cpp
  src/hud.cpp
  src/webots_iface.cpp)

add_executable(line_follower_cpp
  app/line_follower_main.cpp
  ${LAB_CORE_SOURCES})

target_include_directories(line_follower_cpp PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${WEBOTS_INCLUDE_DIRS}
  ${LAB_EIGEN_INCLUDE})

target_link_libraries(line_follower_cpp PRIVATE
  webots_controller ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json)

if(LAB_BUILD_YOLO)
  add_executable(yolo_parity tests/yolo_parity_main.cpp
    src/config.cpp src/camera_enhance.cpp src/params.cpp src/track.cpp src/birdseye.cpp
    src/segmentation.cpp src/fit.cpp src/perception.cpp src/control.cpp
    src/calibration.cpp src/logger.cpp src/report.cpp
    src/yolo.cpp src/yolo_perception.cpp)
  target_include_directories(yolo_parity PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${WEBOTS_INCLUDE_DIRS}
    ${LAB_ORT_INCLUDE_DIR} ${LAB_EIGEN_INCLUDE})
  target_link_libraries(yolo_parity PRIVATE
    ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json ${LAB_ORT_LIB})
  target_compile_definitions(yolo_parity PRIVATE LAB_ENABLE_YOLO=1 ${LAB_ORT_COMPILE_DEFS})
  if(LAB_YOLO_DEBUG)
    target_compile_definitions(yolo_parity PRIVATE LAB_YOLO_DEBUG=1)
    target_compile_definitions(line_follower_cpp PRIVATE LAB_YOLO_DEBUG=1)
  endif()

  target_sources(line_follower_cpp PRIVATE src/yolo.cpp src/yolo_perception.cpp)
  target_compile_definitions(line_follower_cpp PRIVATE LAB_ENABLE_YOLO=1 ${LAB_ORT_COMPILE_DEFS})
  target_include_directories(line_follower_cpp PRIVATE ${LAB_ORT_INCLUDE_DIR})
  target_link_libraries(line_follower_cpp PRIVATE ${LAB_ORT_LIB})
endif()

set(LAB_CONTROLLER_DIR "${CMAKE_SOURCE_DIR}/../controllers/line_follower_cpp")
file(MAKE_DIRECTORY "${LAB_CONTROLLER_DIR}")
set_target_properties(line_follower_cpp PROPERTIES
  ENABLE_EXPORTS OFF
  WINDOWS_EXPORT_ALL_SYMBOLS OFF
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
add_custom_command(TARGET line_follower_cpp POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          $<TARGET_FILE:line_follower_cpp>
          "${LAB_CONTROLLER_DIR}/line_follower_cpp.exe")

if(LAB_BUILD_TESTS)
  enable_testing()
  add_executable(test_perception tests/test_perception.cpp
    src/config.cpp src/camera_enhance.cpp src/params.cpp src/track.cpp src/birdseye.cpp
    src/segmentation.cpp src/fit.cpp src/perception.cpp src/control.cpp
    src/calibration.cpp src/logger.cpp src/report.cpp)
  target_include_directories(test_perception PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${WEBOTS_INCLUDE_DIRS}
    ${LAB_EIGEN_INCLUDE})
  target_link_libraries(test_perception PRIVATE
    ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json)
  add_test(NAME perception COMMAND test_perception
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures)
endif()

if(LAB_BUILD_RUN_REPORT)
  add_executable(run_report app/tools/run_report.cpp
    src/config.cpp src/camera_enhance.cpp src/params.cpp src/track.cpp src/birdseye.cpp
    src/segmentation.cpp src/fit.cpp src/perception.cpp src/control.cpp
    src/calibration.cpp src/logger.cpp src/report.cpp)
  target_include_directories(run_report PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include ${WEBOTS_INCLUDE_DIRS}
    ${LAB_EIGEN_INCLUDE})
  target_link_libraries(run_report PRIVATE
    ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json)
endif()

if(LAB_BUILD_TOOLS)
  foreach(tool build_world verify_perception demo_line_detection run_report)
    add_executable(${tool} app/tools/${tool}.cpp ${LAB_CORE_SOURCES})
    target_include_directories(${tool} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${WEBOTS_INCLUDE_DIRS} ${LAB_OPENCV_INCLUDE_DIRS})
    target_link_libraries(${tool} PRIVATE
      webots_controller ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json ${LAB_OPENCV_LIBS})
  endforeach()
endif()
