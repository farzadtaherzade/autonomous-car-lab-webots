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

if(LAB_BUILD_YOLO OR LAB_BUILD_TOOLS)
  find_package(OpenCV CONFIG REQUIRED COMPONENTS core imgproc imgcodecs highgui dnn)
endif()

set(LAB_CORE_SOURCES
  src/config.cpp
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
  target_sources(line_follower_cpp PRIVATE src/yolo.cpp)
  target_link_libraries(line_follower_cpp PRIVATE ${OpenCV_LIBS})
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
    src/config.cpp src/params.cpp src/track.cpp src/birdseye.cpp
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
    src/config.cpp src/params.cpp src/track.cpp src/birdseye.cpp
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
      ${CMAKE_CURRENT_SOURCE_DIR}/include ${WEBOTS_INCLUDE_DIRS})
    target_link_libraries(${tool} PRIVATE
      webots_controller ${LAB_EIGEN_TARGET} nlohmann_json::nlohmann_json ${OpenCV_LIBS})
  endforeach()
endif()
