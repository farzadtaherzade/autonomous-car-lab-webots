# Generate a temporary world that selects the C++ controller.
# Usage: cmake -P cpp/cmake/make_cpp_world.cmake
get_filename_component(PROJECT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(SOURCE "${PROJECT_ROOT}/worlds/test_track.wbt")
set(DEST "${PROJECT_ROOT}/worlds/test_track_cpp.wbt")

file(READ "${SOURCE}" WORLD)
string(REPLACE "controller \"line_follower\"" "controller \"line_follower_cpp\"" WORLD "${WORLD}")
file(WRITE "${DEST}" "${WORLD}")
message(STATUS "Wrote ${DEST}")
