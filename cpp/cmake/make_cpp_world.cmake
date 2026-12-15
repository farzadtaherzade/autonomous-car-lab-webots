# Generate a temporary world that selects the C++ controller.
# Usage: cmake [-DTRACK=s_curve] -P cpp/cmake/make_cpp_world.cmake
get_filename_component(PROJECT_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
if(NOT DEFINED TRACK)
  set(TRACK test_track)
endif()
if(NOT TRACK MATCHES "^(test_track|s_curve)$")
  message(FATAL_ERROR "TRACK must be test_track or s_curve")
endif()
set(SOURCE "${PROJECT_ROOT}/worlds/${TRACK}.wbt")
set(DEST "${PROJECT_ROOT}/worlds/${TRACK}_cpp.wbt")

file(READ "${SOURCE}" WORLD)
string(REPLACE "controller \"line_follower\"" "controller \"line_follower_cpp\"" WORLD "${WORLD}")
file(WRITE "${DEST}" "${WORLD}")
message(STATUS "Wrote ${DEST}")
