# Webots R2027a controller CMake glue.
set(WEBOTS_HOME "C:/Program Files/Webots" CACHE PATH "Webots installation root")
set(WEBOTS_INCLUDE_DIRS
  "${WEBOTS_HOME}/include/controller/cpp"
  "${WEBOTS_HOME}/include/controller/c")

if(NOT EXISTS "${WEBOTS_HOME}/lib/controller/${CMAKE_IMPORT_LIBRARY_PREFIX}CppController${CMAKE_IMPORT_LIBRARY_SUFFIX}" AND NOT EXISTS "${WEBOTS_HOME}/lib/controller/${CMAKE_SHARED_LIBRARY_PREFIX}CppController${CMAKE_SHARED_LIBRARY_SUFFIX}")
  message(FATAL_ERROR "Webots C++ controller library not found under ${WEBOTS_HOME}/lib/controller")
endif()

add_library(webots_controller INTERFACE)
target_include_directories(webots_controller INTERFACE ${WEBOTS_INCLUDE_DIRS})
target_link_directories(webots_controller INTERFACE "${WEBOTS_HOME}/lib/controller")
target_link_libraries(webots_controller INTERFACE CppController Controller)
target_compile_definitions(webots_controller INTERFACE _GLIBCXX_USE_CXX11_ABI=1)
