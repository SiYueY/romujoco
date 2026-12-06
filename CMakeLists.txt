cmake_minimum_required(VERSION 3.22)
project(romujoco VERSION 3.17.0 LANGUAGES C CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(ROMUJOCO_BUILD_NATIVE_VIEWER "Build Native Viewer" OFF)
option(ROMUJOCO_BUILD_WEB_VIEWER "Build Web Viewer" OFF)
option(ROMUJOCO_BUILD_CAMERA_CAPTURE "Build EGL Camera Capture" OFF)
option(ROMUJOCO_BUILD_MODEL_TOOLS "Build model CLI" OFF)
option(ROMUJOCO_BUILD_LIDAR "Build CPU LiDAR" ON)
option(ROMUJOCO_BUILD_EXAMPLES "Build examples" OFF)
set(ROMUJOCO_MENAGERIE_DIRECTORY "" CACHE PATH "Verified fixed Menagerie fixtures (test-only)")
set(ROMUJOCO_BCR_DIRECTORY "" CACHE PATH "Verified fixed BCR fixtures (test-only)")
set(ROMUJOCO_EBIM_DIRECTORY "" CACHE PATH "Verified fixed EBiM fixtures (test-only)")

find_package(Git REQUIRED)
execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco"
  OUTPUT_VARIABLE mujoco_commit OUTPUT_STRIP_TRAILING_WHITESPACE
  COMMAND_ERROR_IS_FATAL ANY)
if(NOT mujoco_commit STREQUAL "800a109a4bdd02cb60404d565db4ae16fb04a53b")
  message(FATAL_ERROR "RoMuJoCo requires the pinned MuJoCo 3.17.0 submodule")
endif()
if(TARGET mujoco OR TARGET mujoco::mujoco)
  message(FATAL_ERROR "RoMuJoCo source build requires its single pinned MuJoCo engine")
endif()
set(MUJOCO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_SIMULATE ${ROMUJOCO_BUILD_NATIVE_VIEWER} CACHE BOOL "" FORCE)
set(SIMULATE_BUILD_EXECUTABLE OFF CACHE BOOL "" FORCE)
set(MUJOCO_SIMULATE_USE_SYSTEM_GLFW ON CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_STUDIO OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
set(MUJOCO_USE_FILAMENT OFF CACHE BOOL "" FORCE)
set(MUJOCO_WITH_USD OFF CACHE BOOL "" FORCE)
if(ROMUJOCO_BUILD_NATIVE_VIEWER)
  find_package(Threads REQUIRED)
  find_package(glfw3 3.3 CONFIG REQUIRED)
endif()
add_subdirectory(third_party/mujoco EXCLUDE_FROM_ALL)

if(ROMUJOCO_BUILD_NATIVE_VIEWER OR ROMUJOCO_BUILD_CAMERA_CAPTURE OR ROMUJOCO_BUILD_WEB_VIEWER)
  set(ROMUJOCO_VIEWER_ENABLED ON)
  add_library(romujoco_viewer SHARED)
  add_library(romujoco::viewer ALIAS romujoco_viewer)
  set_target_properties(romujoco_viewer PROPERTIES EXPORT_NAME viewer
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES INSTALL_RPATH "$ORIGIN")
  target_compile_definitions(romujoco_viewer PRIVATE ROMUJOCO_VIEWER_BUILDING_LIBRARY)
  target_link_libraries(romujoco_viewer PUBLIC romujoco)
  if(ROMUJOCO_BUILD_NATIVE_VIEWER)
    target_sources(romujoco_viewer PRIVATE src/viewer/simulate.cpp)
    target_link_libraries(romujoco_viewer PRIVATE libmujoco_simulate glfw Threads::Threads)
    target_include_directories(romujoco_viewer SYSTEM PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/simulate")
    install(FILES include/romujoco/viewer/simulate.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco/viewer)
  endif()
  if(ROMUJOCO_BUILD_CAMERA_CAPTURE)
    find_package(Threads REQUIRED)
    find_package(OpenGL REQUIRED COMPONENTS EGL OpenGL)
    target_sources(romujoco_viewer PRIVATE src/viewer/camera_capture.cpp)
    target_link_libraries(romujoco_viewer PRIVATE OpenGL::EGL OpenGL::OpenGL Threads::Threads)
    install(FILES include/romujoco/viewer/camera_capture.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco/viewer)
  endif()
  if(ROMUJOCO_BUILD_WEB_VIEWER)
    find_package(Threads REQUIRED)
    include(cmake/usockets.cmake)
    romujoco_add_usockets(romujoco_usockets)
    include(cmake/prepare_web_assets.cmake)
    romujoco_prepare_web_assets("${CMAKE_CURRENT_BINARY_DIR}/web")
    target_sources(romujoco_viewer PRIVATE src/viewer/web.cpp
      third_party/mujoco/python/mujoco/experimental/studio/web/state_payload.cc)
    target_include_directories(romujoco_viewer SYSTEM PRIVATE third_party/uWebSockets/src third_party/uWebSockets/uSockets/src
      third_party/mujoco/python/mujoco/experimental/studio/web)
    target_compile_definitions(romujoco_viewer PRIVATE LIBUS_NO_SSL LIBUS_USE_EPOLL UWS_NO_ZLIB)
    target_link_libraries(romujoco_viewer PRIVATE romujoco_usockets Threads::Threads ${CMAKE_DL_LIBS})
    install(FILES include/romujoco/viewer/web.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco/viewer)
    install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/web/" DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/web)
    install(FILES third_party/uWebSockets/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME uWebSockets-LICENSE)
    install(FILES third_party/uWebSockets/uSockets/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME uSockets-LICENSE)
  endif()
  target_compile_options(romujoco_viewer PRIVATE -Wall -Wextra -Werror)
  target_link_options(romujoco_viewer PRIVATE "LINKER:--exclude-libs,ALL"
    "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
  set_property(TARGET romujoco_viewer APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
  install(TARGETS romujoco_viewer EXPORT romujocoTargets LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
else()
  set(ROMUJOCO_VIEWER_ENABLED OFF)
endif()

add_library(romujoco SHARED src/simulation.cpp src/model.cpp src/joint.cpp src/actuator.cpp src/stepper.cpp src/timing.cpp)
add_library(romujoco::romujoco ALIAS romujoco)
if(ROMUJOCO_BUILD_LIDAR)
  target_sources(romujoco PRIVATE src/lidar.cpp)
  install(FILES include/romujoco/lidar.hpp DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco)
endif()
target_include_directories(romujoco PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_definitions(romujoco PRIVATE ROMUJOCO_BUILDING_LIBRARY)
target_link_libraries(romujoco PUBLIC $<BUILD_INTERFACE:mujoco> $<INSTALL_INTERFACE:mujoco::mujoco>)
target_compile_options(romujoco PRIVATE -Wall -Wextra -Werror)
set_target_properties(romujoco PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES
  INSTALL_RPATH "$ORIGIN")
target_link_options(romujoco PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
set_property(TARGET romujoco APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
set_target_properties(mujoco PROPERTIES INSTALL_RPATH "$ORIGIN")

if(ROMUJOCO_BUILD_MODEL_TOOLS)
  add_executable(romujoco-model tools/model.cpp)
  target_link_libraries(romujoco-model PRIVATE romujoco::romujoco)
  target_compile_options(romujoco-model PRIVATE -Wall -Wextra -Werror)
  set_target_properties(romujoco-model PROPERTIES INSTALL_RPATH "$ORIGIN/../${CMAKE_INSTALL_LIBDIR}")
  install(TARGETS romujoco-model RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

# The upstream install config requires OpenGL even for headless consumers.
# Install the same engine and declare its imported metadata in our config.
# Resolve upstream's relative header list at its source directory.
get_target_property(mujoco_headers mujoco PUBLIC_HEADER)
list(TRANSFORM mujoco_headers PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/")
set_target_properties(mujoco PROPERTIES PUBLIC_HEADER "${mujoco_headers}")
install(TARGETS mujoco
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/mujoco)
install(TARGETS romujoco EXPORT romujocoTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(EXPORT romujocoTargets NAMESPACE romujoco::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco)
install(FILES include/romujoco/visibility.hpp include/romujoco/simulation.hpp include/romujoco/view.hpp
  include/romujoco/stepper.hpp
  include/romujoco/timing.hpp
  include/romujoco/model.hpp include/romujoco/joint.hpp include/romujoco/actuator.hpp
  include/romujoco/sensor.hpp include/romujoco/body.hpp include/romujoco/site.hpp include/romujoco/camera.hpp
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco)
get_target_property(romujoco_engine_definitions mujoco INTERFACE_COMPILE_DEFINITIONS)
if(NOT romujoco_engine_definitions)
  set(romujoco_engine_definitions "")
endif()
configure_package_config_file(cmake/romujocoConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfig.cmake"
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco
  PATH_VARS CMAKE_INSTALL_LIBDIR CMAKE_INSTALL_INCLUDEDIR)
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/romujocoConfigVersion.cmake"
  VERSION ${PROJECT_VERSION} COMPATIBILITY ExactVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfigVersion.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco)
install(FILES LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME romujoco-LICENSE)
install(FILES third_party/mujoco/LICENSE
  DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME mujoco-LICENSE)
include(FetchContent)
foreach(dependency lodepng tinyxml2 tinyobjloader ccd qhull miniz marchingcubecpp)
  FetchContent_GetProperties(${dependency} SOURCE_DIR dependency_source)
  if(dependency STREQUAL "tinyxml2")
    set(license_file LICENSE.txt)
  elseif(dependency STREQUAL "ccd")
    set(license_file BSD-LICENSE)
  elseif(dependency STREQUAL "qhull")
    set(license_file COPYING.txt)
  elseif(dependency STREQUAL "marchingcubecpp")
    set(license_file README.md)
  else()
    set(license_file LICENSE)
  endif()
  install(FILES "${dependency_source}/${license_file}"
    DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME "${dependency}-LICENSE")
endforeach()

if(ROMUJOCO_BUILD_EXAMPLES)
  if(ROMUJOCO_BUILD_CAMERA_CAPTURE)
    add_executable(camera_capture example/camera_capture.cpp)
    target_link_libraries(camera_capture PRIVATE romujoco::viewer)
    target_compile_options(camera_capture PRIVATE -Wall -Wextra -Werror)
  endif()
  if(ROMUJOCO_BUILD_LIDAR)
    add_executable(lidar example/lidar.cpp)
    target_link_libraries(lidar PRIVATE romujoco::romujoco)
    target_compile_options(lidar PRIVATE -Wall -Wextra -Werror)
  endif()
  if(ROMUJOCO_BUILD_WEB_VIEWER)
    add_executable(g1_web example/unitree_g1/web.cpp example/unitree_g1/controller.cpp)
    target_link_libraries(g1_web PRIVATE romujoco::viewer)
    target_compile_options(g1_web PRIVATE -Wall -Wextra -Werror)
  endif()
  if(ROMUJOCO_BUILD_NATIVE_VIEWER AND ROMUJOCO_BUILD_WEB_VIEWER)
    add_executable(multi_viewer example/multi_viewer.cpp example/unitree_g1/controller.cpp)
    target_link_libraries(multi_viewer PRIVATE romujoco::viewer)
    target_compile_options(multi_viewer PRIVATE -Wall -Wextra -Werror)
  endif()
  add_executable(minimal example/minimal.cpp)
  target_link_libraries(minimal PRIVATE romujoco::romujoco)
  add_executable(g1_simulation example/unitree_g1/simulation.cpp example/unitree_g1/controller.cpp)
  target_link_libraries(g1_simulation PRIVATE romujoco::romujoco)
  target_compile_options(g1_simulation PRIVATE -Wall -Wextra -Werror)
  add_executable(realtime example/realtime.cpp)
  target_link_libraries(realtime PRIVATE romujoco::romujoco)
  target_compile_options(realtime PRIVATE -Wall -Wextra -Werror)
  if(ROMUJOCO_BUILD_NATIVE_VIEWER)
    add_executable(g1_simulate example/unitree_g1/simulate.cpp example/unitree_g1/controller.cpp)
    target_link_libraries(g1_simulate PRIVATE romujoco::viewer)
    target_compile_options(g1_simulate PRIVATE -Wall -Wextra -Werror)
  endif()
endif()

include(CTest)
if(BUILD_TESTING)
  include(tests/register.cmake)
endif()


# Developer-only style check, never a build or runtime dependency.
find_program(ROMUJOCO_CLANG_FORMAT NAMES clang-format-14 clang-format)
if(ROMUJOCO_CLANG_FORMAT)
  file(GLOB_RECURSE romujoco_format_sources CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/tools/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/example/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/example/*.hpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp")
  add_custom_target(format-check
    COMMAND "${ROMUJOCO_CLANG_FORMAT}" --dry-run --Werror --style=file ${romujoco_format_sources}
    COMMENT "Check RoMuJoCo C++ formatting"
    VERBATIM)
endif()


# One public SDK archive per platform. Feature-cropped installs remain useful
# for source builds and tests, but do not expose a release packaging target.
if(ROMUJOCO_BUILD_NATIVE_VIEWER AND ROMUJOCO_BUILD_WEB_VIEWER
    AND ROMUJOCO_BUILD_CAMERA_CAPTURE AND ROMUJOCO_BUILD_LIDAR
    AND ROMUJOCO_BUILD_MODEL_TOOLS)
  set(CPACK_GENERATOR "TGZ")
  set(CPACK_PACKAGE_NAME "romujoco")
  set(CPACK_PACKAGE_VERSION "${PROJECT_VERSION}")
  string(TOLOWER "${CMAKE_SYSTEM_NAME}" romujoco_package_os)
  set(CPACK_PACKAGE_FILE_NAME "romujoco-${PROJECT_VERSION}-${romujoco_package_os}-${CMAKE_SYSTEM_PROCESSOR}")
  set(CPACK_PACKAGE_CHECKSUM SHA256)
  set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY ON)
  set(CPACK_ARCHIVE_COMPONENT_INSTALL OFF)
  set(CPACK_PACKAGE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/release")
  set(CPACK_VERBATIM_VARIABLES YES)
  include(CPack)
endif()
