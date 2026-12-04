cmake_minimum_required(VERSION 3.22)
project(romujoco VERSION 1.0.0 LANGUAGES C CXX)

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
option(ROMUJOCO_BUILD_EXAMPLES "Build examples" OFF)
# LiDAR is enabled by default when its implementation becomes available.
foreach(feature NATIVE_VIEWER WEB_VIEWER CAMERA_CAPTURE MODEL_TOOLS)
  if(ROMUJOCO_BUILD_${feature})
    message(FATAL_ERROR "ROMUJOCO_BUILD_${feature} is not implemented yet")
  endif()
endforeach()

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
set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_STUDIO OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
set(MUJOCO_USE_FILAMENT OFF CACHE BOOL "" FORCE)
set(MUJOCO_WITH_USD OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/mujoco EXCLUDE_FROM_ALL)

add_library(romujoco SHARED src/simulation.cpp src/model.cpp src/joint.cpp src/actuator.cpp)
add_library(romujoco::romujoco ALIAS romujoco)
target_include_directories(romujoco PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(romujoco PUBLIC $<BUILD_INTERFACE:mujoco> $<INSTALL_INTERFACE:mujoco::mujoco>)
target_compile_options(romujoco PRIVATE -Wall -Wextra -Werror)
set_target_properties(romujoco PROPERTIES
  CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES
  INSTALL_RPATH "$ORIGIN")
target_link_options(romujoco PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
set_property(TARGET romujoco APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
set_target_properties(mujoco PROPERTIES INSTALL_RPATH "$ORIGIN")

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
install(FILES include/romujoco/simulation.hpp include/romujoco/view.hpp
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
  VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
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
  add_executable(minimal example/minimal.cpp)
  target_link_libraries(minimal PRIVATE romujoco::romujoco)
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(view_test tests/view_test.cpp)
  target_include_directories(view_test PRIVATE include)
  target_compile_options(view_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME view COMMAND view_test)
  add_executable(native_smoke tests/native_smoke.cpp)
  target_link_libraries(native_smoke PRIVATE mujoco)
  target_compile_options(native_smoke PRIVATE -Wall -Wextra -Werror)
  add_test(NAME native_smoke COMMAND native_smoke)
  add_executable(simulation_test tests/simulation_test.cpp)
  target_link_libraries(simulation_test PRIVATE romujoco::romujoco)
  target_compile_options(simulation_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME simulation COMMAND simulation_test
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml"
    "${CMAKE_CURRENT_BINARY_DIR}/simulation-test.mjb")
  add_executable(ownership_failure_test tests/ownership_failure_test.cpp)
  target_link_libraries(ownership_failure_test PRIVATE romujoco::romujoco)
  target_compile_options(ownership_failure_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME ownership_failure COMMAND ownership_failure_test)
  add_executable(loader_test tests/loader_test.cpp)
  target_link_libraries(loader_test PRIVATE romujoco::romujoco lodepng)
  target_compile_options(loader_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME loader COMMAND loader_test "${CMAKE_CURRENT_BINARY_DIR}/loader-fixtures")
  add_executable(state_test tests/state_test.cpp)
  target_link_libraries(state_test PRIVATE romujoco::romujoco)
  target_compile_options(state_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME state COMMAND state_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
  add_executable(model_test tests/model_test.cpp)
  target_link_libraries(model_test PRIVATE romujoco::romujoco)
  target_compile_options(model_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME model COMMAND model_test)
  add_executable(access_test tests/access_test.cpp)
  target_link_libraries(access_test PRIVATE romujoco::romujoco)
  target_compile_options(access_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME access COMMAND access_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/joint_actuator.xml")
  add_executable(observation_test tests/observation_test.cpp)
  target_link_libraries(observation_test PRIVATE romujoco::romujoco)
  target_compile_options(observation_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME observation COMMAND observation_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml")
  foreach(header simulation model view joint actuator sensor body site camera)
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_${header}.cpp"
      "#include <romujoco/${header}.hpp>\nint main() {}\n")
    add_executable(header_${header} "${CMAKE_CURRENT_BINARY_DIR}/header_${header}.cpp")
    target_link_libraries(header_${header} PRIVATE romujoco::romujoco)
    target_compile_options(header_${header} PRIVATE -Wall -Wextra -Werror)
  endforeach()
  if(ROMUJOCO_BUILD_EXAMPLES)
    add_test(NAME minimal COMMAND minimal "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
    add_test(NAME minimal_sensor COMMAND minimal "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml")
  endif()
endif()
