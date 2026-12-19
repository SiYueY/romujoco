cmake_minimum_required(VERSION 3.22)
project(romujoco VERSION 3.17.0 LANGUAGES C CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_CURRENT_SOURCE_DIR STREQUAL CMAKE_SOURCE_DIR)
  set(_romujoco_is_top_level ON)
else()
  set(_romujoco_is_top_level OFF)
endif()

option(ROMUJOCO_BUILD_VIEWER "Build romujoco::viewer (Simulate, Web Viewer, CameraCapture)" ON)
option(ROMUJOCO_BUILD_TOOLS "Build romujoco-model and romujoco-run tools" ${_romujoco_is_top_level})
option(ROMUJOCO_BUILD_TESTS "Build RoMuJoCo examples and tests" ${_romujoco_is_top_level})
option(ROMUJOCO_INSTALL "Generate install, notices, build-identity, and CPack rules" ${_romujoco_is_top_level})
option(BUILD_TESTING "Build tests" OFF)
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
if(ROMUJOCO_BUILD_VIEWER)
  set(MUJOCO_BUILD_SIMULATE ON CACHE BOOL "" FORCE)
  set(SIMULATE_BUILD_EXECUTABLE ON CACHE BOOL "" FORCE)
  set(MUJOCO_SIMULATE_USE_SYSTEM_GLFW ON CACHE BOOL "" FORCE)
else()
  set(MUJOCO_BUILD_SIMULATE OFF CACHE BOOL "" FORCE)
  set(SIMULATE_BUILD_EXECUTABLE OFF CACHE BOOL "" FORCE)
endif()
set(MUJOCO_BUILD_STUDIO OFF CACHE BOOL "" FORCE)
set(MUJOCO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MUJOCO_TEST_PYTHON_UTIL OFF CACHE BOOL "" FORCE)
set(MUJOCO_USE_FILAMENT OFF CACHE BOOL "" FORCE)
set(MUJOCO_WITH_USD OFF CACHE BOOL "" FORCE)
find_package(Threads REQUIRED)
if(ROMUJOCO_BUILD_VIEWER)
  find_package(glfw3 3.3 CONFIG REQUIRED)
  find_package(OpenGL REQUIRED COMPONENTS EGL OpenGL)
endif()
add_subdirectory(third_party/mujoco EXCLUDE_FROM_ALL)

# Preserve the native SDK's internal layout, independently of our own libraries.
set(mujoco_prefix third_party/mujoco)
set(mujoco_libdir "${mujoco_prefix}/lib")
set(mujoco_includedir "${mujoco_prefix}/include")
foreach(dir CMAKE_INSTALL_LIBDIR CMAKE_INSTALL_INCLUDEDIR CMAKE_INSTALL_BINDIR CMAKE_INSTALL_DATADIR)
  if(IS_ABSOLUTE "${${dir}}" OR "${${dir}}" MATCHES "(^|/)[.][.](/|$)")
    message(FATAL_ERROR "Portable SDK requires relative installation directories: ${dir}")
  endif()
endforeach()
file(RELATIVE_PATH engine_from_lib "/sdk/${CMAKE_INSTALL_LIBDIR}" "/sdk/${mujoco_libdir}")
file(RELATIVE_PATH engine_from_bin "/sdk/${CMAKE_INSTALL_BINDIR}" "/sdk/${mujoco_libdir}")
file(RELATIVE_PATH web_from_lib "/sdk/${CMAKE_INSTALL_LIBDIR}" "/sdk/${CMAKE_INSTALL_DATADIR}/romujoco/web")
file(RELATIVE_PATH plugins_from_bin "/sdk/${CMAKE_INSTALL_BINDIR}" "/sdk/${mujoco_prefix}/bin/mujoco_plugin")

add_library(romujoco SHARED src/simulation.cpp src/model.cpp src/joint.cpp
  src/actuator.cpp src/sensor.cpp src/body.cpp src/site.cpp src/camera.cpp src/stepper.cpp src/timing.cpp src/lidar.cpp)
add_library(romujoco::romujoco ALIAS romujoco)
target_compile_features(romujoco PUBLIC cxx_std_20)
target_include_directories(romujoco PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_definitions(romujoco PRIVATE ROMUJOCO_BUILDING_LIBRARY)
target_link_libraries(romujoco PUBLIC $<BUILD_INTERFACE:mujoco> $<INSTALL_INTERFACE:mujoco::mujoco>)
set_target_properties(romujoco PROPERTIES INSTALL_RPATH "$ORIGIN/${engine_from_lib}")

set(_romujoco_lib_targets romujoco)
if(ROMUJOCO_BUILD_VIEWER)
  include(cmake/usockets.cmake)
  romujoco_add_usockets(romujoco_usockets)
  include(cmake/prepare_web_assets.cmake)
  set(ROMUJOCO_WEB_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_DATADIR}/romujoco/web")
  romujoco_prepare_web_assets("${ROMUJOCO_WEB_DIRECTORY}")
  add_library(romujoco_viewer SHARED src/viewer/simulate_viewer.cpp src/viewer/camera_capture.cpp
    src/viewer/web_viewer.cpp third_party/mujoco/python/mujoco/experimental/studio/web/state_payload.cc)
  add_library(romujoco::viewer ALIAS romujoco_viewer)
  set_target_properties(romujoco_viewer PROPERTIES EXPORT_NAME viewer
    INSTALL_RPATH "$ORIGIN:$ORIGIN/${engine_from_lib}")
  target_compile_definitions(romujoco_viewer PRIVATE ROMUJOCO_VIEWER_BUILDING_LIBRARY
    LIBUS_NO_SSL LIBUS_USE_EPOLL UWS_NO_ZLIB
    ROMUJOCO_WEB_INSTALL_RELATIVE="${web_from_lib}")
  target_include_directories(romujoco_viewer SYSTEM PRIVATE
    third_party/mujoco/simulate third_party/uWebSockets/src third_party/uWebSockets/uSockets/src
    third_party/mujoco/python/mujoco/experimental/studio/web)
  target_include_directories(romujoco_viewer PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
  target_link_libraries(romujoco_viewer PUBLIC romujoco PRIVATE libmujoco_simulate glfw
    OpenGL::EGL OpenGL::OpenGL romujoco_usockets Threads::Threads ${CMAKE_DL_LIBS})
  target_link_options(romujoco_viewer PRIVATE "LINKER:--exclude-libs,ALL")
  list(APPEND _romujoco_lib_targets romujoco_viewer)
endif()
foreach(target IN LISTS _romujoco_lib_targets)
  set_target_properties(${target} PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION ${PROJECT_VERSION}
    CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN YES
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}")
  target_compile_options(${target} PRIVATE -Wall -Wextra)
  target_link_options(${target} PRIVATE "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
  set_property(TARGET ${target} APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/romujoco.map")
endforeach()
set_target_properties(mujoco PROPERTIES INSTALL_RPATH "$ORIGIN")
target_link_options(mujoco PRIVATE
  "LINKER:--exclude-libs,ALL"
  "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/mujoco.map")
set_property(TARGET mujoco APPEND PROPERTY LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/cmake/mujoco.map")

if(ROMUJOCO_BUILD_TOOLS)
  add_executable(romujoco-model tools/model.cpp)
  target_link_libraries(romujoco-model PRIVATE mujoco)
  target_include_directories(romujoco-model PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
  target_compile_options(romujoco-model PRIVATE -Wall -Wextra)
  target_compile_definitions(romujoco-model PRIVATE ROMUJOCO_PLUGIN_INSTALL_RELATIVE="${plugins_from_bin}")
  set_target_properties(romujoco-model PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_BINDIR}"
    INSTALL_RPATH "$ORIGIN/${engine_from_bin}")
  add_dependencies(romujoco-model actuator elasticity sdf_plugin sensor)
  if(ROMUJOCO_BUILD_VIEWER)
    file(RELATIVE_PATH own_lib_from_bin "/sdk/${CMAKE_INSTALL_BINDIR}" "/sdk/${CMAKE_INSTALL_LIBDIR}")
    add_executable(romujoco-run tools/run.cpp)
    target_include_directories(romujoco-run PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
    target_link_libraries(romujoco-run PRIVATE romujoco::viewer Threads::Threads)
    target_compile_options(romujoco-run PRIVATE -Wall -Wextra)
    target_compile_definitions(romujoco-run PRIVATE ROMUJOCO_PLUGIN_INSTALL_RELATIVE="${plugins_from_bin}")
    set_target_properties(romujoco-run PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_BINDIR}"
      INSTALL_RPATH "$ORIGIN/${own_lib_from_bin}:$ORIGIN/${engine_from_bin}")
    add_dependencies(romujoco-run actuator elasticity sdf_plugin sensor)
  endif()
endif()
if(ROMUJOCO_BUILD_VIEWER)
  set_target_properties(simulate PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${mujoco_prefix}/bin" INSTALL_RPATH "$ORIGIN/../lib")
endif()
if(ROMUJOCO_INSTALL)
  # Plugins and the official debugger are release payload, not test-only targets.
  set(_romujoco_runtime_deps actuator elasticity sdf_plugin sensor)
  if(ROMUJOCO_BUILD_VIEWER)
    list(APPEND _romujoco_runtime_deps simulate)
  endif()
  add_custom_target(mujoco_runtime ALL DEPENDS ${_romujoco_runtime_deps})
  foreach(plugin actuator elasticity sdf_plugin sensor)
    set_target_properties(${plugin} PROPERTIES INSTALL_RPATH "$ORIGIN/../../lib"
      LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${mujoco_prefix}/bin/mujoco_plugin")
  endforeach()
  if(ROMUJOCO_BUILD_TOOLS)
    install(TARGETS romujoco-model RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    if(ROMUJOCO_BUILD_VIEWER)
      install(TARGETS romujoco-run RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    endif()
  endif()
  if(ROMUJOCO_BUILD_VIEWER)
    install(TARGETS simulate RUNTIME DESTINATION ${mujoco_prefix}/bin)
    install(DIRECTORY "${ROMUJOCO_WEB_DIRECTORY}/" DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/web)
    install(FILES third_party/uWebSockets/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME uWebSockets-LICENSE)
    install(FILES third_party/uWebSockets/uSockets/LICENSE DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/licenses RENAME uSockets-LICENSE)
  endif()
  install(TARGETS actuator elasticity sdf_plugin sensor LIBRARY DESTINATION ${mujoco_prefix}/bin/mujoco_plugin)

  # The upstream install config requires OpenGL even for headless consumers.
  # Install the same engine and declare its imported metadata in our config.
  # Resolve upstream's relative header list at its source directory.
  get_target_property(mujoco_headers mujoco PUBLIC_HEADER)
  list(TRANSFORM mujoco_headers PREPEND "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/")
  set_target_properties(mujoco PROPERTIES PUBLIC_HEADER "${mujoco_headers}")
  install(TARGETS mujoco
    LIBRARY DESTINATION ${mujoco_libdir}
    PUBLIC_HEADER DESTINATION ${mujoco_includedir}/mujoco)
  install(TARGETS ${_romujoco_lib_targets} EXPORT romujocoTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
  install(EXPORT romujocoTargets NAMESPACE romujoco::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco)
  install(DIRECTORY include/romujoco/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/romujoco FILES_MATCHING PATTERN "*.hpp")
  get_target_property(romujoco_engine_definitions mujoco INTERFACE_COMPILE_DEFINITIONS)
  if(NOT romujoco_engine_definitions)
    set(romujoco_engine_definitions "")
  endif()
  configure_package_config_file(cmake/romujocoConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfig.cmake"
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco
    PATH_VARS mujoco_libdir mujoco_includedir)
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/romujocoConfigVersion.cmake"
    VERSION ${PROJECT_VERSION} COMPATIBILITY ExactVersion)
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/romujocoConfigVersion.cmake"
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/romujoco)
  install(FILES LICENSE README.md DESTINATION .)
  install(FILES docs/USAGE.md DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/docs)
  install(DIRECTORY example/quick_start DESTINATION ${CMAKE_INSTALL_DATADIR}/romujoco/examples)
  install(FILES third_party/mujoco/LICENSE
    DESTINATION ${mujoco_prefix})
  include(FetchContent)
  set(native_notices "Third-party notices for the bundled native MuJoCo build.\n")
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
    file(READ "${dependency_source}/${license_file}" license_text)
    string(APPEND native_notices "\n=== ${dependency} ===\n${license_text}\n")
  endforeach()
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/THIRD_PARTY_NOTICES" "${native_notices}")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/THIRD_PARTY_NOTICES" DESTINATION ${mujoco_prefix})
endif()

include(CTest)
if(ROMUJOCO_BUILD_TESTS AND BUILD_TESTING)
  include(example/CMakeLists.txt)
  include(tests/register.cmake)
elseif(_romujoco_is_top_level AND ROMUJOCO_BUILD_VIEWER)
  add_subdirectory(example EXCLUDE_FROM_ALL)
endif()

if(_romujoco_is_top_level)
  # Developer-only style check, never a build or runtime dependency.
  find_program(ROMUJOCO_CLANG_FORMAT NAMES clang-format-14 clang-format)
  if(ROMUJOCO_CLANG_FORMAT)
    file(GLOB_RECURSE romujoco_format_sources CONFIGURE_DEPENDS
      "${CMAKE_CURRENT_SOURCE_DIR}/include/*.hpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/src/*.hpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/tools/*.cpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/example/*.cpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/example/*.hpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.hpp"
      "${CMAKE_CURRENT_SOURCE_DIR}/tools/*.hpp")
    add_custom_target(format-check
      COMMAND "${ROMUJOCO_CLANG_FORMAT}" --dry-run --Werror --style=file ${romujoco_format_sources}
      COMMENT "Check RoMuJoCo C++ formatting"
      VERBATIM)
  endif()

  # Analyze actual owned compile units, including built examples and tests.
  find_program(ROMUJOCO_CLANG_TIDY NAMES clang-tidy-14 clang-tidy)
  find_program(ROMUJOCO_TIDY_PYTHON NAMES python3)
  if(ROMUJOCO_CLANG_TIDY AND ROMUJOCO_TIDY_PYTHON)
    add_custom_target(tidy-check
      COMMAND "${ROMUJOCO_TIDY_PYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/tidy_owned.py"
        --build "${CMAKE_CURRENT_BINARY_DIR}" --tidy "${ROMUJOCO_CLANG_TIDY}"
      COMMENT "Strict owned C++ static analysis"
      VERBATIM)
  endif()
endif()

if(ROMUJOCO_INSTALL)
  # Bind a clean configuration and completed payload build to its source identity.
  execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE romujoco_configure_head OUTPUT_STRIP_TRAILING_WHITESPACE
    COMMAND_ERROR_IS_FATAL ANY)
  execute_process(COMMAND "${GIT_EXECUTABLE}" status --porcelain
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE romujoco_configure_status OUTPUT_STRIP_TRAILING_WHITESPACE
    COMMAND_ERROR_IS_FATAL ANY)
  set(romujoco_configure_clean FALSE)
  if(romujoco_configure_status STREQUAL "")
    set(romujoco_configure_clean TRUE)
  endif()
  set(romujoco_payload_targets ${_romujoco_lib_targets} mujoco actuator elasticity sdf_plugin sensor)
  if(ROMUJOCO_BUILD_VIEWER)
    list(APPEND romujoco_payload_targets simulate)
  endif()
  if(ROMUJOCO_BUILD_TOOLS)
    list(APPEND romujoco_payload_targets romujoco-model)
    if(ROMUJOCO_BUILD_VIEWER)
      list(APPEND romujoco_payload_targets romujoco-run)
    endif()
  endif()
  set(romujoco_payload_paths "")
  foreach(target IN LISTS romujoco_payload_targets)
    list(APPEND romujoco_payload_paths "$<TARGET_FILE:${target}>")
  endforeach()
  add_custom_target(build-identity ALL
    COMMAND "${CMAKE_COMMAND}" "-DGIT=${GIT_EXECUTABLE}" "-DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}"
      "-DOUTPUT=${CMAKE_CURRENT_BINARY_DIR}/build-identity.txt"
      "-DCONFIGURE_HEAD=${romujoco_configure_head}" "-DCONFIGURE_CLEAN=${romujoco_configure_clean}"
      "-DPAYLOAD=${romujoco_payload_paths}" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/record_build_identity.cmake"
    DEPENDS ${romujoco_payload_targets} VERBATIM)

  # Only Release is distributable.
  if(CMAKE_BUILD_TYPE STREQUAL "Release")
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
endif()
