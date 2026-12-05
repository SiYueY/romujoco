# Run with -DROMUJOCO_BUILD=<configured build> -DOUTPUT_ROOT=<new empty path>.
cmake_minimum_required(VERSION 3.22)
if(NOT ROMUJOCO_BUILD OR NOT OUTPUT_ROOT OR EXISTS "${OUTPUT_ROOT}")
  message(FATAL_ERROR "Supply a configured ROMUJOCO_BUILD and a new OUTPUT_ROOT")
endif()
get_filename_component(ROMUJOCO_BUILD "${ROMUJOCO_BUILD}" ABSOLUTE)
get_filename_component(OUTPUT_ROOT "${OUTPUT_ROOT}" ABSOLUTE)
get_filename_component(source "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
file(MAKE_DIRECTORY "${OUTPUT_ROOT}")
set(log "${OUTPUT_ROOT}/qualification.log")
function(run)
  execute_process(COMMAND ${ARGV} RESULT_VARIABLE status OUTPUT_VARIABLE out ERROR_VARIABLE err
    WORKING_DIRECTORY "${OUTPUT_ROOT}")
  file(APPEND "${log}" "COMMAND: ${ARGV}\n${out}${err}\nEXIT: ${status}\n")
  if(NOT status EQUAL 0)
    message(FATAL_ERROR "SDK qualification command failed: ${ARGV}\n${out}${err}")
  endif()
endfunction()
function(reject label diagnostic)
  execute_process(COMMAND ${ARGN} RESULT_VARIABLE status OUTPUT_VARIABLE out ERROR_VARIABLE err
    WORKING_DIRECTORY "${OUTPUT_ROOT}")
  file(APPEND "${log}" "NEGATIVE ${label}: ${ARGN}\n${out}${err}\nEXIT: ${status}\n")
  if(status EQUAL 0 OR NOT "${out}${err}" MATCHES "${diagnostic}")
    message(FATAL_ERROR "Expected rejection ${label}: ${out}${err}")
  endif()
endfunction()

run("${CMAKE_COMMAND}" --install "${ROMUJOCO_BUILD}" --prefix "${OUTPUT_ROOT}/original")
file(RENAME "${OUTPUT_ROOT}/original" "${OUTPUT_ROOT}/moved")
set(prefix "${OUTPUT_ROOT}/moved")
if(EXISTS "${prefix}/include/romujoco/lidar.hpp")
  file(MAKE_DIRECTORY "${OUTPUT_ROOT}/lidar-consumer")
  file(COPY "${source}/tests/lidar_test.cpp" DESTINATION "${OUTPUT_ROOT}/lidar-consumer")
  file(WRITE "${OUTPUT_ROOT}/lidar-consumer/CMakeLists.txt"
    "cmake_minimum_required(VERSION 3.22)\nproject(lidar_consumer LANGUAGES CXX)\nfind_package(romujoco CONFIG REQUIRED)\nif(NOT romujoco_LIDAR_ENABLED)\nmessage(FATAL_ERROR \"LiDAR feature metadata mismatch\")\nendif()\nadd_executable(lidar_consumer lidar_test.cpp)\ntarget_compile_features(lidar_consumer PRIVATE cxx_std_17)\ntarget_link_libraries(lidar_consumer PRIVATE romujoco::romujoco)\n")
  run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/lidar-consumer" -B "${OUTPUT_ROOT}/lidar-build"
    "-DCMAKE_PREFIX_PATH=${prefix}" -DCMAKE_DISABLE_FIND_PACKAGE_OpenGL=TRUE)
  run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/lidar-build" --parallel 2)
  run("${OUTPUT_ROOT}/lidar-build/lidar_consumer")
endif()
file(COPY "${source}/tests/downstream/" DESTINATION "${OUTPUT_ROOT}/consumer")
file(COPY "${source}/tests/fixtures/slide.xml" DESTINATION "${OUTPUT_ROOT}/consumer")
run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/consumer" -B "${OUTPUT_ROOT}/build"
  "-DCMAKE_PREFIX_PATH=${prefix}" -DCMAKE_DISABLE_FIND_PACKAGE_OpenGL=TRUE)
run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/build" --parallel 2)
run("${OUTPUT_ROOT}/build/downstream" "${OUTPUT_ROOT}/consumer/slide.xml")
run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/consumer" -B "${OUTPUT_ROOT}/reuse"
  "-DCMAKE_PREFIX_PATH=${prefix}" "-DREUSE_ENGINE=${prefix}")
run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/reuse" --parallel 2)
run("${OUTPUT_ROOT}/reuse/downstream" "${OUTPUT_ROOT}/consumer/slide.xml")
if(EXPECT_VIEWER)
  run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/consumer" -B "${OUTPUT_ROOT}/required-viewer"
    "-DCMAKE_PREFIX_PATH=${prefix}" -DREQUIRE_VIEWER=ON)
  run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/required-viewer" --parallel 2)
  run("${OUTPUT_ROOT}/required-viewer/downstream" "${OUTPUT_ROOT}/consumer/slide.xml")
  if(EXISTS "${prefix}/include/romujoco/viewer/simulate.hpp")
    file(MAKE_DIRECTORY "${OUTPUT_ROOT}/viewer-consumer")
    file(COPY "${source}/tests/native_test.cpp" DESTINATION "${OUTPUT_ROOT}/viewer-consumer")
    file(WRITE "${OUTPUT_ROOT}/viewer-consumer/CMakeLists.txt"
      "cmake_minimum_required(VERSION 3.22)\nproject(viewer_consumer LANGUAGES CXX)\nfind_package(romujoco CONFIG REQUIRED COMPONENTS viewer)\nadd_executable(viewer_consumer native_test.cpp)\ntarget_compile_features(viewer_consumer PRIVATE cxx_std_17)\ntarget_link_libraries(viewer_consumer PRIVATE romujoco::viewer)\n")
    run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/viewer-consumer" -B "${OUTPUT_ROOT}/viewer-build"
      "-DCMAKE_PREFIX_PATH=${prefix}")
    run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/viewer-build" --parallel 2)
    find_program(xvfb_run xvfb-run REQUIRED)
    run("${xvfb_run}" -a "${OUTPUT_ROOT}/viewer-build/viewer_consumer" "${OUTPUT_ROOT}/consumer/slide.xml" normal)
  endif()
  if(EXISTS "${prefix}/include/romujoco/viewer/web.hpp")
    file(MAKE_DIRECTORY "${OUTPUT_ROOT}/web-consumer")
    file(COPY "${source}/tests/web_test.cpp" DESTINATION "${OUTPUT_ROOT}/web-consumer")
    file(WRITE "${OUTPUT_ROOT}/web-consumer/CMakeLists.txt"
      "cmake_minimum_required(VERSION 3.22)\nproject(web_consumer LANGUAGES CXX)\nfind_package(romujoco CONFIG REQUIRED COMPONENTS viewer)\nif(NOT romujoco_WEB_VIEWER_ENABLED)\n  message(FATAL_ERROR \"Web feature metadata missing\")\nendif()\nadd_executable(web_consumer web_test.cpp)\ntarget_compile_features(web_consumer PRIVATE cxx_std_17)\ntarget_link_libraries(web_consumer PRIVATE romujoco::viewer)\n")
    run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/web-consumer" -B "${OUTPUT_ROOT}/web-build"
      "-DCMAKE_PREFIX_PATH=${prefix}" -DCMAKE_DISABLE_FIND_PACKAGE_OpenGL=TRUE)
    run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/web-build" --parallel 2)
    run("${OUTPUT_ROOT}/web-build/web_consumer" "${OUTPUT_ROOT}/consumer/slide.xml" -)
    file(RENAME "${prefix}/share/romujoco/web" "${prefix}/share/romujoco/web-hidden")
    reject(missing_web_assets "Web asset|filesystem error"
      "${OUTPUT_ROOT}/web-build/web_consumer" "${OUTPUT_ROOT}/consumer/slide.xml" -)
    file(RENAME "${prefix}/share/romujoco/web-hidden" "${prefix}/share/romujoco/web")
    if(G1_MODEL)
      file(MAKE_DIRECTORY "${OUTPUT_ROOT}/web-g1-consumer")
      file(COPY "${source}/example/unitree_g1/web.cpp" "${source}/example/unitree_g1/controller.cpp"
        "${source}/example/unitree_g1/controller.hpp" DESTINATION "${OUTPUT_ROOT}/web-g1-consumer")
      file(WRITE "${OUTPUT_ROOT}/web-g1-consumer/CMakeLists.txt"
        "cmake_minimum_required(VERSION 3.22)\nproject(g1_web_sdk LANGUAGES CXX)\nfind_package(romujoco CONFIG REQUIRED COMPONENTS viewer)\nadd_executable(g1_sdk_example web.cpp controller.cpp)\ntarget_compile_features(g1_sdk_example PRIVATE cxx_std_17)\ntarget_link_libraries(g1_sdk_example PRIVATE romujoco::viewer)\n")
      run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/web-g1-consumer" -B "${OUTPUT_ROOT}/web-g1-build"
        "-DCMAKE_PREFIX_PATH=${prefix}" -DCMAKE_DISABLE_FIND_PACKAGE_OpenGL=TRUE)
      run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/web-g1-build" --parallel 2)
      find_package(Python3 COMPONENTS Interpreter REQUIRED)
      execute_process(COMMAND "${Python3_EXECUTABLE}" -c "import socket; s=socket.socket(); s.bind(('127.0.0.1',0)); print(s.getsockname()[1])"
        OUTPUT_VARIABLE g1_port OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
      run("${OUTPUT_ROOT}/web-g1-build/g1_sdk_example" "${G1_MODEL}" --port "${g1_port}" --seconds 1)
    endif()
    file(GLOB_RECURSE private_artifacts "${prefix}/*.a" "${prefix}/*libusockets*" "${prefix}/*App.h")
    if(private_artifacts)
      message(FATAL_ERROR "Private transport artifacts installed: ${private_artifacts}")
    endif()
  endif()
  if(EXISTS "${prefix}/include/romujoco/viewer/camera_capture.hpp")
    file(MAKE_DIRECTORY "${OUTPUT_ROOT}/camera-consumer")
    file(COPY "${source}/tests/camera_test.cpp" "${source}/tests/fixtures/camera.xml" DESTINATION "${OUTPUT_ROOT}/camera-consumer")
    file(WRITE "${OUTPUT_ROOT}/camera-consumer/CMakeLists.txt"
      "cmake_minimum_required(VERSION 3.22)\nproject(camera_consumer LANGUAGES CXX)\nfind_package(romujoco CONFIG REQUIRED COMPONENTS viewer)\nfind_package(Threads REQUIRED)\nadd_executable(camera_consumer camera_test.cpp)\ntarget_compile_features(camera_consumer PRIVATE cxx_std_17)\ntarget_link_libraries(camera_consumer PRIVATE romujoco::viewer Threads::Threads)\n")
    run("${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/camera-consumer" -B "${OUTPUT_ROOT}/camera-build" "-DCMAKE_PREFIX_PATH=${prefix}")
    run("${CMAKE_COMMAND}" --build "${OUTPUT_ROOT}/camera-build" --parallel 2)
    run("${CMAKE_COMMAND}" -E env --unset=DISPLAY "${OUTPUT_ROOT}/camera-build/camera_consumer" "${OUTPUT_ROOT}/camera-consumer/camera.xml")
  endif()
else()
  reject(missing_viewer "romujoco_FOUND.*FALSE|NOT FOUND"
    "${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/consumer" -B "${OUTPUT_ROOT}/missing-viewer"
    "-DCMAKE_PREFIX_PATH=${prefix}" -DREQUIRE_VIEWER=ON)
endif()
reject(engine_conflict "different engine"
  "${CMAKE_COMMAND}" -S "${OUTPUT_ROOT}/consumer" -B "${OUTPUT_ROOT}/conflict"
  "-DCMAKE_PREFIX_PATH=${prefix}" -DENGINE_CONFLICT=/incompatible/libmujoco.so.3.16.0)

file(WRITE "${OUTPUT_ROOT}/bad_version.c" "int mj_version(void) { return 3016000; }\n")
find_program(cc cc REQUIRED)
run("${cc}" -shared -fPIC "${OUTPUT_ROOT}/bad_version.c" -o "${OUTPUT_ROOT}/bad_version.so")
run("${CMAKE_COMMAND}" -E env "LD_PRELOAD=${OUTPUT_ROOT}/bad_version.so"
  "${OUTPUT_ROOT}/build/version_mismatch" "${OUTPUT_ROOT}/consumer/slide.xml")
find_program(readelf readelf REQUIRED)
foreach(library libromujoco.so libmujoco.so.3.17.0)
  execute_process(COMMAND "${readelf}" -d "${prefix}/lib/${library}" OUTPUT_VARIABLE elf
    COMMAND_ERROR_IS_FATAL ANY)
  file(APPEND "${log}" "${library}\n${elf}\n")
  if(NOT elf MATCHES "RUNPATH.*\\[\\$ORIGIN\\]" OR
      elf MATCHES "NEEDED.*(libGL|libEGL|libglfw|libssl|libuv|libpython|libyaml|libromujoco_viewer)")
    message(FATAL_ERROR "Unexpected SDK runtime dependencies or RUNPATH: ${elf}")
  endif()
endforeach()
if(EXPECT_VIEWER)
  execute_process(COMMAND "${readelf}" -d "${prefix}/lib/libromujoco_viewer.so" OUTPUT_VARIABLE elf
    COMMAND_ERROR_IS_FATAL ANY)
  file(APPEND "${log}" "libromujoco_viewer.so\n${elf}\n")
  if(NOT elf MATCHES "RUNPATH.*\\[\\$ORIGIN\\]" OR elf MATCHES "NEEDED.*(libssl|libuv|libpython|libyaml)")
    message(FATAL_ERROR "Unexpected Viewer dependencies/RUNPATH: ${elf}")
  endif()
  file(READ "${prefix}/lib/cmake/romujoco/romujocoConfig.cmake" feature_config)
  if(feature_config MATCHES "romujoco_WEB_VIEWER_ENABLED ON" AND
      feature_config MATCHES "romujoco_NATIVE_VIEWER_ENABLED OFF" AND
      feature_config MATCHES "romujoco_CAMERA_CAPTURE_ENABLED OFF" AND
      elf MATCHES "NEEDED.*(libGL|libEGL|libglfw|libssl|libcrypto|libz\\.|libuv)")
    message(FATAL_ERROR "Web-only SDK depends on a forbidden graphics/network library: ${elf}")
  endif()
endif()
file(GLOB_RECURSE configs "${prefix}/lib/cmake/*.cmake")
foreach(config IN LISTS configs)
  file(READ "${config}" contents)
  string(FIND "${contents}" "${source}" source_reference)
  if(NOT source_reference EQUAL -1)
    message(FATAL_ERROR "Absolute source/build path leaked into ${config}")
  endif()
endforeach()
if(NOT EXPECT_VIEWER AND (EXISTS "${prefix}/include/romujoco/viewer" OR EXISTS "${prefix}/lib/libromujoco_viewer.so"))
  message(FATAL_ERROR "Core prefix contains unimplemented Viewer")
endif()
message(STATUS "SDK install/relocation/downstream/engine isolation/negative checks PASS: ${log}")
