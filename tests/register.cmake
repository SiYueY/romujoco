# Test targets use the root build directory for existing standalone runners.
add_test(NAME web_assets COMMAND "${CMAKE_COMMAND}"
  "-DWEB_SOURCE=${CMAKE_CURRENT_SOURCE_DIR}" "-DWEB_BUILD=${CMAKE_CURRENT_BINARY_DIR}" "-DWEB_DIRECTORY=${ROMUJOCO_WEB_DIRECTORY}"
  "-DWEB_WHEEL=${ROMUJOCO_WEB_WHEEL}" -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_assets_test.cmake")
add_executable(web_test tests/web_test.cpp)
target_link_libraries(web_test PRIVATE romujoco::viewer)
target_compile_options(web_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME web_lifecycle COMMAND web_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml"
  "${ROMUJOCO_WEB_DIRECTORY}" "${CMAKE_CURRENT_BINARY_DIR}/web-invalid-assets")
set_tests_properties(web_lifecycle PROPERTIES TIMEOUT 60)
add_executable(web_plugin_test tests/web_plugin_test.cpp)
target_link_libraries(web_plugin_test PRIVATE romujoco::viewer)
target_compile_options(web_plugin_test PRIVATE -Wall -Wextra -Werror)
add_dependencies(web_plugin_test elasticity)
add_test(NAME web_plugin COMMAND web_plugin_test $<TARGET_FILE:elasticity>
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/model/plugin/elasticity/cable.xml" "${ROMUJOCO_WEB_DIRECTORY}")
add_test(NAME native_plugin COMMAND native_empty $<TARGET_FILE:elasticity>
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/model/plugin/elasticity/cable.xml")
set_tests_properties(web_plugin native_plugin PROPERTIES TIMEOUT 40)
add_executable(web_model_host tests/web_model_host.cpp)
target_link_libraries(web_model_host PRIVATE romujoco::viewer)
target_compile_options(web_model_host PRIVATE -Wall -Wextra -Werror)
find_package(Python3 COMPONENTS Interpreter REQUIRED)
execute_process(COMMAND "${Python3_EXECUTABLE}" -c
  "import websockets, PIL; from websockets.exceptions import InvalidStatus; import sys; sys.exit(1) if not (__debug__ and websockets.__version__ == '16.0' and PIL.__version__ == '9.0.1') else None; print(websockets.__version__, PIL.__version__)"
  RESULT_VARIABLE web_python_status)
if(NOT web_python_status EQUAL 0)
  message(FATAL_ERROR "Install tests/requirements.txt in a private environment and set Python3_EXECUTABLE")
endif()
add_test(NAME web_model_reference COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_model_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-model-reference" --mode reference)
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  add_test(NAME web_model_g1 COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_model_test.py"
    --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml"
    --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-model-g1")
  set_tests_properties(web_model_g1 PROPERTIES TIMEOUT 180)
endif()
if(ROMUJOCO_BCR_DIRECTORY)
  add_test(NAME web_model_bcr COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_model_test.py"
    --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml"
    --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-model-bcr")
  set_tests_properties(web_model_bcr PROPERTIES TIMEOUT 180)
endif()
set_tests_properties(web_model_reference PROPERTIES TIMEOUT 60)
add_test(NAME web_network COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_network_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-network")
set_tests_properties(web_network PROPERTIES TIMEOUT 60)
add_test(NAME web_control COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_control_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/web_command.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-control")
add_test(NAME web_ticket_expiry COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_ticket_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/web_command.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-ticket-expiry")
add_test(NAME web_ui COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_ui_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/web_command.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-ui")
set_tests_properties(web_control PROPERTIES TIMEOUT 60)
set_tests_properties(web_ticket_expiry PROPERTIES TIMEOUT 150)
set_tests_properties(web_ui PROPERTIES TIMEOUT 240)
add_test(NAME web_visual COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_visual_test.py"
  --host $<TARGET_FILE:web_model_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/web_command.xml"
  --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-visual")
set_tests_properties(web_visual PROPERTIES TIMEOUT 90)
find_program(WEB_CHROME google-chrome REQUIRED)
if(ROMUJOCO_MENAGERIE_DIRECTORY OR ROMUJOCO_BCR_DIRECTORY)
  if(ROMUJOCO_MENAGERIE_DIRECTORY)
    add_test(NAME web_browsers_g1 COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_browser_test.py"
      --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml"
      --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-browsers-g1")
    add_test(NAME web_resources_g1 COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_resources_test.py"
      --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml"
      --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-resources-g1")
    set_tests_properties(web_browsers_g1 PROPERTIES TIMEOUT 360)
    add_test(NAME web_browsers_fr3 COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_browser_test.py"
      --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/franka_fr3_v2/scene.xml"
      --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-browsers-fr3")
    set_tests_properties(web_browsers_fr3 PROPERTIES TIMEOUT 360)
    set_tests_properties(web_resources_g1 PROPERTIES TIMEOUT 70)
  endif()
  if(ROMUJOCO_BCR_DIRECTORY)
    add_test(NAME web_browsers_bcr COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/web_browser_test.py"
      --host $<TARGET_FILE:web_model_host> --model "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml"
      --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/web-browsers-bcr")
    set_tests_properties(web_browsers_bcr PROPERTIES TIMEOUT 360)
  endif()
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_web.cpp" "#include <romujoco/viewer/web_viewer.hpp>\nint main() {}\n")
add_executable(header_web "${CMAKE_CURRENT_BINARY_DIR}/header_web.cpp")
target_link_libraries(header_web PRIVATE romujoco::viewer)
target_compile_options(header_web PRIVATE -Wall -Wextra -Werror)
add_executable(camera_test tests/camera_test.cpp)
target_link_libraries(camera_test PRIVATE romujoco::viewer Threads::Threads)
target_compile_options(camera_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME camera_headless COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
  $<TARGET_FILE:camera_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/camera.xml")
add_executable(camera_context_test tests/camera_context_test.cpp)
target_link_libraries(camera_context_test PRIVATE romujoco::viewer OpenGL::EGL)
target_compile_options(camera_context_test PRIVATE -Wall -Wextra -Werror)
find_program(XVFB_RUN xvfb-run)
add_test(NAME camera_context COMMAND "${XVFB_RUN}" -a $<TARGET_FILE:camera_context_test>
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/camera.xml")
set_tests_properties(camera_headless camera_context PROPERTIES TIMEOUT 40)
# This test specifically exercises an external X11 EGL display.
set_tests_properties(camera_context PROPERTIES ENVIRONMENT "EGL_PLATFORM=x11")
add_executable(camera_geometry_test tests/camera_geometry_test.cpp)
target_link_libraries(camera_geometry_test PRIVATE romujoco::viewer lodepng)
target_compile_options(camera_geometry_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME camera_geometry COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
  $<TARGET_FILE:camera_geometry_test> "${CMAKE_CURRENT_BINARY_DIR}/camera-geometry.png")
set_tests_properties(camera_geometry PROPERTIES TIMEOUT 40)
add_test(NAME cartpole COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY $<TARGET_FILE:cartpole>)
add_test(NAME camera_example COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY $<TARGET_FILE:camera_capture>
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/camera.xml" perspective "${CMAKE_CURRENT_BINARY_DIR}/camera-example.ppm")
add_executable(native_camera_test tests/native_camera_test.cpp)
target_link_libraries(native_camera_test PRIVATE romujoco::viewer Threads::Threads)
target_compile_options(native_camera_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_camera COMMAND "${XVFB_RUN}" -a $<TARGET_FILE:native_camera_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/camera.xml")
set_tests_properties(native_camera PROPERTIES TIMEOUT 50)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_camera_capture.cpp" "#include <romujoco/viewer/camera_capture.hpp>\nint main() {}\n")
add_executable(header_camera_capture "${CMAKE_CURRENT_BINARY_DIR}/header_camera_capture.cpp")
target_link_libraries(header_camera_capture PRIVATE romujoco::viewer)
target_compile_options(header_camera_capture PRIVATE -Wall -Wextra -Werror)
add_executable(lidar_test tests/lidar_test.cpp)
target_link_libraries(lidar_test PRIVATE romujoco::romujoco)
target_compile_options(lidar_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME lidar COMMAND lidar_test)
add_executable(lidar_filters_test tests/lidar_filters_test.cpp)
target_link_libraries(lidar_filters_test PRIVATE romujoco::romujoco)
target_compile_options(lidar_filters_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME lidar_filters COMMAND lidar_filters_test)
add_executable(lidar_robot_test tests/lidar_robot_test.cpp example/unitree_g1/controller.cpp)
target_link_libraries(lidar_robot_test PRIVATE romujoco::romujoco)
target_compile_options(lidar_robot_test PRIVATE -Wall -Wextra -Werror)
if(ROMUJOCO_BCR_DIRECTORY)
  add_test(NAME lidar_bcr COMMAND lidar_robot_test "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml" two_d_lidar_site bcr)
  add_test(NAME lidar_example COMMAND lidar "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml" two_d_lidar_site)
endif()
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  add_test(NAME lidar_g1 COMMAND lidar_robot_test "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml" imu_in_pelvis g1)
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_lidar.cpp" "#include <romujoco/lidar.hpp>\nint main() {}\n")
add_executable(header_lidar "${CMAKE_CURRENT_BINARY_DIR}/header_lidar.cpp")
target_link_libraries(header_lidar PRIVATE romujoco::romujoco)
target_compile_options(header_lidar PRIVATE -Wall -Wextra -Werror)
add_test(NAME model_cli COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/model_cli_test.py"
  $<TARGET_FILE:romujoco-model> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures" $<TARGET_FILE:loader_test>)
set_tests_properties(model_cli PROPERTIES TIMEOUT 40)
add_test(NAME model_run_headless COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/model_run_test.py"
  $<TARGET_FILE:romujoco-run> headless)
set_tests_properties(model_run_headless PROPERTIES TIMEOUT 20)
add_test(NAME model_run_browser COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/model_run_test.py"
  $<TARGET_FILE:romujoco-run> browser)
set_tests_properties(model_run_browser PROPERTIES TIMEOUT 60 LABELS "browser")
add_test(NAME model_convert COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/model_convert_test.py"
  $<TARGET_FILE:romujoco-model> $<TARGET_FILE:loader_test>)
set_tests_properties(model_convert PROPERTIES TIMEOUT 40)
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  add_test(NAME model_cli_robot COMMAND romujoco-model inspect "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml")
endif()
add_executable(native_test tests/native_test.cpp)
target_link_libraries(native_test PRIVATE romujoco::viewer)
target_compile_options(native_test PRIVATE -Wall -Wextra -Werror)
add_executable(native_benchmark tests/native_benchmark.cpp)
target_link_libraries(native_benchmark PRIVATE romujoco::viewer)
target_compile_options(native_benchmark PRIVATE -Wall -Wextra -Werror)
find_program(XVFB_RUN xvfb-run)
add_executable(native_allocation_test tests/native_allocation_test.cpp)
target_link_libraries(native_allocation_test PRIVATE romujoco::viewer glfw)
target_compile_options(native_allocation_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_allocation COMMAND "${XVFB_RUN}" -a
  $<TARGET_FILE:native_allocation_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml")
set_tests_properties(native_allocation PROPERTIES TIMEOUT 30)
foreach(mode normal early timeout)
  add_test(NAME native_${mode} COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    $<TARGET_FILE:native_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml" ${mode})
  set_tests_properties(native_${mode} PROPERTIES TIMEOUT 30)
endforeach()
add_test(NAME native_failure COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
  $<TARGET_FILE:native_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml" failure)
find_package(X11 QUIET)
if(X11_FOUND)
  add_executable(native_web_host tests/native_web_host.cpp)
  target_link_libraries(native_web_host PRIVATE romujoco::viewer glfw X11::X11)
  target_compile_options(native_web_host PRIVATE -Wall -Wextra -Werror)
  add_test(NAME native_web COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/native_web_test.py"
    --host $<TARGET_FILE:native_web_host> --model "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml"
    --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/native-web")
  set_tests_properties(native_web PROPERTIES TIMEOUT 180)
  add_executable(native_ui_test tests/native_ui_test.cpp)
  target_link_libraries(native_ui_test PRIVATE romujoco::viewer glfw X11::X11 lodepng)
  target_compile_options(native_ui_test PRIVATE -Wall -Wextra -Werror)
  add_test(NAME native_ui COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    $<TARGET_FILE:native_ui_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml"
    "${CMAKE_CURRENT_BINARY_DIR}/native-ui.png")
  set_tests_properties(native_ui PROPERTIES TIMEOUT 30)
else()
  message(STATUS "X11 development files missing; native UI integration tests cannot qualify")
  add_test(NAME native_ui COMMAND "${CMAKE_COMMAND}" -E false)
  add_test(NAME native_web COMMAND "${CMAKE_COMMAND}" -E false)
endif()
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_simulate.cpp"
  "#include <romujoco/viewer/simulate_viewer.hpp>\nint main() {}\n")
add_executable(header_simulate "${CMAKE_CURRENT_BINARY_DIR}/header_simulate.cpp")
target_link_libraries(header_simulate PRIVATE romujoco::viewer)
target_compile_options(header_simulate PRIVATE -Wall -Wextra -Werror)
add_executable(span_test tests/span_test.cpp)
target_include_directories(span_test PRIVATE include)
target_compile_options(span_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME span_contract COMMAND span_test)
add_executable(native_smoke tests/native_smoke.cpp)
target_link_libraries(native_smoke PRIVATE mujoco)
target_compile_options(native_smoke PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_smoke COMMAND native_smoke)
add_executable(native_empty tests/native_empty.cpp)
target_link_libraries(native_empty PRIVATE mujoco)
target_compile_options(native_empty PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_empty COMMAND native_empty)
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
add_executable(resource_provider_test tests/resource_provider_test.cpp)
target_link_libraries(resource_provider_test PRIVATE romujoco::romujoco lodepng)
target_compile_options(resource_provider_test PRIVATE -Wall -Wextra -Werror)
target_compile_definitions(resource_provider_test PRIVATE ROMUJOCO_TEST_WEB)
target_link_libraries(resource_provider_test PRIVATE romujoco::viewer)
add_test(NAME resource_provider COMMAND resource_provider_test "${ROMUJOCO_WEB_DIRECTORY}")
set_tests_properties(resource_provider PROPERTIES RUN_SERIAL TRUE TIMEOUT 30)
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
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_all.cpp"
  "#include <romujoco/visibility.hpp>\n#include <romujoco/simulation.hpp>\n#include <romujoco/model.hpp>\n#include <span>\n#include <romujoco/joint.hpp>\n#include <romujoco/actuator.hpp>\n#include <romujoco/sensor.hpp>\n#include <romujoco/body.hpp>\n#include <romujoco/site.hpp>\n#include <romujoco/camera.hpp>\n#include <romujoco/stepper.hpp>\n#include <romujoco/timing.hpp>\n#include <romujoco/lidar.hpp>\n#include <romujoco/viewer/simulate_viewer.hpp>\n#include <romujoco/viewer/web_viewer.hpp>\n#include <romujoco/viewer/camera_capture.hpp>\nint main() {}\n")
add_executable(header_all "${CMAKE_CURRENT_BINARY_DIR}/header_all.cpp")
target_link_libraries(header_all PRIVATE romujoco::viewer)
target_compile_options(header_all PRIVATE -Wall -Wextra -Werror)
add_test(NAME header_all COMMAND header_all)
add_test(NAME header_negative COMMAND "${CMAKE_COMMAND}"
  "-DCOMPILER=${CMAKE_CXX_COMPILER}" "-DINCLUDE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/include"
  "-DMUJOCO_INCLUDE=${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/include"
  "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/header-negative"
  -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/header_negative_test.cmake")
add_executable(group_test tests/group_test.cpp)
target_link_libraries(group_test PRIVATE romujoco::romujoco)
target_compile_options(group_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME group COMMAND group_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/joint_actuator.xml"
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml"
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml")
add_executable(observation_test tests/observation_test.cpp)
target_link_libraries(observation_test PRIVATE romujoco::romujoco)
target_compile_options(observation_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME observation COMMAND observation_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml")
add_executable(contact_test tests/contact_test.cpp)
target_link_libraries(contact_test PRIVATE romujoco::romujoco)
target_compile_options(contact_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME contact COMMAND contact_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/contact.xml")
add_executable(stepper_test tests/stepper_test.cpp)
target_link_libraries(stepper_test PRIVATE romujoco::romujoco)
target_compile_options(stepper_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME stepper COMMAND stepper_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
add_executable(timing_test tests/timing_test.cpp)
target_link_libraries(timing_test PRIVATE romujoco::romujoco)
target_compile_options(timing_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME timing COMMAND timing_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
add_executable(divergence_test tests/divergence_test.cpp)
target_link_libraries(divergence_test PRIVATE romujoco::romujoco)
target_compile_options(divergence_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME divergence COMMAND divergence_test "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
add_executable(robot_test tests/robot_test.cpp)
target_link_libraries(robot_test PRIVATE romujoco::romujoco)
target_compile_options(robot_test PRIVATE -Wall -Wextra -Werror)
if(ROMUJOCO_BCR_DIRECTORY)
  add_test(NAME robot_bcr COMMAND robot_test "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml")
endif()
if(ROMUJOCO_EBIM_DIRECTORY)
  set(ebim_entry "${ROMUJOCO_EBIM_DIRECTORY}/task1_mujoco/robotiq_duo_full_scene_minimal_core/duo_full_scene_grasp.xml")
  if(NOT EXISTS "${ebim_entry}")
    message(FATAL_ERROR "Required fixed EBiM fixture missing: ${ebim_entry}")
  endif()
  add_dependencies(robot_test elasticity)
  add_test(NAME robot_ebim COMMAND robot_test "${ebim_entry}" $<TARGET_FILE:elasticity>)
  add_test(NAME web_plugin_ebim COMMAND web_plugin_test $<TARGET_FILE:elasticity>
    "${ebim_entry}" "${ROMUJOCO_WEB_DIRECTORY}")
endif()
add_executable(combined_fixture_test tests/combined_fixture_test.cpp)
target_link_libraries(combined_fixture_test PRIVATE romujoco::viewer)
target_compile_options(combined_fixture_test PRIVATE -Wall -Wextra -Werror)
set(combined_fixtures synthetic)
set(combined_synthetic "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml")
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  list(APPEND combined_fixtures g1 fr3)
  set(combined_g1 "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml")
  set(combined_fr3 "${ROMUJOCO_MENAGERIE_DIRECTORY}/franka_fr3_v2/scene.xml")
endif()
if(ROMUJOCO_BCR_DIRECTORY)
  list(APPEND combined_fixtures bcr)
  set(combined_bcr "${ROMUJOCO_BCR_DIRECTORY}/mjcf/small_warehouse.xml")
endif()
if(ROMUJOCO_EBIM_DIRECTORY)
  list(APPEND combined_fixtures ebim)
  set(combined_ebim "${ebim_entry}")
  add_dependencies(combined_fixture_test elasticity)
endif()
foreach(fixture IN LISTS combined_fixtures)
  set(plugin_args)
  if(fixture STREQUAL "ebim")
    list(APPEND plugin_args $<TARGET_FILE:elasticity>)
  endif()
  add_test(NAME combined_${fixture} COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    $<TARGET_FILE:combined_fixture_test> "${combined_${fixture}}" "${ROMUJOCO_WEB_DIRECTORY}" ${plugin_args})
  set_tests_properties(combined_${fixture} PROPERTIES TIMEOUT 180 RUN_SERIAL TRUE)
endforeach()
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  foreach(robot unitree_g1 franka_fr3_v2)
    if(NOT EXISTS "${ROMUJOCO_MENAGERIE_DIRECTORY}/${robot}/scene.xml")
      message(FATAL_ERROR "Required robot fixture missing: ${robot}")
    endif()
    add_test(NAME robot_${robot} COMMAND robot_test "${ROMUJOCO_MENAGERIE_DIRECTORY}/${robot}/scene.xml")
  endforeach()
  add_test(NAME g1_simulation COMMAND g1_simulation "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml")
  add_test(NAME g1_paced COMMAND g1_simulation "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml" --paced)
  set(g1_graphics_args)
  list(APPEND g1_graphics_args --graphics-enabled)
  foreach(rate 30 60)
    add_test(NAME g1_web_${rate} COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/g1_web_test.py"
      --example $<TARGET_FILE:g1_web> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml"
      --assets "${ROMUJOCO_WEB_DIRECTORY}" --rate ${rate} --output "${CMAKE_CURRENT_BINARY_DIR}/g1-web-${rate}" ${g1_graphics_args})
    set_tests_properties(g1_web_${rate} PROPERTIES TIMEOUT 240)
  endforeach()
  find_program(XWININFO xwininfo)
  add_test(NAME g1_multi COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tests/multi_viewer_test.py"
    --example $<TARGET_FILE:multi_viewer> --model "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml"
    --assets "${ROMUJOCO_WEB_DIRECTORY}" --output "${CMAKE_CURRENT_BINARY_DIR}/g1-multi")
  set_tests_properties(g1_multi PROPERTIES TIMEOUT 240)
  add_test(NAME g1_native COMMAND "${XVFB_RUN}" -a -s "-screen 0 1024x768x24"
    $<TARGET_FILE:g1_simulate> "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml" --steps 200)
  set_tests_properties(g1_native PROPERTIES TIMEOUT 40)
else()
  message(STATUS "Robot qualification NOT configured: set ROMUJOCO_MENAGERIE_DIRECTORY after fixture verification")
endif()
foreach(header visibility simulation model joint actuator sensor body site camera stepper timing)
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/header_${header}.cpp"
    "#include <romujoco/${header}.hpp>\nint main() {}\n")
  add_executable(header_${header} "${CMAKE_CURRENT_BINARY_DIR}/header_${header}.cpp")
  target_link_libraries(header_${header} PRIVATE romujoco::romujoco)
  target_compile_options(header_${header} PRIVATE -Wall -Wextra -Werror)
endforeach()
add_test(NAME mj_spec COMMAND mj_spec)
add_test(NAME minimal COMMAND minimal "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
add_test(NAME minimal_sensor COMMAND native_access "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml")
add_test(NAME realtime COMMAND realtime "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")

add_test(NAME model_plugin COMMAND romujoco-model inspect
  "${CMAKE_CURRENT_SOURCE_DIR}/third_party/mujoco/model/plugin/elasticity/cable.xml")


add_executable(group_robot_test tests/group_robot_test.cpp example/unitree_g1/controller.cpp)
target_link_libraries(group_robot_test PRIVATE romujoco::viewer)
target_compile_options(group_robot_test PRIVATE -Wall -Wextra -Werror)
if(ROMUJOCO_MENAGERIE_DIRECTORY)
  add_test(NAME group_robot_fr3 COMMAND group_robot_test
    "${ROMUJOCO_MENAGERIE_DIRECTORY}/franka_fr3_v2/scene.xml" fr3)
  add_test(NAME group_robot_g1 COMMAND group_robot_test
    "${ROMUJOCO_MENAGERIE_DIRECTORY}/unitree_g1/scene.xml" g1)
endif()
set(ROMUJOCO_MFR3DUO_MODEL "" CACHE FILEPATH "Fixed optional MFR3Duo MJCF qualification fixture")
if(ROMUJOCO_MFR3DUO_MODEL)
  add_test(NAME group_robot_duo COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
    $<TARGET_FILE:group_robot_test> "${ROMUJOCO_MFR3DUO_MODEL}" duo)
  set_tests_properties(group_robot_duo PROPERTIES TIMEOUT 120 RUN_SERIAL TRUE)
endif()

add_executable(camera_failure_test tests/camera_failure_test.cpp)
target_link_libraries(camera_failure_test PRIVATE romujoco::viewer OpenGL::EGL OpenGL::OpenGL
  ${CMAKE_DL_LIBS})
target_compile_options(camera_failure_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME camera_failure COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
  $<TARGET_FILE:camera_failure_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/camera.xml")
set_tests_properties(camera_failure PROPERTIES TIMEOUT 40)

add_executable(native_close_test tests/native_close_test.cpp)
target_link_libraries(native_close_test PRIVATE romujoco::viewer Threads::Threads)
target_compile_options(native_close_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_close_admission COMMAND "${XVFB_RUN}" -a
  $<TARGET_FILE:native_close_test> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml")
set_tests_properties(native_close_admission PROPERTIES TIMEOUT 35 RUN_SERIAL TRUE)

add_test(NAME model_mutation COMMAND "${CMAKE_COMMAND}" -E env --unset=DISPLAY
  $<TARGET_FILE:model_mutation> "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/observation.xml"
  "${ROMUJOCO_WEB_DIRECTORY}")
set_tests_properties(model_mutation PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)

add_executable(native_key_contract_test tests/native_key_contract_test.cpp)
target_link_libraries(native_key_contract_test PRIVATE romujoco::romujoco)
target_compile_options(native_key_contract_test PRIVATE -Wall -Wextra -Werror)
add_test(NAME native_key_contract COMMAND native_key_contract_test
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/native.xml")

add_executable(abi_contract tests/abi_contract.cpp)
target_link_libraries(abi_contract PRIVATE romujoco::viewer ${CMAKE_DL_LIBS})
target_compile_options(abi_contract PRIVATE -Wall -Wextra -Werror)
add_test(NAME abi_contract COMMAND abi_contract)
add_test(NAME abi_exports COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_SOURCE_DIR}/tests/abi/check_exports.py" $<TARGET_FILE_DIR:romujoco>)

get_property(registered DIRECTORY PROPERTY TESTS)
foreach(test IN LISTS registered)
  if(test MATCHES "^(web_ui|web_visual|web_browsers|g1_web|g1_multi)")
    set_tests_properties(${test} PROPERTIES LABELS browser)
  elseif(test MATCHES "^(web_|native_|camera_|combined_|robot_|g1_|model_|lidar_|resource_provider)")
    set_tests_properties(${test} PROPERTIES LABELS integration)
  else()
    set_tests_properties(${test} PROPERTIES LABELS unit)
  endif()
endforeach()

add_executable(mixed_consumer tests/mixed/main.cpp tests/mixed/debug.cpp tests/mixed/release.cpp)
target_link_libraries(mixed_consumer PRIVATE romujoco::romujoco)
target_compile_options(mixed_consumer PRIVATE -Wall -Wextra -Werror)
set_source_files_properties(tests/mixed/debug.cpp PROPERTIES COMPILE_OPTIONS "-UNDEBUG")
set_source_files_properties(tests/mixed/release.cpp PROPERTIES COMPILE_OPTIONS "-DNDEBUG")
add_test(NAME mixed_consumer COMMAND mixed_consumer "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/slide.xml")
set_tests_properties(mixed_consumer PROPERTIES LABELS unit)
