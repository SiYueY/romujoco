# Compile-only contract checks. Each negative case must fail; the positive
# case proves the compiler invocation itself is valid.
if(NOT DEFINED COMPILER OR NOT DEFINED INCLUDE_DIR OR NOT DEFINED MUJOCO_INCLUDE OR NOT DEFINED WORK_DIR)
  message(FATAL_ERROR "header_negative_test requires COMPILER, INCLUDE_DIR and WORK_DIR")
endif()
file(MAKE_DIRECTORY "${WORK_DIR}")

function(check_source name source expect_failure)
  set(path "${WORK_DIR}/${name}.cpp")
  file(WRITE "${path}" "${source}")
  execute_process(
    COMMAND "${COMPILER}" -std=c++17 -I${INCLUDE_DIR} -I${MUJOCO_INCLUDE} -Wall -Wextra -Werror
            -fsyntax-only "${path}"
    RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
  if(expect_failure)
    if(result EQUAL 0)
      message(FATAL_ERROR "Expected compilation failure: ${name}\n${output}${error}")
    endif()
  else()
    if(NOT result EQUAL 0)
      message(FATAL_ERROR "Expected compilation success: ${name}\n${output}${error}")
    endif()
  endif()
endfunction()

check_source(positive_lvalue
"#include <romujoco/model.hpp>\n#include <vector>\nint main() { std::vector<int> v; romujoco::ArrayView<const int> a(v); (void)a; }\n"
FALSE)
check_source(negative_rvalue_vector
"#include <romujoco/view.hpp>\n#include <vector>\nint main() { romujoco::ArrayView<const int> a(std::vector<int>{1, 2}); (void)a; }\n"
TRUE)
check_source(negative_vector_bool
"#include <romujoco/view.hpp>\n#include <vector>\nint main() { std::vector<bool> v(2); romujoco::ArrayView<const bool> a(v); (void)a; }\n"
TRUE)
check_source(negative_group_rvalue_view
"#include <romujoco/model.hpp>\n#include <utility>\nvoid f(const romujoco::ModelInfo& info) { auto g = info.bind_joints(romujoco::ArrayView<const int>{}); auto j = std::move(g).joints(); (void)j; }\n"
TRUE)
check_source(negative_nodiscard
"#include <romujoco/model.hpp>\nvoid f(const romujoco::ModelInfo& info, const mjData& data) { info.bind_joints(romujoco::ArrayView<const int>{}).read_qpos(data, {}); }\n"
TRUE)

check_source(negative_actuator_group_rvalue
"#include <romujoco/model.hpp>\n#include <utility>\nvoid f(const romujoco::ModelInfo& i) { auto g = i.bind_actuators(romujoco::ArrayView<const int>{}); auto v = std::move(g).actuators(); (void)v; }\n"
TRUE)
check_source(negative_sensor_group_rvalue
"#include <romujoco/model.hpp>\n#include <utility>\nvoid f(const romujoco::ModelInfo& i) { auto g = i.bind_sensors(romujoco::ArrayView<const int>{}); auto v = std::move(g).sensors(); (void)v; }\n"
TRUE)
