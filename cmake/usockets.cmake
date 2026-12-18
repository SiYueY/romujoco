# Private fixed native-epoll implementation, never installed or exported.
function(romujoco_add_usockets target)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "RoMuJoCo Web currently qualifies Linux native epoll only")
  endif()
  set(root "${CMAKE_CURRENT_SOURCE_DIR}/third_party/uWebSockets")
  foreach(dependency IN ITEMS "${root}" "${root}/uSockets")
    execute_process(COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD WORKING_DIRECTORY "${dependency}"
      OUTPUT_VARIABLE commit OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
    if(dependency STREQUAL "${root}")
      set(expected "045bbc11ef4f3ec933c112579d3e8922302a798b")
    else()
      set(expected "86097c490263ab662d62e8e7b541390bdec7d149")
    endif()
    if(NOT commit STREQUAL expected)
      message(FATAL_ERROR "RoMuJoCo requires its fixed uWebSockets/uSockets gitlinks")
    endif()
  endforeach()
  add_library(${target} STATIC
    "${root}/uSockets/src/bsd.c" "${root}/uSockets/src/context.c"
    "${root}/uSockets/src/loop.c" "${root}/uSockets/src/socket.c"
    "${root}/uSockets/src/udp.c" "${root}/uSockets/src/eventing/epoll_kqueue.c")
  target_include_directories(${target} PRIVATE "${root}/uSockets/src")
  target_compile_definitions(${target} PRIVATE LIBUS_NO_SSL LIBUS_USE_EPOLL)
  set_target_properties(${target} PROPERTIES POSITION_INDEPENDENT_CODE ON C_VISIBILITY_PRESET hidden)
endfunction()
