cmake_minimum_required(VERSION 3.16)
project(cpp_core_parity LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(core_cli
    main.cpp
    comm_and_io.cpp
    nav_core.cpp
    state_machine.cpp
    step_schedular.cpp
)

add_executable(raw_replay_harness EXCLUDE_FROM_ALL
    raw_replay_harness.cpp
    comm_and_io.cpp
    nav_core.cpp
    state_machine.cpp
)

add_executable(fault_log_test EXCLUDE_FROM_ALL
    ../Tests/fault_log_test.cpp
    comm_and_io.cpp
)
target_include_directories(fault_log_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
