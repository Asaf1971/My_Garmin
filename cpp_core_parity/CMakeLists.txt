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
