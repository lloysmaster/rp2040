cmake_minimum_required(VERSION 3.16)
project(pid_host_bench C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Build the production PID implementation unchanged. The only platform shim
# is pico.h, which removes the RP2040 flash-placement attribute on a host PC.
add_executable(pid_host_bench
    pid_host_bench.c
    ../../src/control/pid.c
)
set_source_files_properties(../../src/control/pid.c PROPERTIES
    COMPILE_DEFINITIONS "pid_t=fc_pid_t"
)

target_include_directories(pid_host_bench PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../..
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src
)
if(NOT MSVC)
    target_compile_options(pid_host_bench PRIVATE -O2 -Wall -Wextra -Wpedantic)
    target_link_libraries(pid_host_bench PRIVATE m)
endif()
