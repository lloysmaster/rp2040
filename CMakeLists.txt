# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Prefer an existing local SDK installation if present; otherwise fall back to
# fetching a copy into the project. This avoids CMake add_subdirectory errors
# when the fetched copy references files outside the expected source tree.
set(local_pico_sdk_path "${USERHOME}/.pico-sdk/sdk/${sdkVersion}")
if(EXISTS ${local_pico_sdk_path})
    message(STATUS "Using local Pico SDK at ${local_pico_sdk_path}")
    set(PICO_SDK_FETCH_FROM_GIT OFF CACHE BOOL "Fetch Pico SDK from GitHub if no local SDK is available" FORCE)
    set(PICO_SDK_PATH "${local_pico_sdk_path}" CACHE PATH "Path to the Raspberry Pi Pico SDK" FORCE)
else()
    set(PICO_SDK_FETCH_FROM_GIT ON CACHE BOOL "Fetch Pico SDK from GitHub if no local SDK is available" FORCE)
    set(PICO_SDK_FETCH_FROM_GIT_PATH "${CMAKE_CURRENT_LIST_DIR}/.pico-sdk" CACHE FILEPATH "Location for the Pico SDK checkout" FORCE)
    set(PICO_SDK_FETCH_FROM_GIT_TAG "${sdkVersion}" CACHE STRING "Pico SDK tag" FORCE)
    unset(ENV{PICO_SDK_PATH})
    set(PICO_SDK_PATH "" CACHE PATH "Path to the Raspberry Pi Pico SDK" FORCE)
endif()
# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(rp2040 C CXX ASM)

# Flash-safety failures must be reported to MSP, not terminate the FC via assert.
add_compile_definitions(PICO_FLASH_ASSERT_ON_UNSAFE=0)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(rp2040 
                        src/main.c
                      src/hal/mpu/mpu.c
                      src/hal/rx/crossfire.c
                      src/core/attitude.c
                      src/config/fc_config.c
                      src/config/fc_config_flash.c
                      src/control/pid.c
                      src/control/rates.c
                      src/control/dynamic_sdft.c
                      src/diag/filter_diagnostic.c
                      src/diag/control_loop_diagnostic.c
                      src/diag/arm_dshot_diagnostic.c
                      src/control/gyro_filter.h
                      src/control/mixer.c
                      src/control/rpm_filter.h
                      src/hal/esc/dshot.c
                      src/hal/gps/gps.c
                      src/hal/battery/battery.c
                      src/telemetry/telemetry.c
                      src/msp/msp_protocol.c
                      src/msp/msp_usb.c
                      src/esc/four_way/four_way.c
                      src/esc/four_way/blheli_boot.c
                      src/esc/four_way/esc_bus.c
                      src/esc/four_way/hal_tinyusb.c
                      src/msp/usb_descriptors.c
                      src/diag/prearm.h
                      src/diag/diag_common.h
    )

pico_generate_pio_header(rp2040 ${CMAKE_CURRENT_LIST_DIR}/src/hal/esc/dshot.pio)

pico_set_program_name(rp2040 "rp2040")
pico_set_program_version(rp2040 "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(rp2040 0)
pico_enable_stdio_usb(rp2040 0)

# Add the standard library to the build
target_include_directories(rp2040 PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/src/msp
)

target_link_libraries(rp2040
        pico_stdlib
        pico_unique_id
        pico_multicore
        pico_flash
        tinyusb_device
        hardware_spi
        hardware_dma
        hardware_pio
        hardware_uart
        hardware_adc
        hardware_vreg
        hardware_gpio)

# Reserve two erase sectors at the end of the selected board's Flash.
# PICO_FLASH_SIZE_BYTES comes from the Pico SDK board definition, not a
# hard-coded assumption about every RP2040 module's Flash capacity.
set(FC_CONFIG_FLASH_RESERVED_BYTES 8192)
math(EXPR FC_CONFIG_FLASH_LINK_LENGTH
     "${PICO_FLASH_SIZE_BYTES} - ${FC_CONFIG_FLASH_RESERVED_BYTES}")
if(FC_CONFIG_FLASH_LINK_LENGTH LESS 65536)
    message(FATAL_ERROR "Flash is too small for firmware plus config reservation")
endif()
set(FC_CONFIG_LINKER_DIR "${CMAKE_CURRENT_BINARY_DIR}/fc_config_linker")
file(MAKE_DIRECTORY "${FC_CONFIG_LINKER_DIR}")
configure_file(
    "${CMAKE_CURRENT_LIST_DIR}/linker/pico_flash_region.ld.in"
    "${FC_CONFIG_LINKER_DIR}/pico_flash_region.ld" @ONLY)
pico_add_linker_script_override_path(rp2040 "${FC_CONFIG_LINKER_DIR}" FILES pico_flash_region.ld)

# Add the standard include files to the build
target_include_directories(rp2040 PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/src
)

pico_add_extra_outputs(rp2040)
# Emit a linker map to inspect SRAM placement (.time_critical/.data).
target_link_options(rp2040 PRIVATE
    "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/rp2040.map"
    "-Wl,--print-memory-usage"
)

# Control-loop diagnostic selection is configured in config/config.h.

# Standalone synthetic benchmark. Enable explicitly so the normal flight
# firmware remains the default target and its main() is never replaced.
option(BUILD_DYN_SDFT_DIAGNOSTIC "Build standalone SDFT/gyro-filter benchmark firmware" OFF)
if(BUILD_DYN_SDFT_DIAGNOSTIC)
    add_executable(dyn_sdft_diag
        src/diag/dyn_sdft_benchmark.c
        src/control/dynamic_sdft.c
    )
    target_include_directories(dyn_sdft_diag PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src
    )
    target_link_libraries(dyn_sdft_diag
        pico_stdlib
        hardware_timer
    )
    pico_enable_stdio_uart(dyn_sdft_diag 0)
    pico_enable_stdio_usb(dyn_sdft_diag 1)
    pico_add_extra_outputs(dyn_sdft_diag)
    target_link_options(dyn_sdft_diag PRIVATE
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/dyn_sdft_diag.map"
        "-Wl,--print-memory-usage"
    )
endif()
