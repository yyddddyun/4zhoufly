cmake_minimum_required(VERSION 4.2)

project(ToyFC VERSION 0.1.0 LANGUAGES C)

if(NOT CMAKE_TOOLCHAIN_FILE)
    message(FATAL_ERROR
        "ToyFC needs the ARMClang toolchain. Use a CMake preset, or configure with "
        "-DCMAKE_TOOLCHAIN_FILE=cmake/armclang.cmake.")
endif()

# One application for VS Code, Ninja and build.ps1. Never infer a different
# image from missing one-shot cache arguments on CMake regeneration.
option(TOYFC_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
set(drive_file "${CMAKE_CURRENT_SOURCE_DIR}/profiles/manual_1s.json")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${drive_file}")
file(READ "${drive_file}" measured)
string(JSON board GET "${measured}" board)
if(NOT board STREQUAL "ToyFC-1S-M1FR-M2FL-M3RL-M4RR")
    message(FATAL_ERROR "Unexpected motor layout in profiles/manual_1s.json")
endif()
set(manual ON)
include(cmake/drive_profile.cmake)
if(NOT DEFINED base OR base EQUAL 0)
    message(FATAL_ERROR "Set a positive hold_base_permille in profiles/manual_1s.json. Stick capture is not supported. Do not flash an old HEX.")
endif()

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_program(TOYFC_FROMELF_EXE NAMES fromelf fromelf.exe
    HINTS "${TOYFC_ARMCLANG_BIN_DIR}" REQUIRED)

set(TOYFC_CUBEMX_DIR "${CMAKE_CURRENT_SOURCE_DIR}/cubemx/ToyFC")

set(TOYFC_SOURCES
    src/bench.c src/board.c src/clock.c src/startup.c src/drive.c src/drive_pwm.c
    src/rf24.c src/telemetry.c src/pid_trace.c
    src/i2c.c src/mpu6500.c src/spl06.c
    src/attitude.c src/vertical.c src/cascade.c src/pipeline.c src/remote.c src/control_tick.c
)
set(TOYFC_HEADERS
    src/rf24.h src/telemetry.h src/pid_trace.h src/bench_debug.h src/control_tick.h src/app.h src/board.h src/clock.h src/config.h src/drive.h
    src/i2c.h src/mpu6500.h src/spl06.h src/imu_types.h
    src/attitude.h src/vertical.h src/cascade.h src/pid_tuning.h src/pipeline.h src/remote.h src/rc_packet.h
)

# CubeMX-generated Core/Src files. main.c calls toyfc_app_main() from src/bench.c.
# CubeMX's GCC startup_stm32f103xb.s, syscalls.c and sysmem.c are not used:
# ToyFC keeps its own ARMCLANG-compatible vector table in src/startup.c.
set(TOYFC_CUBEMX_SOURCES
    "${TOYFC_CUBEMX_DIR}/Core/Src/main.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/gpio.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/tim.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/usart.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/stm32f1xx_it.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/stm32f1xx_hal_msp.c"
    "${TOYFC_CUBEMX_DIR}/Core/Src/system_stm32f1xx.c"
)
set(TOYFC_CUBEMX_HEADERS
    "${TOYFC_CUBEMX_DIR}/Core/Inc/main.h"
    "${TOYFC_CUBEMX_DIR}/Core/Inc/gpio.h"
    "${TOYFC_CUBEMX_DIR}/Core/Inc/tim.h"
    "${TOYFC_CUBEMX_DIR}/Core/Inc/usart.h"
    "${TOYFC_CUBEMX_DIR}/Core/Inc/stm32f1xx_hal_conf.h"
    "${TOYFC_CUBEMX_DIR}/Core/Inc/stm32f1xx_it.h"
)
set(TOYFC_HAL_SOURCES
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c"
)

# Optimize startup code for size without slowing down the control loop.
    set_source_files_properties(
        "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c"
        "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c"
        "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c"
        "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c"
        PROPERTIES COMPILE_OPTIONS "-Oz")

foreach(_cubemx_file IN LISTS TOYFC_CUBEMX_SOURCES TOYFC_HAL_SOURCES)
    if(NOT EXISTS "${_cubemx_file}")
        message(FATAL_ERROR
            "Missing CubeMX-generated source: ${_cubemx_file}\n"
            "Regenerate the project with cubemx/generate.mxscript or STM32CubeMX.")
    endif()
endforeach()

add_executable(toyfc
    ${TOYFC_SOURCES}
    ${TOYFC_HEADERS}
    ${TOYFC_CUBEMX_SOURCES}
    ${TOYFC_CUBEMX_HEADERS}
    ${TOYFC_HAL_SOURCES}
)
set_target_properties(toyfc PROPERTIES
    OUTPUT_NAME "toyfc"
    # The programmer extension watches .axf and .bin even with a HEX filter.
    # Keep the linker's intermediate image out of its firmware picker.
    SUFFIX ".linked"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}"
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS ON
)
target_include_directories(toyfc PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${TOYFC_CUBEMX_DIR}/Core/Inc"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Inc"
    "${TOYFC_CUBEMX_DIR}/Drivers/STM32F1xx_HAL_Driver/Inc/Legacy"
    "${TOYFC_CUBEMX_DIR}/Drivers/CMSIS/Device/ST/STM32F1xx/Include"
    "${TOYFC_CUBEMX_DIR}/Drivers/CMSIS/Include"
)
target_compile_definitions(toyfc PRIVATE
    __MICROLIB=1
    USE_HAL_DRIVER
    STM32F103xB
    TOYFC_BENCH=1
    ENABLE_MOTORS=1 MANUAL_THROTTLE=1 ${drive_defs} ENABLE_LEDS=1 ENABLE_IWDG=1
    RC_SOURCE_UART=0 RF_TELEMETRY=1 MOTOR_TEST=0
)
target_compile_options(toyfc PRIVATE
    $<$<CONFIG:Release>:-O2>
    -mcpu=cortex-m3
    -mthumb
    -ffunction-sections
    -fdata-sections
    -fno-common
    -g
    -Wall
    -Wextra
)
if(TOYFC_WARNINGS_AS_ERRORS)
    target_compile_options(toyfc PRIVATE -Werror)
endif()

set(TOYFC_MAP_FILE "${CMAKE_BINARY_DIR}/toyfc.map")
target_link_options(toyfc PRIVATE
    --cpu=Cortex-M3
    --library_type=microlib
    --strict
    --entry=Reset_Handler
    "--scatter=${CMAKE_CURRENT_SOURCE_DIR}/toyfc.sct"
    --map --symbols
    --info=sizes
    "--list=${TOYFC_MAP_FILE}"
)

# Emit the firmware and the saved gains together, only after a successful link.
set(info_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/firmware_info.cmake")
set_property(TARGET toyfc APPEND PROPERTY LINK_DEPENDS "${info_script}")
add_custom_command(TARGET toyfc POST_BUILD
    BYPRODUCTS "${CMAKE_BINARY_DIR}/toyfc.hex" "${CMAKE_BINARY_DIR}/toyfc.info"
    COMMAND "${TOYFC_FROMELF_EXE}" --i32
        "--output=${CMAKE_BINARY_DIR}/toyfc.hex" "$<TARGET_FILE:toyfc>"
    COMMAND "${CMAKE_COMMAND}" "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}" "-DHOLD_BASE=${base}" -P "${info_script}"
    WORKING_DIRECTORY "${CMAKE_BINARY_DIR}"
    COMMENT "Generating toyfc.hex [MANUAL_1S]"
    VERBATIM
)

message(STATUS "ToyFC MANUAL_1S | motor outputs enabled, no VBAT protection | ${CMAKE_BINARY_DIR}/toyfc.hex")

# Optional test targets: cmake --build <build-dir> --target tests  (or: ctest)
find_program(TOYFC_POWERSHELL_EXE NAMES powershell powershell.exe pwsh pwsh.exe)
if(TOYFC_POWERSHELL_EXE)
    enable_testing()
    add_test(NAME toyfc_tests
        COMMAND "${TOYFC_POWERSHELL_EXE}" -NoProfile -ExecutionPolicy Bypass
            -File "${CMAKE_CURRENT_SOURCE_DIR}/tests/run_tests.ps1"
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    add_custom_target(tests
        COMMAND "${TOYFC_POWERSHELL_EXE}" -NoProfile -ExecutionPolicy Bypass
            -File "${CMAKE_CURRENT_SOURCE_DIR}/tests/run_tests.ps1"
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        COMMENT "Running ToyFC Cortex-M3 flight-logic tests"
        USES_TERMINAL
        VERBATIM
    )
endif()

