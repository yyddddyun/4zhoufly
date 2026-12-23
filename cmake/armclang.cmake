# CMake toolchain for ToyFC using Keil MDK's Arm Compiler for Embedded 6.
#
# Override the compiler directory if Keil is installed elsewhere:
#   -DTOYFC_ARMCLANG_BIN_DIR=C:/Keil_v5/ARM/ARMCLANG/bin

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m3)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(NOT DEFINED TOYFC_ARMCLANG_BIN_DIR OR "${TOYFC_ARMCLANG_BIN_DIR}" STREQUAL "")
    if(EXISTS "C:/keil5/ARM/ARMCLANG/bin/armclang.exe")
        set(TOYFC_ARMCLANG_BIN_DIR "C:/keil5/ARM/ARMCLANG/bin"
            CACHE PATH "Directory containing armclang, armlink and armar")
    endif()
endif()

find_program(TOYFC_ARMCLANG_EXE NAMES armclang armclang.exe
    HINTS "${TOYFC_ARMCLANG_BIN_DIR}" REQUIRED)
find_program(TOYFC_ARMLINK_EXE NAMES armlink armlink.exe
    HINTS "${TOYFC_ARMCLANG_BIN_DIR}" REQUIRED)
find_program(TOYFC_ARMAR_EXE NAMES armar armar.exe
    HINTS "${TOYFC_ARMCLANG_BIN_DIR}" REQUIRED)

set(CMAKE_C_COMPILER "${TOYFC_ARMCLANG_EXE}" CACHE FILEPATH "" FORCE)
set(CMAKE_LINKER "${TOYFC_ARMLINK_EXE}" CACHE FILEPATH "" FORCE)
set(CMAKE_AR "${TOYFC_ARMAR_EXE}" CACHE FILEPATH "" FORCE)
set(CMAKE_C_COMPILER_TARGET "arm-arm-none-eabi")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)

