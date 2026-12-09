# SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
# SPDX-License-Identifier: GPL-3.0-or-later

cmake_minimum_required(VERSION 3.22)

# A plain `cmake -S . -B ...` also selects the project's cross toolchain.
# An explicit toolchain (including one supplied by a preset) takes precedence.
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-clang.cmake"
        CACHE FILEPATH "Cross-compilation toolchain")
endif()

project(garnet LANGUAGES C CXX ASM)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build configuration" FORCE)
endif()

set(Python3_FIND_VIRTUALENV ONLY)
set(Python3_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/tools/.venv")
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

set(CMAKE_C_FLAGS_DEBUG "-Og -g3")
set(CMAKE_C_FLAGS_RELEASE "-Os -g3")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3")
set(CMAKE_CXX_FLAGS_RELEASE "-Os -g3")

# Shared by application, generated board code, and HAL/LL.
add_library(garnet_mcu INTERFACE)
target_compile_options(garnet_mcu INTERFACE
    -mthumb -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    "$<$<COMPILE_LANGUAGE:C,CXX>:-Wall;-fdata-sections;-ffunction-sections>"
    "$<$<COMPILE_LANGUAGE:CXX>:-fno-rtti;-fno-exceptions;-fno-threadsafe-statics>"
    "$<$<COMPILE_LANGUAGE:ASM>:-x;assembler-with-cpp>"
)
target_link_options(garnet_mcu INTERFACE
    -mthumb -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard
    -fno-rtti -fno-exceptions
)

# our custom adapter for cubemx,
# never adding the generated CubeMX project directly
add_subdirectory(cmake/cubemx)

# Main application target
add_executable(garnet
    platform/startup.cpp

    src/base/utils.cpp
    src/base/panic.cpp
    src/base/coro/port_stm32.cpp
    src/base/coro/executor.cpp

    src/drivers/ll_helper.cpp
    src/drivers/i2c_bus.cpp
    src/drivers/uart.cpp

    src/services/fumi/wirecodec.cpp
    src/services/fumi/shared.cpp
    src/services/fumi/logger.cpp
    src/services/fumi/cmdpipe.cpp
    src/services/hermes.cpp
    src/services/janus.cpp

    src/control/ctrloop.cpp

    src/main.cpp
)

target_include_directories(garnet PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")

set_target_properties(garnet PROPERTIES SUFFIX ".elf")
target_link_libraries(garnet PRIVATE cubemx::cubemx m)

# HAL/LL without LTO.
# TODO(masshiroio): make everything compile with LTO
foreach(target IN ITEMS garnet cubemx_board)
    target_compile_options(${target} PRIVATE -flto -fno-strict-aliasing)
endforeach()

# Keep startup loops free of libc memcpy/memset lowering before .data/.bss init.
set_source_files_properties(platform/startup.cpp PROPERTIES
    COMPILE_OPTIONS "-fno-builtin"
)

set(garnet_linker_script "${CMAKE_CURRENT_SOURCE_DIR}/platform/STM32G474XX_FLASH.ld")
target_link_options(garnet PRIVATE
    -flto -fno-strict-aliasing
    -nostartfiles
    "-T${garnet_linker_script}"
    "LINKER:-Map=$<TARGET_FILE_DIR:garnet>/garnet.map"
    LINKER:--gc-sections
    LINKER:--print-memory-usage
    LINKER:--build-id=sha1
)
set_property(TARGET garnet APPEND PROPERTY LINK_DEPENDS "${garnet_linker_script}")
set_property(TARGET garnet APPEND PROPERTY ADDITIONAL_CLEAN_FILES
    "$<TARGET_FILE_DIR:garnet>/garnet.map")

add_custom_command(
    TARGET garnet POST_BUILD

    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_fumicon_json.py"
        "$<TARGET_FILE:garnet>" "${CMAKE_CURRENT_BINARY_DIR}/fumicon.json"

    BYPRODUCTS
        ${CMAKE_CURRENT_BINARY_DIR}/fumicon.json

    COMMENT "Generating fumicon firmware metadata fumicon.json..."
    VERBATIM
)

option(GARNET_ENABLE_FLASH "Provide the OpenOCD flash target" ON)
if(GARNET_ENABLE_FLASH)
    find_program(OPENOCD_BIN openocd REQUIRED)
    add_custom_target(flash
        COMMAND "${OPENOCD_BIN}"
            -f interface/stlink.cfg
            -f target/stm32g4x.cfg
            -c "program {$<TARGET_FILE:garnet>} verify reset exit"
        DEPENDS garnet
        USES_TERMINAL
        VERBATIM
        COMMENT "Flashing garnet via OpenOCD"
    )
endif()
