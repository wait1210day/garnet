# SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
# SPDX-License-Identifier: GPL-3.0-or-later

# Cross-compilation environment for Arm Toolchain for Embedded (ATfE).
# Locate ATfE via -DATFE_ROOT=<path>, the ATFE_ROOT environment variable,
# or by having ATfE's bin/ directory on PATH.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(_atfe_root "")
if(DEFINED ATFE_ROOT AND NOT "${ATFE_ROOT}" STREQUAL "")
    set(_atfe_root "${ATFE_ROOT}")
elseif(DEFINED ENV{ATFE_ROOT} AND NOT "$ENV{ATFE_ROOT}" STREQUAL "")
    set(_atfe_root "$ENV{ATFE_ROOT}")
endif()

if(NOT "${_atfe_root}" STREQUAL "")
    find_program(CMAKE_C_COMPILER clang HINTS "${_atfe_root}/bin" NO_DEFAULT_PATH REQUIRED)
    find_program(CMAKE_CXX_COMPILER clang++ HINTS "${_atfe_root}/bin" NO_DEFAULT_PATH REQUIRED)
else()
    find_program(CMAKE_C_COMPILER clang REQUIRED)
    find_program(CMAKE_CXX_COMPILER clang++ REQUIRED)
endif()
set(CMAKE_ASM_COMPILER "${CMAKE_C_COMPILER}")

get_filename_component(_atfe_bin_dir "${CMAKE_C_COMPILER}" DIRECTORY)
set(_atfe_cfg_file "${_atfe_bin_dir}/llvmlibc.cfg")
if(NOT EXISTS "${_atfe_cfg_file}")
    message(FATAL_ERROR
        "Found clang at '${CMAKE_C_COMPILER}', but '${_atfe_cfg_file}' is missing. "
        "Please point ATFE_ROOT (env or -DATFE_ROOT=...) to your Arm Toolchain for Embedded "
        "installation, or prepend its bin/ directory to PATH.")
endif()

find_program(CMAKE_AR llvm-ar HINTS "${_atfe_bin_dir}" NO_DEFAULT_PATH REQUIRED)
find_program(CMAKE_RANLIB llvm-ranlib HINTS "${_atfe_bin_dir}" NO_DEFAULT_PATH REQUIRED)
find_program(CMAKE_OBJCOPY llvm-objcopy HINTS "${_atfe_bin_dir}" NO_DEFAULT_PATH REQUIRED)
find_program(CMAKE_OBJDUMP llvm-objdump HINTS "${_atfe_bin_dir}" NO_DEFAULT_PATH REQUIRED)
find_program(CMAKE_SIZE llvm-size HINTS "${_atfe_bin_dir}" NO_DEFAULT_PATH REQUIRED)

set(CMAKE_C_COMPILER_TARGET arm-none-eabi)
set(CMAKE_CXX_COMPILER_TARGET arm-none-eabi)
set(CMAKE_ASM_COMPILER_TARGET arm-none-eabi)

set(_atfe_cfg "--config=${_atfe_cfg_file}")
set(CMAKE_C_FLAGS_INIT "${_atfe_cfg}")
set(CMAKE_CXX_FLAGS_INIT "${_atfe_cfg}")
set(CMAKE_ASM_FLAGS_INIT "${_atfe_cfg}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${_atfe_cfg} -fuse-ld=lld")
