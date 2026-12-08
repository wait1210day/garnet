# SPDX-FileCopyrightText: 2026 masshiroio <masshirosora.io@gmail.com>
# SPDX-License-Identifier: GPL-3.0-or-later

cmake_minimum_required(VERSION 3.22)

project(garnet_host_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(GARNET_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../src")

option(GARNET_TEST_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" ON)

set(SAN_FLAGS "")
if(GARNET_TEST_SANITIZERS)
    set(SAN_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer)
endif()

# Compile ecr with embedded-equivalent flags (-fno-exceptions -fno-rtti)
# so any accidental exception/RTTI usage fails immediately on host.
add_library(ecr STATIC
    "${GARNET_SRC_DIR}/base/coro/executor.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/coro/port_host.cpp"
)
target_include_directories(ecr PUBLIC "${GARNET_SRC_DIR}")
target_compile_definitions(ecr PUBLIC ECR_HOST_TEST=1)
target_compile_options(ecr PRIVATE
    -Wall -Wextra -Wpedantic
    -fno-exceptions -fno-rtti
    ${SAN_FLAGS}
)
target_link_options(ecr PUBLIC ${SAN_FLAGS})

enable_testing()
find_package(GTest REQUIRED)
include(GoogleTest)

add_executable(test_ecr
    "${CMAKE_CURRENT_SOURCE_DIR}/coro/test_ecr.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/coro/test_sync.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/coro/test_queue.cpp"
)
target_link_libraries(test_ecr PRIVATE
    ecr
    GTest::gtest_main
)
target_compile_options(test_ecr PRIVATE
    -Wall -Wextra
    ${SAN_FLAGS}
)

gtest_discover_tests(test_ecr)
