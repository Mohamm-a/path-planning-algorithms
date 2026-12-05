cmake_minimum_required(VERSION 3.16)

project(core_skeleton LANGUAGES CXX)

include(GNUInstallDirs)

# Every first-party translation unit is compiled with the same strict warning
# set. -Wdouble-promotion is required because the ESP32-S3 has no double FPU
# [FROM: hardware feedback, current task].
set(ROBOT_CORE_WARNINGS -Wall -Wextra -Wpedantic -Wdouble-promotion -Werror)

# Header-only core. No external dependencies [FROM: AGENTS.md section 4].
# Build-tree and install-tree include paths are separated so the exported
# package points at the installed headers [FROM: Phase A plan, approved].
add_library(core INTERFACE)
target_include_directories(core INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_features(core INTERFACE cxx_std_17)

# Floating-point contraction is pinned off. GCC contracts by default on Xtensa
# and may fuse across statements, Apple clang contracts within one expression,
# so only "off" is one rule set that every compiler and platform agrees on
# [FROM: hardware feedback, section 9]. The option is INTERFACE so consumers
# inherit it; a consumer that passes -ffp-contract=fast later still overrides it.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    list(APPEND ROBOT_CORE_WARNINGS -ffp-contract=off)
    target_compile_options(core INTERFACE -ffp-contract=off)
endif()

# DEPRECATED verification-only double build. Float is the supported production
# and ESP-32 configuration. Do not mix this with the float build: `real` changes
# every struct layout, so all translation units in a target must agree.
# Retained only so historical experiments still configure; not a release gate.
option(ROBOT_CORE_REAL_DOUBLE "DEPRECATED: build the core with real = double (verification only)" OFF)
if(ROBOT_CORE_REAL_DOUBLE)
    target_compile_definitions(core INTERFACE CORE_REAL_DOUBLE)
endif()

# Odometry implementation. Kept out of the header-only core target so the
# core interface stays include-only [FROM: Phase A plan approval].
add_library(core_odometry STATIC src/odometry.cpp)
target_link_libraries(core_odometry PUBLIC core)
target_compile_options(core_odometry PRIVATE ${ROBOT_CORE_WARNINGS})

# Map manager implementation (grid storage is caller-owned). Kept out of the
# header-only core target, matching core_odometry [FROM: Phase A plan approval].
add_library(core_map STATIC src/map_manager.cpp)
target_link_libraries(core_map PUBLIC core)
target_compile_options(core_map PRIVATE ${ROBOT_CORE_WARNINGS})

# Global planner implementation (A*, stubs, factory, replan trigger). Kept out
# of the header-only core target, matching core_map [FROM: Phase A plan approval].
add_library(core_global_planner STATIC src/global_planner_manager.cpp)
target_link_libraries(core_global_planner PUBLIC core)
target_compile_options(core_global_planner PRIVATE ${ROBOT_CORE_WARNINGS})

# TEB local planner implementation (bicycle rollout, projected descent). Kept
# out of the header-only core target, matching core_global_planner
# [FROM: Phase A plan approval].
add_library(core_teb_local_planner STATIC src/teb_local_planner.cpp)
target_link_libraries(core_teb_local_planner PUBLIC core)
target_compile_options(core_teb_local_planner PRIVATE ${ROBOT_CORE_WARNINGS})

# Output converter implementation. Matches the per-stage libraries above.
add_library(core_output_converter STATIC src/output_converter.cpp)
target_link_libraries(core_output_converter PUBLIC core)
target_compile_options(core_output_converter PRIVATE ${ROBOT_CORE_WARNINGS})

# Core facade: owns the stages and runs the pipeline in step() [FROM: Phase A
# plan approval, decision D1]. Links every stage library.
add_library(core_facade STATIC src/core.cpp)
target_link_libraries(core_facade PUBLIC core core_odometry core_map core_global_planner core_teb_local_planner core_output_converter)
target_compile_options(core_facade PRIVATE ${ROBOT_CORE_WARNINGS})

# Compile-only check: includes every public and stage header. Not a test. Not
# installed or exported.
add_library(core_compile_check OBJECT src/compile_check.cpp)
target_link_libraries(core_compile_check PRIVATE core)
target_compile_options(core_compile_check PRIVATE ${ROBOT_CORE_WARNINGS})

# Opt-in end-to-end wall simulation. Off by default and not installed. Build
# it with the placeholder values as -D flags in CMAKE_CXX_FLAGS so the core
# libraries and the simulation are compiled with the same values.
option(ROBOT_CORE_BUILD_SIM "Build the end-to-end wall simulation" OFF)
if(ROBOT_CORE_BUILD_SIM)
    add_executable(wall_sim sim/wall_sim.cpp)
    target_link_libraries(wall_sim PRIVATE core_facade)
    target_compile_options(wall_sim PRIVATE ${ROBOT_CORE_WARNINGS})

    # Safety regression harness (C1 no-goal cache, C3 horizon bound, L1/L2
    # storage overlap). Sim-only, like wall_sim.
    add_executable(core_regression sim/core_regression.cpp)
    target_link_libraries(core_regression PRIVATE core_facade)
    target_compile_options(core_regression PRIVATE ${ROBOT_CORE_WARNINGS})

    # Deterministic acceptance test: a straight corridor and a room with one
    # block. Chosen so no decision sits near its threshold, which makes it
    # usable as the ESP32 acceptance check [FROM: Phase A approval, B1-B8].
    add_executable(acceptance_sim sim/acceptance_sim.cpp)
    target_link_libraries(acceptance_sim PRIVATE core_facade)
    target_compile_options(acceptance_sim PRIVATE ${ROBOT_CORE_WARNINGS})
endif()

# ---------------------------------------------------------------------------
# Installation and package export
# ---------------------------------------------------------------------------
# Consumers: find_package(robot_core REQUIRED) then
# target_link_libraries(my_robot PRIVATE robot_core::core_facade).

set(ROBOT_CORE_TARGETS
    core
    core_odometry
    core_map
    core_global_planner
    core_teb_local_planner
    core_output_converter
    core_facade)

install(TARGETS ${ROBOT_CORE_TARGETS}
    EXPORT robot_core_targets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# Public and stage headers, including placeholders.hpp. Installed as-is.
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT robot_core_targets
    FILE robot_core-targets.cmake
    NAMESPACE robot_core::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_core)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/robot_core-config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/robot_core-config.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_core)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/robot_core-config.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/robot_core)
