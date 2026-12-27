# SPDX-License-Identifier: MIT
# Copyright (c) 2026 bnYekta

cmake_minimum_required(VERSION 3.16)

project(
  HexaGrav
  VERSION 1.0.0
  DESCRIPTION "Zero-heap, hardware-agnostic C++ hexapod kinematics, gravity compensation, and planetary locomotion engine"
  LANGUAGES CXX
)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(CTest)

option(HEXAGRAV_BUILD_TESTS "Build C++ unit test executables and MCU footprint benchmark" ON)
option(HEXAGRAV_BUILD_EXAMPLES "Build native CMake examples" ON)
option(HEXAGRAV_STRICT_WARNINGS "Compile HexaGrav with strict compiler warnings" ON)
option(HEXAGRAV_USE_CPP11 "Compile using C++11 standard instead of C++17" OFF)

set(HEXAGRAV_SOURCES
  src/Kinematics.cpp
  src/GravityComp.cpp
  src/MotionProfile.cpp
  src/GaitEngine.cpp
  src/PowerBudget.cpp
  src/SafetyGuard.cpp
  src/ServoAdapter.cpp
)

set(HEXAGRAV_HEADERS
  src/HexaGrav.h
  src/HexaGravConfig.h
  src/HexaGravTypes.h
  src/Kinematics.h
  src/GravityComp.h
  src/MotionProfile.h
  src/GaitEngine.h
  src/PowerBudget.h
  src/SafetyGuard.h
  src/ServoAdapter.h
)

add_library(hexagrav STATIC ${HEXAGRAV_SOURCES} ${HEXAGRAV_HEADERS})
add_library(HexaGrav::hexagrav ALIAS hexagrav)

if(HEXAGRAV_USE_CPP11)
  target_compile_features(hexagrav PUBLIC cxx_std_11)
else()
  target_compile_features(hexagrav PUBLIC cxx_std_17)
endif()

set_target_properties(hexagrav PROPERTIES CXX_EXTENSIONS OFF)

target_include_directories(hexagrav
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/hexagrav>
)

if(HEXAGRAV_STRICT_WARNINGS)
  if(MSVC)
    target_compile_options(hexagrav PRIVATE /W4 /WX)
  else()
    target_compile_options(hexagrav PRIVATE -Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)
  endif()
endif()

if(HEXAGRAV_BUILD_EXAMPLES)
  add_executable(hexagrav_native_demo examples/06_Native_CMake_Demo/main.cpp)
  target_link_libraries(hexagrav_native_demo PRIVATE HexaGrav::hexagrav)
  if(HEXAGRAV_STRICT_WARNINGS AND NOT MSVC)
    target_compile_options(hexagrav_native_demo PRIVATE -Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)
  endif()
endif()

if(BUILD_TESTING AND HEXAGRAV_BUILD_TESTS)
  set(HEXAGRAV_TEST_NAMES
    test_kinematics
    test_gravity_and_power
    test_gait_and_motion
    test_safety_and_servo360
  )

  foreach(TEST_NAME IN LISTS HEXAGRAV_TEST_NAMES)
    add_executable(${TEST_NAME} tests/${TEST_NAME}.cpp)
    target_link_libraries(${TEST_NAME} PRIVATE HexaGrav::hexagrav)
    if(HEXAGRAV_STRICT_WARNINGS AND NOT MSVC)
      target_compile_options(${TEST_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)
    endif()
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
  endforeach()

  add_executable(bench_mcu_footprint tests/bench_mcu_footprint.cpp)
  target_link_libraries(bench_mcu_footprint PRIVATE HexaGrav::hexagrav)
  if(HEXAGRAV_STRICT_WARNINGS AND NOT MSVC)
    target_compile_options(bench_mcu_footprint PRIVATE -Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow)
  endif()
endif()

install(TARGETS hexagrav
  EXPORT HexaGravTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

install(FILES include/hexagrav/HexaGrav.hpp ${HEXAGRAV_HEADERS}
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/hexagrav
)

install(EXPORT HexaGravTargets
  FILE HexaGravTargets.cmake
  NAMESPACE HexaGrav::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/HexaGrav
)

configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/HexaGravConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/HexaGravConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/HexaGrav
)

write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/HexaGravConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/HexaGravConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/HexaGravConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/HexaGrav
)
