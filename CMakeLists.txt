cmake_minimum_required(VERSION 3.20)
project(sensor_stream VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(SENSOR_BUILD_TESTS "Build unit tests" ON)
option(SENSOR_WERROR "Treat warnings as errors" ON)
set(SENSOR_SANITIZER "" CACHE STRING "Sanitizer to enable: address, thread, undefined (empty = none)")

# Sanitizers apply to every target, GoogleTest included: TSan needs the whole
# program instrumented to avoid false reports.
if(SENSOR_SANITIZER)
  add_compile_options(-fsanitize=${SENSOR_SANITIZER} -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=${SENSOR_SANITIZER})
  if(SENSOR_SANITIZER STREQUAL "undefined")
    add_compile_options(-fno-sanitize-recover=all) # fail the test, do not just print
  endif()
endif()

find_package(Threads REQUIRED)

# Warnings only for our own code, not third-party.
add_library(sensor_warnings INTERFACE)
target_compile_options(sensor_warnings INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
  -Wold-style-cast -Wnon-virtual-dtor -Woverloaded-virtual
  $<$<BOOL:${SENSOR_WERROR}>:-Werror>)

add_library(sensor_core
  src/types.cpp
  src/simulator.cpp
  src/tracker.cpp
  src/anomaly_detector.cpp
  src/processor.cpp
  src/pipeline.cpp)
target_include_directories(sensor_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(sensor_core PUBLIC Threads::Threads PRIVATE sensor_warnings)

add_executable(sensor_app src/main.cpp)
target_link_libraries(sensor_app PRIVATE sensor_core sensor_warnings)

if(SENSOR_BUILD_TESTS)
  enable_testing()
  find_package(GTest 1.12 QUIET)
  if(NOT GTest_FOUND)
    include(FetchContent)
    FetchContent_Declare(googletest
      URL https://github.com/google/googletest/releases/download/v1.15.2/googletest-1.15.2.tar.gz
      DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
  endif()

  add_executable(sensor_tests
    tests/matrix_test.cpp
    tests/ring_buffer_test.cpp
    tests/simulator_test.cpp
    tests/kalman_filter_test.cpp
    tests/anomaly_detector_test.cpp
    tests/pipeline_test.cpp)
  target_link_libraries(sensor_tests PRIVATE sensor_core sensor_warnings GTest::gtest_main)

  include(GoogleTest)
  gtest_discover_tests(sensor_tests DISCOVERY_TIMEOUT 30)
endif()
