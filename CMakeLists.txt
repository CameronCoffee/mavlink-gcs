cmake_minimum_required(VERSION 3.20)
project(mavlink_gcs LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

include(FetchContent)

# MAVLink: header-only C library generated from the official message definitions.
# Pinned to a full commit hash (2026-12-01): git verifies the content against it, so every
# build uses exactly these headers. To update: replace the hash with a newer commit.
# Previously GIT_TAG was master.
FetchContent_Declare(mavlink
  GIT_REPOSITORY https://github.com/mavlink/c_library_v2.git
  GIT_TAG        1a82fdbcbb05c6b6004056fec99c99d700e079b6)
FetchContent_Declare(googletest
  GIT_REPOSITORY https://github.com/google/googletest.git
  GIT_TAG        v1.15.2
  GIT_SHALLOW    TRUE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(mavlink googletest)

add_library(mavlink_headers INTERFACE)
# SYSTEM: don't apply our warning flags to the generated headers
target_include_directories(mavlink_headers SYSTEM INTERFACE ${mavlink_SOURCE_DIR})

add_library(gcs_core
  src/command.cpp
  src/console.cpp
  src/copter.cpp
  src/flight_test.cpp
  src/ground_station.cpp
  src/mavlink_link.cpp
  src/mission.cpp
  src/mission_service.cpp
  src/plan_executor.cpp
  src/plans.cpp
  src/submarine.cpp
  src/telemetry.cpp
  src/tcp_transport.cpp
  src/vehicle.cpp
  src/vehicle_session.cpp)
target_include_directories(gcs_core PUBLIC include)
target_link_libraries(gcs_core PUBLIC mavlink_headers)
target_compile_options(gcs_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(gcs src/main.cpp)
target_link_libraries(gcs PRIVATE gcs_core)
target_compile_options(gcs PRIVATE -Wall -Wextra -Wpedantic)

# End-to-end flight test against a live vehicle (run by CI against ArduPilot SITL).
add_executable(flight_test e2e/flight_test_main.cpp)
target_link_libraries(flight_test PRIVATE gcs_core)
target_compile_options(flight_test PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(gcs_tests
  tests/test_commands.cpp
  tests/test_console.cpp
  tests/test_flight_test.cpp
  tests/test_ground_station.cpp
  tests/test_mavlink_link.cpp
  tests/test_mission.cpp
  tests/test_mission_service.cpp
  tests/test_plan_executor.cpp
  tests/test_plans.cpp
  tests/test_telemetry.cpp
  tests/test_vehicle.cpp
  tests/test_vehicle_session.cpp)
target_link_libraries(gcs_tests PRIVATE gcs_core GTest::gmock GTest::gtest_main)
target_compile_options(gcs_tests PRIVATE -Wall -Wextra)

include(GoogleTest)
gtest_discover_tests(gcs_tests NO_PRETTY_VALUES)   # each TEST becomes its own ctest entry
