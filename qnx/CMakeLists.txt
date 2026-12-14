# Host build of the portable Guardian core, the host runtime and the unit tests.
# The QNX runtime (src/main_qnx.cpp) is built with the Makefile and qcc instead.
cmake_minimum_required(VERSION 3.10)
project(gripguard CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(gg_core STATIC
  src/types.cpp src/config.cpp src/protocol.cpp src/validator.cpp src/envelope.cpp
  src/estimator.cpp src/governor.cpp src/state_machine.cpp src/monitor.cpp src/guardian.cpp
  src/platform.cpp src/runtime_common.cpp)
target_include_directories(gg_core PUBLIC include)
if(MSVC)
  target_compile_options(gg_core PUBLIC /W4)
else()
  target_compile_options(gg_core PUBLIC -Wall -Wextra -Wno-unused-parameter)
endif()
if(WIN32)
  target_link_libraries(gg_core PUBLIC ws2_32)
  if(MINGW)
    target_compile_definitions(gg_core PUBLIC __USE_MINGW_ANSI_STDIO=1)
  endif()
endif()

add_executable(gg_guardian_host src/main_host.cpp)
target_link_libraries(gg_guardian_host gg_core)

add_executable(gg_tests tests/test_main.cpp)
target_link_libraries(gg_tests gg_core)

enable_testing()
add_test(NAME unit COMMAND gg_tests ${CMAKE_CURRENT_SOURCE_DIR}/../test_vectors/protocol_vectors.txt)
