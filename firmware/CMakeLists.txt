# VoltGuard BMS firmware — host build (unit tests + SIL shared library).
# The STM32 target is built with port/stm32f446/Makefile.
cmake_minimum_required(VERSION 3.16)
project(voltguard_bms C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(WARN -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion
         -Wstrict-prototypes -Wmissing-prototypes -Wcast-align -Wundef -Werror)

file(GLOB CORE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/core/src/*.c)
add_library(voltguard_core STATIC ${CORE_SRC})
target_include_directories(voltguard_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_compile_options(voltguard_core PRIVATE ${WARN})
target_link_libraries(voltguard_core PUBLIC m)

# Shared library used by the Python software-in-the-loop simulation.
add_library(voltguard_sil SHARED ${CORE_SRC})
target_include_directories(voltguard_sil PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/core/include)
target_compile_options(voltguard_sil PRIVATE ${WARN})
target_link_libraries(voltguard_sil PUBLIC m)

option(VOLTGUARD_SANITIZE "Build the core and tests with ASan/UBSan" OFF)
if(VOLTGUARD_SANITIZE)
  target_compile_options(voltguard_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  target_link_options(voltguard_core PUBLIC -fsanitize=address,undefined)
endif()

enable_testing()
file(GLOB TEST_SRC ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.c)
foreach(t ${TEST_SRC})
  get_filename_component(name ${t} NAME_WE)
  add_executable(${name} ${t})
  target_link_libraries(${name} voltguard_core)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Werror)
  if(VOLTGUARD_SANITIZE)
    target_compile_options(${name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    target_link_options(${name} PRIVATE -fsanitize=address,undefined)
  endif()
  add_test(NAME ${name} COMMAND ${name})
endforeach()
