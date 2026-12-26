# SPDX-License-Identifier: GPL-3.0-only
cmake_minimum_required(VERSION 3.15)
project(DMXAbstractionLib VERSION 1.1.0 LANGUAGES C)

option(DMX_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(DMX_BUILD_STATIC       "Build a static library instead of a shared one" OFF)
option(DMX_HAL_RTS_ENABLE     "Windows: keep RTS asserted while the port is open" OFF)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(STATUS "dmx_ft232: building 64-bit  (Python must be 64-bit)")
else()
    message(STATUS "dmx_ft232: building 32-bit  (Python must be 32-bit)")
endif()

set(DMX_SOURCES src/dmx_core.c)
if(WIN32)
    list(APPEND DMX_SOURCES src/hal_win32.c)
else()
    list(APPEND DMX_SOURCES src/hal_posix.c)
endif()

if(DMX_BUILD_STATIC)
    add_library(dmx_ft232 STATIC ${DMX_SOURCES})
    target_compile_definitions(dmx_ft232 PUBLIC DMX_STATIC)
else()
    add_library(dmx_ft232 SHARED ${DMX_SOURCES})
    target_compile_definitions(dmx_ft232 PRIVATE DMX_BUILDING_DLL)
endif()

target_include_directories(dmx_ft232
    PUBLIC  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
            $<INSTALL_INTERFACE:include>
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

if(MSVC)
    target_compile_options(dmx_ft232 PRIVATE /W4 /utf-8 $<$<BOOL:${DMX_WARNINGS_AS_ERRORS}>:/WX>)
else()
    target_compile_options(dmx_ft232 PRIVATE -Wall -Wextra -Wpedantic -fvisibility=hidden
        $<$<BOOL:${DMX_WARNINGS_AS_ERRORS}>:-Werror>)
endif()

if(WIN32)
    target_link_libraries(dmx_ft232 PRIVATE winmm)
    if(DMX_HAL_RTS_ENABLE)
        target_compile_definitions(dmx_ft232 PRIVATE DMX_HAL_RTS_ENABLE=1)
    endif()

    set_target_properties(dmx_ft232 PROPERTIES PREFIX "")
else()
    find_package(Threads REQUIRED)
    target_link_libraries(dmx_ft232 PRIVATE Threads::Threads)
endif()

install(TARGETS dmx_ft232
        RUNTIME DESTINATION bin
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib)
install(FILES include/dmx_ft232.h DESTINATION include)

install(FILES LICENSE README.md DESTINATION share/doc/DMXAbstractionLib)

option(BUILD_TESTING "Build hardware-free tests" OFF)
if(BUILD_TESTING)
    enable_testing()
    # Keep platform clocks and threads, substituting only serial I/O.
    if(WIN32)
        set(platform src/hal_win32.c)
    else()
        set(platform src/hal_posix.c)
    endif()
    add_library(test_platform OBJECT ${platform})
    foreach(fn port_open port_close port_send_break port_write port_purge_tx tx_margin_us)
        target_compile_definitions(test_platform PRIVATE hal_${fn}=real_${fn})
    endforeach()
    add_executable(dmx_core_test tests/test.c tests/mock_port.c src/dmx_core.c)
    target_compile_definitions(dmx_core_test PRIVATE DMX_STATIC)
    target_include_directories(dmx_core_test PRIVATE include src)
    target_link_libraries(dmx_core_test PRIVATE test_platform)
    if(WIN32)
        target_link_libraries(dmx_core_test PRIVATE winmm)
    else()
        target_link_libraries(dmx_core_test PRIVATE Threads::Threads)
    endif()
    if(MSVC)
        target_compile_options(test_platform PRIVATE /utf-8)
        target_compile_options(dmx_core_test PRIVATE /utf-8)
    endif()
    add_test(NAME core COMMAND dmx_core_test)
    if(NOT DMX_BUILD_STATIC)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(NAME ctypes COMMAND Python3::Interpreter -X utf8
                 "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_dmx_ctypes.py" --lib "$<TARGET_FILE:dmx_ft232>")
    endif()
endif()

option(DMX_BUILD_EXAMPLES "Build the C transmitter example" OFF)
if(DMX_BUILD_EXAMPLES)
    add_executable(dmx_basic examples/basic.c)
    target_link_libraries(dmx_basic PRIVATE dmx_ft232)
    if(MSVC)
        target_compile_options(dmx_basic PRIVATE /utf-8)
    endif()
endif()
