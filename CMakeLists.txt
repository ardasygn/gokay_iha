cmake_minimum_required(VERSION 3.20)

project(gokay_native LANGUAGES C CXX)

option(GOKAY_BUILD_RPI_HW "Enable Raspberry Pi 4 hardware targets and flags" OFF)
option(GOKAY_BUILD_TESTS "Build C11 and C++20 unit tests" ON)
option(GOKAY_ENABLE_SANITIZERS "Enable ASan and UBSan on GOKAY native targets" OFF)
option(GOKAY_ENABLE_TSAN "Enable ThreadSanitizer (TSan) on GOKAY native targets" OFF)

if(GOKAY_ENABLE_SANITIZERS AND GOKAY_ENABLE_TSAN)
    message(FATAL_ERROR "GOKAY_ENABLE_SANITIZERS and GOKAY_ENABLE_TSAN cannot both be ON")
endif()

find_package(Threads REQUIRED)

function(gokay_apply_strict_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /WX)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Werror)
    endif()
endfunction()

function(gokay_apply_sanitizers target_name)
    if(MSVC)
        return()
    endif()
    if(GOKAY_ENABLE_SANITIZERS)
        target_compile_options(${target_name} PRIVATE
            -fsanitize=address,undefined
            -fno-omit-frame-pointer
        )
        target_link_options(${target_name} PRIVATE
            -fsanitize=address,undefined
        )
    elseif(GOKAY_ENABLE_TSAN)
        target_compile_options(${target_name} PRIVATE
            -fsanitize=thread
            -fno-omit-frame-pointer
        )
        target_link_options(${target_name} PRIVATE
            -fsanitize=thread
        )
    endif()
endfunction()

# ==============================================================================
# 1. Pure C11 Shared Memory ABI, Atomic Ops & MAVLink v2 Wire Codec
#    (ZERO malloc/calloc/realloc/free, ZERO libstdc++, ZERO libzmq)
# ==============================================================================
add_library(gokay_c_abi STATIC
    c/src/shm_atomic_ops.c
    c/src/mavlink_v2_wire.c
)
add_library(gokay::c_abi ALIAS gokay_c_abi)

target_include_directories(gokay_c_abi
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/c/include"
)

set_target_properties(gokay_c_abi PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)

gokay_apply_strict_warnings(gokay_c_abi)
gokay_apply_sanitizers(gokay_c_abi)

if(GOKAY_BUILD_RPI_HW)
    target_compile_definitions(gokay_c_abi PUBLIC GOKAY_BUILD_RPI_HW=1)
else()
    target_compile_definitions(gokay_c_abi PUBLIC GOKAY_BUILD_RPI_HW=0)
endif()

# ==============================================================================
# 1b. Pure C11 Safety Daemon Library & Executable (gokay_safetyd — Issue #6)
#     (ZERO malloc/calloc/realloc/free, ZERO libstdc++, ZERO libzmq)
# ==============================================================================
add_library(gokay_safetyd_lib STATIC
    c/safety_daemon/gokay_safetyd_core.c
)
target_include_directories(gokay_safetyd_lib
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/c/include"
)
target_link_libraries(gokay_safetyd_lib
    PUBLIC
        gokay_c_abi
)
set_target_properties(gokay_safetyd_lib PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
)
gokay_apply_strict_warnings(gokay_safetyd_lib)
gokay_apply_sanitizers(gokay_safetyd_lib)

add_executable(gokay_safetyd
    c/safety_daemon/gokay_safetyd.c
)
set_target_properties(gokay_safetyd PROPERTIES
    C_STANDARD 11
    C_STANDARD_REQUIRED ON
    C_EXTENSIONS OFF
    LINKER_LANGUAGE C
)
target_link_libraries(gokay_safetyd PRIVATE gokay_safetyd_lib gokay_c_abi)
gokay_apply_strict_warnings(gokay_safetyd)
gokay_apply_sanitizers(gokay_safetyd)

# ==============================================================================
# 2. Optional libzmq Discovery (Non-RT Control Plane; NEVER linked to gokay_c_abi)
# ==============================================================================
set(GOKAY_ZMQ_FOUND FALSE)
if(NOT CMAKE_CROSSCOMPILING OR GOKAY_RPI_SYSROOT)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
        pkg_check_modules(LIBZMQ QUIET IMPORTED_TARGET libzmq)
        if(LIBZMQ_FOUND)
            set(GOKAY_ZMQ_FOUND TRUE)
        endif()
    endif()
    if(NOT GOKAY_ZMQ_FOUND)
        find_path(GOKAY_ZMQ_INCLUDE_DIR NAMES zmq.h)
        find_library(GOKAY_ZMQ_LIBRARY NAMES zmq libzmq)
        if(GOKAY_ZMQ_INCLUDE_DIR AND GOKAY_ZMQ_LIBRARY)
            set(GOKAY_ZMQ_FOUND TRUE)
        endif()
    endif()
endif()

# ==============================================================================
# 3. C++20 Core Library (Clock, SHM Bus, ZMQ Control Bus, TimeSync, CentroidTF,
#    Modular Payload Profiles)
# ==============================================================================
add_library(gokay_cpp_core STATIC
    cpp/src/core/clock.cpp
    cpp/src/core/shm_bus.cpp
    cpp/src/core/zmq_control_bus.cpp
    cpp/src/core/time_sync.cpp
    cpp/src/core/centroid_tf.cpp
    cpp/src/control/module_profiles.cpp
    cpp/src/control/module_manager.cpp
    cpp/src/control/density_filter.cpp
    cpp/src/control/arbiter.cpp
    cpp/src/control/sensor_health.cpp
    cpp/src/control/fault_monitor.cpp
    cpp/src/control/mission_fsm.cpp
    cpp/src/control/safety_supervisor.cpp
    cpp/src/control/flight_core.cpp
    cpp/src/sensors/nfc_scanner.cpp
    cpp/src/sensors/rangefinder_uart.cpp
    cpp/src/sensors/telemetry_sensors.cpp
    cpp/src/comms/pixhawk_mavlink.cpp
)
add_library(gokay::cpp_core ALIAS gokay_cpp_core)

target_include_directories(gokay_cpp_core
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/cpp/include"
)

target_link_libraries(gokay_cpp_core
    PUBLIC
        gokay_c_abi
        Threads::Threads
)

if(GOKAY_ZMQ_FOUND)
    target_compile_definitions(gokay_cpp_core PUBLIC GOKAY_HAS_ZMQ=1)
    if(TARGET PkgConfig::LIBZMQ)
        target_link_libraries(gokay_cpp_core PRIVATE PkgConfig::LIBZMQ)
    else()
        target_include_directories(gokay_cpp_core PRIVATE "${GOKAY_ZMQ_INCLUDE_DIR}")
        target_link_libraries(gokay_cpp_core PRIVATE "${GOKAY_ZMQ_LIBRARY}")
    endif()
else()
    target_compile_definitions(gokay_cpp_core PUBLIC GOKAY_HAS_ZMQ=0)
endif()

set_target_properties(gokay_cpp_core PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

gokay_apply_strict_warnings(gokay_cpp_core)
gokay_apply_sanitizers(gokay_cpp_core)

# ==============================================================================
# 4. Runtime Pre-Init Executable (/dev/shm & /run/gokay cleanup)
# ==============================================================================
add_executable(gokay_preinit
    cpp/src/runtime/gokay_preinit.cpp
)
set_target_properties(gokay_preinit PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)
target_link_libraries(gokay_preinit PRIVATE gokay_cpp_core)
gokay_apply_strict_warnings(gokay_preinit)
gokay_apply_sanitizers(gokay_preinit)

# ==============================================================================
# 5. Unit Tests (Pure C11 + GoogleTest C++20)
# ==============================================================================
if(GOKAY_BUILD_TESTS)
    enable_testing()

    # Pure C11 ABI & atomic ops test (links ONLY gokay_c_abi, zero C++ runtime)
    add_executable(test_shm_abi_c
        cpp/tests/test_shm_abi_c.c
    )
    set_target_properties(test_shm_abi_c PROPERTIES
        C_STANDARD 11
        C_STANDARD_REQUIRED ON
        C_EXTENSIONS OFF
        LINKER_LANGUAGE C
    )
    target_link_libraries(test_shm_abi_c PRIVATE gokay_c_abi)
    gokay_apply_strict_warnings(test_shm_abi_c)
    gokay_apply_sanitizers(test_shm_abi_c)
    add_test(NAME test_shm_abi_c COMMAND test_shm_abi_c)

    # Offline-safe GoogleTest discovery:
    # 1) Installed package on non-cross builds
    # 2) Local distro source (/usr/src/googletest on Ubuntu-22.04)
    # 3) FetchContent fallback
    if(NOT CMAKE_CROSSCOMPILING)
        find_package(GTest QUIET)
    endif()
    if(NOT GTest_FOUND)
        if(EXISTS "/usr/src/googletest/CMakeLists.txt")
            set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
            set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
            add_subdirectory(/usr/src/googletest "${CMAKE_BINARY_DIR}/googletest-build" EXCLUDE_FROM_ALL)
            if(TARGET gtest AND NOT TARGET GTest::gtest)
                add_library(GTest::gtest ALIAS gtest)
            endif()
            if(TARGET gtest_main AND NOT TARGET GTest::gtest_main)
                add_library(GTest::gtest_main ALIAS gtest_main)
            endif()
        else()
            include(FetchContent)
            FetchContent_Declare(
                googletest
                URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
                DOWNLOAD_EXTRACT_TIMESTAMP TRUE
            )
            set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
            set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
            set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
            FetchContent_MakeAvailable(googletest)
        endif()
    endif()

    function(gokay_add_gtest target_name source_file)
        add_executable(${target_name} "${source_file}")
        set_target_properties(${target_name} PROPERTIES
            CXX_STANDARD 20
            CXX_STANDARD_REQUIRED ON
            CXX_EXTENSIONS OFF
        )
        target_link_libraries(${target_name}
            PRIVATE
                gokay_cpp_core
                GTest::gtest_main
                Threads::Threads
        )
        gokay_apply_strict_warnings(${target_name})
        gokay_apply_sanitizers(${target_name})
        add_test(NAME ${target_name} COMMAND ${target_name})
    endfunction()

    gokay_add_gtest(test_shm_abi_cpp cpp/tests/test_shm_abi_cpp.cpp)
    gokay_add_gtest(test_clock cpp/tests/test_clock.cpp)
    gokay_add_gtest(test_shm_bus cpp/tests/test_shm_bus.cpp)
    gokay_add_gtest(test_zmq_control_bus cpp/tests/test_zmq_control_bus.cpp)
    gokay_add_gtest(test_time_sync_tf cpp/tests/test_time_sync_tf.cpp)
    gokay_add_gtest(test_module_interface cpp/tests/test_module_interface.cpp)
    gokay_add_gtest(test_nfc_modes cpp/tests/test_nfc_modes.cpp)
    gokay_add_gtest(test_safety_daemon cpp/tests/test_safety_daemon.cpp)
    target_link_libraries(test_safety_daemon PRIVATE gokay_safetyd_lib)
    gokay_add_gtest(test_pixhawk_mavlink cpp/tests/test_pixhawk_mavlink.cpp)
    gokay_add_gtest(test_sensors cpp/tests/test_sensors.cpp)
    gokay_add_gtest(test_flight_core cpp/tests/test_flight_core.cpp)
endif()
