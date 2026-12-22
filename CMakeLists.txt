cmake_minimum_required(VERSION 3.20)
project(vegapilot VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(VEGAPILOT_TARGET "SIM" CACHE STRING "Build target: SIM or ARIES_V3")
set_property(CACHE VEGAPILOT_TARGET PROPERTY STRINGS "SIM" "ARIES_V3")

if(MSVC)
    add_compile_options(/W4 /WX)
else()
    add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion)
endif()

# Platform-independent C99 firmware core (shared identically by SIM and future target)
add_library(vegapilot_core STATIC
    firmware/core/vp_core.c
    firmware/core/vp_scheduler.c
    firmware/estimator/vp_quat.c
    firmware/estimator/vp_mahony.c
    firmware/estimator/vp_estimator_pipeline.c
    firmware/control/vp_attitude_ctl.c
    firmware/sensors/vp_imu.c
    firmware/drivers/vp_imu_driver.c
    firmware/drivers/vp_imu_sim_driver.c
    firmware/mixer/vp_mixer.c
    firmware/failsafe/vp_arming.c
)

target_include_directories(vegapilot_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/core
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/estimator
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/control
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/sensors
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/hal
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/mixer
    ${CMAKE_CURRENT_SOURCE_DIR}/firmware/failsafe
)

if(NOT MSVC)
    target_link_libraries(vegapilot_core PUBLIC m)
endif()

if(VEGAPILOT_TARGET STREQUAL "SIM")
    target_compile_definitions(vegapilot_core PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    add_library(vegapilot_hal_sim STATIC
        firmware/hal/vp_hal_sim.c
    )
    target_include_directories(vegapilot_hal_sim PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/core
        ${CMAKE_CURRENT_SOURCE_DIR}/firmware/hal
    )
    target_compile_definitions(vegapilot_hal_sim PUBLIC VEGAPILOT_DESKTOP_SIL=1)

    # Simulation shared library (.dll on Windows) for Python ctypes SIL & GCS tests
    add_library(vegapilot_sil SHARED
        firmware/core/vp_sil_api.c
    )
    target_link_libraries(vegapilot_sil PRIVATE vegapilot_core vegapilot_hal_sim)
    target_compile_definitions(vegapilot_sil PRIVATE VEGAPILOT_SIL_BUILD_DLL=1 VEGAPILOT_DESKTOP_SIL=1)
    set_target_properties(vegapilot_sil PROPERTIES PREFIX "")

    # C Unit Tests
    enable_testing()
    set(VP_UNIT_TESTS
        test_scheduler
        test_quat
        test_mahony
        test_estimator_pipeline
        test_attitude_ctl
        test_imu
        test_imu_driver
        test_mixer
        test_arming
        test_hal_sim
    )
    foreach(t ${VP_UNIT_TESTS})
        add_executable(${t} tests/unit/${t}.c)
        target_link_libraries(${t} PRIVATE vegapilot_core vegapilot_hal_sim)
        target_include_directories(${t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests/unit)
        add_test(NAME ${t} COMMAND ${t})
    endforeach()

elseif(VEGAPILOT_TARGET STREQUAL "ARIES_V3")
    message(FATAL_ERROR "ARIES_V3 target build is gated until Phase 7 physical hardware and SDK verification.")
else()
    message(FATAL_ERROR "Unsupported VEGAPILOT_TARGET='${VEGAPILOT_TARGET}'. Expected SIM or ARIES_V3.")
endif()
