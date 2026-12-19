cmake_minimum_required(VERSION 3.20)

project(EcoDrive LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ECODRIVE_BUILD_ID "unknown" CACHE STRING "Build identifier embedded in trace captures")
add_compile_definitions(ECODRIVE_BUILD_ID=\"${ECODRIVE_BUILD_ID}\")

add_library(ecodrive SHARED
    src/plugin.cpp
    src/input_device.cpp
    src/telemetry.cpp
    src/file_path_utils.cpp
    src/file_logger.cpp
    src/persistence_store.cpp
    src/telemetry_trace.cpp
    src/config.cpp
    src/trip_tracker.cpp
    src/adaptive_learner.cpp
    src/coasting_controller.cpp
    src/shifter.cpp
)

target_include_directories(ecodrive PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/sdk
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(MSVC)
    target_compile_definitions(ecodrive PRIVATE
        _CRT_SECURE_NO_WARNINGS
        WIN32_LEAN_AND_MEAN
        NOMINMAX
        _USRDLL
        SCS_PLUGIN_EXPORTS
    )

    target_link_options(ecodrive PRIVATE
        "/DEF:${CMAKE_CURRENT_SOURCE_DIR}/ecodrive.def"
    )
endif()

set_target_properties(ecodrive PROPERTIES
    OUTPUT_NAME "ecodrive"
    PREFIX ""
)

add_compile_definitions(
    WIN32 _WINDOWS UNICODE _UNICODE NOMINMAX
    _CRT_SECURE_NO_WARNINGS
    _WIN32_WINNT=0x0601
)

if(MSVC)
    # Force the legacy preprocessor; the SCS SDK headers predate /Zc:preprocessor.
    add_compile_options(/Zc:preprocessor-)
    add_compile_options(/permissive)
endif()

include(CTest)

if(BUILD_TESTING)
    add_executable(ecodrive_unit_tests
        tests/unit_tests.cpp
        src/plugin.cpp
        src/telemetry.cpp
        src/file_path_utils.cpp
        src/file_logger.cpp
        src/persistence_store.cpp
        src/telemetry_trace.cpp
        src/config.cpp
        src/input_device.cpp
        src/trip_tracker.cpp
        src/adaptive_learner.cpp
        src/coasting_controller.cpp
        src/shifter.cpp
    )

    target_include_directories(ecodrive_unit_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/sdk
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    if(MSVC)
        target_compile_definitions(ecodrive_unit_tests PRIVATE
            _CRT_SECURE_NO_WARNINGS
            WIN32_LEAN_AND_MEAN
            NOMINMAX
        )
    endif()

    add_test(
        NAME ecodrive_unit_tests
        COMMAND ecodrive_unit_tests
    )
endif()
