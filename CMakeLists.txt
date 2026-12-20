cmake_minimum_required(VERSION 3.20)

project(EcoDrive LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ECODRIVE_BUILD_ID "unknown" CACHE STRING "Build identifier embedded in trace captures")

# The controller, telemetry, persistence and input implementation is shared
# by the Windows plugin and the unit-test host. Keep SCS entry points out of
# this library so it can be linked without inheriting DLL export semantics.
set(ECODRIVE_CORE_SOURCES
    src/input_device.cpp
    src/telemetry.cpp
    src/frame_processor.cpp
    src/file_path_utils.cpp
    src/file_logger.cpp
    src/persistence_store.cpp
    src/telemetry_trace.cpp
    src/trace_reader.cpp
    src/config.cpp
    src/trip_tracker.cpp
    src/adaptive_learner.cpp
    src/coasting_controller.cpp
    src/shifter.cpp
)

add_library(ecodrive_core STATIC ${ECODRIVE_CORE_SOURCES})
target_include_directories(ecodrive_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/sdk
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_compile_definitions(ecodrive_core PRIVATE
    "ECODRIVE_BUILD_ID=\"${ECODRIVE_BUILD_ID}\""
)

function(ecodrive_configure_compile_target target)
    target_compile_definitions(${target} PRIVATE
        WIN32
        _WINDOWS
        WIN32_LEAN_AND_MEAN
        UNICODE
        _UNICODE
        NOMINMAX
        _CRT_SECURE_NO_WARNINGS
        _WIN32_WINNT=0x0601
    )

    if(MSVC)
        # Force the legacy preprocessor; the SCS SDK headers predate
        # /Zc:preprocessor.
        target_compile_options(${target} PRIVATE
            /W3
            /Zc:preprocessor-
            /permissive
        )
    endif()
endfunction()

ecodrive_configure_compile_target(ecodrive_core)

# The shared DLL contains only the SCS API entry points and links the common
# implementation from ecodrive_core.
add_library(ecodrive SHARED
    src/plugin.cpp
)
target_link_libraries(ecodrive PRIVATE ecodrive_core)
ecodrive_configure_compile_target(ecodrive)

if(MSVC)
    target_compile_definitions(ecodrive PRIVATE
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

include(CTest)

if(BUILD_TESTING)
    # plugin.cpp is compiled into the test host as well so the SCS lifecycle
    # callbacks can be exercised against the fake host. It is not compiled
    # with DLL-only definitions and all implementation code comes from core.
    add_executable(ecodrive_unit_tests
        tests/unit_tests.cpp
        src/plugin.cpp
    )
    target_link_libraries(ecodrive_unit_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_unit_tests)

    # Guard the target boundary in addition to the compile-definition
    # configuration below: neither core nor tests may inherit DLL exports.
    get_target_property(ECODRIVE_CORE_DEFINITIONS ecodrive_core COMPILE_DEFINITIONS)
    get_target_property(ECODRIVE_TEST_DEFINITIONS ecodrive_unit_tests COMPILE_DEFINITIONS)
    foreach(definitions IN ITEMS
        "${ECODRIVE_CORE_DEFINITIONS}"
        "${ECODRIVE_TEST_DEFINITIONS}"
    )
        if(definitions MATCHES "(^|;)(_USRDLL|SCS_PLUGIN_EXPORTS)(;|$)")
            message(FATAL_ERROR
                "ecodrive_core and ecodrive_unit_tests must not use DLL-only definitions: ${definitions}")
        endif()
    endforeach()

    add_executable(ecodrive_config_documentation_tests
        tests/config_documentation_tests.cpp
    )
    target_link_libraries(ecodrive_config_documentation_tests PRIVATE ecodrive_core)
    target_compile_definitions(ecodrive_config_documentation_tests PRIVATE
        "ECODRIVE_SOURCE_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}\""
    )
    ecodrive_configure_compile_target(ecodrive_config_documentation_tests)
    add_test(
        NAME ecodrive_config_documentation_tests
        COMMAND ecodrive_config_documentation_tests
    )
    set_tests_properties(ecodrive_config_documentation_tests PROPERTIES TIMEOUT 20)

    add_executable(ecodrive_replay_golden_tests
        tests/replay_golden_tests.cpp
    )
    target_link_libraries(ecodrive_replay_golden_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_replay_golden_tests)
    add_test(NAME ecodrive_replay_golden_tests COMMAND ecodrive_replay_golden_tests)
    set_tests_properties(ecodrive_replay_golden_tests PROPERTIES TIMEOUT 30)

    add_executable(ecodrive_input_sink_tests
        tests/input_sink_tests.cpp
    )
    target_link_libraries(ecodrive_input_sink_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_input_sink_tests)
    add_test(NAME ecodrive_input_sink_tests COMMAND ecodrive_input_sink_tests)
    set_tests_properties(ecodrive_input_sink_tests PROPERTIES TIMEOUT 20)

    add_executable(ecodrive_shift_quality_tests
        tests/shift_quality_tests.cpp
    )
    target_link_libraries(ecodrive_shift_quality_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_shift_quality_tests)
    add_test(NAME ecodrive_shift_quality_tests COMMAND ecodrive_shift_quality_tests)
    set_tests_properties(ecodrive_shift_quality_tests PROPERTIES TIMEOUT 20)

    add_executable(ecodrive_trace_reader_tests
        tests/trace_reader_tests.cpp
    )
    target_link_libraries(ecodrive_trace_reader_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_trace_reader_tests)

    add_test(
        NAME ecodrive_trace_reader_tests
        COMMAND ecodrive_trace_reader_tests
    )
    set_tests_properties(ecodrive_trace_reader_tests PROPERTIES TIMEOUT 20)

    add_executable(ecodrive_session_log_tests
        tests/session_log_tests.cpp
    )
    target_link_libraries(ecodrive_session_log_tests PRIVATE ecodrive_core)
    ecodrive_configure_compile_target(ecodrive_session_log_tests)
    add_test(NAME ecodrive_session_log_tests COMMAND ecodrive_session_log_tests)
    set_tests_properties(ecodrive_session_log_tests PROPERTIES TIMEOUT 20)

    add_test(
        NAME ecodrive_unit_tests
        COMMAND ecodrive_unit_tests
            --exclude telemetry_active_truck_profile_export_then_reset_is_scoped_and_persisted
    )
    set_tests_properties(ecodrive_unit_tests PROPERTIES TIMEOUT 90)

    add_test(
        NAME ecodrive_active_profile_admin_tests
        COMMAND ecodrive_unit_tests
            --filter telemetry_active_truck_profile_export_then_reset_is_scoped_and_persisted
    )
    set_tests_properties(ecodrive_active_profile_admin_tests PROPERTIES TIMEOUT 30)

    if(MSVC)
        get_filename_component(ECODRIVE_COMPILER_DIRECTORY
            "${CMAKE_CXX_COMPILER}" DIRECTORY)
        find_program(ECODRIVE_DUMPBIN_EXECUTABLE
            NAMES dumpbin.exe dumpbin
            HINTS "${ECODRIVE_COMPILER_DIRECTORY}")
        if(NOT ECODRIVE_DUMPBIN_EXECUTABLE)
            message(FATAL_ERROR
                "dumpbin was not found; required to verify the SCS DLL export table.")
        endif()

        add_test(
            NAME ecodrive_plugin_exports
            COMMAND powershell.exe -NoProfile -ExecutionPolicy Bypass
                -File "${CMAKE_CURRENT_SOURCE_DIR}/tests/verify_plugin_exports.ps1"
                -DllPath "$<TARGET_FILE:ecodrive>"
                -DumpbinPath "${ECODRIVE_DUMPBIN_EXECUTABLE}"
        )
    endif()
endif()
