cmake_minimum_required(VERSION 3.21)
project(tempo_cpp VERSION 0.10.0 LANGUAGES CXX)
set(TEMPO_VERSION_STRING "0.10.0")

# WPILib 2027 alpha-7's wpi/util/Endian.hpp requires C++23 std::byteswap.
# This ordinary variable shadows a caller's -D cache value; its -std flag
# also follows CMAKE_CXX_FLAGS on the compiler command line.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(TEMPO_WPILIB_YEAR "2026" CACHE STRING "WPILib artifact year")
find_package(Python3 REQUIRED COMPONENTS Interpreter)
execute_process(COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/../tools/packs/sync-bundled-pack.py"
    RESULT_VARIABLE pack_sync_status)
if(NOT pack_sync_status EQUAL 0)
    message(FATAL_ERROR "Bundled pack generation failed")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/../assets/fields/manifest.tsv"
    "${CMAKE_CURRENT_SOURCE_DIR}/../assets/fields/DEFAULT")
# WPILib 2027 beta 1 moved the pose origin from the blue corner to the field
# center with +X toward blue, so the bundled packs exist in both frames. A 2027
# build takes the center ones, unless TEMPO_WPILIB_BUILT_VERSION names a 2027 alpha.
# A build for an alpha that leaves the version unset passes -DTEMPO_PACK_CENTER=OFF.
# The default isn't cached, so it follows the year when a build directory changes it.
set(TEMPO_PACK_CENTER "AUTO" CACHE STRING "Bundle the game packs that measure from the field center (ON, OFF or AUTO)")
set(tempo_pack_center ${TEMPO_PACK_CENTER})
if(tempo_pack_center STREQUAL "AUTO")
    set(tempo_pack_center OFF)
    if(TEMPO_WPILIB_YEAR VERSION_GREATER_EQUAL 2027
            AND NOT "${TEMPO_WPILIB_BUILT_VERSION}" MATCHES "^2027\\.0\\.0-?a")
        set(tempo_pack_center ON)
    endif()
endif()
include(FetchContent)

# nlohmann/json (header-only) for .tempo-auto round-trip
FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
)
FetchContent_MakeAvailable(nlohmann_json)

# MSVC runs the destructors a throw passes only under /EHsc. Without it a lock
# held where a refusal is thrown stays held, and the next std::mutex::lock on
# that thread throws "resource deadlock would occur". CMake's default MSVC
# CMAKE_CXX_FLAGS carries /EHsc, but a -DCMAKE_CXX_FLAGS on the command line
# replaces the default (java/build.gradle passes one for the WPILib headers),
# so every target here sets it. src/Native.cpp refuses to compile without it.
if(MSVC)
    add_compile_options(/EHsc)
endif()

# Core library (no WPILib dependency)
# Loads the Rust C ABI at runtime through dlopen / LoadLibrary.
set(TEMPO_CORE_SOURCES
    src/Native.cpp
    src/DriveModel.cpp
    src/AimEvaluator.cpp
    src/internal/OrphanedHandles.cpp
    src/internal/AutoRun.cpp
    src/internal/Background.cpp
    src/internal/ConsoleLines.cpp
    src/internal/RouteExecution.cpp
    src/internal/RouteLog.cpp
    src/internal/WpilibVersion.cpp
    src/internal/RouteSteps.cpp
    src/internal/NativeHooks.cpp
    src/internal/DirectRuns.cpp
    src/internal/FreezeAhead.cpp
    src/internal/AutoFingerprint.cpp
    src/internal/RouteConfig.cpp
    src/internal/SchedulerCore.cpp
    src/GamePack.cpp
    src/BundledPacks.cpp
    src/PackSelection.cpp
    src/Region.cpp
    src/Replanner.cpp
    src/Facade.cpp
    src/Composer.cpp
    src/RunMerge.cpp
    src/Control.cpp
    src/SimRun.cpp
    src/DirectScheduler.cpp
    src/Setlist.cpp
    src/TempoAutos.cpp
    src/TempoAuto.cpp
    src/TempoLogging.cpp
    src/MeasuredConfigs.cpp
    src/TempoCalibration.cpp
)

# The four translation units that need a WPILib C++ toolchain. Named here
# rather than inside the TEMPO_BUILD_WPILIB block because the distribution
# build folds them into the `tempo` archive instead of a second one.
set(TEMPO_WPILIB_SOURCES
    src/wpi/TempoCommand.cpp
    src/wpi/Setlist.cpp
    src/wpi/TempoAutos.cpp
    src/wpi/Pose.cpp
)

# WPILib adapter (optional)
# The TempoCommand adapter depends on WPILib C++ (wpilibc, wpimath, ntcore,
# wpiutil). The default core-only build requires no WPILib toolchain.
# Enable the adapter inside a CMake project that provides those
# targets, e.g.:
#   set(TEMPO_BUILD_WPILIB ON)
#   add_subdirectory(path/to/tempo/cpp)
#   target_link_libraries(tempo_wpi PUBLIC wpilibc wpimath ntcore wpiutil)
option(TEMPO_BUILD_WPILIB "Build the WPILib adapter (TempoCommand, Setlist, Pose)" OFF)

# Vendordep binaries include the adapter in the tempo archive. GNU ld searches
# archives in command-line order, while native-utils supplies `**/*.a` in glob
# order. A combined archive avoids a tempo_wpi-before-tempo link requirement.
option(TEMPO_WPILIB_IN_CORE
    "Compile the WPILib adapter into the tempo archive rather than a separate tempo_wpi" OFF)

# Where the WPILib C++ headers live when they are not on the compiler's default
# search path. A GradleRIO project gets them from its own vendor targets; a
# cross-compile for the vendordep stages them out of maven and points here.
set(TEMPO_WPILIB_INCLUDE_DIRS "" CACHE STRING
    "Extra include directories holding the WPILib C++ headers")

# The WPILib version the adapter is compiled against, and every version a Tempo
# artifact exists for as comma-separated version=vendordep pairs. The Gradle
# build that packages the vendordep sets both; the adapter then refuses to run
# on another WPILib (src/wpi/internal/WpilibVersionCheck.h). Left empty, the
# adapter skips the check.
set(TEMPO_WPILIB_BUILT_VERSION "" CACHE STRING
    "WPILib version the adapter is compiled against, e.g. 2027.0.0-alpha-7")
set(TEMPO_WPILIB_SUPPORTED "" CACHE STRING
    "WPILib versions with a Tempo artifact, as version=vendordep pairs")

if(TEMPO_BUILD_WPILIB)
    # 2027 moved every WPILib C++ name (see include/tempo/wpi/WpiCompat.h). The
    # season is a compile definition rather than a probe because the adapter is
    # always built inside a robot project that already knows which WPILib it
    # pulled: -DTEMPO_WPILIB_YEAR=2027, or the same define in a GradleRIO
    # `cppCompiler.args`. PUBLIC: the installed headers switch on it too, so a
    # consumer that disagrees would see different types than the .cpp files did.
    set(TEMPO_WPILIB_YEAR "2026" CACHE STRING "WPILib season the adapter targets (2026 or 2027)")
    set_property(CACHE TEMPO_WPILIB_YEAR PROPERTY STRINGS 2026 2027)
    if(NOT TEMPO_WPILIB_YEAR MATCHES "^(2026|2027)$")
        message(FATAL_ERROR
            "TEMPO_WPILIB_YEAR must be 2026 or 2027, got '${TEMPO_WPILIB_YEAR}'")
    endif()
endif()

if(TEMPO_BUILD_WPILIB AND TEMPO_WPILIB_IN_CORE)
    list(APPEND TEMPO_CORE_SOURCES ${TEMPO_WPILIB_SOURCES})
endif()

add_library(tempo STATIC ${TEMPO_CORE_SOURCES})
target_include_directories(tempo
    PUBLIC  ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(tempo PRIVATE ${CMAKE_DL_LIBS} nlohmann_json::nlohmann_json)
target_compile_definitions(tempo PRIVATE TEMPO_VERSION="${TEMPO_VERSION_STRING}" TEMPO_PACK_YEAR=${TEMPO_WPILIB_YEAR}
    TEMPO_PACK_CENTER=$<BOOL:${tempo_pack_center}>)
if(TEMPO_BUILD_WPILIB)
    target_compile_definitions(tempo PRIVATE TEMPO_HAS_WPILIB)
    target_include_directories(tempo SYSTEM PRIVATE ${TEMPO_WPILIB_INCLUDE_DIRS})
endif()

# Missing enum cases are errors in library and test targets. Default-free
# switches must cover every Condition::Kind and Control::Base enumerator.
# Clang also diagnoses unused anonymous-namespace helpers missed by GCC.
# -Wextra is off: the measured additional diagnostics were 27 aggregate
# initializers using member defaults (-Wmissing-field-initializers).
if(MSVC)
    target_compile_options(tempo PRIVATE /W3 /we4062)
else()
    target_compile_options(tempo PRIVATE -Wall -Werror=switch)
endif()

# The library rounds every product before it is summed, as Java and Python do.
# GCC fuses multiply-adds by default when it targets aarch64, which would move
# values handed to the planner by an ulp. MSVC's default x64 target (SSE2) has
# no fused multiply-add instruction. Header code compiles under the including
# program's flags, not these, so a sum of products that feeds the core is
# defined in the library: src/DriveModel.cpp holds the drivetrain model's and
# src/AimEvaluator.cpp the aim evaluator's. Two header cases remain. The rotated
# corner in RobotFootprint.h has products that are exact for the axis-aligned
# directions it receives, and it stores them through volatile for any other. The
# simulators under include/tempo/sim stand in for a robot and do not feed the
# planner's inputs.
if(NOT MSVC)
    target_compile_options(tempo PRIVATE -ffp-contract=off)
endif()

if(TEMPO_BUILD_WPILIB AND TEMPO_WPILIB_IN_CORE)
    target_compile_definitions(tempo PUBLIC TEMPO_WPILIB_YEAR=${TEMPO_WPILIB_YEAR})
    if(TEMPO_WPILIB_BUILT_VERSION)
        target_compile_definitions(tempo PRIVATE
            TEMPO_WPILIB_BUILT_VERSION="${TEMPO_WPILIB_BUILT_VERSION}"
            TEMPO_WPILIB_SUPPORTED="${TEMPO_WPILIB_SUPPORTED}")
    endif()
    if(TEMPO_WPILIB_INCLUDE_DIRS)
        # SYSTEM: WPILib's own headers warn under -Wall, and they are not ours
        # to fix from here.
        target_include_directories(tempo SYSTEM PRIVATE ${TEMPO_WPILIB_INCLUDE_DIRS})
    endif()
endif()

if(TEMPO_BUILD_WPILIB AND NOT TEMPO_WPILIB_IN_CORE)
    # the core library asks the HAL the robot program links whether it runs on
    # robot hardware as a TempoAuto is built, comparing HAL_GetRuntimeType with
    # the season's simulation value
    if(TEMPO_WPILIB_YEAR STREQUAL "2027")
        target_compile_definitions(tempo PRIVATE TEMPO_HAL_SIMULATION_RUNTIME=1)
    else()
        target_compile_definitions(tempo PRIVATE TEMPO_HAL_SIMULATION_RUNTIME=2)
    endif()
    add_library(tempo_wpi STATIC ${TEMPO_WPILIB_SOURCES})
    target_include_directories(tempo_wpi
        PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
        PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    if(TEMPO_WPILIB_INCLUDE_DIRS)
        target_include_directories(tempo_wpi SYSTEM PRIVATE ${TEMPO_WPILIB_INCLUDE_DIRS})
    endif()
    target_link_libraries(tempo_wpi PUBLIC tempo PRIVATE nlohmann_json::nlohmann_json)
    target_compile_definitions(tempo_wpi PUBLIC TEMPO_WPILIB_YEAR=${TEMPO_WPILIB_YEAR})
    if(TEMPO_WPILIB_BUILT_VERSION)
        target_compile_definitions(tempo_wpi PRIVATE
            TEMPO_WPILIB_BUILT_VERSION="${TEMPO_WPILIB_BUILT_VERSION}"
            TEMPO_WPILIB_SUPPORTED="${TEMPO_WPILIB_SUPPORTED}")
    endif()
    # The consuming project must also link the WPILib targets onto tempo_wpi.
endif()

# Tests (GoogleTest via FetchContent)
option(TEMPO_BUILD_TESTS "Build the Tempo C++ tests" ON)
if(TEMPO_BUILD_TESTS)
    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
    )
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)

    enable_testing()
    add_executable(tempo_public_header_consumer tests/test_public_headers.cpp)
    target_link_libraries(tempo_public_header_consumer PRIVATE tempo)
    add_test(NAME PublicHeaderConsumer COMMAND tempo_public_header_consumer)

    # a hook callable that returns a command does not compile, and the compiler
    # says to pass the command itself; the control case must compile.
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set(tempo_hook_result_source ${CMAKE_CURRENT_SOURCE_DIR}/tests/compile_fail/hook_returns_command.cpp)
        foreach(tempo_case control composer_hook wait_hook window setlist_then group_member pointer
                hooks_factory)
            add_test(NAME HookCallableResult.${tempo_case}
                COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only -DTEMPO_CASE_${tempo_case}
                        -I${CMAKE_CURRENT_SOURCE_DIR}/include ${tempo_hook_result_source})
            if(NOT tempo_case STREQUAL "control")
                set_tests_properties(HookCallableResult.${tempo_case} PROPERTIES
                    PASS_REGULAR_EXPRESSION "to run a command, pass the command itself")
            endif()
        endforeach()
        # every public header outside tempo/wpi compiles warning-free under
        # -Wall -Wextra in a program that includes it. The tempo/wpi headers
        # need WPILib's own headers on the include path.
        file(GLOB_RECURSE tempo_public_headers RELATIVE ${CMAKE_CURRENT_SOURCE_DIR}/include
            CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/include/tempo/*.h)
        list(FILTER tempo_public_headers EXCLUDE REGEX "^tempo/wpi/")
        list(SORT tempo_public_headers)
        set(tempo_header_includes "")
        foreach(tempo_header ${tempo_public_headers})
            string(APPEND tempo_header_includes "#include <${tempo_header}>\n")
        endforeach()
        file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/public_headers_warning_free.cpp
            "${tempo_header_includes}")
        add_test(NAME PublicHeadersWarningFree
            COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only -Wall -Wextra -Werror
                    -I${CMAKE_CURRENT_SOURCE_DIR}/include
                    ${CMAKE_CURRENT_BINARY_DIR}/public_headers_warning_free.cpp)
        # the public geometry surface compiled against each season's real WPILib
        # headers. A season's test is added when its variable (or the environment
        # variable of the same name) names a directory of that season's unpacked
        # WPILib C++ headers; see docs/contributing/testing.md.
        foreach(tempo_year 2026 2027)
            set(TEMPO_WPILIB_HEADERS_${tempo_year} "$ENV{TEMPO_WPILIB_HEADERS_${tempo_year}}"
                CACHE PATH "unpacked WPILib ${tempo_year} C++ headers for the geometry probe")
            if(TEMPO_WPILIB_HEADERS_${tempo_year})
                add_test(NAME WpilibGeometryProbe.${tempo_year}
                    COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only
                            -DTEMPO_WPILIB_YEAR=${tempo_year}
                            -I${CMAKE_CURRENT_SOURCE_DIR}/include
                            -isystem ${TEMPO_WPILIB_HEADERS_${tempo_year}}
                            ${CMAKE_CURRENT_SOURCE_DIR}/tests/wpilib_geometry_probe.cpp)
                # tempo/wpi/Setlist.h takes a WPILib command as a Setlist step
                # and a units time as a wait.
                add_test(NAME WpiSetlistHeaderTakesWpilib.${tempo_year}
                    COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only
                            -DTEMPO_WPILIB_YEAR=${tempo_year}
                            -I${CMAKE_CURRENT_SOURCE_DIR}/include
                            -isystem ${TEMPO_WPILIB_HEADERS_${tempo_year}}
                            ${CMAKE_CURRENT_SOURCE_DIR}/tests/wpilib_setlist_include_probe.cpp)
                # each form of tempo::wpi::configure picks its overload.
                add_test(NAME WpiConfigureOverloads.${tempo_year}
                    COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only
                            -DTEMPO_WPILIB_YEAR=${tempo_year}
                            -I${CMAKE_CURRENT_SOURCE_DIR}/include
                            -isystem ${TEMPO_WPILIB_HEADERS_${tempo_year}}
                            ${CMAKE_CURRENT_SOURCE_DIR}/tests/wpilib_configure_probe.cpp)
            endif()
        endforeach()
        set(tempo_wait_source ${CMAKE_CURRENT_SOURCE_DIR}/tests/compile_fail/wait_takes_a_time.cpp)
        foreach(tempo_case control double int)
            add_test(NAME SetlistWaitTakesATime.${tempo_case}
                COMMAND ${CMAKE_CXX_COMPILER} -std=c++23 -fsyntax-only -DTEMPO_CASE_${tempo_case}
                        -I${CMAKE_CURRENT_SOURCE_DIR}/include ${tempo_wait_source})
            if(NOT tempo_case STREQUAL "control")
                set_tests_properties(SetlistWaitTakesATime.${tempo_case} PROPERTIES
                    PASS_REGULAR_EXPRESSION "takes a time: `units::second_t\\{0.5\\}` or `500_ms`")
            endif()
        endforeach()
    endif()

    add_executable(tempo_tests
        tests/test_types.cpp
        tests/test_game_pack.cpp
        tests/test_pack_selection.cpp
        tests/test_replanner.cpp
        tests/test_authoring_refusals.cpp
        tests/test_composer.cpp
        tests/test_configure_alliance.cpp
        tests/test_composer_contract.cpp
        tests/test_composer_direct.cpp
        tests/test_wpilib_geometry_surface.cpp
        tests/test_passed_on_arrival.cpp
        tests/test_fraction_basis.cpp
        tests/test_zone_trigger_edges.cpp
        tests/test_failure_fallback.cpp
        tests/test_setlist.cpp
        tests/test_setlist_routes.cpp
        tests/test_setlist_flow.cpp
        tests/test_point_to_point.cpp
        tests/test_setlist_to.cpp
        tests/test_setlist_hooks.cpp
        tests/test_arrive_with.cpp
        tests/test_setlist_scheduler.cpp
        tests/test_setlist_freeze.cpp
        tests/test_setlist_runs.cpp
        tests/test_setlist_messages.cpp
        tests/test_native_hooks_e2e.cpp
        tests/test_command_workflow.cpp
        tests/test_runnable_acceptance.cpp
        tests/test_route_warmup.cpp
        tests/test_route_build.cpp
        tests/test_route_start.cpp
        tests/test_planning_settings.cpp
        tests/test_warm_progress.cpp
        tests/test_robot_planning.cpp
        tests/test_first_plan_source.cpp
        tests/test_no_route_warning.cpp
        tests/test_field_prebake.cpp
        tests/test_run_merge.cpp
        tests/test_merged_occurrences.cpp
        tests/test_gamepack_derive.cpp
        tests/test_terrain_crossing.cpp
        tests/test_smooth_junction.cpp
        tests/test_native_sequencer.cpp
        tests/test_status_block.cpp
        tests/test_background.cpp
        tests/test_control.cpp
        tests/test_running_auto_surfaces.cpp
        tests/test_live_tuning.cpp
        tests/test_module_config.cpp
        tests/test_config_chain.cpp
        tests/test_footprint.cpp
        tests/test_mecanum_config.cpp
        tests/test_mecanum_aim_limit.cpp
        tests/test_conformance.cpp
        tests/test_rotation.cpp
        tests/test_rotation_targets.cpp
        tests/test_shove_recovery.cpp
        tests/test_sim_realism.cpp
        tests/test_sim_physics_golden.cpp
        tests/test_simulator_chassis.cpp
        tests/test_empty_phase.cpp
        tests/test_command_effects.cpp
        tests/test_preplan.cpp
        tests/test_follower_kind_encoding.cpp
        tests/test_tempo_command_stall_policy.cpp
        tests/test_auto_registry.cpp
        tests/test_auto_preplan.cpp
        tests/test_auto_start_pose.cpp
        tests/test_setlist_registry.cpp
        tests/reset_autos.cpp
        tests/test_route_logging.cpp
        tests/test_limits.cpp
        tests/test_limits_are_ceilings.cpp
        tests/test_supply_current_limit.cpp
        tests/test_measured_motion.cpp
        tests/test_delayed_reset.cpp
        tests/test_wpilib_version.cpp
        tests/test_measured_limits.cpp
        tests/test_calibration.cpp
    )
    target_link_libraries(tempo_tests PRIVATE tempo GTest::gtest_main nlohmann_json::nlohmann_json)
    target_include_directories(tempo_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_compile_definitions(tempo_tests PRIVATE
        TEMPO_PACK_CENTER=$<BOOL:${tempo_pack_center}>
        TEMPO_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
    )
    # Enforce exhaustive enum switches in tests as well as the library.
    # Both kind_code() and instance_for() must handle every Control::Base.
    if(MSVC)
        # C4062: enumerator not handled in switch with no default label.
        target_compile_options(tempo_tests PRIVATE /we4062)
    else()
        target_compile_options(tempo_tests PRIVATE -Wall -Werror=switch)
    endif()

    # The tests load tempo_core at runtime. Point them at the Rust release build
    # by copying the shared library next to the test executable.
    set(TEMPO_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../rust/target/release" CACHE PATH
        "Directory containing the freshly built tempo_core shared library")
    set(TEMPO_CORE_LIBRARY_FOUND FALSE)
    foreach(libname tempo_core.dll libtempo_core.so libtempo_core.dylib)
        if(EXISTS "${TEMPO_CORE_DIR}/${libname}")
            set(TEMPO_CORE_LIBRARY_FOUND TRUE)
            add_custom_command(TARGET tempo_tests POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${TEMPO_CORE_DIR}/${libname}"
                        "$<TARGET_FILE_DIR:tempo_tests>/${libname}")
        endif()
    endforeach()
    if(NOT TEMPO_CORE_LIBRARY_FOUND)
        message(FATAL_ERROR
            "No tempo_core shared library found in TEMPO_CORE_DIR=${TEMPO_CORE_DIR}; "
            "build the release core first so tests cannot fall back to a stale artifact")
    endif()

    include(GoogleTest)
    # the tests tick routes faster than a robot loop, so every runtime they
    # build makes each plan in the tick that needs it and repeats tick for
    # tick; a robot runtime holds at rest for a plan made off its loop.
    gtest_discover_tests(tempo_tests
        PROPERTIES ENVIRONMENT "TEMPO_PLANNING_MODE=replay")

    # Setlist authoring, the scheduler core, the route steps, branches, a
    # run's merged legs, warm-up, route builds off the loop and their helper
    # threads, and a robot-mode run again under AddressSanitizer, so a route
    # that frees what its own tick still reads, a warmed runtime nothing
    # frees, or a build that reads the config or pack a configure on the loop
    # replaced, fails ctest rather than passing by luck. The instrumented
    # sources shadow their copies in `tempo`: the linker takes an archive
    # member only for a symbol nothing before it defined. Linux GCC and Clang
    # only.
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        add_executable(tempo_scheduler_asan_tests
            tests/asan_options.cpp
            tests/reset_autos.cpp
            tests/test_setlist.cpp
            tests/test_setlist_scheduler.cpp
            tests/test_setlist_runs.cpp
            tests/test_route_warmup.cpp
            tests/test_route_build.cpp
            tests/test_warm_progress.cpp
            tests/test_robot_planning.cpp
            tests/test_run_merge.cpp
            tests/test_config_chain.cpp
            tests/test_live_tuning.cpp
            src/internal/AutoRun.cpp
            src/internal/Background.cpp
            src/internal/RouteExecution.cpp
            src/internal/RouteSteps.cpp
            src/internal/SchedulerCore.cpp
            src/Facade.cpp
            src/GamePack.cpp
            src/RunMerge.cpp
            src/Setlist.cpp
            src/TempoAuto.cpp
        )
        target_link_libraries(tempo_scheduler_asan_tests PRIVATE
            tempo GTest::gtest_main nlohmann_json::nlohmann_json)
        target_include_directories(tempo_scheduler_asan_tests PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include)
        target_compile_definitions(tempo_scheduler_asan_tests PRIVATE
            TEMPO_PACK_YEAR=${TEMPO_WPILIB_YEAR}
            TEMPO_PACK_CENTER=$<BOOL:${tempo_pack_center}>
            TEMPO_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
        )
        target_compile_options(tempo_scheduler_asan_tests PRIVATE
            -Wall -Werror=switch -fsanitize=address -fno-omit-frame-pointer)
        target_link_options(tempo_scheduler_asan_tests PRIVATE -fsanitize=address)
        foreach(libname libtempo_core.so)
            if(EXISTS "${TEMPO_CORE_DIR}/${libname}")
                add_custom_command(TARGET tempo_scheduler_asan_tests POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different
                            "${TEMPO_CORE_DIR}/${libname}"
                            "$<TARGET_FILE_DIR:tempo_scheduler_asan_tests>/${libname}")
            endif()
        endforeach()
        # leak detection stays on (tests/asan_options.cpp), so a loop of
        # Setlists run inside each other that a refused freeze leaves holding
        # itself fails ctest. The environment holds one entry: CMake 3.31's
        # gtest_discover_tests leaves every entry of a list after the first
        # unset.
        gtest_discover_tests(tempo_scheduler_asan_tests
            TEST_PREFIX "asan."
            PROPERTIES ENVIRONMENT "TEMPO_PLANNING_MODE=replay")
    endif()
    # every config setting with a unit, against each season's real units
    # headers: the value converts to SI, a plain number and a supplier keep their
    # own overloads, and nothing is ambiguous.
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        foreach(tempo_year 2026 2027)
            if(TEMPO_WPILIB_HEADERS_${tempo_year})
                add_executable(tempo_config_units_${tempo_year} tests/wpilib_config_units.cpp)
                target_link_libraries(tempo_config_units_${tempo_year} PRIVATE tempo)
                target_compile_definitions(tempo_config_units_${tempo_year} PRIVATE
                    TEMPO_WPILIB_YEAR=${tempo_year})
                target_include_directories(tempo_config_units_${tempo_year} SYSTEM PRIVATE
                    ${TEMPO_WPILIB_HEADERS_${tempo_year}})
                foreach(libname libtempo_core.so)
                    if(EXISTS "${TEMPO_CORE_DIR}/${libname}")
                        add_custom_command(TARGET tempo_config_units_${tempo_year} POST_BUILD
                            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                                    "${TEMPO_CORE_DIR}/${libname}"
                                    "$<TARGET_FILE_DIR:tempo_config_units_${tempo_year}>/${libname}")
                    endif()
                endforeach()
                add_test(NAME WpiConfigUnits.${tempo_year}
                    COMMAND tempo_config_units_${tempo_year})
            endif()
        endforeach()
    endif()
    # Stable build target used by binding plans; it reuses this configured
    # shared tree and never creates a per-run CMake output root.
    add_custom_target(tempo_cpp_tests DEPENDS tempo_tests)
endif()
