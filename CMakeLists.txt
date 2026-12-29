cmake_minimum_required(VERSION 3.25)

# If the default g++ is too old for the C++23 this library needs, pick a newer
# one that is already installed. Stock Ubuntu 24.04 defaults to GCC 13 but
# packages 14, so without this the documented build command — which pre-push
# runs verbatim — fails there while working on newer distros. An explicit
# choice (CXX in the environment, or -DCMAKE_CXX_COMPILER) always wins.
#
# Must run before project(), which is what reads CMAKE_CXX_COMPILER.
if(NOT DEFINED CMAKE_CXX_COMPILER AND NOT DEFINED ENV{CXX})
    find_program(BGSPPRC_DEFAULT_GXX g++)
    if(BGSPPRC_DEFAULT_GXX)
        execute_process(
            COMMAND ${BGSPPRC_DEFAULT_GXX} -dumpversion
            OUTPUT_VARIABLE BGSPPRC_DEFAULT_GXX_VERSION
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        if(BGSPPRC_DEFAULT_GXX_VERSION VERSION_LESS 14)
            # Newest first. Use a per-candidate cache variable: find_program
            # caches its result, so reusing one name across the loop would let
            # an earlier miss or hit shadow the later candidates.
            foreach(candidate g++-15 g++-14)
                find_program(BGSPPRC_GXX_${candidate} ${candidate})
                if(BGSPPRC_GXX_${candidate})
                    set(CMAKE_CXX_COMPILER ${BGSPPRC_GXX_${candidate}})
                    message(STATUS
                        "Default g++ is ${BGSPPRC_DEFAULT_GXX_VERSION}; "
                        "using ${BGSPPRC_GXX_${candidate}} instead")
                    break()
                endif()
            endforeach()
        endif()
    endif()
endif()

project(bgspprc VERSION 0.3.0 LANGUAGES CXX)

# Fail early and legibly on a compiler that cannot do the C++23 this library
# needs. Without this the first symptom is a wall of template errors from a
# header, which reads as a code bug rather than a toolchain one.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 14)
    message(FATAL_ERROR
        "GCC ${CMAKE_CXX_COMPILER_VERSION} is too old; bgspprc needs GCC >= 14. "
        "Select a newer compiler, e.g. cmake -B build -DCMAKE_CXX_COMPILER=g++-14")
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 17)
    # Apple numbers its clang on its own scale, not LLVM's. Apple clang 16
    # (Xcode 16.0-16.2) is based on LLVM 17; Apple clang 17 (Xcode 16.3 on,
    # and Xcode 26's) on LLVM 19, so 17 is the first that meets LLVM 18. Its
    # libc++ is left to the <print> check below.
    message(FATAL_ERROR
        "Apple clang ${CMAKE_CXX_COMPILER_VERSION} is too old; bgspprc needs Apple "
        "clang >= 17 (Xcode 16.3 or later, based on LLVM 19). Update the Xcode "
        "Command Line Tools (softwareupdate --list), or use Homebrew's LLVM: "
        "cmake -B build -DCMAKE_CXX_COMPILER=$(brew --prefix llvm)/bin/clang++")
elseif(CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 18)
    message(FATAL_ERROR
        "Clang ${CMAKE_CXX_COMPILER_VERSION} is too old; bgspprc needs Clang >= 18. "
        "Select a newer compiler, e.g. cmake -B build -DCMAKE_CXX_COMPILER=clang++-18")
endif()

# Emit compile_commands.json for clang-tidy and IDEs, but only when we
# are the top-level project — otherwise a downstream consumer embedding
# us via add_subdirectory could have its own compile db clobbered.
if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# Point git at the tracked hooks in .githooks/. core.hooksPath is per-checkout
# local config and cannot be committed, so it has to be set at configure time —
# otherwise a fresh clone silently has no gates at all.
#
# Guarded on being the top-level project: without that, a consumer embedding us
# via add_subdirectory/FetchContent would get core.hooksPath written into *its*
# repository, pointing at our hooks.
option(BGSPPRC_INSTALL_GIT_HOOKS "Point core.hooksPath at .githooks/" ON)

if(BGSPPRC_INSTALL_GIT_HOOKS
   AND PROJECT_IS_TOP_LEVEL
   # True for the .git *file* a linked worktree has, as well as a real .git dir.
   AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.git")
    # --local, not --get: a plain `git config --get` also reads global and
    # system scope, so a contributor with a global core.hooksPath would take
    # the "already set" branch and end up with no project hooks at all.
    execute_process(
        COMMAND git config --local --get core.hooksPath
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        OUTPUT_VARIABLE BGSPPRC_HOOKS_PATH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)

    if(NOT BGSPPRC_HOOKS_PATH STREQUAL ".githooks")
        execute_process(
            COMMAND git config --local core.hooksPath .githooks
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
            RESULT_VARIABLE BGSPPRC_HOOKS_RESULT
            ERROR_QUIET)
        # Only claim success when git actually succeeded — a read-only .git
        # would otherwise give a green configure with no hooks installed.
        if(BGSPPRC_HOOKS_RESULT EQUAL 0)
            message(STATUS "Git hooks enabled (core.hooksPath=.githooks)")
        else()
            message(WARNING
                "Could not set core.hooksPath; git hooks are NOT active. "
                "Run: git config --local core.hooksPath .githooks")
        endif()
    endif()
endif()

# Header-only INTERFACE library
add_library(bgspprc INTERFACE)
target_include_directories(bgspprc INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
target_compile_features(bgspprc INTERFACE cxx_std_23)

# Option to disable SIMD (for ablation studies)
option(BGSPPRC_DISABLE_SIMD "Disable SIMD in dominance checks" OFF)
if(BGSPPRC_DISABLE_SIMD)
    target_compile_definitions(bgspprc INTERFACE BGSPPRC_DISABLE_SIMD)
endif()

# Detect -march=native once at top level so both CLI and test targets can
# opt in. Not propagated through the INTERFACE library to avoid forcing a
# host-specific ISA on downstream consumers.
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag(-march=native BGSPPRC_HAS_MARCH_NATIVE)
set(BGSPPRC_PROJECT_FLAGS "")
if(BGSPPRC_HAS_MARCH_NATIVE)
    list(APPEND BGSPPRC_PROJECT_FLAGS -march=native)
endif()

# The benchmark build (#283): the optimization flags run_pathwyse.sh gives
# PathWyse too, in place of -O2 and not beside it, since the last -O wins and
# target options come after CMAKE_CXX_FLAGS. Everything here gets them, so
# the test suite can run on what the benchmarks time. A toolchain without one
# of them is an error: a silent fallback would time another build.
option(BGSPPRC_BENCHMARK_BUILD
    "Build with the benchmarks' flags: -O3 -march=native -DNDEBUG, link-time optimization" OFF)
set(BGSPPRC_OPT_FLAGS -O2)
if(BGSPPRC_BENCHMARK_BUILD)
    if(NOT BGSPPRC_HAS_MARCH_NATIVE)
        message(FATAL_ERROR "BGSPPRC_BENCHMARK_BUILD needs a compiler that takes -march=native")
    endif()
    include(CheckIPOSupported)
    check_ipo_supported(RESULT _bgspprc_ipo OUTPUT _bgspprc_ipo_error LANGUAGES CXX)
    if(NOT _bgspprc_ipo)
        message(FATAL_ERROR "BGSPPRC_BENCHMARK_BUILD needs link-time optimization, which "
                            "this toolchain does not support:\n${_bgspprc_ipo_error}")
    endif()
    set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
    set(BGSPPRC_OPT_FLAGS -O3 -DNDEBUG)
    # The link generates the code, so it gets the flags as well.
    add_link_options(-O3 ${BGSPPRC_PROJECT_FLAGS})
endif()

# CLI, tests and examples (opt-in, off by default when consumed as submodule)
option(BGSPPRC_BUILD_CLI "Build bgspprc-solve CLI" ${PROJECT_IS_TOP_LEVEL})
option(BGSPPRC_BUILD_TESTS "Build unit tests" ${PROJECT_IS_TOP_LEVEL})
option(BGSPPRC_BUILD_EXAMPLES "Build examples" ${PROJECT_IS_TOP_LEVEL})

# The CLI, tests and examples print with <print>, which the library headers do
# not use. A Clang new enough for the check above can still sit on an older
# libstdc++ (Clang 18 on stock Ubuntu 24.04 finds GCC 13's), whose missing
# <print> would otherwise surface as a compile error mid-build.
if(BGSPPRC_BUILD_CLI OR BGSPPRC_BUILD_TESTS OR BGSPPRC_BUILD_EXAMPLES)
    include(CheckCXXSourceCompiles)
    set(CMAKE_REQUIRED_FLAGS ${CMAKE_CXX23_STANDARD_COMPILE_OPTION})
    check_cxx_source_compiles("#include <print>\nint main() { std::println(\"\"); }"
        BGSPPRC_HAS_STD_PRINT)
    unset(CMAKE_REQUIRED_FLAGS)
    if(NOT BGSPPRC_HAS_STD_PRINT)
        message(FATAL_ERROR
            "The C++ standard library has no <print>; the CLI, tests and examples "
            "need libstdc++ >= 14 or libc++ >= 17. Install a newer one (e.g. g++-14 "
            "for libstdc++), or turn off BGSPPRC_BUILD_CLI, BGSPPRC_BUILD_TESTS and "
            "BGSPPRC_BUILD_EXAMPLES to build the library alone.")
    endif()
endif()

# The CLI's ng representation (#223): 0 is the local remap (NgPathResource),
# W > 0 the global set of W 64-bit words (NgSetResource<W>), which falls back
# on the local remap for an instance of more than 64·W vertices.
set(BGSPPRC_NG_WORDS 0 CACHE STRING
    "Words of the CLI's global ng set; 0 keeps the local remap")
if(NOT BGSPPRC_NG_WORDS MATCHES "^(0|[1-9][0-9]?)$")
    message(FATAL_ERROR "BGSPPRC_NG_WORDS must be a whole number from 0 to 99, "
                        "not '${BGSPPRC_NG_WORDS}'")
endif()

# The CLI's rank-1 cut state widths (#281), as a list of words: with any, it
# also reads VRPSolver's pricing problems (.json) and takes for each file the
# narrowest width that holds its cuts. Empty by default, as every width builds
# the solver once more per executor.
set(BGSPPRC_R1C_WORDS "" CACHE STRING
    "Rank-1 cut state widths (words, as in 1;2;4) of a CLI that reads pricing files")
if(NOT BGSPPRC_R1C_WORDS MATCHES "^([1-9][0-9]?(;[1-9][0-9]?)*)?$")
    message(FATAL_ERROR "BGSPPRC_R1C_WORDS must be a list of whole numbers from 1 to 99, "
                        "not '${BGSPPRC_R1C_WORDS}'")
endif()
set(_bgspprc_r1c_words ${BGSPPRC_R1C_WORDS})
list(REMOVE_DUPLICATES _bgspprc_r1c_words)
list(SORT _bgspprc_r1c_words COMPARE NATURAL)
list(JOIN _bgspprc_r1c_words "," _bgspprc_r1c_words)

# A Ninja job pool for the two heaviest translation units at -O2 (#225):
# tests/test_stress.cpp (~2.2 GB, built twice) and cli/main.cpp (~1.4 GB,
# built twice, four times with the tests, where bgspprc-solve-r1c's two cut
# widths take ~1.9 GB); the next, tests/test_resource.cpp, takes ~1.2 GB and
# is not pooled.
# Unpooled, a -j8 build can run all six at once and swap a 14 GB machine.
# One heavy compile per 6 GiB of the host's RAM by default (not a container's
# limit, and fixed at the first configure: set the option to override);
# other generators ignore pools. Only the CLI and tests use it. A parent
# project that sets JOB_POOLS must APPEND, or Ninja finds no bgspprc_heavy.
if(BGSPPRC_BUILD_CLI OR BGSPPRC_BUILD_TESTS)
    cmake_host_system_information(RESULT _bgspprc_mem_mib QUERY TOTAL_PHYSICAL_MEMORY)
    math(EXPR _bgspprc_heavy_jobs "${_bgspprc_mem_mib} / 6144")
    if(_bgspprc_heavy_jobs LESS 1)
        set(_bgspprc_heavy_jobs 1)
    endif()
    set(BGSPPRC_HEAVY_COMPILE_JOBS ${_bgspprc_heavy_jobs} CACHE STRING
        "Most of the heaviest translation units Ninja compiles at once")
    if(NOT BGSPPRC_HEAVY_COMPILE_JOBS MATCHES "^[1-9][0-9]*$")
        message(FATAL_ERROR "BGSPPRC_HEAVY_COMPILE_JOBS must be a positive whole number, "
                            "not '${BGSPPRC_HEAVY_COMPILE_JOBS}'")
    endif()
    set_property(GLOBAL APPEND PROPERTY JOB_POOLS bgspprc_heavy=${BGSPPRC_HEAVY_COMPILE_JOBS})
endif()

if(BGSPPRC_BUILD_CLI)
    # Regenerate version.h on every build so the embedded git hash tracks HEAD
    # without a reconfigure. configure_file is content-idempotent, so this
    # doesn't trigger spurious relinks when the hash hasn't changed.
    set(BGSPPRC_VERSION_HEADER ${CMAKE_CURRENT_BINARY_DIR}/generated/version.h)
    add_custom_target(bgspprc_version ALL
        BYPRODUCTS ${BGSPPRC_VERSION_HEADER}
        COMMAND ${CMAKE_COMMAND}
            -DSRC_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -DBGSPPRC_VERSION=${PROJECT_VERSION}
            -DVERSION_IN=${CMAKE_CURRENT_SOURCE_DIR}/cli/version.h.in
            -DVERSION_OUT=${BGSPPRC_VERSION_HEADER}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/generate_version.cmake
        COMMENT "Generating bgspprc version.h"
        VERBATIM)

    add_executable(bgspprc-solve cli/main.cpp)
    add_dependencies(bgspprc-solve bgspprc_version)
    target_link_libraries(bgspprc-solve PRIVATE bgspprc)
    target_include_directories(bgspprc-solve PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_BINARY_DIR}/generated)
    target_compile_options(bgspprc-solve PRIVATE
        -Wall -Wextra -Wpedantic ${BGSPPRC_OPT_FLAGS} ${BGSPPRC_PROJECT_FLAGS})
    target_compile_definitions(bgspprc-solve PRIVATE BGSPPRC_NG_WORDS=${BGSPPRC_NG_WORDS}
        BGSPPRC_R1C_WORDS=${_bgspprc_r1c_words})

    # Parity CLI with SIMD code paths disabled, used by benchmarks to isolate
    # the SIMD contribution (the *_base modes in run_benchmarks.sh).
    add_executable(bgspprc-solve-nosimd cli/main_nosimd.cpp)
    add_dependencies(bgspprc-solve-nosimd bgspprc_version)
    target_link_libraries(bgspprc-solve-nosimd PRIVATE bgspprc)
    target_include_directories(bgspprc-solve-nosimd PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/cli
        ${CMAKE_CURRENT_BINARY_DIR}/generated)
    target_compile_options(bgspprc-solve-nosimd PRIVATE
        -Wall -Wextra -Wpedantic ${BGSPPRC_OPT_FLAGS} ${BGSPPRC_PROJECT_FLAGS})
    target_compile_definitions(bgspprc-solve-nosimd PRIVATE BGSPPRC_DISABLE_SIMD
        BGSPPRC_NG_WORDS=${BGSPPRC_NG_WORDS} BGSPPRC_R1C_WORDS=${_bgspprc_r1c_words})
    set_property(TARGET bgspprc-solve bgspprc-solve-nosimd PROPERTY JOB_POOL_COMPILE bgspprc_heavy)
endif()

if(BGSPPRC_BUILD_TESTS)
    # Catch2 v3 (#300), at the spoorendonk repos' pin. Its assertions are not
    # thread-safe: a test checks on its own thread only, never in a worker
    # task. SYSTEM keeps its headers out of our warnings and clang-tidy.
    include(FetchContent)
    FetchContent_Declare(
        Catch2
        GIT_REPOSITORY https://github.com/catchorg/Catch2.git
        GIT_TAG v3.7.1
        GIT_SHALLOW TRUE
        SYSTEM)
    FetchContent_MakeAvailable(Catch2)
    list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
    include(Catch)

    enable_testing()

    # Registers each Catch2 test case of a test executable as a ctest test
    # named `<name>: <test case>` and labelled <name>, so `ctest -L '^<name>$'`
    # selects what the one <name> test ran before. -L and -R take a regex: an
    # unanchored `unit_tests` also selects unit_tests_nosimd and cli_unit_tests.
    function(bgspprc_discover_tests target name)
        catch_discover_tests(${target}
            TEST_PREFIX "${name}: "
            PROPERTIES LABELS ${name} ${ARGN})
    endfunction()

    # Compiler flags for project targets only (not propagated to consumers)
    add_compile_options(-Wall -Wextra -Wpedantic ${BGSPPRC_OPT_FLAGS} ${BGSPPRC_PROJECT_FLAGS})

    set(BGSPPRC_TEST_SOURCES
        tests/test_executor.cpp
        tests/test_problem_view.cpp
        tests/test_resource.cpp
        tests/test_scc.cpp
        tests/test_bucket_graph.cpp
        tests/test_bucket_arc_filter.cpp
        tests/test_cross_join.cpp
        tests/test_cross_join_bidir.cpp
        tests/test_interrupt.cpp
        tests/test_enum_cap.cpp
        tests/test_join_bound.cpp
        tests/test_grid_size.cpp
        tests/test_mode_options.cpp
        tests/test_small_instance.cpp
        tests/test_dynamic_ng.cpp
        tests/test_ng_reach.cpp
        tests/test_path_bounds.cpp
        tests/test_tie_order.cpp)

    # test_stress.cpp is an object library of its own, so its compile alone
    # joins the heavy pool: a pool is set per target, not per source.
    foreach(_variant runner runner_nosimd)
        add_library(test_stress_${_variant} OBJECT tests/test_stress.cpp)
        target_link_libraries(test_stress_${_variant} PRIVATE bgspprc Catch2::Catch2)
        set_property(TARGET test_stress_${_variant} PROPERTY JOB_POOL_COMPILE bgspprc_heavy)
        add_executable(test_${_variant} ${BGSPPRC_TEST_SOURCES}
            $<TARGET_OBJECTS:test_stress_${_variant}>)
        target_link_libraries(test_${_variant} PRIVATE bgspprc Catch2::Catch2WithMain)
    endforeach()
    bgspprc_discover_tests(test_runner unit_tests)

    # Parity build: same sources, SIMD code paths disabled. Catches a class
    # of bugs where the SIMD lowering diverges from its scalar fallback.
    target_compile_definitions(test_stress_runner_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)
    target_compile_definitions(test_runner_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)
    bgspprc_discover_tests(test_runner_nosimd unit_tests_nosimd)

    # StdThreadExecutor when a thread cannot start or memory runs out (#181).
    # Its own executables, since they replace pthread_create and operator new.
    # A failure is often a hang, hence the timeout, which ctest holds per test
    # case (each takes about a tenth of a second).
    foreach(_variant thread_start thread_start_nosimd)
        add_executable(test_${_variant} tests/test_thread_start.cpp)
        target_link_libraries(test_${_variant} PRIVATE bgspprc Catch2::Catch2WithMain
            ${CMAKE_DL_LIBS})
        bgspprc_discover_tests(test_${_variant} ${_variant} TIMEOUT 30)
    endforeach()
    target_compile_definitions(test_thread_start_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)

    # The memory of a join under max_join_candidates (#383). Its own
    # executables, since they replace operator new.
    foreach(_variant join_memory join_memory_nosimd)
        add_executable(test_${_variant} tests/test_join_memory.cpp)
        target_link_libraries(test_${_variant} PRIVATE bgspprc Catch2::Catch2WithMain)
        bgspprc_discover_tests(test_${_variant} ${_variant})
    endforeach()
    target_compile_definitions(test_join_memory_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)

    # Randomized brute-force harness (#262): seeded scenarios checked against
    # an independent oracle. Its own main; with no arguments it runs the
    # gate's seed range (fuzz_smoke), and `test_fuzz --seeds A:B` the long
    # sweep. Both SIMD builds, as for every test target.
    foreach(_variant fuzz fuzz_nosimd)
        add_executable(test_${_variant} tests/test_${_variant}.cpp)
        target_link_libraries(test_${_variant} PRIVATE bgspprc)
        set_property(TARGET test_${_variant} PROPERTY JOB_POOL_COMPILE bgspprc_heavy)
        add_test(NAME ${_variant}_smoke COMMAND test_${_variant})
        set_tests_properties(${_variant}_smoke PROPERTIES TIMEOUT 120)
    endforeach()
    target_compile_definitions(test_fuzz_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)

    # Grid sizing (#161) under the sanitizers that flag an unrepresentable
    # float-to-int cast or an int overflow, aborting on the first one. Both
    # SIMD builds, as for every test target. Skipped with a warning where the
    # compiler or its runtime lacks them.
    include(CheckCXXSourceCompiles)
    set(BGSPPRC_UBSAN_FLAGS
        -fsanitize=float-cast-overflow,signed-integer-overflow -fno-sanitize-recover=all)
    list(JOIN BGSPPRC_UBSAN_FLAGS " " CMAKE_REQUIRED_FLAGS)  # a string, not a list
    set(CMAKE_REQUIRED_LINK_OPTIONS ${BGSPPRC_UBSAN_FLAGS})
    check_cxx_source_compiles("int main() { return 0; }" BGSPPRC_HAS_UBSAN)
    unset(CMAKE_REQUIRED_FLAGS)
    unset(CMAKE_REQUIRED_LINK_OPTIONS)
    if(BGSPPRC_HAS_UBSAN)
        foreach(_variant ubsan ubsan_nosimd)
            add_executable(test_grid_${_variant} tests/test_grid_size.cpp)
            target_link_libraries(test_grid_${_variant} PRIVATE bgspprc Catch2::Catch2WithMain)
            target_compile_options(test_grid_${_variant} PRIVATE ${BGSPPRC_UBSAN_FLAGS})
            target_link_options(test_grid_${_variant} PRIVATE ${BGSPPRC_UBSAN_FLAGS})
            bgspprc_discover_tests(test_grid_${_variant} grid_${_variant})
        endforeach()
        target_compile_definitions(test_grid_ubsan_nosimd PRIVATE BGSPPRC_DISABLE_SIMD)
    else()
        message(WARNING "The compiler lacks -fsanitize=float-cast-overflow: the "
                        "grid_ubsan tests are not registered.")
    endif()

    if(BGSPPRC_BUILD_CLI)
        add_executable(test_cli tests/test_instance_io.cpp tests/test_pricing_io.cpp)
        target_link_libraries(test_cli PRIVATE bgspprc Catch2::Catch2WithMain)
        target_include_directories(test_cli PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/cli)
        target_compile_definitions(test_cli PRIVATE
            FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures")
        bgspprc_discover_tests(test_cli cli_unit_tests)

        add_test(NAME cli_integration
            COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli.sh
                $<TARGET_FILE:bgspprc-solve>
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures)
        # Only there to end a hang: the script takes under 30 s beside the other
        # tests, and about five times that beside other builds too (#377).
        set_tests_properties(cli_integration PROPERTIES TIMEOUT 300)

        # The same checks through a CLI on the 2-word global ng set (#223),
        # so the representation BGSPPRC_NG_WORDS picks is built and solves
        # alike whatever the option is set to here.
        add_executable(bgspprc-solve-ng2 cli/main_ng2.cpp)
        add_dependencies(bgspprc-solve-ng2 bgspprc_version)
        target_link_libraries(bgspprc-solve-ng2 PRIVATE bgspprc)
        target_include_directories(bgspprc-solve-ng2 PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/cli
            ${CMAKE_CURRENT_BINARY_DIR}/generated)
        target_compile_options(bgspprc-solve-ng2 PRIVATE
            -Wall -Wextra -Wpedantic ${BGSPPRC_OPT_FLAGS} ${BGSPPRC_PROJECT_FLAGS})
        target_compile_definitions(bgspprc-solve-ng2 PRIVATE BGSPPRC_NG_WORDS=2)
        set_property(TARGET bgspprc-solve-ng2 PROPERTY JOB_POOL_COMPILE bgspprc_heavy)
        add_test(NAME cli_integration_ng2
            COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli.sh
                $<TARGET_FILE:bgspprc-solve-ng2>
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures)
        set_tests_properties(cli_integration_ng2 PROPERTIES TIMEOUT 300)
        add_test(NAME cli_ng_fallback
            COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli_ng_fallback.sh
                $<TARGET_FILE:bgspprc-solve> $<TARGET_FILE:bgspprc-solve-ng2>)
        set_tests_properties(cli_ng_fallback PROPERTIES TIMEOUT 60)

        # A CLI that reads pricing files with rank-1 cuts (#281), whatever
        # BGSPPRC_R1C_WORDS is set to here.
        add_executable(bgspprc-solve-r1c cli/main_r1c.cpp)
        add_dependencies(bgspprc-solve-r1c bgspprc_version)
        target_link_libraries(bgspprc-solve-r1c PRIVATE bgspprc)
        target_include_directories(bgspprc-solve-r1c PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/cli
            ${CMAKE_CURRENT_BINARY_DIR}/generated)
        target_compile_options(bgspprc-solve-r1c PRIVATE
            -Wall -Wextra -Wpedantic ${BGSPPRC_OPT_FLAGS} ${BGSPPRC_PROJECT_FLAGS})
        target_compile_definitions(bgspprc-solve-r1c PRIVATE BGSPPRC_R1C_WORDS=1,2)
        set_property(TARGET bgspprc-solve-r1c PROPERTY JOB_POOL_COMPILE bgspprc_heavy)
        add_test(NAME cli_pricing
            COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_cli_pricing.sh
                $<TARGET_FILE:bgspprc-solve-r1c> $<TARGET_FILE:bgspprc-solve>
                ${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures)
        set_tests_properties(cli_pricing PROPERTIES TIMEOUT 60)

        # Two committed spprclib instances through the benchmark harness, so
        # the scripts behind the published tables keep working.
        add_test(NAME benchmark_smoke
            COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/benchmark_smoke.sh
                $<TARGET_FILE:bgspprc-solve>)
        set_tests_properties(benchmark_smoke PROPERTIES TIMEOUT 120 SKIP_RETURN_CODE 77)
    endif()

    add_executable(bench_runner tests/test_benchmarks.cpp)
    target_link_libraries(bench_runner PRIVATE bgspprc Catch2::Catch2WithMain)
    target_include_directories(bench_runner PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/cli)
    target_compile_definitions(bench_runner PRIVATE
        DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/instances")

    # The benchmark tooling's pytest suite, when an interpreter with pytest is
    # found (`.venv/bin/python` first, the main checkout's from a linked
    # worktree, as for the lint tools). Skipped with a warning otherwise: the
    # C++ build must not depend on a Python setup.
    # NO_CACHE, so a .venv made after a first configure is picked up.
    include(cmake/VenvHint.cmake)
    find_program(BGSPPRC_PYTHON NAMES python3 python
        HINTS ${_bgspprc_lint_hint} NAMES_PER_DIR NO_CACHE)
    if(BGSPPRC_PYTHON)
        # 3.10+: the tooling uses `X | None` annotations.
        execute_process(COMMAND ${BGSPPRC_PYTHON} -c
            "import sys, pytest; sys.exit(sys.version_info < (3, 10))"
            RESULT_VARIABLE BGSPPRC_HAS_PYTEST OUTPUT_QUIET ERROR_QUIET)
    endif()
    if(BGSPPRC_PYTHON AND BGSPPRC_HAS_PYTEST EQUAL 0)
        add_test(NAME python_tests
            COMMAND ${BGSPPRC_PYTHON} -m pytest -q -p no:cacheprovider
                    ${CMAKE_CURRENT_SOURCE_DIR}/benchmarks)
        # test_benchmark_build.py configures this project with it.
        set_tests_properties(python_tests PROPERTIES ENVIRONMENT "CXX=${CMAKE_CXX_COMPILER}")
        # The prize-collecting family (#319): its converter's output solved
        # by the two-word ng set CLI, on a committed synthetic instance, and
        # on a few of the record's where it is fetched (a skip otherwise).
        if(BGSPPRC_BUILD_CLI)
            foreach(_pc_mode fixture record)
                add_test(NAME pc_smoke_${_pc_mode}
                    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/pc_smoke.sh
                        $<TARGET_FILE:bgspprc-solve-ng2> ${BGSPPRC_PYTHON} ${_pc_mode})
                set_tests_properties(pc_smoke_${_pc_mode} PROPERTIES
                    TIMEOUT 60 SKIP_RETURN_CODE 77)
            endforeach()
        endif()
    else()
        message(WARNING "No Python with pytest found: python_tests is not "
                        "registered, so the gate skips the benchmark tooling's "
                        "tests. Install with: uv venv && uv pip install -r requirements-dev.txt")
    endif()

    # The documentation's bucket graph figure: the program that dumps the graph
    # it draws, and a test that the committed SVGs are what the script draws
    # from it (docs_figure, label `docs`). Top level only, as the site is.
    if(PROJECT_IS_TOP_LEVEL)
        add_executable(docs_bucket_graph docs/figures/bucket_graph.cpp)
        target_link_libraries(docs_bucket_graph PRIVATE bgspprc)
        set(BGSPPRC_HAS_PY310 1)
        if(BGSPPRC_PYTHON)
            execute_process(COMMAND ${BGSPPRC_PYTHON} -c
                "import sys; sys.exit(sys.version_info < (3, 10))"
                RESULT_VARIABLE BGSPPRC_HAS_PY310 OUTPUT_QUIET ERROR_QUIET)
        endif()
        if(BGSPPRC_HAS_PY310 EQUAL 0)
            add_test(NAME docs_figure
                COMMAND ${BGSPPRC_PYTHON}
                        ${CMAKE_CURRENT_SOURCE_DIR}/docs/figures/make_bucket_graph.py --check
                        $<TARGET_FILE:docs_bucket_graph>)
            set_tests_properties(docs_figure PROPERTIES LABELS docs)
            # The results tables in the README and on the results page are
            # what benchmarks/compute_means.py makes of the committed CSVs.
            add_test(NAME results_tables
                COMMAND ${BGSPPRC_PYTHON}
                        ${CMAKE_CURRENT_SOURCE_DIR}/benchmarks/compute_means.py --check
                        ${CMAKE_CURRENT_SOURCE_DIR}/README.md
                        ${CMAKE_CURRENT_SOURCE_DIR}/docs/results.md)
            set_tests_properties(results_tables PROPERTIES LABELS docs)
        else()
            message(WARNING "No Python 3.10 or later found: docs_figure and "
                            "results_tables are not registered, so the gate "
                            "checks neither the documentation's figure nor its "
                            "results tables.")
        endif()
    endif()

    # project(VERSION) is the one version; CITATION.cff and the FetchContent
    # tag in docs/cpp.md agree (cmake/check_versions.cmake).
    add_test(NAME version_sync
        COMMAND ${CMAKE_COMMAND} -DVERSION=${PROJECT_VERSION}
            -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_versions.cmake)

    # The documentation site builds warning-free (docs_build, label `docs`):
    # the `docs` workflow's build, `-W` included; `-E` re-reads every page, so
    # a warning in one that did not change is not lost to Sphinx's cache.
    # Registered when doxygen and that interpreter with pyproject.toml's `docs`
    # group are found, and skipped with a warning otherwise: the gate installs
    # nothing. Top level only, as the site is ours.
    if(PROJECT_IS_TOP_LEVEL)
        find_program(BGSPPRC_DOXYGEN doxygen NO_CACHE)
        set(BGSPPRC_HAS_DOCS 1)
        if(BGSPPRC_DOXYGEN AND BGSPPRC_PYTHON)
            execute_process(COMMAND ${BGSPPRC_PYTHON} -c
                "import breathe, furo, myst_parser, sphinx, sphinx_llms_txt, sphinxcontrib.pseudocode, sphinxext.opengraph"
                RESULT_VARIABLE BGSPPRC_HAS_DOCS OUTPUT_QUIET ERROR_QUIET)
        endif()
        if(BGSPPRC_HAS_DOCS EQUAL 0)
            add_test(NAME docs_build
                COMMAND ${BGSPPRC_PYTHON} -m sphinx -W -E -q -b html
                    ${CMAKE_CURRENT_SOURCE_DIR}/docs
                    ${CMAKE_CURRENT_BINARY_DIR}/docs/html)
            set_tests_properties(docs_build PROPERTIES
                LABELS docs
                ENVIRONMENT "BGSPPRC_DOXYGEN=${BGSPPRC_DOXYGEN};BGSPPRC_DOXYGEN_OUT=${CMAKE_CURRENT_BINARY_DIR}/docs/doxygen")
        else()
            message(WARNING "No doxygen, or no Python with the docs group, found: "
                            "docs_build is not registered, so the gate skips the "
                            "Sphinx build of docs/. Install doxygen, and the group "
                            "with: uv pip install --group docs")
        endif()
    endif()
endif()

if(BGSPPRC_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# Lint gates, last so every option above is defined (BGSPPRC_BUILD_EXAMPLES).
# Top level only: they read our compile_commands.json, which only a top-level
# build writes, and a consumer's ctest is not ours to lint.
if(BGSPPRC_BUILD_TESTS AND PROJECT_IS_TOP_LEVEL)
    # Every translation unit the build compiles; tidying them reaches every
    # header. See cmake/Lint.cmake.
    set(BGSPPRC_LINT_UNITS ${BGSPPRC_TEST_SOURCES} tests/test_stress.cpp tests/test_benchmarks.cpp
        tests/test_thread_start.cpp tests/test_join_memory.cpp tests/test_fuzz.cpp
        tests/test_fuzz_nosimd.cpp
        docs/figures/bucket_graph.cpp)
    if(BGSPPRC_BUILD_CLI)
        list(APPEND BGSPPRC_LINT_UNITS cli/main.cpp cli/main_nosimd.cpp cli/main_ng2.cpp
            cli/main_r1c.cpp tests/test_instance_io.cpp tests/test_pricing_io.cpp)
    endif()
    if(BGSPPRC_BUILD_EXAMPLES)
        list(APPEND BGSPPRC_LINT_UNITS
            examples/basic_spprc.cpp examples/custom_resource.cpp)
    endif()
    include(cmake/Lint.cmake)
endif()
