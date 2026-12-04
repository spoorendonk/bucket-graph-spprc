# The version_sync ctest test (CMakeLists.txt): CMake's project(VERSION) is
# the one source of bgspprc's version, and CITATION.cff, docs/cpp.md's
# FetchContent tag and the README's software BibTeX each say the same. A tag names a release only once it is
# pushed, so bump them together at a release.
#
# Usage: cmake -DVERSION=<PROJECT_VERSION> -DSOURCE_DIR=<repository root>
#              -P check_versions.cmake

set(mismatches "")

# The one line of FILE matching REGEX, whose first group is the version;
# WHAT names that line in the report.
function(check_version file what regex)
    file(STRINGS "${SOURCE_DIR}/${file}" lines REGEX "${regex}")
    list(LENGTH lines count)
    if(NOT count EQUAL 1)
        set(mismatches "${mismatches}\n  ${file} (${what}): ${count} matching lines, expected one"
            PARENT_SCOPE)
        return()
    endif()
    string(REGEX MATCH "${regex}" _ "${lines}")
    if(NOT CMAKE_MATCH_1 STREQUAL VERSION)
        set(mismatches "${mismatches}\n  ${file} (${what}): ${CMAKE_MATCH_1}" PARENT_SCOPE)
    endif()
endfunction()

check_version(CITATION.cff "version" "^version: \"([^\"]*)\"$")
check_version(docs/cpp.md "FetchContent tag" "^ +GIT_TAG +v([^ )]*)\\)$")
check_version(README.md "software BibTeX version" "^  version += {([^}]*)},$")

if(mismatches)
    message(FATAL_ERROR "CMakeLists.txt's project(VERSION) is ${VERSION}, "
                        "but these say otherwise:${mismatches}")
endif()
