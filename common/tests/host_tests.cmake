# SPDX-License-Identifier: MIT
# The host tests of the builds on the Pico SDK (freertos/, threadx/,
# contiki/), with the host's compiler and CTest: the functions their
# <OS>/tests/host_tests.cmake define their tests with, and the test of the
# shared sources (common/tests/run.sh).  Each build's top CMakeLists.txt
# reads its tests/host_tests.cmake in place of the firmware when HOST_TESTS
# is set (the preset host-tests of <OS>/CMakePresets.json):
#
#   cd <OS>
#   cmake --preset host-tests             (build/host-tests)
#   cmake --build --preset host-tests     build the test programs
#   ctest --preset host-tests             run them
#   cmake --workflow --preset host-tests  the three steps
#
# A test program is compiled with every option on the command line in the
# order the test gives (none from CMake: no build type, no C standard of
# its own), so that the include directories' order and the warnings with
# -Werror are the test's.  The options of one source that differ from the
# others' (the board's builds compile some files with their own) come from
# a macro of the test that sets "extra" from "src", the source as given
# (relative to the OS's directory).

include_guard(GLOBAL)

set(HOST_TESTS_COMMON ${CMAKE_CURRENT_LIST_DIR}/..)

# The options as the compiler gets them from the build directory: the
# relative paths of -I<dir>, "-iquote <dir>" and "-include <file>" (a file
# that is there; another is searched for on the include path) made absolute
# from the OS's directory; and as CMake keeps them: "-iquote <dir>" and
# "-include <file>" are one option each (CMake drops repeated options, and
# would drop a second "-include").
function(_host_test_options out)
  set(res)
  set(next)
  foreach(o IN LISTS ARGN)
    if(next)
      cmake_path(ABSOLUTE_PATH o BASE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} NORMALIZE
        OUTPUT_VARIABLE path)
      if(next STREQUAL "-iquote" OR EXISTS ${path})
        set(o ${path})
      endif()
      list(APPEND res "SHELL:${next} ${o}")
      set(next)
    elseif(o STREQUAL "-include" OR o STREQUAL "-iquote")
      set(next ${o})
    elseif(o MATCHES "^-I(.+)$")
      cmake_path(ABSOLUTE_PATH CMAKE_MATCH_1 BASE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        NORMALIZE OUTPUT_VARIABLE path)
      list(APPEND res "-I${path}")
    else()
      list(APPEND res "${o}")
    endif()
  endforeach()
  set(${out} "${res}" PARENT_SCOPE)
endfunction()

# host_test_objects(<name> [OPTIONS <option>...] [EXTRA <macro>]
#                   SOURCES <source>...)
#
# The objects of the SOURCES (relative to the OS's directory) compiled with
# the OPTIONS, then the options the macro EXTRA (when given) sets in
# "extra" for the source in "src".  <name> is a library without code of
# its own that carries them: linked into a program (host_test_program()'s
# OBJECTS), the program links the objects.
function(host_test_objects name)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "EXTRA" "OPTIONS;SOURCES")
  # The sources grouped by their extra options: one object library each.
  set(keys)
  foreach(src IN LISTS arg_SOURCES)
    set(extra)
    if(arg_EXTRA)
      cmake_language(CALL ${arg_EXTRA})
    endif()
    string(MD5 key "${extra}")
    if(NOT key IN_LIST keys)
      list(APPEND keys ${key})
      set(extra_${key} "${extra}")
      set(sources_${key})
    endif()
    cmake_path(ABSOLUTE_PATH src BASE_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
      NORMALIZE OUTPUT_VARIABLE path)
    list(APPEND sources_${key} ${path})
  endforeach()
  add_library(${name} INTERFACE)
  set(i 0)
  foreach(key IN LISTS keys)
    math(EXPR i "${i} + 1")
    add_library(${name}.${i} OBJECT ${sources_${key}})
    _host_test_options(options ${arg_OPTIONS} ${extra_${key}})
    target_compile_options(${name}.${i} PRIVATE ${options})
    target_sources(${name} INTERFACE $<TARGET_OBJECTS:${name}.${i}>)
  endforeach()
endfunction()

# host_test_program(<name> [OPTIONS <option>...] [EXTRA <macro>]
#                   [SOURCES <source>...] [OBJECTS <host_test_objects>...]
#                   [LIBRARIES <library>...] [LINK_OPTIONS <option>...])
#
# The test program <name>: the SOURCES compiled as host_test_objects()
# compiles them, linked with the OBJECTS, then the LIBRARIES, with the
# LINK_OPTIONS.
function(host_test_program name)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "EXTRA"
    "OPTIONS;SOURCES;OBJECTS;LIBRARIES;LINK_OPTIONS")
  add_executable(${name})
  if(arg_SOURCES)
    host_test_objects(${name}.objects OPTIONS ${arg_OPTIONS} EXTRA ${arg_EXTRA}
      SOURCES ${arg_SOURCES})
    target_link_libraries(${name} PRIVATE ${name}.objects)
  endif()
  target_link_libraries(${name} PRIVATE ${arg_OBJECTS} ${arg_LIBRARIES})
  target_link_options(${name} PRIVATE ${arg_LINK_OPTIONS})
endfunction()

# host_test(<name> [TIMEOUT <seconds>] [SKIP <reason>] COMMAND <command>...)
#
# The test <name>, run in the OS's directory: it fails when the command
# fails or runs longer than TIMEOUT.  With SKIP (a requirement that is
# missing, the reason), the test is reported as skipped and its command not
# run.
function(host_test name)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "TIMEOUT;SKIP" "COMMAND")
  if(DEFINED arg_SKIP)
    add_test(NAME ${name} COMMAND ${CMAKE_COMMAND} -E echo "SKIPPED: ${arg_SKIP}")
    set_tests_properties(${name} PROPERTIES SKIP_REGULAR_EXPRESSION "^SKIPPED: ")
    return()
  endif()
  add_test(NAME ${name} COMMAND ${arg_COMMAND}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  if(arg_TIMEOUT)
    set_tests_properties(${name} PROPERTIES TIMEOUT ${arg_TIMEOUT})
  endif()
endfunction()

# host_test_transcript(<name> [TIMEOUT <seconds>])
#
# The test <name>: the program <name> writes its transcript into
# <name>.transcript in the build directory, a new one each time (the file
# is removed first: a program may append to it).
function(host_test_transcript name)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "TIMEOUT" "")
  host_test(${name} TIMEOUT ${arg_TIMEOUT} COMMAND sh -c [[rm -f "$1" && exec "$0" "$1"]]
    $<TARGET_FILE:${name}> ${CMAKE_CURRENT_BINARY_DIR}/${name}.transcript)
endfunction()

# host_test_same(<name> <test A> <test B>)
#
# The test <name>: the transcripts of the tests <test A> and <test B>
# (host_test_transcript(); they are its fixtures, run before it) are the
# same; the first lines of their difference otherwise.
function(host_test_same name test_a test_b)
  set_tests_properties(${test_a} PROPERTIES FIXTURES_SETUP ${test_a})
  set_tests_properties(${test_b} PROPERTIES FIXTURES_SETUP ${test_b})
  add_test(NAME ${name} COMMAND sh -c
    [[cmp -s "$1" "$2" && printf 'the same transcript (%s lines)\n' "$(wc -l <"$1")" ||
      { diff "$1" "$2" | head -n 40; exit 1; }]] sh
    ${CMAKE_CURRENT_BINARY_DIR}/${test_a}.transcript
    ${CMAKE_CURRENT_BINARY_DIR}/${test_b}.transcript)
  set_tests_properties(${name} PROPERTIES FIXTURES_REQUIRED "${test_a};${test_b}")
endfunction()

# The tests of the shared sources (common/tests/run.sh, which the Zephyr
# and NuttX builds' host tests run too): one test, "common".
function(host_test_common)
  host_test(common COMMAND ${HOST_TESTS_COMMON}/tests/run.sh)
endfunction()
