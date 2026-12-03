# SPDX-License-Identifier: MIT
# Formatting the C sources of a build on the Pico SDK (freertos/, threadx/,
# contiki/): with clang-format and the build's <OS>/.clang-format (FreeRTOS,
# ThreadX), or with uncrustify and a configuration the build names
# (Contiki-NG: Contiki-NG's own).  What each build formats is its own list,
# in <OS>/format.cmake, which calls pico_sdk_format() below.  Two ways to
# use that file:
#
#   include(<OS>/format.cmake)   in <OS>/CMakeLists.txt, after project():
#                                adds the targets "format" (rewrite the
#                                files that differ) and "format-check"
#                                (report them and fail), not part of "all":
#
#                                  cmake --build --preset usb-console --target format-check
#
#   cmake [-DFORMAT=<mode>] -P <OS>/format.cmake
#                                without a build directory: <mode> is fix
#                                (the default: rewrite), check (report the
#                                files that differ; exit status 1) or list
#                                (print the files, relative to the
#                                repository)
#
# The targets run the second form, so the files are listed when they run
# (a new file needs no new configuration).  clang-format is that of
# <OS>/.venv, made or checked when fix or check runs (FETCH=clang-format of
# <OS>/pico-sdk.cmake, common/chip/rp2040/port/pico_sdk/pico_sdk_fetch.cmake),
# not at the configuration.  uncrustify is the host's (PATH), as it is.

if(CMAKE_SCRIPT_MODE_FILE)
  cmake_minimum_required(VERSION 3.13)
endif()

include_guard(GLOBAL)

# pico_sdk_format(SOURCES <pattern>... [EXCLUDE <regex>...]
#                 [UNCRUSTIFY <configuration>])
#
# Called by <OS>/format.cmake.  SOURCES are paths relative to the
# repository (the directory above <OS>/), with wildcards or not: a
# directory stands for the *.c and *.h files under it, a file for itself.
# A pattern with wildcards may match nothing (a part without that port
# directory); a path without wildcards must exist.  EXCLUDE are regular
# expressions on the files' paths relative to the repository.  UNCRUSTIFY
# formats with uncrustify and that configuration file instead of
# clang-format; the caller makes sure the file is there before fix or
# check.
function(pico_sdk_format)
  cmake_parse_arguments(PARSE_ARGV 0 arg "" "UNCRUSTIFY" "SOURCES;EXCLUDE")
  set(list_file ${CMAKE_CURRENT_LIST_FILE})
  get_filename_component(os_dir ${list_file} DIRECTORY)
  get_filename_component(root ${os_dir}/.. ABSOLUTE)
  get_filename_component(os ${os_dir} NAME)
  if(arg_UNCRUSTIFY)
    set(tool uncrustify)
  else()
    set(tool clang-format)
  endif()

  if(NOT CMAKE_SCRIPT_MODE_FILE)
    add_custom_target(format
      COMMAND ${CMAKE_COMMAND} -DFORMAT=fix -P ${list_file}
      COMMENT "${tool}: rewriting the files of ${os}/format.cmake that differ"
      USES_TERMINAL VERBATIM)
    add_custom_target(format-check
      COMMAND ${CMAKE_COMMAND} -DFORMAT=check -P ${list_file}
      COMMENT "${tool}: checking the files of ${os}/format.cmake"
      USES_TERMINAL VERBATIM)
    return()
  endif()

  if(NOT DEFINED FORMAT)
    set(FORMAT fix)
  endif()
  if(NOT FORMAT MATCHES "^(fix|check|list)$")
    message(FATAL_ERROR "${os}/format.cmake: FORMAT is fix, check or list, not \"${FORMAT}\"")
  endif()

  set(files)
  foreach(pattern IN LISTS arg_SOURCES)
    if(pattern MATCHES "[*?[]")
      file(GLOB hits LIST_DIRECTORIES true ${root}/${pattern})
    elseif(EXISTS ${root}/${pattern})
      set(hits ${root}/${pattern})
    else()
      message(FATAL_ERROR "${os}/format.cmake: ${pattern} is listed but missing")
    endif()
    foreach(hit IN LISTS hits)
      if(IS_DIRECTORY ${hit})
        file(GLOB_RECURSE found ${hit}/*.c ${hit}/*.h)
        list(APPEND files ${found})
      elseif(hit MATCHES "\\.[ch]$")
        list(APPEND files ${hit})
      endif()
    endforeach()
  endforeach()
  set(kept)
  foreach(f IN LISTS files)
    file(RELATIVE_PATH rel ${root} ${f})
    set(drop FALSE)
    foreach(re IN LISTS arg_EXCLUDE)
      if(rel MATCHES "${re}")
        set(drop TRUE)
        break()
      endif()
    endforeach()
    if(NOT drop)
      list(APPEND kept ${rel})
    endif()
  endforeach()
  list(REMOVE_DUPLICATES kept)
  list(SORT kept)
  if(NOT kept)
    message(FATAL_ERROR "${os}/format.cmake: no sources")
  endif()

  if(FORMAT STREQUAL "list")
    list(JOIN kept "\n" text)
    execute_process(COMMAND ${CMAKE_COMMAND} -E echo "${text}")
    return()
  endif()

  list(LENGTH kept n)
  if(arg_UNCRUSTIFY)
    _pico_sdk_format_uncrustify()
    return()
  endif()

  # clang-format of the pinned version in <OS>/.venv, made when missing.
  set(FETCH clang-format)
  include(${os_dir}/pico-sdk.cmake)
  set(clang_format ${os_dir}/.venv/bin/clang-format)

  if(FORMAT STREQUAL "fix")
    execute_process(
      COMMAND ${clang_format} --style=file:${os_dir}/.clang-format -i ${kept}
      WORKING_DIRECTORY ${root} RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "${os}/format.cmake: clang-format failed")
    endif()
    message(STATUS "clang-format: ${n} files of ${os}/format.cmake formatted")
    return()
  endif()

  execute_process(
    COMMAND ${clang_format} --style=file:${os_dir}/.clang-format --dry-run --Werror ${kept}
    WORKING_DIRECTORY ${root} RESULT_VARIABLE rc ERROR_VARIABLE err)
  if(rc EQUAL 0)
    message(STATUS "clang-format: ${n} files of ${os}/format.cmake checked, none differ")
    return()
  endif()
  # clang-format's diagnostics, then the files they name.
  message("${err}")
  string(REGEX MATCHALL "(^|\n)[^\n:]+:[0-9]+:[0-9]+: error:" hits "${err}")
  set(differ)
  foreach(hit IN LISTS hits)
    string(REGEX REPLACE "^\n?([^\n:]+):[0-9]+:[0-9]+: error:$" "\\1" f "${hit}")
    list(APPEND differ ${f})
  endforeach()
  list(REMOVE_DUPLICATES differ)
  list(JOIN differ "\n  " differ)
  message(FATAL_ERROR "clang-format: files of ${os}/format.cmake that differ "
    "(cmake --build ... --target format, or cmake -P ${os}/format.cmake, rewrites them):\n  ${differ}")
endfunction()

# The files ${kept} (relative to ${root}) with uncrustify and
# ${arg_UNCRUSTIFY}, as Contiki-NG's tools/code-style/uncrustify-*-style.sh
# run it: fix rewrites the files that differ (uncrustify --replace leaves
# the others untouched), check (uncrustify --check) names them.  A macro: it
# reads and ends pico_sdk_format()'s variables.
macro(_pico_sdk_format_uncrustify)
  find_program(PICO_SDK_FORMAT_UNCRUSTIFY uncrustify)
  if(NOT PICO_SDK_FORMAT_UNCRUSTIFY)
    message(FATAL_ERROR "${os}/format.cmake: uncrustify is needed (on PATH; for example "
      "the uncrustify package of the distribution)")
  endif()
  if(FORMAT STREQUAL "fix")
    execute_process(
      COMMAND ${PICO_SDK_FORMAT_UNCRUSTIFY} -q -c ${arg_UNCRUSTIFY} --no-backup --replace ${kept}
      WORKING_DIRECTORY ${root} RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "${os}/format.cmake: uncrustify failed")
    endif()
    message(STATUS "uncrustify: ${n} files of ${os}/format.cmake formatted")
  else()
    # uncrustify --check prints "FAIL: <file> (...)" for each file that
    # differs and exits with 1.
    execute_process(
      COMMAND ${PICO_SDK_FORMAT_UNCRUSTIFY} -q -c ${arg_UNCRUSTIFY} --check ${kept}
      WORKING_DIRECTORY ${root} RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
    if(rc EQUAL 0)
      message(STATUS "uncrustify: ${n} files of ${os}/format.cmake checked, none differ")
    else()
      string(REGEX MATCHALL "FAIL: [^ \n]+" hits "${out}${err}")
      if(NOT hits)
        message(FATAL_ERROR "${os}/format.cmake: uncrustify failed:\n${out}${err}")
      endif()
      list(TRANSFORM hits REPLACE "^FAIL: " "")
      list(JOIN hits "\n  " differ)
      message(FATAL_ERROR "uncrustify: files of ${os}/format.cmake that differ "
        "(cmake --build ... --target format, or cmake -P ${os}/format.cmake, rewrites them):\n  ${differ}")
    endif()
  endif()
endmacro()
