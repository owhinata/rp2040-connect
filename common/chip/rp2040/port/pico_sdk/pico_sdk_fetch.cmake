# SPDX-License-Identifier: MIT
# Fetching what the builds on the Pico SDK (freertos/, threadx/, contiki/)
# build with, at configure time: the Raspberry Pi Pico SDK, the Arm GNU
# Toolchain and their kernels' trees, and the clang-format of the FreeRTOS
# and ThreadX builds' format.cmake.  Nothing of it is in Git.  This file holds the logic only and
# does nothing when included; the versions and hashes are each OS's own,
# in the files that call it:
#
#   <OS>/pico-sdk.cmake    the Pico SDK, the toolchain and (FreeRTOS,
#                          ThreadX) clang-format (pico_sdk_fetch(), below)
#   <OS>/<kernel>.cmake    the kernel's tree (pico_sdk_fetch_git(), below):
#                          freertos/FreeRTOS-Kernel.cmake,
#                          threadx/threadx.cmake (contiki/contiki-ng.cmake
#                          has its own, with its local patches)
#
# Everything is fetched next to the calling file (<OS>/pico-sdk,
# <OS>/toolchain/arm-gnu-toolchain-<version>, <OS>/.venv, the kernel's
# tree) and only when it is missing: with the trees in place no network is
# needed.  A fetch is made in a temporary place, checked (the commit of the
# tag; the SHA-256 of the archive) and renamed into place, under a lock: an
# interrupted run leaves nothing that a later run takes for complete, and
# builds configuring at the same time wait for each other.  A clone found
# at another commit is left as it is, with a warning.

if(CMAKE_SCRIPT_MODE_FILE)
  cmake_minimum_required(VERSION 3.13)
endif()

include_guard(GLOBAL)

find_package(Git QUIET)

# The commit of the clone in ${dir}, or "" when it is not one.
function(_pico_sdk_fetch_head out dir)
  set(head)
  if(EXISTS ${dir}/.git)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} rev-parse HEAD
      OUTPUT_VARIABLE head OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  endif()
  set(${out} "${head}" PARENT_SCOPE)
endfunction()

# Initializes the submodules of ${dir} that are not ("git submodule status"
# starts their line with "-"), shallow.
function(_pico_sdk_fetch_submodules name dir)
  foreach(sm IN LISTS ARGN)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} submodule status -- ${sm}
      OUTPUT_VARIABLE status ERROR_QUIET)
    if(status MATCHES "^-")
      message(STATUS "${name}: fetching the submodule ${sm}")
      execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} submodule update --init --depth=1
        -- ${sm} RESULT_VARIABLE rc)
      if(NOT rc EQUAL 0)
        message(FATAL_ERROR "${name}: could not fetch the submodule ${sm} of ${dir}")
      endif()
    endif()
  endforeach()
endfunction()

function(_pico_sdk_fetch_files name dir)
  foreach(f IN LISTS ARGN)
    if(NOT EXISTS ${dir}/${f})
      message(FATAL_ERROR "${name}: ${dir}/${f} is missing")
    endif()
  endforeach()
endfunction()

# pico_sdk_fetch_git(<dir> URL <url> TAG <tag> COMMIT <commit>
#                    [SUBMODULES <path>...] [FILES <path>...])
#
# Makes sure <dir> is a clone of <tag> of <url>: when it is missing, the tag
# is cloned shallow into <dir>.tmp, its commit is checked against <commit>,
# the SUBMODULES are fetched (shallow; the others are not) and the FILES
# (paths in the tree) checked, then <dir>.tmp is renamed to <dir>.  The lock
# is <dir>.lock.  An existing clone gets the SUBMODULES it lacks and is
# checked for the FILES.
function(pico_sdk_fetch_git dir)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "URL;TAG;COMMIT" "SUBMODULES;FILES")
  get_filename_component(name ${dir} NAME)
  if(NOT GIT_FOUND)
    message(FATAL_ERROR "${name}: git is needed to fetch ${arg_URL}")
  endif()

  _pico_sdk_fetch_head(head ${dir})
  if(NOT head AND EXISTS ${dir})
    message(FATAL_ERROR "${name}: ${dir} exists but is not a Git clone; "
      "remove it and configure again")
  endif()
  if(head AND NOT head STREQUAL arg_COMMIT)
    message(WARNING "${name}: ${dir} is at ${head}, not ${arg_COMMIT} (${arg_TAG}); "
      "leaving it as it is")
  endif()

  file(LOCK ${dir}.lock GUARD FUNCTION TIMEOUT 600 RESULT_VARIABLE locked)
  if(NOT locked EQUAL 0)
    message(FATAL_ERROR "${name}: cannot lock ${dir}.lock: ${locked}")
  endif()
  # Another run may have fetched it while this one waited.
  _pico_sdk_fetch_head(head ${dir})
  if(head)
    _pico_sdk_fetch_submodules(${name} ${dir} ${arg_SUBMODULES})
    _pico_sdk_fetch_files(${name} ${dir} ${arg_FILES})
    return()
  endif()

  set(tmp ${dir}.tmp)
  file(REMOVE_RECURSE ${tmp})
  message(STATUS "Fetching ${arg_TAG} of ${arg_URL} into ${dir}")
  execute_process(
    COMMAND ${GIT_EXECUTABLE} -c advice.detachedHead=false clone --depth 1
      --branch ${arg_TAG} ${arg_URL} ${tmp}
    RESULT_VARIABLE rc)
  if(NOT rc EQUAL 0)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "${name}: could not clone ${arg_TAG} of ${arg_URL}")
  endif()
  _pico_sdk_fetch_head(head ${tmp})
  if(NOT head STREQUAL arg_COMMIT)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "${name}: ${arg_TAG} of ${arg_URL} is ${head}, not ${arg_COMMIT}")
  endif()
  _pico_sdk_fetch_submodules(${name} ${tmp} ${arg_SUBMODULES})
  _pico_sdk_fetch_files(${name} ${tmp} ${arg_FILES})
  file(RENAME ${tmp} ${dir})
endfunction()

# pico_sdk_fetch_arm_gnu(<out> DIR <dir> VERSION <version> SHA256 <sha256>)
#
# Makes sure the Arm GNU Toolchain <version> for arm-none-eabi is in
# <dir>/arm-gnu-toolchain-<version> and sets <out> to that directory.  When
# it is missing, Arm's archive for x86_64 Linux (the only host it is
# fetched for) is downloaded into <dir>/.download (as <file>.part until its
# SHA-256 is checked; a complete archive there is used again), unpacked
# into <dir>/.extract and its one top directory renamed into place; then
# both are removed.  The lock is <dir>/.lock.
function(pico_sdk_fetch_arm_gnu out)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "DIR;VERSION;SHA256" "")
  set(name arm-gnu-toolchain)
  set(tc ${arg_DIR}/arm-gnu-toolchain-${arg_VERSION})
  set(${out} ${tc} PARENT_SCOPE)
  if(EXISTS ${tc}/bin/arm-none-eabi-gcc)
    return()
  endif()

  cmake_host_system_information(RESULT os QUERY OS_NAME)
  cmake_host_system_information(RESULT arch QUERY OS_PLATFORM)
  if(NOT os STREQUAL "Linux" OR NOT arch STREQUAL "x86_64")
    message(FATAL_ERROR "${name}: the pinned toolchain is fetched for x86_64 Linux "
      "only (this host: ${os}-${arch})")
  endif()

  file(MAKE_DIRECTORY ${arg_DIR})
  file(LOCK ${arg_DIR}/.lock GUARD FUNCTION TIMEOUT 1800 RESULT_VARIABLE locked)
  if(NOT locked EQUAL 0)
    message(FATAL_ERROR "${name}: cannot lock ${arg_DIR}/.lock: ${locked}")
  endif()
  # Another run may have fetched it while this one waited.
  if(EXISTS ${tc}/bin/arm-none-eabi-gcc)
    return()
  endif()

  set(file arm-gnu-toolchain-${arg_VERSION}-x86_64-arm-none-eabi.tar.xz)
  set(url https://developer.arm.com/-/media/Files/downloads/gnu/${arg_VERSION}/binrel/${file})
  set(dl ${arg_DIR}/.download)
  set(sum)
  if(EXISTS ${dl}/${file})
    file(SHA256 ${dl}/${file} sum)
  endif()
  if(NOT sum STREQUAL arg_SHA256)
    file(REMOVE_RECURSE ${dl})
    message(STATUS "Fetching ${url}")
    # Not EXPECTED_HASH: on a failed download it stops with its own error
    # before STATUS can be read; the hash is checked below instead.
    file(DOWNLOAD ${url} ${dl}/${file}.part
      TLS_VERIFY ON
      INACTIVITY_TIMEOUT 60
      STATUS status)
    list(GET status 0 code)
    list(GET status 1 reason)
    if(code EQUAL 0)
      file(SHA256 ${dl}/${file}.part sum)
      if(NOT sum STREQUAL arg_SHA256)
        set(code -1)
        set(reason "SHA-256 ${sum}, not ${arg_SHA256}")
      endif()
    endif()
    if(NOT code EQUAL 0)
      file(REMOVE_RECURSE ${dl})
      message(FATAL_ERROR "${name}: could not fetch\n  ${url}\n(${reason})")
    endif()
    file(RENAME ${dl}/${file}.part ${dl}/${file})
  endif()

  set(tmp ${arg_DIR}/.extract)
  file(REMOVE_RECURSE ${tmp})
  file(MAKE_DIRECTORY ${tmp})
  message(STATUS "Unpacking ${file} into ${tc}")
  # cmake -E tar, not file(ARCHIVE_EXTRACT), which needs CMake 3.18.
  execute_process(COMMAND ${CMAKE_COMMAND} -E tar xf ${dl}/${file}
    WORKING_DIRECTORY ${tmp} RESULT_VARIABLE rc)
  if(NOT rc EQUAL 0)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "${name}: could not unpack ${dl}/${file}")
  endif()
  # The archive holds one directory; its name is dropped.
  file(GLOB top LIST_DIRECTORIES true ${tmp}/*)
  list(LENGTH top n)
  if(NOT n EQUAL 1 OR NOT EXISTS ${top}/bin/arm-none-eabi-gcc)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "${name}: unexpected layout of ${file}")
  endif()
  file(REMOVE_RECURSE ${tc})
  file(RENAME ${top} ${tc})
  file(REMOVE_RECURSE ${tmp} ${dl})
endfunction()

# pico_sdk_fetch_clang_format(<venv> VERSION <version>)
#
# Makes sure <venv> is a Python venv with clang-format <version> (PyPI's
# build of LLVM's clang-format) in <venv>/bin/clang-format.
function(pico_sdk_fetch_clang_format venv)
  cmake_parse_arguments(PARSE_ARGV 1 arg "" "VERSION" "")
  set(py ${venv}/bin/python)
  if(NOT EXISTS ${py})
    find_program(PICO_SDK_FETCH_PYTHON3 python3)
    if(NOT PICO_SDK_FETCH_PYTHON3)
      message(FATAL_ERROR "clang-format: python3 is needed to make ${venv}")
    endif()
    execute_process(COMMAND ${PICO_SDK_FETCH_PYTHON3} -m venv ${venv} RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "clang-format: could not make the Python venv ${venv}")
    endif()
  endif()
  set(have)
  if(EXISTS ${venv}/bin/clang-format)
    execute_process(
      COMMAND ${py} -c "from importlib.metadata import version; print(version('clang-format'))"
      OUTPUT_VARIABLE have OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  endif()
  if(NOT have STREQUAL arg_VERSION)
    execute_process(COMMAND ${py} -m pip install --quiet clang-format==${arg_VERSION}
      RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "clang-format: could not install clang-format ${arg_VERSION} "
        "into ${venv}")
    endif()
  endif()
endfunction()

# pico_sdk_fetch(SDK_TAG <tag> SDK_COMMIT <commit> SDK_SUBMODULES <path>...
#                ARM_GNU_VERSION <version> ARM_GNU_SHA256 <sha256>
#                CLANG_FORMAT_VERSION <version>)
#
# What <OS>/pico-sdk.cmake calls with its versions, in the directory of
# the file that calls it (<OS>/).  Two ways to use that file:
#
#   include(<OS>/pico-sdk.cmake)   at the top of a CMakeLists.txt that
#                                  builds for the board, before
#                                  pico_sdk_import.cmake and project():
#                                  the host's tools are checked, the Pico
#                                  SDK and the toolchain fetched when
#                                  missing, and PICO_SDK_PATH (a cache
#                                  entry, set every time),
#                                  PICO_TOOLCHAIN_PATH (which the SDK's
#                                  pico_sdk_import.cmake turns into the
#                                  compiler before project()) and
#                                  PICOTOOL_FETCH_FROM_GIT_PATH (<OS>/picotool,
#                                  where the SDK keeps picotool's source; a
#                                  cache entry that -D can override) set;
#                                  no environment is read
#   cmake [-DFETCH=<what>] -P <OS>/pico-sdk.cmake
#                                  from a script: <what> is a list of
#                                  pico-sdk, toolchain and clang-format
#                                  (<OS>/.venv; format.cmake), by default
#                                  "pico-sdk;toolchain"; the exit status is
#                                  not 0 when one cannot be had
macro(pico_sdk_fetch)
  cmake_parse_arguments(_pico_sdk_fetch ""
    "SDK_TAG;SDK_COMMIT;ARM_GNU_VERSION;ARM_GNU_SHA256;CLANG_FORMAT_VERSION"
    "SDK_SUBMODULES" ${ARGN})
  if(CMAKE_SCRIPT_MODE_FILE)
    if(NOT DEFINED FETCH)
      set(FETCH pico-sdk toolchain)
    endif()
    set(_pico_sdk_fetch_what ${FETCH})
  else()
    set(_pico_sdk_fetch_what pico-sdk toolchain)
    _pico_sdk_fetch_check_host()
  endif()
  foreach(_pico_sdk_fetch_part IN LISTS _pico_sdk_fetch_what)
    if(_pico_sdk_fetch_part STREQUAL "pico-sdk")
      pico_sdk_fetch_git(${CMAKE_CURRENT_LIST_DIR}/pico-sdk
        URL https://github.com/raspberrypi/pico-sdk.git
        TAG ${_pico_sdk_fetch_SDK_TAG}
        COMMIT ${_pico_sdk_fetch_SDK_COMMIT}
        SUBMODULES ${_pico_sdk_fetch_SDK_SUBMODULES}
        FILES external/pico_sdk_import.cmake lib/tinyusb/src/tusb.h)
    elseif(_pico_sdk_fetch_part STREQUAL "toolchain")
      pico_sdk_fetch_arm_gnu(_pico_sdk_fetch_tc
        DIR ${CMAKE_CURRENT_LIST_DIR}/toolchain
        VERSION ${_pico_sdk_fetch_ARM_GNU_VERSION}
        SHA256 ${_pico_sdk_fetch_ARM_GNU_SHA256})
    elseif(_pico_sdk_fetch_part STREQUAL "clang-format")
      pico_sdk_fetch_clang_format(${CMAKE_CURRENT_LIST_DIR}/.venv
        VERSION ${_pico_sdk_fetch_CLANG_FORMAT_VERSION})
    else()
      message(FATAL_ERROR "pico_sdk_fetch: unknown FETCH part \"${_pico_sdk_fetch_part}\" "
        "(pico-sdk, toolchain or clang-format)")
    endif()
  endforeach()
  if(NOT CMAKE_SCRIPT_MODE_FILE)
    set(PICO_SDK_PATH ${CMAKE_CURRENT_LIST_DIR}/pico-sdk CACHE PATH
      "The Raspberry Pi Pico SDK (${CMAKE_CURRENT_LIST_FILE})" FORCE)
    set(PICO_TOOLCHAIN_PATH ${_pico_sdk_fetch_tc})
    set(PICOTOOL_FETCH_FROM_GIT_PATH ${CMAKE_CURRENT_LIST_DIR}/picotool CACHE PATH
      "Where the Pico SDK keeps picotool's source")
  endif()
endmacro()

# The host's tools a firmware's build needs besides the ones CMake and the
# Pico SDK look for themselves (Python 3 for boot2's checksum): git for the
# fetches, and a host C and C++ compiler for picotool, which the Pico SDK
# builds for the host to make the UF2.
function(_pico_sdk_fetch_check_host)
  set(missing)
  if(NOT GIT_FOUND)
    list(APPEND missing git)
  endif()
  find_program(PICO_SDK_FETCH_HOST_CC NAMES cc gcc clang)
  if(NOT PICO_SDK_FETCH_HOST_CC)
    list(APPEND missing "a C compiler (cc)")
  endif()
  find_program(PICO_SDK_FETCH_HOST_CXX NAMES c++ g++ clang++)
  if(NOT PICO_SDK_FETCH_HOST_CXX)
    list(APPEND missing "a C++ compiler (c++)")
  endif()
  if(missing)
    list(JOIN missing ", " missing)
    message(FATAL_ERROR "Missing host tools: ${missing} (the C and C++ compilers "
      "build picotool for the host)")
  endif()
endfunction()
