# SPDX-License-Identifier: Apache-2.0
# Contiki-NG, the kernel of the Contiki-NG build.  It is not in Git: this
# file fetches it into contiki-ng/ next to it and sets
#
#   CONTIKI_NG_DIR             that directory (its os/ holds the sources
#                              the build compiles, platform/contiki_ng.cmake)
#   CONTIKI_NG_VERSION_STRING  "Contiki-NG-release/v5.2", the text the
#                              upstream make gives CONTIKI_VERSION_STRING
#                              ("Contiki-NG-" and git describe of the tree)
#
# Two ways to use it:
#
#   include(<this file>)   from a build, at configure time
#                          (platform/contiki_ng.cmake)
#   cmake -P <this file>   from a script that needs the tree without a
#                          firmware build (the host tests); the exit status
#                          is not 0 when it cannot be had
#
# When the tree is there at the expected commit, nothing is done and no
# network is needed.  Otherwise the tag is cloned shallow (no submodules:
# the kernel needs none) into a temporary directory, its commit is checked
# and the directory is renamed into place, under a lock: an interrupted run
# leaves no half-made tree in contiki-ng/.  A tree at another commit is
# left as it is, with a warning.
#
# The version: release/v5.2 (commit 4ccd1a3, 2026-08-13).

if(CMAKE_SCRIPT_MODE_FILE)
  cmake_minimum_required(VERSION 3.13)
endif()

set(CONTIKI_NG_DIR ${CMAKE_CURRENT_LIST_DIR}/contiki-ng)

function(_contiki_ng_fetch dir)
  set(url https://github.com/contiki-ng/contiki-ng.git)
  set(tag release/v5.2)
  set(commit 4ccd1a3b9e767f168d12ec3df187fe6b7dc736b5)
  set(CONTIKI_NG_VERSION_STRING "Contiki-NG-${tag}" PARENT_SCOPE)

  find_package(Git QUIET)
  if(NOT GIT_FOUND)
    message(FATAL_ERROR "contiki-ng: git is needed to fetch Contiki-NG")
  endif()

  # The commit of the tree in ${dir}, or "" when it is not a clone.
  function(_contiki_ng_head out dir)
    set(head)
    if(EXISTS ${dir}/.git)
      execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} rev-parse HEAD
        OUTPUT_VARIABLE head OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    endif()
    set(${out} "${head}" PARENT_SCOPE)
  endfunction()

  _contiki_ng_head(head ${dir})
  if(head STREQUAL commit)
    return()
  endif()
  if(head)
    message(WARNING "contiki-ng: ${dir} is at ${head}, not ${commit} (${tag}); "
      "leaving it as it is")
    return()
  endif()
  if(EXISTS ${dir})
    message(FATAL_ERROR "contiki-ng: ${dir} exists but is not a Git clone; "
      "remove it and configure again")
  endif()

  set(lock ${dir}.lock)
  file(LOCK ${lock} GUARD FUNCTION TIMEOUT 600 RESULT_VARIABLE locked)
  if(NOT locked EQUAL 0)
    message(FATAL_ERROR "contiki-ng: cannot lock ${lock}: ${locked}")
  endif()
  # Another run may have fetched it while this one waited.
  _contiki_ng_head(head ${dir})
  if(head STREQUAL commit)
    return()
  endif()

  set(tmp ${dir}.tmp)
  file(REMOVE_RECURSE ${tmp})
  message(STATUS "Fetching Contiki-NG ${tag} into ${dir}")
  execute_process(
    COMMAND ${GIT_EXECUTABLE} -c advice.detachedHead=false clone --depth 1
      --branch ${tag} ${url} ${tmp}
    RESULT_VARIABLE rc)
  if(NOT rc EQUAL 0)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "contiki-ng: could not clone ${tag} of ${url}")
  endif()
  _contiki_ng_head(head ${tmp})
  if(NOT head STREQUAL commit)
    file(REMOVE_RECURSE ${tmp})
    message(FATAL_ERROR "contiki-ng: ${tag} of ${url} is ${head}, not ${commit}")
  endif()
  file(RENAME ${tmp} ${dir})
endfunction()

_contiki_ng_fetch(${CONTIKI_NG_DIR})
