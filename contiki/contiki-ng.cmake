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
# When the tree is there at the expected commit, only the local patches
# are checked (below) and no network is needed.  Otherwise the tag is
# cloned shallow (no submodules: the kernel needs none) into a temporary
# directory, its commit is checked and the directory is renamed into
# place, under a lock: an interrupted run leaves no half-made tree in
# contiki-ng/.  A tree at another commit is left as it is, with a warning.
#
# The local patches, patches/contiki-ng/*.patch, are applied to the tree
# in name order, as the NuttX build's (nuttx/script/setup.sh): what has
# been applied is recorded in the clone's .git/local-patches/ (a copy of
# each applied patch and the list of names and SHA-256 in "applied"),
# outside the work tree.  When the set of patches differs from the record
# (a patch added, removed or changed), the recorded patches are taken back
# in reverse order and the current ones applied.  A tree with local
# changes but no record is refused (restore it with
# "git -C contiki/contiki-ng checkout -- ." first).
#
# The version: release/v5.2 (commit 4ccd1a3, 2026-08-13).

if(CMAKE_SCRIPT_MODE_FILE)
  cmake_minimum_required(VERSION 3.13)
endif()

set(CONTIKI_NG_DIR ${CMAKE_CURRENT_LIST_DIR}/contiki-ng)
set(_CONTIKI_NG_PATCH_DIR ${CMAKE_CURRENT_LIST_DIR}/patches/contiki-ng)

find_package(Git QUIET)
if(NOT GIT_FOUND)
  message(FATAL_ERROR "contiki-ng: git is needed to fetch and patch Contiki-NG")
endif()

function(_contiki_ng_fetch dir)
  set(url https://github.com/contiki-ng/contiki-ng.git)
  set(tag release/v5.2)
  set(commit 4ccd1a3b9e767f168d12ec3df187fe6b7dc736b5)
  set(CONTIKI_NG_VERSION_STRING "Contiki-NG-${tag}" PARENT_SCOPE)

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

# Applies patches/contiki-ng/*.patch to the tree in ${dir} (above).
function(_contiki_ng_patch dir)
  set(pdir ${_CONTIKI_NG_PATCH_DIR})
  set(rec ${dir}/.git/local-patches)
  file(GLOB patches ${pdir}/*.patch)
  list(SORT patches)
  # A build configures again when a patch changes.
  if(NOT CMAKE_SCRIPT_MODE_FILE)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${pdir} ${patches})
  endif()
  set(want "")
  foreach(p IN LISTS patches)
    get_filename_component(name ${p} NAME)
    file(SHA256 ${p} sum)
    string(APPEND want "${name} ${sum}\n")
  endforeach()
  set(have "")
  if(EXISTS ${rec}/applied)
    file(READ ${rec}/applied have)
  endif()
  if(want STREQUAL have)
    return()
  endif()

  file(LOCK ${dir}.lock GUARD FUNCTION TIMEOUT 600 RESULT_VARIABLE locked)
  if(NOT locked EQUAL 0)
    message(FATAL_ERROR "contiki-ng: cannot lock ${dir}.lock: ${locked}")
  endif()
  # Another run may have applied them while this one waited.
  set(have "")
  if(EXISTS ${rec}/applied)
    file(READ ${rec}/applied have)
  endif()
  if(want STREQUAL have)
    return()
  endif()

  if(NOT EXISTS ${rec}/applied)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} diff --quiet RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "contiki-ng: ${dir} has local changes and no record of applied "
        "patches; restore it with \"git -C ${dir} checkout -- .\" and configure again")
    endif()
  endif()

  # Take back what is applied, last first.
  if(EXISTS ${rec}/applied)
    string(REGEX MATCHALL "[^\n]+" lines "${have}")
    list(REVERSE lines)
    foreach(line IN LISTS lines)
      string(REGEX REPLACE " .*" "" name "${line}")
      execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} apply --reverse ${rec}/${name}
        RESULT_VARIABLE rc)
      if(NOT rc EQUAL 0)
        message(FATAL_ERROR "contiki-ng: cannot take back ${name} from ${dir}; restore it "
          "with \"git -C ${dir} checkout -- .\", remove ${rec} and configure again")
      endif()
      message(STATUS "contiki-ng: reverted ${name}")
    endforeach()
  endif()
  file(REMOVE_RECURSE ${rec})
  file(MAKE_DIRECTORY ${rec})
  file(WRITE ${rec}/applied "")

  foreach(p IN LISTS patches)
    get_filename_component(name ${p} NAME)
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} apply --check ${p} RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "contiki-ng: ${p} does not apply to ${dir}")
    endif()
    execute_process(COMMAND ${GIT_EXECUTABLE} -C ${dir} apply ${p} RESULT_VARIABLE rc)
    if(NOT rc EQUAL 0)
      message(FATAL_ERROR "contiki-ng: could not apply ${p} to ${dir}")
    endif()
    file(COPY ${p} DESTINATION ${rec})
    file(SHA256 ${p} sum)
    file(APPEND ${rec}/applied "${name} ${sum}\n")
    message(STATUS "contiki-ng: applied ${name}")
  endforeach()
endfunction()

_contiki_ng_fetch(${CONTIKI_NG_DIR})
_contiki_ng_patch(${CONTIKI_NG_DIR})
