# SPDX-License-Identifier: MIT
# ST's LSM6DSO register driver, lsm6dso_reg.c and lsm6dso_reg.h, which the
# driver's core is written on (internal/lsm6dso_core.h).  They are not in Git:
# this file fetches them into lsm6dso_STdC/ next to it (the directory's name
# in ST's STMems_Standard_C_drivers and in Zephyr's hal_st) and sets
#
#   LSM6DSO_STDC_DIR   that directory, to compile lsm6dso_reg.c from and to
#                      add to the include path
#
# Two ways to use it:
#
#   include(<this file>)   from a build, at configure time (the builds on the
#                          Pico SDK, port/pico_sdk/lsm6dso.cmake; the NuttX
#                          build, nuttx/drivers/lsm6dso/CMakeLists.txt)
#   cmake -P <this file>   from a script that needs the files without a
#                          firmware build (the host tests); the exit status
#                          is not 0 when they cannot be had
#
# When both files are there with the expected SHA-256, nothing is done and
# no network is needed.  Otherwise they are downloaded (TLS verified) into a
# temporary directory, checked, converted from upstream's CRLF to LF (as
# hal_st stores them) and checked again, then renamed into place, under a
# lock: an interrupted run leaves no half-written file in lsm6dso_STdC/, and
# builds configuring at the same time (FreeRTOS and ThreadX) wait for each
# other.  The Zephyr build does not use this file: it compiles the same
# version from hal_st.
#
# The version: lsm6dso-pid v3.2.2, the driver submodule of
# STMems_Standard_C_drivers v2.13.2 (the version in Zephyr's hal_st).

if(CMAKE_SCRIPT_MODE_FILE)
  cmake_minimum_required(VERSION 3.13)
endif()

set(LSM6DSO_STDC_DIR ${CMAKE_CURRENT_LIST_DIR}/lsm6dso_STdC)

# The files of ${dir} that are missing or not the expected ones, in ${out}.
function(_lsm6dso_stdc_missing out dir)
  set(missing)
  foreach(f lsm6dso_reg.c lsm6dso_reg.h)
    set(sum)
    if(EXISTS ${dir}/${f})
      file(SHA256 ${dir}/${f} sum)
    endif()
    if(NOT "${sum}" STREQUAL "${${f}_sha256}")
      list(APPEND missing ${f})
    endif()
  endforeach()
  set(${out} ${missing} PARENT_SCOPE)
endfunction()

function(_lsm6dso_stdc_fetch dir)
  set(commit f55167674138aca789c70a2970187c6322192dde)
  set(url https://raw.githubusercontent.com/STMicroelectronics/lsm6dso-pid/${commit})
  # The SHA-256 of the files as stored (LF) and as downloaded (CRLF).
  set(lsm6dso_reg.c_sha256 4a17a4ca5c2a33d2116171f23b65b96a2e497537c443b295b487f60b2fb389ab)
  set(lsm6dso_reg.h_sha256 ee2c5a6cca9fd78a454a25f015c17d73fa809620cdc42b971b1750ba66eb4326)
  set(lsm6dso_reg.c_sha256_crlf 0ba42733ac6242bebd4b404d6c7e45b7420f6f15cbdfc4d34b0ae966698271a1)
  set(lsm6dso_reg.h_sha256_crlf fe8eb5586cfe75148957d74a75b148b0d6ccf09e81e45d211981050b0e533546)

  _lsm6dso_stdc_missing(missing ${dir})
  if(NOT missing)
    return()
  endif()
  file(MAKE_DIRECTORY ${dir})
  file(LOCK ${dir}/.lock GUARD FUNCTION TIMEOUT 600 RESULT_VARIABLE locked)
  if(NOT locked EQUAL 0)
    message(FATAL_ERROR "lsm6dso_STdC: cannot lock ${dir}/.lock: ${locked}")
  endif()
  # Another run may have fetched them while this one waited.
  _lsm6dso_stdc_missing(missing ${dir})
  set(tmp ${dir}/.download)
  foreach(f IN LISTS missing)
    message(STATUS "Fetching ST's ${f} (lsm6dso-pid ${commit}) into ${dir}")
    file(REMOVE_RECURSE ${tmp})
    # Not EXPECTED_HASH: on a failed download it stops with its own error
    # before STATUS can be read; the hash is checked below instead.
    file(DOWNLOAD ${url}/${f} ${tmp}/${f}.crlf
      TLS_VERIFY ON
      INACTIVITY_TIMEOUT 60
      STATUS status)
    list(GET status 0 code)
    list(GET status 1 reason)
    if(code EQUAL 0)
      file(SHA256 ${tmp}/${f}.crlf sum)
      if(NOT sum STREQUAL "${${f}_sha256_crlf}")
        set(code -1)
        set(reason "SHA-256 ${sum}, not ${${f}_sha256_crlf}")
      endif()
    endif()
    if(NOT code EQUAL 0)
      file(REMOVE_RECURSE ${tmp})
      message(FATAL_ERROR "lsm6dso_STdC: could not fetch ST's LSM6DSO register "
        "driver file ${f} from\n  ${url}/${f}\n(${reason}).  "
        "The files may also be put by hand into\n  ${dir}\n"
        "lsm6dso_reg.c and lsm6dso_reg.h of lsm6dso-pid ${commit} with LF "
        "line ends, as in Zephyr's hal_st "
        "(modules/hal/st/sensor/stmemsc/lsm6dso_STdC/driver; SHA-256: "
        "lsm6dso_reg.c ${lsm6dso_reg.c_sha256}, "
        "lsm6dso_reg.h ${lsm6dso_reg.h_sha256}).")
    endif()
    file(READ ${tmp}/${f}.crlf text)
    string(REPLACE "\r\n" "\n" text "${text}")
    file(WRITE ${tmp}/${f} "${text}")
    file(SHA256 ${tmp}/${f} sum)
    if(NOT sum STREQUAL "${${f}_sha256}")
      file(REMOVE_RECURSE ${tmp})
      message(FATAL_ERROR "lsm6dso_STdC: ${f} from ${url}/${f} has the "
        "SHA-256 ${sum} after its conversion to LF, not ${${f}_sha256}")
    endif()
    file(RENAME ${tmp}/${f} ${dir}/${f})
  endforeach()
  file(REMOVE_RECURSE ${tmp})
endfunction()

_lsm6dso_stdc_fetch(${LSM6DSO_STDC_DIR})
