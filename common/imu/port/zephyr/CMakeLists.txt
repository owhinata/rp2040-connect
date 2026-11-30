# SPDX-License-Identifier: MIT
# The measurement application's modules (common/imu, shared with the NuttX build and the builds
# on the Pico SDK) on Zephyr: a Zephyr module (zephyr/module.yml, which the application lists
# in ZEPHYR_EXTRA_MODULES) built as a library of its own, with the options of Kconfig here:
#
# - the start of the modules, app_main() (app_main.c), which the application's main() calls;
# - the option of the key-value store (CONFIG_KV_STORE, Kconfig here; the store and its "kv"
#   command are common/services/kv/port/zephyr/kv_store.cmake and
#   common/shell/kv/port/zephyr/kv_shell.cmake, which the application includes);
# - the IMU acquisition service (CONFIG_APP_IMU: imu_stream.c with the "imu" command and the
#   thread imu_stream_tid, the batches imu_raw_batch.c, imu_raw_packet.c, imu_raw_time.c,
#   imu_tick_clock.c, imu_raw_queue.c), its calibration (imu_cal.c, imu_cal_codec.c), the MQTT
#   transport on Zephyr's MQTT library (imu_raw_mqtt.c, imu_raw_status.c) and the time
#   synchronization (time_sync.c with its estimate time_offset.c; CONFIG_NINA_NTP_*);
# - the Wi-Fi profile and its automatic connection (CONFIG_WIFI_PROFILE: wifi_profile.c, on
#   Zephyr's wifi_credentials; wifi_profile_os.h here: the reconnection thread's ID).
#
# Its include paths: common/imu, this directory (the OS part above), the key-value store's
# include/ (kv_store.h), the NINA driver's include/ (nina_wifi.h, for the Wi-Fi profile) and
# common/chip/rp2040/include (rp2040_timer_us.h, for the time synchronization).
set(imu_dir ${CMAKE_CURRENT_LIST_DIR}/../..)
cmake_path(NORMAL_PATH imu_dir)
set(imu_common_dir ${imu_dir}/..)
cmake_path(NORMAL_PATH imu_common_dir)

zephyr_library_named(imu)
zephyr_library_sources(${imu_dir}/app_main.c)
zephyr_library_sources_ifdef(CONFIG_APP_IMU ${imu_dir}/imu_cal.c ${imu_dir}/imu_cal_codec.c
  ${imu_dir}/time_sync.c ${imu_dir}/time_offset.c ${imu_dir}/imu_stream.c
  ${imu_dir}/imu_raw_batch.c ${imu_dir}/imu_raw_packet.c ${imu_dir}/imu_raw_time.c
  ${imu_dir}/imu_tick_clock.c ${imu_dir}/imu_raw_queue.c ${imu_dir}/imu_raw_mqtt.c
  ${imu_dir}/imu_raw_status.c)
zephyr_library_sources_ifdef(CONFIG_WIFI_PROFILE ${imu_dir}/wifi_profile.c)
zephyr_library_include_directories(${imu_dir} ${CMAKE_CURRENT_LIST_DIR}
  ${imu_common_dir}/services/kv/include ${imu_common_dir}/drivers/nina/include
  ${imu_common_dir}/chip/rp2040/include)
