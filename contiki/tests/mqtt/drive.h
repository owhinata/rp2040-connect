/* SPDX-License-Identifier: Apache-2.0 */
/* The scenario driver's calls of the transport that do not wait
 * (drive.c); the waits and the stop are each side's.
 */

#ifndef TESTS_MQTT_DRIVE_H
#define TESTS_MQTT_DRIVE_H

#include <stdint.h>

/* imu_raw_mqtt_start(): FIXED: imu.host 10.42.0.9 (else the default
 * gateway); DEVICE: the name's index (2: a name the start refuses).
 */
void drive_start(uint32_t fixed, uint32_t device);
/* imu_raw_mqtt_submit() of the batch SEQ of WORDS words. */
void drive_submit(uint32_t seq, uint32_t words);
void drive_report(uint32_t state, uint32_t epoch);
void drive_info(uint32_t epoch);
/* imu_raw_mqtt_get_stats(). */
void drive_stats(void);

#endif /* TESTS_MQTT_DRIVE_H */
