// SPDX-License-Identifier: BSD-3-Clause
//! The LSM6DSO's register addresses and field encodings that the driver's
//! core uses, with ST's names.
//!
//! Translated from ST's lsm6dso_reg.h (STMems_Standard_C_drivers,
//! Copyright (c) 2021 STMicroelectronics, BSD-3-Clause), fetched to
//! common/drivers/lsm6dso/lsm6dso_STdC/ by lsm6dso_STdC.cmake. Only
//! constants; the register functions are the firmware's bus code.

// Register addresses.
pub const LSM6DSO_FIFO_CTRL1: u8 = 0x07;
pub const LSM6DSO_FIFO_CTRL2: u8 = 0x08;
pub const LSM6DSO_FIFO_CTRL3: u8 = 0x09;
pub const LSM6DSO_FIFO_CTRL4: u8 = 0x0A;
pub const LSM6DSO_INT1_CTRL: u8 = 0x0D;
pub const LSM6DSO_WHO_AM_I: u8 = 0x0F;
pub const LSM6DSO_CTRL1_XL: u8 = 0x10;
pub const LSM6DSO_CTRL2_G: u8 = 0x11;
pub const LSM6DSO_FIFO_STATUS1: u8 = 0x3A;
pub const LSM6DSO_FIFO_STATUS2: u8 = 0x3B;
pub const LSM6DSO_TIMESTAMP0: u8 = 0x40;
pub const LSM6DSO_TIMESTAMP1: u8 = 0x41;
pub const LSM6DSO_TIMESTAMP2: u8 = 0x42;
pub const LSM6DSO_TIMESTAMP3: u8 = 0x43;
pub const LSM6DSO_INTERNAL_FREQ_FINE: u8 = 0x63;
pub const LSM6DSO_FIFO_DATA_OUT_TAG: u8 = 0x78;

/// The value of WHO_AM_I.
pub const LSM6DSO_ID: u8 = 0x6C;

// lsm6dso_fs_xl_t (CTRL1_XL.fs_xl).
pub const LSM6DSO_2G: u8 = 0;
/// If XL_FS_MODE = '1': LSM6DSO_2g.
pub const LSM6DSO_16G: u8 = 1;
pub const LSM6DSO_4G: u8 = 2;
pub const LSM6DSO_8G: u8 = 3;

// lsm6dso_odr_xl_t and lsm6dso_odr_g_t (CTRL1_XL.odr_xl, CTRL2_G.odr_g):
// the same values for both sensors.
pub const LSM6DSO_XL_ODR_OFF: u8 = 0;
pub const LSM6DSO_XL_ODR_12HZ5: u8 = 1;
pub const LSM6DSO_XL_ODR_26HZ: u8 = 2;
pub const LSM6DSO_XL_ODR_52HZ: u8 = 3;
pub const LSM6DSO_XL_ODR_104HZ: u8 = 4;
pub const LSM6DSO_XL_ODR_208HZ: u8 = 5;
pub const LSM6DSO_XL_ODR_417HZ: u8 = 6;
pub const LSM6DSO_XL_ODR_833HZ: u8 = 7;
pub const LSM6DSO_XL_ODR_1667HZ: u8 = 8;
pub const LSM6DSO_XL_ODR_3333HZ: u8 = 9;
pub const LSM6DSO_XL_ODR_6667HZ: u8 = 10;

// lsm6dso_fs_g_t (CTRL2_G.fs_g with fs_125).
pub const LSM6DSO_250DPS: u8 = 0;
pub const LSM6DSO_125DPS: u8 = 1;
pub const LSM6DSO_500DPS: u8 = 2;
pub const LSM6DSO_1000DPS: u8 = 4;
pub const LSM6DSO_2000DPS: u8 = 6;

// lsm6dso_xl_hm_mode_t and lsm6dso_g_hm_mode_t (power modes).
pub const LSM6DSO_HIGH_PERFORMANCE_MD: u8 = 0;
pub const LSM6DSO_LOW_NORMAL_POWER_MD: u8 = 1;
pub const LSM6DSO_ULTRA_LOW_POWER_MD: u8 = 2;
pub const LSM6DSO_GY_HIGH_PERFORMANCE: u8 = 0;
pub const LSM6DSO_GY_NORMAL: u8 = 1;

// lsm6dso_hp_slope_xl_en_t: the accelerometer's LPF2 bandwidths.
pub const LSM6DSO_LP_ODR_DIV_10: u8 = 0x01;
pub const LSM6DSO_LP_ODR_DIV_20: u8 = 0x02;
pub const LSM6DSO_LP_ODR_DIV_45: u8 = 0x03;
pub const LSM6DSO_LP_ODR_DIV_100: u8 = 0x04;
pub const LSM6DSO_LP_ODR_DIV_200: u8 = 0x05;
pub const LSM6DSO_LP_ODR_DIV_400: u8 = 0x06;
pub const LSM6DSO_LP_ODR_DIV_800: u8 = 0x07;

// lsm6dso_reg_access_t and lsm6dso_i3c_disable_t.
pub const LSM6DSO_USER_BANK: u8 = 0;
pub const LSM6DSO_I3C_DISABLE: u8 = 0x80;

// lsm6dso_bdr_xl_t and lsm6dso_bdr_gy_t (FIFO_CTRL3): 0 is not batched,
// 1 to 10 the ODRs' values above.
pub const LSM6DSO_XL_NOT_BATCHED: u8 = 0;
pub const LSM6DSO_GY_NOT_BATCHED: u8 = 0;
// lsm6dso_odr_t_batch_t (FIFO_CTRL4.odr_t_batch).
pub const LSM6DSO_TEMP_NOT_BATCHED: u8 = 0;
// lsm6dso_fifo_mode_t (FIFO_CTRL4.fifo_mode).
pub const LSM6DSO_BYPASS_MODE: u8 = 0;
pub const LSM6DSO_BYPASS_TO_STREAM_MODE: u8 = 4;
pub const LSM6DSO_STREAM_MODE: u8 = 6;
// lsm6dso_odr_ts_batch_t (FIFO_CTRL4.odr_ts_batch).
pub const LSM6DSO_NO_DECIMATION: u8 = 0;
pub const LSM6DSO_DEC_1: u8 = 1;
pub const LSM6DSO_DEC_8: u8 = 2;
pub const LSM6DSO_DEC_32: u8 = 3;
// lsm6dso_uncoptr_rate_t (compression).
pub const LSM6DSO_CMP_DISABLE: u8 = 0x00;
