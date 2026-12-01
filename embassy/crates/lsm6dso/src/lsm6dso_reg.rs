// SPDX-License-Identifier: BSD-3-Clause
//! The LSM6DSO's register addresses and field encodings that the driver's
//! core uses, with ST's names, and ST's register functions that the core
//! calls, on the platform's bus ([`Lsm6dsoOs`]): the same register reads
//! and writes in the same order, with the same early returns and the same
//! writes after a failed read (where ST's function goes on, the value read
//! is taken as 0: the C's then writes what its uninitialized variable
//! held).
//!
//! Translated from ST's lsm6dso_reg.h and lsm6dso_reg.c
//! (STMems_Standard_C_drivers, Copyright (c) 2021 STMicroelectronics,
//! BSD-3-Clause), fetched to common/drivers/lsm6dso/lsm6dso_STdC/ by
//! lsm6dso_STdC.cmake. Each function names ST's; a `Result` stands for
//! ST's `int32_t` (0, or a sum of negative values: an error whenever any
//! access failed).

use crate::errno::Errno;
use crate::lsm6dso_os::Lsm6dsoOs;

// Register addresses.
pub const LSM6DSO_FUNC_CFG_ACCESS: u8 = 0x01;
pub const LSM6DSO_FIFO_CTRL1: u8 = 0x07;
pub const LSM6DSO_FIFO_CTRL2: u8 = 0x08;
pub const LSM6DSO_FIFO_CTRL3: u8 = 0x09;
pub const LSM6DSO_FIFO_CTRL4: u8 = 0x0A;
pub const LSM6DSO_INT1_CTRL: u8 = 0x0D;
pub const LSM6DSO_INT2_CTRL: u8 = 0x0E;
pub const LSM6DSO_WHO_AM_I: u8 = 0x0F;
pub const LSM6DSO_CTRL1_XL: u8 = 0x10;
pub const LSM6DSO_CTRL2_G: u8 = 0x11;
pub const LSM6DSO_CTRL3_C: u8 = 0x12;
pub const LSM6DSO_CTRL4_C: u8 = 0x13;
pub const LSM6DSO_CTRL5_C: u8 = 0x14;
pub const LSM6DSO_CTRL6_C: u8 = 0x15;
pub const LSM6DSO_CTRL7_G: u8 = 0x16;
pub const LSM6DSO_CTRL8_XL: u8 = 0x17;
pub const LSM6DSO_CTRL9_XL: u8 = 0x18;
pub const LSM6DSO_CTRL10_C: u8 = 0x19;
pub const LSM6DSO_OUTX_L_G: u8 = 0x22;
pub const LSM6DSO_OUTX_L_A: u8 = 0x28;
pub const LSM6DSO_FIFO_STATUS1: u8 = 0x3A;
pub const LSM6DSO_FIFO_STATUS2: u8 = 0x3B;
pub const LSM6DSO_TIMESTAMP0: u8 = 0x40;
pub const LSM6DSO_TIMESTAMP1: u8 = 0x41;
pub const LSM6DSO_TIMESTAMP2: u8 = 0x42;
pub const LSM6DSO_TIMESTAMP3: u8 = 0x43;
pub const LSM6DSO_TAP_CFG2: u8 = 0x58;
pub const LSM6DSO_MD1_CFG: u8 = 0x5E;
pub const LSM6DSO_MD2_CFG: u8 = 0x5F;
pub const LSM6DSO_I3C_BUS_AVB: u8 = 0x62;
pub const LSM6DSO_INTERNAL_FREQ_FINE: u8 = 0x63;
pub const LSM6DSO_FIFO_DATA_OUT_TAG: u8 = 0x78;

// The embedded functions' bank.
pub const LSM6DSO_EMB_FUNC_INT1: u8 = 0x0A;
pub const LSM6DSO_FSM_INT1_A: u8 = 0x0B;
pub const LSM6DSO_FSM_INT1_B: u8 = 0x0C;
pub const LSM6DSO_EMB_FUNC_INT2: u8 = 0x0E;
pub const LSM6DSO_FSM_INT2_A: u8 = 0x0F;
pub const LSM6DSO_FSM_INT2_B: u8 = 0x10;
pub const LSM6DSO_FSM_ENABLE_A: u8 = 0x46;
pub const LSM6DSO_EMB_FUNC_ODR_CFG_B: u8 = 0x5F;
// The sensor hub's bank.
pub const LSM6DSO_MASTER_CONFIG: u8 = 0x14;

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
pub const LSM6DSO_SENSOR_HUB_BANK: u8 = 1;
pub const LSM6DSO_EMBEDDED_FUNC_BANK: u8 = 2;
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

// The register functions -----------------------------------------------------

/// lsm6dso_read_reg() of one register: its value, 0 when the read failed.
async fn read1<O: Lsm6dsoOs>(os: &O, reg: u8) -> (Result<(), Errno>, u8) {
    let mut value = [0u8; 1];
    let ret = os.read(reg, &mut value).await;
    if ret.is_err() {
        value[0] = 0;
    }
    (ret, value[0])
}

/// lsm6dso_write_reg() of one register.
async fn write1<O: Lsm6dsoOs>(os: &O, reg: u8, value: u8) -> Result<(), Errno> {
    os.write(reg, &[value]).await
}

/// `value` with the field of `width` bits at `shift` set to `field`.
#[inline]
fn field(value: u8, shift: u32, width: u32, field: u8) -> u8 {
    let mask = (((1u16 << width) - 1) as u8) << shift;
    (value & !mask) | ((field << shift) & mask)
}

/// The read-modify-write of one field that most of ST's setters are: the
/// write only after a successful read.
async fn update<O: Lsm6dsoOs>(
    os: &O,
    reg: u8,
    shift: u32,
    width: u32,
    value: u8,
) -> Result<(), Errno> {
    let (ret, old) = read1(os, reg).await;
    ret?;
    write1(os, reg, field(old, shift, width, value)).await
}

/// lsm6dso_mem_bank_set(): FUNC_CFG_ACCESS written without a read (its
/// other bits are reserved and must be zero).
pub async fn lsm6dso_mem_bank_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    write1(os, LSM6DSO_FUNC_CFG_ACCESS, (val & 0x03) << 6).await
}

/// lsm6dso_device_id_get().
pub async fn lsm6dso_device_id_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, u8) {
    read1(os, LSM6DSO_WHO_AM_I).await
}

/// lsm6dso_i3c_disable_set(): CTRL9_XL's i3c_disable, then I3C_BUS_AVB's
/// i3c_bus_avb_sel; each written also after a failed read.
pub async fn lsm6dso_i3c_disable_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    let (ret, ctrl9_xl) = read1(os, LSM6DSO_CTRL9_XL).await;
    let ret = ret.and(
        write1(
            os,
            LSM6DSO_CTRL9_XL,
            field(ctrl9_xl, 1, 1, (val & 0x80) >> 7),
        )
        .await,
    );
    ret?;
    let (ret, avb) = read1(os, LSM6DSO_I3C_BUS_AVB).await;
    ret.and(write1(os, LSM6DSO_I3C_BUS_AVB, field(avb, 3, 2, val & 0x03)).await)
}

/// lsm6dso_sh_master_get(): MASTER_CONFIG's master_on, in the sensor hub's
/// bank.
pub async fn lsm6dso_sh_master_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, u8) {
    if let Err(e) = lsm6dso_mem_bank_set(os, LSM6DSO_SENSOR_HUB_BANK).await {
        return (Err(e), 0);
    }
    let (ret, reg) = read1(os, LSM6DSO_MASTER_CONFIG).await;
    let ret = ret.and(lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await);
    (ret, (reg >> 2) & 1)
}

/// lsm6dso_sh_master_set().
pub async fn lsm6dso_sh_master_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    lsm6dso_mem_bank_set(os, LSM6DSO_SENSOR_HUB_BANK).await?;
    let (ret, reg) = read1(os, LSM6DSO_MASTER_CONFIG).await;
    let ret = ret.and(write1(os, LSM6DSO_MASTER_CONFIG, field(reg, 2, 1, val)).await);
    ret.and(lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await)
}

/// lsm6dso_reset_set(): CTRL3_C's sw_reset.
pub async fn lsm6dso_reset_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL3_C, 0, 1, val).await
}

/// lsm6dso_xl_power_mode_set(): CTRL5_C's xl_ulp_en, then CTRL6_C's
/// xl_hm_mode.
pub async fn lsm6dso_xl_power_mode_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL5_C, 7, 1, (val & 0x02) >> 1).await?;
    update(os, LSM6DSO_CTRL6_C, 4, 1, val & 0x01).await
}

/// lsm6dso_xl_full_scale_set(): CTRL1_XL's fs_xl.
pub async fn lsm6dso_xl_full_scale_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL1_XL, 2, 2, val).await
}

/// lsm6dso_fsm_enable_get(): FSM_ENABLE_A and FSM_ENABLE_B in the embedded
/// functions' bank: whether any state machine is enabled.
async fn lsm6dso_fsm_enable_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, bool) {
    let mut enable = [0u8; 2];
    let ret = lsm6dso_mem_bank_set(os, LSM6DSO_EMBEDDED_FUNC_BANK).await;
    let read = os.read(LSM6DSO_FSM_ENABLE_A, &mut enable).await;
    if read.is_err() {
        enable = [0; 2];
    }
    let ret = ret
        .and(read)
        .and(lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await);
    (ret, (enable[0] | enable[1]) != 0)
}

/// lsm6dso_fsm_data_rate_get(): EMB_FUNC_ODR_CFG_B's fsm_odr (0: 12.5 Hz,
/// 1: 26 Hz, 2: 52 Hz, 3: 104 Hz).
async fn lsm6dso_fsm_data_rate_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, u8) {
    if let Err(e) = lsm6dso_mem_bank_set(os, LSM6DSO_EMBEDDED_FUNC_BANK).await {
        return (Err(e), 0);
    }
    let (ret, reg) = read1(os, LSM6DSO_EMB_FUNC_ODR_CFG_B).await;
    if let Err(e) = ret {
        let _ = lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await;
        return (Err(e), 0);
    }
    let ret = lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await;
    (ret, (reg >> 3) & 0x03)
}

/// The data rate after the state machines' constraint of
/// lsm6dso_xl_data_rate_set() and lsm6dso_gy_data_rate_set(): at least the
/// state machines' rate (ST's switch over its four rates: a rate below
/// theirs, off included, becomes theirs; any other stays).
async fn fsm_constrained_odr<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<u8, Errno> {
    let (ret, enabled) = lsm6dso_fsm_enable_get(os).await;
    ret?;
    if !enabled {
        return Ok(val);
    }
    let (ret, fsm_odr) = lsm6dso_fsm_data_rate_get(os).await;
    ret?;
    // LSM6DSO_ODR_FSM_12Hz5..104Hz are the ODR register values 1..4 less 1.
    let min = fsm_odr + 1;
    Ok(if val < min { min } else { val })
}

/// lsm6dso_xl_data_rate_set(): CTRL1_XL's odr_xl, after the state
/// machines' constraint; written also after a failed read.
pub async fn lsm6dso_xl_data_rate_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    let odr = fsm_constrained_odr(os, val).await?;
    let (ret, reg) = read1(os, LSM6DSO_CTRL1_XL).await;
    ret.and(write1(os, LSM6DSO_CTRL1_XL, field(reg, 4, 4, odr)).await)
}

/// lsm6dso_gy_power_mode_set(): CTRL7_G's g_hm_mode.
pub async fn lsm6dso_gy_power_mode_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL7_G, 7, 1, val).await
}

/// lsm6dso_gy_full_scale_set(): CTRL2_G's fs_g (with fs_125).
pub async fn lsm6dso_gy_full_scale_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL2_G, 1, 3, val).await
}

/// lsm6dso_gy_data_rate_set(): CTRL2_G's odr_g, after the state machines'
/// constraint; written also after a failed read.
pub async fn lsm6dso_gy_data_rate_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    let odr = fsm_constrained_odr(os, val).await?;
    let (ret, reg) = read1(os, LSM6DSO_CTRL2_G).await;
    ret.and(write1(os, LSM6DSO_CTRL2_G, field(reg, 4, 4, odr)).await)
}

/// lsm6dso_block_data_update_set(): CTRL3_C's bdu.
pub async fn lsm6dso_block_data_update_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL3_C, 6, 1, val).await
}

/// lsm6dso_xl_filter_lp2_set(): CTRL1_XL's lpf2_xl_en.
pub async fn lsm6dso_xl_filter_lp2_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL1_XL, 1, 1, val).await
}

/// lsm6dso_xl_hp_path_on_out_set(): CTRL8_XL's hp_slope_xl_en,
/// hp_ref_mode_xl and hpcf_xl.
pub async fn lsm6dso_xl_hp_path_on_out_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    let (ret, reg) = read1(os, LSM6DSO_CTRL8_XL).await;
    ret?;
    let reg = field(reg, 2, 1, (val & 0x10) >> 4);
    let reg = field(reg, 4, 1, (val & 0x20) >> 5);
    let reg = field(reg, 5, 3, val & 0x07);
    write1(os, LSM6DSO_CTRL8_XL, reg).await
}

/// lsm6dso_timestamp_set(): CTRL10_C's timestamp_en.
pub async fn lsm6dso_timestamp_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_CTRL10_C, 5, 1, val).await
}

/// lsm6dso_odr_cal_reg_get(): INTERNAL_FREQ_FINE (0 when the read failed).
pub async fn lsm6dso_odr_cal_reg_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, u8) {
    read1(os, LSM6DSO_INTERNAL_FREQ_FINE).await
}

/// The three little-endian values of a 6-byte read (0 when it failed).
async fn raw3<O: Lsm6dsoOs>(os: &O, reg: u8) -> (Result<(), Errno>, [i16; 3]) {
    let mut buff = [0u8; 6];
    let ret = os.read(reg, &mut buff).await;
    if ret.is_err() {
        buff = [0; 6];
    }
    (
        ret,
        [
            i16::from_le_bytes([buff[0], buff[1]]),
            i16::from_le_bytes([buff[2], buff[3]]),
            i16::from_le_bytes([buff[4], buff[5]]),
        ],
    )
}

/// lsm6dso_acceleration_raw_get(): OUTX_L_A to OUTZ_H_A.
pub async fn lsm6dso_acceleration_raw_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, [i16; 3]) {
    raw3(os, LSM6DSO_OUTX_L_A).await
}

/// lsm6dso_angular_rate_raw_get(): OUTX_L_G to OUTZ_H_G.
pub async fn lsm6dso_angular_rate_raw_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, [i16; 3]) {
    raw3(os, LSM6DSO_OUTX_L_G).await
}

/// lsm6dso_fifo_mode_set(): FIFO_CTRL4's fifo_mode.
pub async fn lsm6dso_fifo_mode_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL4, 0, 3, val).await
}

/// lsm6dso_fifo_xl_batch_set(): FIFO_CTRL3's bdr_xl.
pub async fn lsm6dso_fifo_xl_batch_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL3, 0, 4, val).await
}

/// lsm6dso_fifo_gy_batch_set(): FIFO_CTRL3's bdr_gy.
pub async fn lsm6dso_fifo_gy_batch_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL3, 4, 4, val).await
}

/// lsm6dso_fifo_temp_batch_set(): FIFO_CTRL4's odr_t_batch.
pub async fn lsm6dso_fifo_temp_batch_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL4, 4, 2, val).await
}

/// lsm6dso_fifo_timestamp_decimation_set(): FIFO_CTRL4's odr_ts_batch.
pub async fn lsm6dso_fifo_timestamp_decimation_set<O: Lsm6dsoOs>(
    os: &O,
    val: u8,
) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL4, 6, 2, val).await
}

/// lsm6dso_fifo_stop_on_wtm_set(): FIFO_CTRL2's stop_on_wtm.
pub async fn lsm6dso_fifo_stop_on_wtm_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    update(os, LSM6DSO_FIFO_CTRL2, 7, 1, val).await
}

/// lsm6dso_compression_algo_set(): FIFO_CTRL2's fifo_compr_rt_en and
/// uncoptr_rate.
pub async fn lsm6dso_compression_algo_set<O: Lsm6dsoOs>(os: &O, val: u8) -> Result<(), Errno> {
    let (ret, reg) = read1(os, LSM6DSO_FIFO_CTRL2).await;
    ret?;
    let reg = field(reg, 6, 1, (val & 0x04) >> 2);
    let reg = field(reg, 1, 2, val & 0x03);
    write1(os, LSM6DSO_FIFO_CTRL2, reg).await
}

/// lsm6dso_fifo_watermark_set(): FIFO_CTRL1 (the low 8 bits, written
/// whole) and FIFO_CTRL2's wtm (the ninth bit), after a read of FIFO_CTRL2.
pub async fn lsm6dso_fifo_watermark_set<O: Lsm6dsoOs>(os: &O, val: u16) -> Result<(), Errno> {
    let (ret, ctrl2) = read1(os, LSM6DSO_FIFO_CTRL2).await;
    ret?;
    let ret = write1(os, LSM6DSO_FIFO_CTRL1, val as u8).await;
    ret.and(
        write1(
            os,
            LSM6DSO_FIFO_CTRL2,
            field(ctrl2, 0, 1, ((val & 0x0100) >> 8) as u8),
        )
        .await,
    )
}

/// What lsm6dso_pin_int1_route_get() reads (`lsm6dso_pin_int1_route_t`,
/// kept as the registers it is made of): INT1_CTRL, MD1_CFG and, in the
/// embedded functions' bank, EMB_FUNC_INT1, FSM_INT1_A and FSM_INT1_B;
/// drdy_temp and timestamp from INT2_CTRL and MD2_CFG while INT2 is on
/// INT1 (CTRL4_C's int2_on_int1), 0 otherwise.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PinInt1Route {
    pub int1_ctrl: u8,
    pub md1_cfg: u8,
    pub emb_func_int1: u8,
    pub fsm_int1_a: u8,
    pub fsm_int1_b: u8,
    pub drdy_temp: bool,
    pub timestamp: bool,
}

impl PinInt1Route {
    /// The route's fifo_th (INT1_CTRL's int1_fifo_th).
    pub fn set_fifo_th(&mut self, enabled: bool) {
        self.int1_ctrl = field(self.int1_ctrl, 3, 1, enabled as u8);
    }
}

/// lsm6dso_pin_int1_route_get().
pub async fn lsm6dso_pin_int1_route_get<O: Lsm6dsoOs>(os: &O) -> Result<PinInt1Route, Errno> {
    let mut route = PinInt1Route::default();

    lsm6dso_mem_bank_set(os, LSM6DSO_EMBEDDED_FUNC_BANK).await?;
    let (ret, emb_func_int1) = read1(os, LSM6DSO_EMB_FUNC_INT1).await;
    let (r, fsm_int1_a) = read1(os, LSM6DSO_FSM_INT1_A).await;
    let ret = ret.and(r);
    let (r, fsm_int1_b) = read1(os, LSM6DSO_FSM_INT1_B).await;
    let ret = ret
        .and(r)
        .and(lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await);
    ret?;
    let (ret, int1_ctrl) = read1(os, LSM6DSO_INT1_CTRL).await;
    ret?;
    let (ret, md1_cfg) = read1(os, LSM6DSO_MD1_CFG).await;
    ret?;
    let (ret, ctrl4_c) = read1(os, LSM6DSO_CTRL4_C).await;
    ret?;
    if ctrl4_c & 0x20 != 0 {
        let (ret, int2_ctrl) = read1(os, LSM6DSO_INT2_CTRL).await;
        let (r, md2_cfg) = read1(os, LSM6DSO_MD2_CFG).await;
        ret.and(r)?;
        route.drdy_temp = int2_ctrl & 0x04 != 0;
        route.timestamp = md2_cfg & 0x01 != 0;
    }
    route.int1_ctrl = int1_ctrl;
    // MD1_CFG's int1_emb_func is not part of the route (set computes it).
    route.md1_cfg = md1_cfg & !0x02;
    // EMB_FUNC_INT1's step detector, tilt, significant motion and long
    // counter (the other bits are not used).
    route.emb_func_int1 = emb_func_int1 & 0xB8;
    route.fsm_int1_a = fsm_int1_a;
    route.fsm_int1_b = fsm_int1_b;
    Ok(route)
}

/// lsm6dso_pin_int2_route_get(ctx, NULL, ...): what the INT1 route's set
/// needs of it, whether any of INT2's events that count for TAP_CFG2's
/// interrupts_enable is routed (INT2_CTRL but its unused bit, MD2_CFG
/// but its timestamp and embedded functions' bits).
async fn lsm6dso_pin_int2_route_get<O: Lsm6dsoOs>(os: &O) -> (Result<(), Errno>, bool) {
    let mut int2_ctrl = 0u8;
    let mut md2_cfg = 0u8;
    let mut ctrl4_c = 0u8;

    let mut ret = lsm6dso_mem_bank_set(os, LSM6DSO_EMBEDDED_FUNC_BANK).await;
    if ret.is_ok() {
        ret = read1(os, LSM6DSO_EMB_FUNC_INT2).await.0;
    }
    if ret.is_ok() {
        ret = read1(os, LSM6DSO_FSM_INT2_A).await.0;
    }
    if ret.is_ok() {
        ret = read1(os, LSM6DSO_FSM_INT2_B).await.0;
    }
    if ret.is_ok() {
        ret = lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await;
    }
    if ret.is_ok() {
        (ret, int2_ctrl) = read1(os, LSM6DSO_INT2_CTRL).await;
    }
    if ret.is_ok() {
        (ret, md2_cfg) = read1(os, LSM6DSO_MD2_CFG).await;
    }
    if ret.is_ok() {
        (ret, ctrl4_c) = read1(os, LSM6DSO_CTRL4_C).await;
    }
    if ret.is_ok() && ctrl4_c & 0x20 == 0 {
        (ret, int2_ctrl) = read1(os, LSM6DSO_INT2_CTRL).await;
        if ret.is_ok() {
            (ret, md2_cfg) = read1(os, LSM6DSO_MD2_CFG).await;
        }
    }
    (ret, int2_ctrl & 0x7F != 0 || md2_cfg & 0xFC != 0)
}

/// lsm6dso_pin_int1_route_set(): INT1_CTRL; CTRL4_C's int2_on_int1 (on
/// when drdy_temp or timestamp is routed); INT2_CTRL's int2_drdy_temp and
/// MD2_CFG's int2_timestamp; the embedded functions' and state machines'
/// routes in their bank; MD1_CFG with int1_emb_func; TAP_CFG2's
/// interrupts_enable (on when any event of INT1 or INT2 is routed).
pub async fn lsm6dso_pin_int1_route_set<O: Lsm6dsoOs>(
    os: &O,
    val: PinInt1Route,
) -> Result<(), Errno> {
    write1(os, LSM6DSO_INT1_CTRL, val.int1_ctrl).await?;

    let (ret, ctrl4_c) = read1(os, LSM6DSO_CTRL4_C).await;
    ret?;
    let int2_on_int1 = (val.drdy_temp || val.timestamp) as u8;
    write1(os, LSM6DSO_CTRL4_C, field(ctrl4_c, 5, 1, int2_on_int1)).await?;

    let (ret, int2_ctrl) = read1(os, LSM6DSO_INT2_CTRL).await;
    ret.and(
        write1(
            os,
            LSM6DSO_INT2_CTRL,
            field(int2_ctrl, 2, 1, val.drdy_temp as u8),
        )
        .await,
    )?;
    let (ret, md2_cfg) = read1(os, LSM6DSO_MD2_CFG).await;
    ret.and(
        write1(
            os,
            LSM6DSO_MD2_CFG,
            field(md2_cfg, 0, 1, val.timestamp as u8),
        )
        .await,
    )?;

    let emb_func_int1 = val.emb_func_int1 & 0xB8;
    lsm6dso_mem_bank_set(os, LSM6DSO_EMBEDDED_FUNC_BANK).await?;
    let ret = write1(os, LSM6DSO_EMB_FUNC_INT1, emb_func_int1).await;
    let ret = ret.and(write1(os, LSM6DSO_FSM_INT1_A, val.fsm_int1_a).await);
    let ret = ret.and(write1(os, LSM6DSO_FSM_INT1_B, val.fsm_int1_b).await);
    ret.and(lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await)?;

    let emb_func = (emb_func_int1 | val.fsm_int1_a | val.fsm_int1_b) != 0;
    let md1_cfg = field(val.md1_cfg, 1, 1, emb_func as u8);
    write1(os, LSM6DSO_MD1_CFG, md1_cfg).await?;

    let (ret, tap_cfg2) = read1(os, LSM6DSO_TAP_CFG2).await;
    let (r, int2_routed) = lsm6dso_pin_int2_route_get(os).await;
    ret.and(r)?;
    let enable = int2_routed || val.int1_ctrl != 0 || md1_cfg & 0xFD != 0;
    write1(os, LSM6DSO_TAP_CFG2, field(tap_cfg2, 7, 1, enable as u8)).await
}
