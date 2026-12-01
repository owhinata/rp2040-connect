// SPDX-License-Identifier: MIT
//! crates/i2c-dw's RP2040 parts at the register level: the DMA boundary
//! (port/i2c_dw_dma_os_rp2040.rs) writes what the C's
//! port/pico_sdk/i2c_dw_dma_os_rp2040.c makes the Pico SDK write
//! (dma_channel_configure(): READ_ADDR, WRITE_ADDR, TRANS_COUNT, AL1_CTRL
//! with dma_channel_get_default_config()'s fields; the INTE1 bit through
//! the SET and CLR aliases; INTS1 written with the bit; MULTI_CHAN_TRIGGER;
//! CHAN_ABORT; AL1_CTRL's BUSY), and the driver's register constants are
//! the firmware's PAC's addresses (rp-pac).

use i2c_dw::internal::i2c_dw_registers::*;
use i2c_dw::port::i2c_dw_dma_os::I2cDwDmaOs;
use i2c_dw::port::i2c_dw_dma_os_rp2040::*;
use i2c_dw_ref::{Script, SimRegs, lock, rust_end, rust_start, with_sim};

fn writes() -> Vec<(usize, u32)> {
    with_sim(|s| {
        let w = s
            .trace
            .iter()
            .filter(|a| a.write)
            .map(|a| (a.addr, a.value))
            .collect();
        s.trace.clear();
        w
    })
}

#[test]
fn sdk_writes() {
    let _g = lock();
    rust_start(&Script::default());
    let dma = I2cDwDmaOsRp2040::new(SimRegs, 1, 0);
    assert_eq!(dma.channels(), [0, 1]);
    assert_eq!(dma.i2c_dw_dma_os_request_channel(), -19);
    assert_eq!(dma.i2c_dw_dma_os_initialize(), 0);
    assert_eq!(dma.i2c_dw_dma_os_request_channel(), 0);
    assert_eq!(dma.i2c_dw_dma_os_request_channel(), 1);
    assert_eq!(dma.i2c_dw_dma_os_request_channel(), -16);
    // A channel not held is refused.
    assert_eq!(dma.i2c_dw_dma_os_start(2), -22);
    assert_eq!(dma.i2c_dw_dma_os_config_tx(12, 0, 0, 1), -22);
    with_sim(|s| s.trace.clear());

    with_sim(|s| s.buffers = vec![(0x2000_1000, 0x100)]);
    assert_eq!(
        dma.i2c_dw_dma_os_config_tx(0, 0x2000_1000, 0x4004_4010, 40),
        0
    );
    // EN, 16-bit, read increment, chained to itself, DREQ 32.
    assert_eq!(
        writes(),
        [
            (0x5000_0000, 0x2000_1000),
            (0x5000_0004, 0x4004_4010),
            (0x5000_0008, 40),
            (0x5000_0010, 0x0010_0015),
        ]
    );
    assert_eq!(
        dma.i2c_dw_dma_os_config_rx(1, 0x4004_4010, 0x2000_1080, 40),
        0
    );
    // EN, 8-bit, write increment, chained to itself (1), DREQ 33.
    assert_eq!(
        writes(),
        [
            (0x5000_0040, 0x4004_4010),
            (0x5000_0044, 0x2000_1080),
            (0x5000_0048, 40),
            (0x5000_0050, 0x0010_8821),
        ]
    );
    assert_eq!(dma.i2c_dw_dma_os_start(1), 0);
    assert_eq!(
        writes(),
        [(0x5000_041c, 2), (0x5000_2414, 2), (0x5000_0430, 2)]
    );
    // Busy: no second configuration or start.
    assert!(dma.i2c_dw_dma_os_is_busy(1));
    assert_eq!(
        dma.i2c_dw_dma_os_config_rx(1, 0x4004_4010, 0x2000_1080, 40),
        -16
    );
    assert_eq!(dma.i2c_dw_dma_os_start(1), -16);
    with_sim(|s| s.trace.clear());
    assert_eq!(dma.i2c_dw_dma_os_stop(1), 0);
    assert_eq!(writes(), [(0x5000_3414, 2), (0x5000_0444, 2)]);
    assert!(!dma.i2c_dw_dma_os_is_busy(1));
    dma.i2c_dw_dma_os_acknowledge(1);
    assert_eq!(writes(), [(0x5000_041c, 2)]);
    dma.i2c_dw_dma_os_release_channel(1);
    assert_eq!(writes(), [(0x5000_3414, 2), (0x5000_041c, 2)]);
    // Released: nothing more.
    dma.i2c_dw_dma_os_release_channel(1);
    assert_eq!(writes(), []);
    assert_eq!(dma.held(), 1);
    rust_end();
}

/// The handler: only held channels with their INTS1 bit; a bus error
/// reported as -EIO with the error flags cleared through the SET alias;
/// the callback only for a channel set up.
#[test]
fn handler() {
    let _g = lock();
    rust_start(&Script {
        dma_bus_error: Some((0, 3)),
        ..Script::default()
    });
    let dma = I2cDwDmaOsRp2040::new(SimRegs, 0, 1);
    dma.i2c_dw_dma_os_initialize();
    assert_eq!(dma.i2c_dw_dma_os_request_channel(), 0);
    let words = [0x100u16; 8];
    with_sim(|s| s.buffers = vec![(words.as_ptr() as usize, 16)]);
    assert_eq!(
        dma.i2c_dw_dma_os_config_tx(0, words.as_ptr() as usize, 0x4004_4010, 8),
        0
    );
    // The controller enabled with the TX DMA on: the channel moves 3 words,
    // then fails.
    with_sim(|s| {
        s.write32(0x4004_406c, 1);
        s.write32(0x4004_4088, 2);
        s.write32(0x4004_408c, 15);
    });
    assert_eq!(dma.i2c_dw_dma_os_start(0), 0);
    with_sim(|s| {
        for _ in 0..4 {
            s.step();
        }
        assert!(s.dma_pending());
        s.trace.clear();
    });
    let mut calls = Vec::new();
    dma.i2c_dw_dma_os_isr(|ch, st| calls.push((ch, st)));
    assert_eq!(calls, [(0, -5)]);
    assert_eq!(
        writes(),
        [
            (0x5000_041c, 1),
            (0x5000_3414, 1),
            (0x5000_2010, 0x6000_0000)
        ]
    );
    with_sim(|s| assert!(!s.dma_pending()));
    rust_end();
}

/// The constants are the PAC's addresses.
#[test]
fn addresses() {
    let a = |p: *mut ()| p as usize;
    let dma = rp_pac::DMA;
    assert_eq!(DMA_BASE, a(dma.as_ptr()));
    for ch in 0..12u32 {
        let c = dma.ch(ch as usize);
        assert_eq!(
            dma_ch_reg(ch, DMA_CH0_READ_ADDR_OFFSET),
            c.read_addr().as_ptr() as usize
        );
        assert_eq!(
            dma_ch_reg(ch, DMA_CH0_WRITE_ADDR_OFFSET),
            c.write_addr().as_ptr() as usize
        );
        assert_eq!(
            dma_ch_reg(ch, DMA_CH0_TRANS_COUNT_OFFSET),
            c.trans_count().as_ptr() as usize
        );
        assert_eq!(
            dma_ch_reg(ch, DMA_CH0_CTRL_TRIG_OFFSET),
            c.ctrl_trig().as_ptr() as usize
        );
        assert_eq!(
            dma_ch_reg(ch, DMA_CH0_AL1_CTRL_OFFSET),
            c.al1_ctrl().as_ptr() as usize
        );
    }
    assert_eq!(DMA_BASE + DMA_INTE1_OFFSET, dma.inte(1).as_ptr() as usize);
    assert_eq!(DMA_BASE + DMA_INTS1_OFFSET, dma.ints(1).as_ptr() as usize);
    assert_eq!(
        DMA_BASE + DMA_MULTI_CHAN_TRIGGER_OFFSET,
        dma.multi_chan_trigger().as_ptr() as usize
    );
    assert_eq!(
        DMA_BASE + DMA_CHAN_ABORT_OFFSET,
        dma.chan_abort().as_ptr() as usize
    );
    assert_eq!(
        rp_pac::dma::vals::TreqSel::I2C0_TX.to_bits() as u32,
        DREQ_I2C0_TX
    );
    assert_eq!(
        rp_pac::dma::vals::TreqSel::I2C0_RX.to_bits() as u32,
        DREQ_I2C0_RX
    );
    let mut ctrl = rp_pac::dma::regs::CtrlTrig(0);
    ctrl.set_busy(true);
    assert_eq!(ctrl.0, DMA_CH0_CTRL_TRIG_BUSY_BITS);

    let i2c = rp_pac::I2C0;
    let base = a(i2c.as_ptr());
    assert_eq!(base, 0x4004_4000);
    let off = |p: *mut ()| a(p) - base;
    assert_eq!(off(i2c.ic_con().as_ptr() as _), DW_IC_REG_CON);
    assert_eq!(off(i2c.ic_tar().as_ptr() as _), DW_IC_REG_TAR);
    assert_eq!(off(i2c.ic_data_cmd().as_ptr() as _), DW_IC_REG_DATA_CMD);
    assert_eq!(
        off(i2c.ic_fs_scl_hcnt().as_ptr() as _),
        DW_IC_REG_FS_SCL_HCNT
    );
    assert_eq!(
        off(i2c.ic_fs_scl_lcnt().as_ptr() as _),
        DW_IC_REG_FS_SCL_LCNT
    );
    assert_eq!(
        off(i2c.ic_ss_scl_hcnt().as_ptr() as _),
        DW_IC_REG_SS_SCL_HCNT
    );
    assert_eq!(off(i2c.ic_intr_stat().as_ptr() as _), DW_IC_REG_INTR_STAT);
    assert_eq!(off(i2c.ic_intr_mask().as_ptr() as _), DW_IC_REG_INTR_MASK);
    assert_eq!(off(i2c.ic_rx_tl().as_ptr() as _), DW_IC_REG_RX_TL);
    assert_eq!(off(i2c.ic_tx_tl().as_ptr() as _), DW_IC_REG_TX_TL);
    assert_eq!(off(i2c.ic_clr_intr().as_ptr() as _), DW_IC_REG_CLR_INTR);
    assert_eq!(
        off(i2c.ic_clr_tx_abrt().as_ptr() as _),
        DW_IC_REG_CLR_TX_ABRT
    );
    assert_eq!(
        off(i2c.ic_clr_stop_det().as_ptr() as _),
        DW_IC_REG_CLR_STOP_DET
    );
    assert_eq!(off(i2c.ic_enable().as_ptr() as _), DW_IC_REG_ENABLE);
    assert_eq!(off(i2c.ic_status().as_ptr() as _), DW_IC_REG_STATUS);
    assert_eq!(off(i2c.ic_txflr().as_ptr() as _), DW_IC_REG_TXFLR);
    assert_eq!(off(i2c.ic_rxflr().as_ptr() as _), DW_IC_REG_RXFLR);
    assert_eq!(off(i2c.ic_sda_hold().as_ptr() as _), DW_IC_REG_SDAHOLD);
    assert_eq!(
        off(i2c.ic_tx_abrt_source().as_ptr() as _),
        DW_IC_REG_TXABRTSRC
    );
    assert_eq!(off(i2c.ic_dma_cr().as_ptr() as _), DW_IC_REG_DMA_CR);
    assert_eq!(off(i2c.ic_dma_tdlr().as_ptr() as _), DW_IC_REG_TDLR);
    assert_eq!(off(i2c.ic_dma_rdlr().as_ptr() as _), DW_IC_REG_RDLR);
    assert_eq!(off(i2c.ic_fs_spklen().as_ptr() as _), DW_IC_REG_FS_SPKLEN);
    assert_eq!(off(i2c.ic_comp_type().as_ptr() as _), DW_IC_REG_COMP_TYPE);
}
