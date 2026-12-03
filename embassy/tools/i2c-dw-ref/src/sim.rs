// SPDX-License-Identifier: MIT
//! A simulated RP2040 for the differential tests: I2C0 (a DesignWare
//! DW_apb_i2c in controller mode, its FIFOs, interrupts, abort and DMA
//! requests), the DMA's channels (their registers with the atomic
//! aliases, DREQs 32 and 33, INTE1/INTS1, CHAN_ABORT), a target on the bus
//! (a register file at one address), a clock, and the scripted faults of
//! [`Script`]. Both cores run on it, one at a time, each on a fresh copy;
//! every CPU access to a register is recorded ([`Access`]), with the time.
//!
//! The model is the datasheet's behaviour as far as the cores depend on
//! it: TX_EMPTY when TXFLR <= IC_TX_TL, RX_FULL when RXFLR > IC_RX_TL, a
//! command's RESTART and STOP, an automatic RESTART on a change of
//! direction, an address NACK or a data NACK that aborts (TX_ABRT with its
//! source, the TX FIFO flushed and kept flushed until TX_ABRT is cleared,
//! a STOP), the user abort (ENABLE.ABORT, cleared when done), the bus held
//! when the TX FIFO is empty without STOP, and with
//! RX_FIFO_FULL_HLD_CTRL the bus held when the RX FIFO is full (without
//! it, RX_OVER). The DMA's TX request is TXFLR <= IC_DMA_TDLR, its RX
//! request RXFLR > IC_DMA_RDLR, each with its IC_DMA_CR bit.

use std::collections::VecDeque;

pub const I2C0_BASE: usize = 0x4004_4000;
pub const DMA_BASE: usize = 0x5000_0000;
const FIFO_DEPTH: usize = 16;

// IC_* offsets.
const CON: usize = 0x00;
const TAR: usize = 0x04;
const DATA_CMD: usize = 0x10;
const INTR_STAT: usize = 0x2c;
const INTR_MASK: usize = 0x30;
const RAW_INTR_STAT: usize = 0x34;
const RX_TL: usize = 0x38;
const TX_TL: usize = 0x3c;
const CLR_INTR: usize = 0x40;
const CLR_TX_ABRT: usize = 0x54;
const CLR_STOP_DET: usize = 0x60;
const ENABLE: usize = 0x6c;
const STATUS: usize = 0x70;
const TXFLR: usize = 0x74;
const RXFLR: usize = 0x78;
const SDA_HOLD: usize = 0x7c;
const TX_ABRT_SOURCE: usize = 0x80;
const DMA_CR: usize = 0x88;
const DMA_TDLR: usize = 0x8c;
const DMA_RDLR: usize = 0x90;
const COMP_TYPE: usize = 0xfc;
const SS_SCL_HCNT: usize = 0x14;
const SS_SCL_LCNT: usize = 0x18;
const FS_SCL_HCNT: usize = 0x1c;
const FS_SCL_LCNT: usize = 0x20;
/// RESETS's RESET register (the trace of a block reset).
pub const RESETS: usize = 0x4000_c000;
/// The registers in the traces of the bus clear's pins.
pub const IO_BANK0: usize = 0x4001_4000;
pub const SIO_GPIO_IN: usize = 0xd000_0004;
pub const SIO_GPIO_OE_SET: usize = 0xd000_0024;
pub const SIO_GPIO_OE_CLR: usize = 0xd000_0028;

// Interrupt bits.
pub const RX_UNDER: u32 = 1 << 0;
pub const RX_OVER: u32 = 1 << 1;
pub const RX_FULL: u32 = 1 << 2;
pub const TX_OVER: u32 = 1 << 3;
pub const TX_EMPTY: u32 = 1 << 4;
pub const TX_ABRT: u32 = 1 << 6;
pub const STOP_DET: u32 = 1 << 9;
pub const START_DET: u32 = 1 << 10;
pub const SCL_STUCK_LOW: u32 = 1 << 14;

// TX_ABRT_SOURCE bits.
pub const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
pub const ABRT_TXDATA_NOACK: u32 = 1 << 3;
pub const ARB_LOST: u32 = 1 << 12;
pub const ABRT_USER_ABRT: u32 = 1 << 16;

// The DMA's registers.
const CH_STRIDE: usize = 0x40;
const CH_READ_ADDR: usize = 0x00;
const CH_WRITE_ADDR: usize = 0x04;
const CH_TRANS_COUNT: usize = 0x08;
const CH_CTRL_TRIG: usize = 0x0c;
const CH_AL1_CTRL: usize = 0x10;
const INTR: usize = 0x400;
const INTE1: usize = 0x414;
const INTS1: usize = 0x41c;
const MULTI_CHAN_TRIGGER: usize = 0x430;
const CHAN_ABORT: usize = 0x444;
const BUSY: u32 = 1 << 24;
const WRITE_ERROR: u32 = 1 << 29;
const READ_ERROR: u32 = 1 << 30;
const AHB_ERROR: u32 = 1 << 31;

/// One access of the CPU to a register: write or read, the address, the
/// value, the time (microseconds).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    pub write: bool,
    pub addr: usize,
    pub value: u32,
    pub time_us: u64,
}

/// What the target saw on the bus.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BusEvent {
    /// A START (or RESTART) with the address and the direction; whether
    /// it was acknowledged.
    Start {
        addr: u16,
        read: bool,
        ack: bool,
    },
    Write(u8),
    Read(u8),
    Stop,
}

/// The faults and the timing of a scenario.
#[derive(Clone, Debug)]
pub struct Script {
    /// The target's address (it acknowledges only this one).
    pub target: u16,
    /// The data byte (counted from 1, over the whole run) that the target
    /// does not acknowledge.
    pub nack_data: Option<u32>,
    /// Bus steps the controller makes after a handler before the next
    /// pending interrupt is served (0: at once).
    pub steps_per_irq: u32,
    /// The bus stops after this many commands (SCL held low): the
    /// transfer times out.
    pub stuck_after: Option<u32>,
    /// SCL_STUCK_LOW is raised once the bus is stuck.
    pub scl_stuck_irq: bool,
    /// The controller's abort finishes (ENABLE.ABORT clears).
    pub abort_works: bool,
    /// The channel that ignores CHAN_ABORT (stays busy).
    pub dma_stuck_channel: Option<u32>,
    /// A bus error on this channel after this many transfers of it (once).
    pub dma_bus_error: Option<(u32, u32)>,
    /// An aborted channel flags a late completion (RP2040-E13).
    pub dma_late_completion: bool,
    /// When both lines are pending, DMA_IRQ_1 is served first.
    pub dma_irq_first: bool,
    /// Bytes a DMA channel moves per tick.
    pub dma_burst: u32,
    /// The time of one bus step (a byte), microseconds.
    pub step_us: u64,
    /// Arbitration lost at this command (counted from 1).
    pub arb_lost_at: Option<u32>,
    /// The bus is released (SCL let go) this long after the scenario's
    /// start (`Sim::start_us`): a stuck bus moves again and a controller's
    /// abort that did not finish finishes.
    pub release_at_us: Option<u64>,
    /// Once the bus has been stuck (`stuck_after`) under a transfer, the
    /// controller is wedged: it puts nothing more on the bus, also after
    /// the release, until its block reset ([`Sim::block_reset`]). Its
    /// abort still finishes as `abort_works` and the release say.
    pub wedge: bool,
    /// When the bus gets stuck under a transfer, the target holds SDA low
    /// (a byte cut in its middle) and releases it after this many SCL
    /// clocks it sees on the pins driven as GPIOs (0: it does not hold
    /// SDA; 255: it never releases it).
    pub sda_hold: u32,
}

impl Default for Script {
    fn default() -> Self {
        Self {
            target: 0x6a,
            nack_data: None,
            steps_per_irq: 0,
            stuck_after: None,
            scl_stuck_irq: false,
            abort_works: true,
            dma_stuck_channel: None,
            dma_bus_error: None,
            dma_late_completion: false,
            dma_irq_first: false,
            dma_burst: 4,
            step_us: 7,
            arb_lost_at: None,
            release_at_us: None,
            wedge: false,
            sda_hold: 0,
        }
    }
}

#[derive(Clone, Default, Debug)]
struct Channel {
    read_addr: u32,
    write_addr: u32,
    trans_count: u32,
    ctrl: u32,
    busy: bool,
    error: u32,
    cur_read: u64,
    cur_write: u64,
    left: u32,
    moved: u32,
}

/// What the next tick does.
pub enum Tick {
    I2cIrq,
    DmaIrq,
    Progress,
    Idle,
}

/// The simulated chip.
pub struct Sim {
    pub script: Script,
    pub now_us: u64,
    /// The scenario's start (what `Script::release_at_us` counts from).
    pub start_us: u64,
    pub trace: Vec<Access>,
    pub bus: Vec<BusEvent>,
    /// The target's registers and its register pointer.
    pub regs: [u8; 256],
    ptr: u8,
    first_write: bool,

    con: u32,
    tar: u32,
    other: std::collections::HashMap<usize, u32>,
    intr_mask: u32,
    rx_tl: u32,
    tx_tl: u32,
    enable: u32,
    raw: u32,
    abrt_source: u32,
    dma_cr: u32,
    tdlr: u32,
    rdlr: u32,
    tx: VecDeque<u16>,
    rx: VecDeque<u8>,
    in_txn: bool,
    dir_read: bool,
    commands: u32,
    data_bytes: u32,
    stuck: bool,
    /// The controller is wedged (`Script::wedge`).
    wedged: bool,
    /// The clocks the target still waits for before it releases SDA (0:
    /// SDA free; 255: never).
    sda_left: u32,
    /// The pins as GPIOs (the bus clear): SCL and SDA driven low.
    scl_driven_low: bool,
    sda_driven_low: bool,
    /// The pins are GPIOs (between `bus_gpio(true)` and `bus_gpio(false)`).
    pins_gpio: bool,
    credit: u32,

    ch: Vec<Channel>,
    dma_intr: u32,
    inte1: u32,
    chan_abort: u32,
    /// Full host addresses of the buffers the DMA may use (their low 32
    /// bits are what a channel's register holds).
    pub buffers: Vec<(usize, usize)>,
    /// The register (address) a DMA channel's configuration writes a
    /// buffer's address to next, and that buffer address in full
    /// ([`Sim::expect_buffer_address`]).
    buffer_write: Option<(usize, usize)>,
    /// The deadlines of the timers polled while the core waits.
    pub timers: Vec<u64>,
}

impl Sim {
    pub fn new(script: Script) -> Self {
        let mut regs = [0u8; 256];
        for (i, r) in regs.iter_mut().enumerate() {
            *r = (i as u8).wrapping_mul(7).wrapping_add(3);
        }
        regs[0x0f] = 0x6c;
        Self {
            script,
            now_us: 1_000_000,
            start_us: 1_000_000,
            trace: Vec::new(),
            bus: Vec::new(),
            regs,
            ptr: 0,
            first_write: false,
            con: 0x65,
            tar: 0x055,
            other: [(SDA_HOLD, 1u32), (0xa0, 7), (0xa4, 1)]
                .into_iter()
                .collect(),
            intr_mask: 0x8ff,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            raw: 0,
            abrt_source: 0,
            dma_cr: 0,
            tdlr: 0,
            rdlr: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            in_txn: false,
            dir_read: false,
            commands: 0,
            data_bytes: 0,
            stuck: false,
            wedged: false,
            sda_left: 0,
            scl_driven_low: false,
            sda_driven_low: false,
            pins_gpio: false,
            credit: 0,
            ch: vec![Channel::default(); 12],
            dma_intr: 0,
            inte1: 0,
            chan_abort: 0,
            buffers: Vec::new(),
            buffer_write: None,
            timers: Vec::new(),
        }
    }

    fn enabled(&self) -> bool {
        self.enable & 1 != 0
    }

    /// The level interrupts with the latched ones.
    fn raw_status(&self) -> u32 {
        let mut raw = self.raw;
        if self.enabled() {
            if self.tx.len() as u32 <= self.tx_tl {
                raw |= TX_EMPTY;
            }
            if self.rx.len() as u32 > self.rx_tl {
                raw |= RX_FULL;
            }
        }
        raw
    }

    /// IC_INTR_MASK, IC_DMA_CR, IC_ENABLE, CHAN_ABORT, and the channels
    /// still busy (for the tests, without a trace entry).
    pub fn intr_mask(&self) -> u32 {
        self.intr_mask
    }

    pub fn dma_cr(&self) -> u32 {
        self.dma_cr
    }

    pub fn enable(&self) -> u32 {
        self.enable
    }

    pub fn chan_abort(&self) -> u32 {
        self.chan_abort
    }

    pub fn busy_channels(&self) -> u32 {
        (0..12)
            .filter(|&n| self.ch[n].busy)
            .fold(0, |m, n| m | 1 << n)
    }

    pub fn i2c_pending(&self) -> bool {
        self.raw_status() & self.intr_mask != 0
    }

    pub fn dma_pending(&self) -> bool {
        self.dma_intr & self.inte1 != 0
    }

    /// The block reset of I2C0 (RESETS): the controller's registers at
    /// their reset values, its FIFOs empty, no interrupt, wedged only if
    /// SDA reads low at the reset (as the RP2040's controller is). The
    /// bus (stuck or released) and the target stay as they are. Traced as
    /// a write of I2C0's bit (3) to the RESETS register.
    pub fn block_reset(&mut self) {
        self.trace.push(Access {
            write: true,
            addr: RESETS,
            value: 1 << 3,
            time_us: self.now_us,
        });
        self.con = 0x65;
        self.tar = 0x055;
        self.other = [
            (SS_SCL_HCNT, 0x28u32),
            (SS_SCL_LCNT, 0x2f),
            (FS_SCL_HCNT, 0x06),
            (FS_SCL_LCNT, 0x0d),
            (SDA_HOLD, 1),
            (0xa0, 7),
            (0xa4, 1),
        ]
        .into_iter()
        .collect();
        self.intr_mask = 0x8ff;
        self.rx_tl = 0;
        self.tx_tl = 0;
        self.enable = 0;
        self.raw = 0;
        self.abrt_source = 0;
        self.dma_cr = 0;
        self.tdlr = 0;
        self.rdlr = 0;
        self.tx.clear();
        self.rx.clear();
        self.in_txn = false;
        // The block leaves its reset wedged when SDA reads low then.
        self.wedged = !self.sda_level();
    }

    /// The pins of I2C0 as GPIOs (`on`) or back to the controller; a change
    /// of SCL or SDA while they are GPIOs wedges the controller until its
    /// next block reset (as the RP2040's controller sees it). Traced
    /// as writes of the function (5 SIO, 3 I2C) to GPIO12's then GPIO13's
    /// IO_BANK0 control register.
    pub fn bus_gpio(&mut self, on: bool) {
        for gpio in [12usize, 13] {
            self.trace.push(Access {
                write: true,
                addr: IO_BANK0 + 8 * gpio + 4,
                value: if on { 5 } else { 3 },
                time_us: self.now_us,
            });
        }
        self.pins_gpio = on;
        if !on {
            self.scl_driven_low = false;
            self.sda_driven_low = false;
        }
    }

    fn scl_level(&self) -> bool {
        !(self.stuck && !self.released() || self.scl_driven_low)
    }

    fn sda_level(&self) -> bool {
        !(self.sda_driven_low || self.sda_left != 0)
    }

    /// The level of SCL (`scl`) or SDA. Traced as a read of SIO's GPIO_IN
    /// with the two pins' bits (SDA 12, SCL 13).
    pub fn bus_get(&mut self, scl: bool) -> bool {
        let value = (self.sda_level() as u32) << 12 | (self.scl_level() as u32) << 13;
        self.trace.push(Access {
            write: false,
            addr: SIO_GPIO_IN,
            value,
            time_us: self.now_us,
        });
        if scl {
            self.scl_level()
        } else {
            self.sda_level()
        }
    }

    /// SCL (`scl`) or SDA driven low or released. A release of SCL that
    /// reads high is a clock for the target holding SDA; a release of SDA
    /// while SCL is high that leaves SDA high is a STOP (on the bus).
    /// Traced as a write of the pin's bit to SIO's GPIO_OE_SET or _CLR.
    pub fn bus_low(&mut self, scl: bool, low: bool) {
        let bit = if scl { 1u32 << 13 } else { 1 << 12 };
        self.trace.push(Access {
            write: true,
            addr: if low {
                SIO_GPIO_OE_SET
            } else {
                SIO_GPIO_OE_CLR
            },
            value: bit,
            time_us: self.now_us,
        });
        let was = if scl {
            self.scl_driven_low
        } else {
            self.sda_driven_low
        };
        if self.pins_gpio && was != low {
            self.wedged = true;
        }
        if scl {
            let was_low = self.scl_driven_low;
            self.scl_driven_low = low;
            if was_low && !low && self.scl_level() && self.sda_left != 0 && self.sda_left != 255 {
                self.sda_left -= 1;
            }
        } else {
            let was_low = self.sda_driven_low;
            self.sda_driven_low = low;
            if was_low && !low && self.scl_level() && self.sda_level() {
                self.bus.push(BusEvent::Stop);
                self.in_txn = false;
            }
        }
    }

    // CPU accesses ---------------------------------------------------------

    pub fn read32(&mut self, addr: usize) -> u32 {
        let value = self.read_inner(addr);
        self.trace.push(Access {
            write: false,
            addr,
            value,
            time_us: self.now_us,
        });
        value
    }

    pub fn write32(&mut self, addr: usize, value: u32) {
        let traced = match self.buffer_write {
            Some((reg, buffer)) if reg == addr && value == buffer as u32 => {
                self.buffer_write = None;
                self.buffer_token(buffer).unwrap_or(value)
            }
            _ => value,
        };
        self.trace.push(Access {
            write: true,
            addr,
            value: traced,
            time_us: self.now_us,
        });
        self.write_inner(addr, value);
    }

    /// Until [`Sim::clear_buffer_address`], the write of `buffer` (a full
    /// host address) to channel `channel`'s READ_ADDR (`tx`) or WRITE_ADDR
    /// is traced as the buffer's token ([`Sim::buffer_token`]): the two
    /// sides' buffers are not at the same addresses. Only that register
    /// and that value: a value elsewhere that equals a buffer's low 32
    /// bits (a register value, the controller's address) stays as it is.
    pub fn expect_buffer_address(&mut self, channel: u32, tx: bool, buffer: usize) {
        let offset = if tx { CH_READ_ADDR } else { CH_WRITE_ADDR };
        self.buffer_write = Some((DMA_BASE + channel as usize * CH_STRIDE + offset, buffer));
    }

    pub fn clear_buffer_address(&mut self) {
        self.buffer_write = None;
    }

    /// The token of a full host address in [`Sim::buffers`]: 0xc0de_0000
    /// plus the offset in the first (the commands), 0xbbbb_0000 plus the
    /// offset in the second (the bytes read).
    pub fn buffer_token(&self, addr: usize) -> Option<u32> {
        self.buffers
            .iter()
            .zip([0xc0de_0000u32, 0xbbbb_0000])
            .find(|((base, len), _)| addr >= *base && addr < base + len)
            .map(|((base, _), token)| token + (addr - base) as u32)
    }

    fn read_inner(&mut self, addr: usize) -> u32 {
        if (I2C0_BASE..I2C0_BASE + 0x100).contains(&addr) {
            let off = addr - I2C0_BASE;
            return match off {
                CON => self.con,
                TAR => self.tar,
                DATA_CMD => match self.rx.pop_front() {
                    Some(b) => b as u32,
                    None => {
                        self.raw |= RX_UNDER;
                        0
                    }
                },
                INTR_STAT => self.raw_status() & self.intr_mask,
                INTR_MASK => self.intr_mask,
                RAW_INTR_STAT => self.raw_status(),
                RX_TL => self.rx_tl,
                TX_TL => self.tx_tl,
                CLR_INTR => {
                    self.raw = 0;
                    self.abrt_source = 0;
                    0
                }
                CLR_TX_ABRT => {
                    self.raw &= !TX_ABRT;
                    self.abrt_source = 0;
                    0
                }
                CLR_STOP_DET => {
                    self.raw &= !STOP_DET;
                    0
                }
                ENABLE => self.enable,
                STATUS => {
                    let mut s = 0;
                    if self.in_txn || !self.tx.is_empty() && self.enabled() {
                        s |= 1;
                    }
                    if self.tx.len() < FIFO_DEPTH {
                        s |= 1 << 1;
                    }
                    if self.tx.is_empty() {
                        s |= 1 << 2;
                    }
                    if !self.rx.is_empty() {
                        s |= 1 << 3;
                    }
                    if self.rx.len() == FIFO_DEPTH {
                        s |= 1 << 4;
                    }
                    s
                }
                TXFLR => self.tx.len() as u32,
                RXFLR => self.rx.len() as u32,
                TX_ABRT_SOURCE => self.abrt_source,
                DMA_CR => self.dma_cr,
                DMA_TDLR => self.tdlr,
                DMA_RDLR => self.rdlr,
                COMP_TYPE => 0x4457_0140,
                _ => *self.other.get(&off).unwrap_or(&0),
            };
        }
        if (DMA_BASE..DMA_BASE + 0x4000).contains(&addr) {
            let off = (addr - DMA_BASE) & 0xfff;
            if off < 12 * CH_STRIDE {
                let c = &self.ch[off / CH_STRIDE];
                return match off % CH_STRIDE {
                    CH_READ_ADDR => c.read_addr,
                    CH_WRITE_ADDR => c.write_addr,
                    CH_TRANS_COUNT => c.trans_count,
                    CH_CTRL_TRIG | CH_AL1_CTRL => c.ctrl | if c.busy { BUSY } else { 0 } | c.error,
                    _ => 0,
                };
            }
            return match off {
                INTR => self.dma_intr,
                INTE1 => self.inte1,
                INTS1 => self.dma_intr & self.inte1,
                CHAN_ABORT => self.chan_abort,
                _ => 0,
            };
        }
        panic!("read of an unknown register 0x{addr:08x}");
    }

    fn write_inner(&mut self, addr: usize, value: u32) {
        if (I2C0_BASE..I2C0_BASE + 0x100).contains(&addr) {
            let off = addr - I2C0_BASE;
            match off {
                CON => self.con = value & 0x7ff,
                TAR => self.tar = value & 0xfff,
                DATA_CMD => self.push_command(value as u16 & 0x7ff),
                INTR_MASK => self.intr_mask = value & 0x7fff,
                RX_TL => self.rx_tl = value & 0xff,
                TX_TL => self.tx_tl = value & 0xff,
                ENABLE => {
                    let was = self.enabled();
                    self.enable = (self.enable & 2) | (value & 3);
                    if was && !self.enabled() {
                        self.tx.clear();
                        self.rx.clear();
                        self.in_txn = false;
                    }
                }
                DMA_CR => self.dma_cr = value & 3,
                DMA_TDLR => self.tdlr = value & 0xf,
                DMA_RDLR => self.rdlr = value & 0xf,
                _ => {
                    self.other.insert(off, value);
                }
            }
            return;
        }
        if (DMA_BASE..DMA_BASE + 0x4000).contains(&addr) {
            let alias = (addr - DMA_BASE) >> 12;
            let off = (addr - DMA_BASE) & 0xfff;
            let apply = |old: u32| match alias {
                0 => value,
                1 => old ^ value,
                2 => old | value,
                _ => old & !value,
            };
            if off < 12 * CH_STRIDE {
                let n = off / CH_STRIDE;
                let c = &mut self.ch[n];
                match off % CH_STRIDE {
                    CH_READ_ADDR => c.read_addr = apply(c.read_addr),
                    CH_WRITE_ADDR => c.write_addr = apply(c.write_addr),
                    CH_TRANS_COUNT => c.trans_count = apply(c.trans_count),
                    CH_AL1_CTRL | CH_CTRL_TRIG => {
                        let old = c.ctrl | c.error;
                        let new = apply(old);
                        // The error flags clear when written with 1.
                        c.error &= !(new & (READ_ERROR | WRITE_ERROR) & value);
                        if c.error & (READ_ERROR | WRITE_ERROR) == 0 {
                            c.error = 0;
                        }
                        c.ctrl = new & 0x00ff_ffff;
                        if off % CH_STRIDE == CH_CTRL_TRIG {
                            self.trigger(n);
                        }
                    }
                    _ => {}
                }
                return;
            }
            match off {
                INTE1 => self.inte1 = apply(self.inte1) & 0xfff,
                INTS1 | INTR => self.dma_intr &= !value,
                MULTI_CHAN_TRIGGER => {
                    for n in 0..12 {
                        if value & (1 << n) != 0 {
                            self.trigger(n);
                        }
                    }
                }
                CHAN_ABORT => {
                    for n in 0..12u32 {
                        if value & (1 << n) == 0 {
                            continue;
                        }
                        if self.script.dma_stuck_channel == Some(n) {
                            self.chan_abort |= 1 << n;
                            continue;
                        }
                        let was_busy = self.ch[n as usize].busy;
                        self.ch[n as usize].busy = false;
                        if was_busy && self.script.dma_late_completion {
                            self.dma_intr |= 1 << n;
                        }
                    }
                }
                _ => {}
            }
            return;
        }
        panic!("write of an unknown register 0x{addr:08x} = 0x{value:x}");
    }

    fn trigger(&mut self, n: usize) {
        let c = &mut self.ch[n];
        if c.ctrl & 1 == 0 || c.trans_count == 0 {
            return;
        }
        c.busy = true;
        c.left = c.trans_count;
        c.moved = 0;
        c.cur_read = c.read_addr as u64;
        c.cur_write = c.write_addr as u64;
    }

    fn push_command(&mut self, cmd: u16) {
        if !self.enabled() || self.raw & TX_ABRT != 0 {
            // Flushed while TX_ABRT is set.
            return;
        }
        if self.tx.len() == FIFO_DEPTH {
            self.raw |= TX_OVER;
            return;
        }
        self.tx.push_back(cmd);
    }

    /// The host address of a channel's 32-bit address.
    fn host_addr(&self, a: u64) -> Option<usize> {
        self.buffers
            .iter()
            .find(|(base, len)| {
                let lo = *base as u64 & 0xffff_ffff;
                a >= lo && a < lo + *len as u64
            })
            .map(|(base, _)| (*base as u64 & !0xffff_ffff | a) as usize)
    }

    // Progress ------------------------------------------------------------

    /// One DMA transfer of channel `n` if its DREQ asks for it.
    fn dma_move(&mut self, n: usize) -> bool {
        let c = &self.ch[n];
        if !c.busy {
            return false;
        }
        let treq = (c.ctrl >> 15) & 0x3f;
        let size = (c.ctrl >> 2) & 3;
        if let Some((ech, at)) = self.script.dma_bus_error
            && ech as usize == n
            && c.moved == at
        {
            self.script.dma_bus_error = None;
            let c = &mut self.ch[n];
            c.busy = false;
            c.error = AHB_ERROR | READ_ERROR;
            self.dma_intr |= 1 << n;
            return true;
        }
        match treq {
            32 => {
                if self.dma_cr & 2 == 0 || self.tx.len() as u32 > self.tdlr || !self.enabled() {
                    return false;
                }
                let a = self
                    .host_addr(c.cur_read)
                    .expect("TX DMA from an unknown buffer");
                assert_eq!(size, 1, "TX DMA of 16-bit words");
                // SAFETY: a buffer the test registered, within its length.
                let word = unsafe { (a as *const u16).read_unaligned() };
                let dest = c.cur_write as usize;
                assert_eq!(dest, I2C0_BASE + DATA_CMD);
                self.push_command(word & 0x7ff);
                let c = &mut self.ch[n];
                c.cur_read += 2;
            }
            33 => {
                if self.dma_cr & 1 == 0 || self.rx.len() as u32 <= self.rdlr {
                    return false;
                }
                assert_eq!(size, 0, "RX DMA of bytes");
                let byte = self.rx.pop_front().unwrap();
                let a = self
                    .host_addr(c.cur_write)
                    .expect("RX DMA to an unknown buffer");
                // SAFETY: as above.
                unsafe { (a as *mut u8).write(byte) };
                let c = &mut self.ch[n];
                c.cur_write += 1;
            }
            _ => return false,
        }
        let c = &mut self.ch[n];
        c.moved += 1;
        c.left -= 1;
        if c.left == 0 {
            c.busy = false;
            self.dma_intr |= 1 << n;
        }
        true
    }

    fn stall_on_rx(&self) -> bool {
        self.rx.len() == FIFO_DEPTH && self.con & (1 << 9) != 0
    }

    /// Whether the bus has been released (`Script::release_at_us`).
    fn released(&self) -> bool {
        self.script
            .release_at_us
            .is_some_and(|t| self.now_us >= self.start_us + t)
    }

    /// Whether the controller's abort finishes.
    fn abort_finishes(&self) -> bool {
        self.script.abort_works || self.released()
    }

    /// Whether the controller or a DMA channel can do something.
    pub fn can_progress(&self) -> bool {
        if !self.enabled() {
            return false;
        }
        if self.enable & 2 != 0 {
            return self.abort_finishes();
        }
        if self.stuck && !self.released() || self.wedged {
            return false;
        }
        let dma = self.ch.iter().any(|c| c.busy);
        let bus = !self.tx.is_empty() && self.raw & TX_ABRT == 0 && !self.stall_on_rx();
        bus || dma && self.dma_could_move()
    }

    fn dma_could_move(&self) -> bool {
        self.ch.iter().any(|c| {
            if !c.busy {
                return false;
            }
            match (c.ctrl >> 15) & 0x3f {
                32 => self.dma_cr & 2 != 0 && self.tx.len() as u32 <= self.tdlr,
                33 => self.dma_cr & 1 != 0 && self.rx.len() as u32 > self.rdlr,
                _ => false,
            }
        })
    }

    fn abort_bus(&mut self, source: u32) {
        self.tx.clear();
        self.raw |= TX_ABRT;
        self.abrt_source |= source;
        if self.in_txn {
            self.bus.push(BusEvent::Stop);
            self.raw |= STOP_DET;
            self.in_txn = false;
        }
    }

    /// One step: the DMA's transfers that are asked for, then one command
    /// on the bus.
    pub fn step(&mut self) {
        if self.released() {
            self.stuck = false;
        }
        if self.enable & 2 != 0 {
            if self.abort_finishes() {
                self.abort_bus(ABRT_USER_ABRT);
                self.enable &= !2;
            }
            return;
        }
        for _ in 0..self.script.dma_burst {
            let mut any = false;
            for n in 0..12 {
                any |= self.dma_move(n);
            }
            if !any {
                break;
            }
        }
        if self.tx.is_empty() || self.raw & TX_ABRT != 0 || self.stall_on_rx() || self.wedged {
            return;
        }
        if let Some(n) = self.script.stuck_after
            && self.commands >= n
            && !self.released()
        {
            if !self.stuck {
                self.sda_left = self.script.sda_hold;
            }
            self.stuck = true;
            self.wedged = self.script.wedge;
            if self.script.scl_stuck_irq {
                self.raw |= SCL_STUCK_LOW;
            }
            return;
        }
        let cmd = self.tx.pop_front().unwrap();
        self.commands += 1;
        self.now_us += self.script.step_us;
        if self.script.arb_lost_at == Some(self.commands) {
            self.abort_bus(ARB_LOST);
            return;
        }
        let read = cmd & 0x100 != 0;
        let restart = cmd & 0x400 != 0;
        let stop = cmd & 0x200 != 0;
        if !self.in_txn || restart || read != self.dir_read {
            let addr = (self.tar & 0x3ff) as u16;
            let ack = addr == self.script.target;
            self.raw |= START_DET;
            self.bus.push(BusEvent::Start { addr, read, ack });
            if !ack {
                self.in_txn = true;
                self.abort_bus(ABRT_7B_ADDR_NOACK);
                return;
            }
            self.in_txn = true;
            self.dir_read = read;
            self.first_write = !read;
        }
        if read {
            if self.rx.len() == FIFO_DEPTH {
                self.raw |= RX_OVER;
            } else {
                let b = self.regs[self.ptr as usize];
                self.ptr = self.ptr.wrapping_add(1);
                self.rx.push_back(b);
                self.bus.push(BusEvent::Read(b));
            }
        } else {
            let b = cmd as u8;
            self.data_bytes += 1;
            self.bus.push(BusEvent::Write(b));
            if self.script.nack_data == Some(self.data_bytes) {
                self.abort_bus(ABRT_TXDATA_NOACK);
                return;
            }
            if self.first_write {
                self.ptr = b;
                self.first_write = false;
            } else {
                self.regs[self.ptr as usize] = b;
                self.ptr = self.ptr.wrapping_add(1);
            }
        }
        if stop {
            self.bus.push(BusEvent::Stop);
            self.raw |= STOP_DET;
            self.in_txn = false;
        }
    }

    /// What the next tick does: a pending interrupt (unless the
    /// controller still has steps to make after the last handler), the
    /// controller's or the DMA's progress, or nothing.
    pub fn next_tick(&mut self) -> Tick {
        let i2c = self.i2c_pending();
        let dma = self.dma_pending();
        let progress = self.can_progress();
        if (i2c || dma) && (self.credit == 0 || !progress) {
            self.credit = self.script.steps_per_irq;
            if dma && (self.script.dma_irq_first || !i2c) {
                return Tick::DmaIrq;
            }
            return Tick::I2cIrq;
        }
        if progress {
            self.credit = self.credit.saturating_sub(1);
            return Tick::Progress;
        }
        Tick::Idle
    }
}
