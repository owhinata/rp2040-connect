// SPDX-License-Identifier: MIT
//! A transfer future dropped before it ends (Rust only; the C has no such
//! case): the drop leaves the bus and the DMA safe at once (the
//! interrupts masked, the abort requested, the DMA off and the channels'
//! aborts requested), and the next transfer, under the bus lock, finishes
//! the clean-up first (the C's timeout path: the 1 ms wait; the DMA
//! read's stop and abort waits, the error count, the channels' release or
//! the quarantine) and then runs. Also: the bus lock between two
//! transfers polled together, and a waiter dropped.

use std::future::Future;
use std::pin::pin;
use std::task::{Context, Poll, Waker};

use i2c_dw_ref::{BusEvent, Script, block_on, lock, rust_end, rust_setup, rust_tick, with_sim};

// SAFETY (the transfers and the quarantine's reads here): the buffers
// are locals that outlive each transfer's future, which is dropped (or
// run to its end) before them, never leaked; the quarantine is read
// between transfers.

/// Polls `f` `polls` times, running the simulation in between, then drops
/// it; whether it ended.
fn poll_then_drop<F: Future>(
    i2c: &i2c_dw_ref::RustI2c,
    dma_os: &i2c_dw::port::i2c_dw_dma_os_rp2040::I2cDwDmaOsRp2040<i2c_dw_ref::SimRegs>,
    f: F,
    polls: usize,
) -> bool {
    let mut f = pin!(f);
    let mut cx = Context::from_waker(Waker::noop());
    for _ in 0..polls {
        with_sim(|s| s.timers.clear());
        if f.as_mut().poll(&mut cx).is_ready() {
            return true;
        }
        rust_tick(i2c, dma_os);
    }
    false
}

async fn who_am_i(i2c: &i2c_dw_ref::RustI2c) -> Result<u8, i2c_dw::Errno> {
    i2c.i2c_reg_read_byte(0x6a, 0x0f).await
}

#[test]
fn interrupt_path() {
    let _g = lock();
    let (i2c, _dma, dma_os, init) = rust_setup(&Script::default());
    assert_eq!(init, 0);
    let mut buf = [0xeeu8; 20];
    {
        let fut = unsafe { i2c.i2c_burst_read(0x6a, 0x78, &mut buf) };
        assert!(!poll_then_drop(i2c, dma_os, fut, 12));
    }
    // Masked and aborting at once; nothing more reaches the buffer.
    let copy = buf;
    with_sim(|s| assert_eq!(s.intr_mask(), 0));
    for _ in 0..50 {
        with_sim(|s| s.timers.push(s.now_us + 1000));
        rust_tick(i2c, dma_os);
    }
    assert_eq!(buf, copy);
    let before = with_sim(|s| s.now_us);
    assert_eq!(block_on(i2c, dma_os, who_am_i(i2c)), Ok(0x6c));
    // The 1 ms of the C's timeout path came first.
    let setup = with_sim(|s| {
        s.trace
            .iter()
            .rfind(|a| a.write && a.addr == 0x4004_4004)
            .map(|a| a.time_us)
            .unwrap()
    });
    assert!(setup >= before + 1000, "{setup} {before}");
    let (sim, _) = rust_end();
    assert_eq!(sim.enable() & 2, 0);
}

#[test]
fn dma_read() {
    let _g = lock();
    let (i2c, dma, dma_os, _) = rust_setup(&Script::default());
    let mut buf = [0u8; 200];
    {
        let fut = unsafe { i2c.i2c_burst_read(0x6a, 0x78, &mut buf) };
        assert!(!poll_then_drop(i2c, dma_os, fut, 30));
    }
    with_sim(|s| {
        assert_eq!(s.intr_mask(), 0);
        assert_eq!(s.dma_cr(), 0);
    });
    // The next transfer stops the channels, counts the error, releases
    // the channels, then reads by DMA again.
    let mut buf = [0u8; 64];
    assert_eq!(
        block_on(i2c, dma_os, unsafe {
            i2c.i2c_burst_read(0x6a, 0x78, &mut buf)
        }),
        Ok(())
    );
    let stats = dma.get_stats();
    assert_eq!((stats.transfers, stats.errors), (1, 1));
    assert_eq!(dma_os.held(), 0);
    assert!(!unsafe { i2c.i2c_dw_quarantined() });
    rust_end();
}

#[test]
fn dma_read_stuck_channel() {
    let _g = lock();
    let s = Script {
        dma_stuck_channel: Some(1),
        ..Script::default()
    };
    let (i2c, dma, dma_os, _) = rust_setup(&s);
    let mut buf = [0u8; 200];
    {
        let fut = unsafe { i2c.i2c_burst_read(0x6a, 0x78, &mut buf) };
        assert!(!poll_then_drop(i2c, dma_os, fut, 30));
    }
    // A second transfer dropped in the clean-up's wait for the channels.
    {
        let fut = who_am_i(i2c);
        assert!(!poll_then_drop(i2c, dma_os, fut, 5));
    }
    assert!(!unsafe { i2c.i2c_dw_quarantined() });
    // The third finishes it: the channel does not stop, the controller is
    // quarantined, the error counted once, the channels kept.
    assert_eq!(
        block_on(i2c, dma_os, who_am_i(i2c)),
        Err(i2c_dw::Errno::EIO)
    );
    assert!(unsafe { i2c.i2c_dw_quarantined() });
    assert_eq!(dma.get_stats().errors, 1);
    assert_eq!(dma_os.held(), 0b11);
    let (_, logs) = rust_end();
    assert!(logs.iter().any(|l| l.contains("DMA channels did not stop")));
}

/// Two transfers polled together: the second waits for the bus lock, the
/// bus sees them one after the other; a third waiter dropped leaves the
/// lock usable.
#[test]
fn bus_lock() {
    let _g = lock();
    let (i2c, _dma, dma_os, _) = rust_setup(&Script::default());
    let mut a = [0u8; 40];
    let mut b = [0u8; 3];
    let mut c = [0u8; 1];
    {
        let fa = pin!(unsafe { i2c.i2c_burst_read(0x6a, 0x78, &mut a) });
        let fb = pin!(unsafe { i2c.i2c_burst_read(0x6a, 0x10, &mut b) });
        let mut fa = fa;
        let mut fb = fb;
        let mut cx = Context::from_waker(Waker::noop());
        let (mut ra, mut rb) = (None, None);
        {
            let fc = pin!(unsafe { i2c.i2c_burst_read(0x6a, 0x0f, &mut c) });
            let mut fc = fc;
            with_sim(|s| s.timers.clear());
            assert!(fa.as_mut().poll(&mut cx).is_pending());
            assert!(fb.as_mut().poll(&mut cx).is_pending());
            assert!(fc.as_mut().poll(&mut cx).is_pending());
        }
        while ra.is_none() || rb.is_none() {
            with_sim(|s| s.timers.clear());
            if ra.is_none()
                && let Poll::Ready(r) = fa.as_mut().poll(&mut cx)
            {
                ra = Some(r);
            }
            if rb.is_none()
                && let Poll::Ready(r) = fb.as_mut().poll(&mut cx)
            {
                rb = Some(r);
            }
            if ra.is_none() || rb.is_none() {
                rust_tick(i2c, dma_os);
            }
        }
        assert_eq!((ra, rb), (Some(Ok(())), Some(Ok(()))));
    }
    assert_eq!(block_on(i2c, dma_os, who_am_i(i2c)), Ok(0x6c));
    let (sim, _) = rust_end();
    // Each transfer's bus events in one piece: a START with a write of
    // its register, then its reads, then STOP.
    let starts: Vec<usize> = sim
        .bus
        .iter()
        .enumerate()
        .filter(|(_, e)| matches!(e, BusEvent::Start { read: false, .. }))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(starts.len(), 3);
    assert_eq!(sim.bus[starts[0] + 1], BusEvent::Write(0x78));
    assert_eq!(sim.bus[starts[1] - 1], BusEvent::Stop);
    assert_eq!(sim.bus[starts[1] + 1], BusEvent::Write(0x10));
}
