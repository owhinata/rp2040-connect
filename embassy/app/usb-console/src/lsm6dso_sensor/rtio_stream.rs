// Copyright (c) 2023 Google LLC
//
// SPDX-License-Identifier: Apache-2.0
//
//! The sensor API's stream of the LSM6DSOX for "sensor stream": the
//! multishot request of the sensor shell's RTIO context and its one
//! streaming handle (common/compat/sensor_shell_stream.c,
//! common/compat/zephyr_rtio.c's multishot handling), the driver's
//! submission (lsm6dso_sensor_submit_stream() of
//! common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio_stream.c: the FIFO
//! watermark trigger with its data only, -ENOTSUP otherwise, -EBUSY while
//! the FIFO stream serves another request), and its service by the FIFO
//! stream's steps (lsm6dso_stream_run() for this request, [`serve`]) with
//! the processing of each batch (the sensor shell's processing thread,
//! sensor_shell_tid).
//!
//! Who runs what: the FIFO stream's steps need its INT1 line and state,
//! which the IMU acquisition's task owns (src/imu/imu_stream.rs, the RTOS
//! builds' FIFO worker and stream thread in one, on the upper executor);
//! between its runs that task serves this request ([`serve`]). The RTOS
//! builds' processing thread has the highest priority of the application
//! (Zephyr 0, FreeRTOS 20: above the FIFO worker, the acquisition and the
//! network), so each batch is decoded and printed as soon as it is
//! completed, before the worker's next step; here the task decodes and
//! prints each batch itself right after the step that read it, on the
//! upper executor, above the network's and the shell's: the same order.
//! The two never run together: the acquisition and this stream share the
//! FIFO stream, which serves one request at a time. Printing waits for the
//! session's terminal ([`crate::console::session_print`]), which drops
//! what a terminal does not take. The batch is the acquisition's buffer
//! (the C's pool block for one full FIFO): the next step reads into it
//! after the batch is printed, all that the FIFO then holds, as the RTOS
//! builds read more at once when the printing is slow.
//!
//! The C's request ends at the step after its cancellation ("sensor stream
//! ... off"): its INT1 or its 20 ms poll; the stop's completion
//! (-ECANCELED) prints nothing. The commands take the stream one at a time
//! (the C's stream_lock); an "on" while the request is allocated (not yet
//! ended by an error or by its cancellation) is refused and leaves it. A completion (a batch or the end) for a
//! session whose terminal has changed since the "on" (the Telnet client
//! went, or another came) cancels the request instead, as "off" would, and
//! prints nothing. A batch completed after the
//! cancellation is dropped with the request, and the next step stops the
//! FIFO. After each batch the request is submitted again, which runs the
//! next step at once (lsm6dso_stream_submit()).

use core::cell::Cell;
use core::future::Future;
use core::pin::{Pin, pin};
use core::task::{Context, Poll};

use embassy_futures::select::select;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::{Mutex, MutexGuard};
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use lsm6dso::lsm6dso_stream::{Lsm6dsoStream, STREAM_CANCEL_POLL_MS, StreamRun};
use sensor::errno::{ECANCELED, ENOTSUP};
use sensor::sensor::{SENSOR_STREAM_DATA_INCLUDE, SENSOR_TRIG_FIFO_WATERMARK};
use sensor::sensor_shell::{Processor, SensorBuf};
use sensor::sensor_shell_stream::StreamControl;

use crate::console::{Session, session_print};
use crate::lsm6dsox::{Int1, LSM6DSOX, LSM6DSOX_STREAM};

/// The command's request and its context.
#[derive(Clone, Copy)]
struct State {
    /// current_streaming_handle: the last stream's number, cleared by "off"
    /// and when the stream's terminal goes.
    handle: Option<u32>,
    /// The request the FIFO stream serves (its submission is allocated):
    /// its number and whether it was canceled.
    live: Option<(u32, bool)>,
    /// The number of the next request.
    next: u32,
    /// The processing context's session (the C's static ctx.sh: the last
    /// "on" sets it) and the number of its terminal then
    /// (stream_terminal).
    session: Option<Session>,
    terminal: u32,
}

static STATE: BlockingMutex<CriticalSectionRawMutex, Cell<State>> =
    BlockingMutex::new(Cell::new(State {
        handle: None,
        live: None,
        next: 0,
        session: None,
        terminal: 0,
    }));

/// The command's lock (stream_lock): one "sensor stream" at a time, from
/// the check of the existing stream to the submission.
static STREAM_LOCK: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());

/// The number of `session`'s terminal (sensor_shell_os_terminal()): the
/// Telnet client's, which changes when it goes or another comes; the USB
/// port's stays.
fn terminal(session: Session) -> u32 {
    match session {
        Session::Usb => 0,
        Session::Telnet => crate::telnet::telnet_terminal(),
    }
}

/// A request accepted for the FIFO stream's task.
static REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn state<R>(f: impl FnOnce(&mut State) -> R) -> R {
    STATE.lock(|cell| {
        let mut s = cell.get();
        let r = f(&mut s);
        cell.set(s);
        r
    })
}

/// The stream's control for one "sensor stream" command on `session`.
pub struct ShellStream {
    session: Session,
}

impl ShellStream {
    pub fn new(session: Session) -> Self {
        Self { session }
    }
}

impl StreamControl for ShellStream {
    type Guard = MutexGuard<'static, CriticalSectionRawMutex, ()>;

    async fn lock(&self) -> Self::Guard {
        STREAM_LOCK.lock().await
    }

    fn device_get_binding(&self, name: &[u8]) -> Option<bool> {
        super::device_get_binding(name)
    }

    /// rtio_iodev_sqe_from_handle() of the handle: it names the request
    /// the stream serves (allocated until its end).
    fn running(&self) -> bool {
        state(|s| s.handle.is_some() && s.handle == s.live.map(|(n, _)| n))
    }

    /// rtio_sqe_cancel(): marks the request canceled if the handle still
    /// names the one the stream serves; the handle cleared.
    fn stop(&mut self) {
        state(|s| {
            cancel_handle(s);
            s.handle = None;
        });
    }

    /// sensor_stream(): a new request with this session (and the number of
    /// its terminal) as its context, submitted to the device. For another device than the sensor (whose
    /// API is not a sensor's, which the C would call anyway) the
    /// submission is refused with -ENOTSUP, as the sensor API refuses a
    /// stream to a driver without a submit().
    fn stream(&mut self, sensor: bool, trigger: u32, opt: u32) -> Option<i32> {
        let session = self.session;
        let number = state(|s| {
            let n = s.next;
            s.next = n.wrapping_add(1);
            s.handle = Some(n);
            s.session = Some(session);
            s.terminal = terminal(session);
            n
        });
        if !sensor || trigger != SENSOR_TRIG_FIFO_WATERMARK || opt != SENSOR_STREAM_DATA_INCLUDE {
            return Some(-ENOTSUP);
        }
        if let Err(e) = LSM6DSOX_STREAM.submit() {
            return Some(e.neg());
        }
        state(|s| s.live = Some((number, false)));
        REQUEST.signal(());
        None
    }
}

/// rtio_sqe_cancel() of the command's handle, in the state's critical
/// section.
fn cancel_handle(s: &mut State) {
    if let (Some(handle), Some((live, _))) = (s.handle, s.live)
        && handle == live
    {
        s.live = Some((live, true));
    }
}

/// Whether the session that started the stream has lost its terminal since
/// (its Telnet client went, or another came): the request is then
/// canceled, as "off" would, the handle cleared, and the completion
/// dropped. While a command has the stream, the next completion looks
/// again.
fn orphaned() -> bool {
    let Ok(_lock) = STREAM_LOCK.try_lock() else {
        return false;
    };
    state(|s| {
        let gone = s.handle.is_some() && s.session.is_some_and(|ses| terminal(ses) != s.terminal);
        if gone {
            cancel_handle(s);
            s.handle = None;
        }
        gone
    })
}

/// A request for [`serve`] was accepted; for the FIFO stream's task,
/// while it does not run the IMU acquisition.
pub async fn requested() {
    REQUEST.wait().await
}

/// A future polled by a function of its own: the stream's service stays
/// out of the acquisition task's poll (in the flash, ram_code.x), which
/// only calls it.
struct OutOfLine<'a, F>(Pin<&'a mut F>);

impl<F: Future> Future for OutOfLine<'_, F> {
    type Output = F::Output;

    #[inline(never)]
    fn poll(mut self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<F::Output> {
        self.0.as_mut().poll(cx)
    }
}

/// Serves the accepted request until it ends, with the FIFO stream's
/// state, INT1 and the batch buffer of the task that owns them.
pub async fn serve(stream: &mut Lsm6dsoStream, int1: &mut Int1, buf: &mut [u8]) {
    OutOfLine(pin!(serve_request(stream, int1, buf))).await
}

/// What the state says of the request `number` at a step: gone (its
/// submission was freed), canceled, or live.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Request {
    Gone,
    Canceled,
    Live,
}

fn live(number: u32) -> Request {
    match state(|s| s.live) {
        Some((n, true)) if n == number => Request::Canceled,
        Some((n, false)) if n == number => Request::Live,
        _ => Request::Gone,
    }
}

/// Frees the request `number`'s submission.
fn free(number: u32) {
    state(|s| {
        if s.live.is_some_and(|(n, _)| n == number) {
            s.live = None;
        }
    });
}

/// The processing context's session.
fn session() -> Option<Session> {
    state(|s| s.session)
}

/// The end of the request `number` with `result` (its submission freed):
/// the processing prints "Read failed: %d" for an error other than
/// -ECANCELED.
async fn complete(number: u32, result: i32) {
    free(number);
    if orphaned() {
        return;
    }
    if result != -ECANCELED
        && result < 0
        && let Some(session) = session()
    {
        let mut line = LineBuf::new();
        let _ = core::fmt::write(&mut line, format_args!("Read failed: {result}\n"));
        session_print(session, line.as_bytes()).await;
    }
}

/// The processing of a batch (sensor_shell_processing_callback()): its
/// lines on the context's session.
async fn process(batch: &[u8]) {
    if orphaned() {
        return;
    }
    let Some(session) = session() else {
        return;
    };
    for line in Processor::new(SensorBuf::Fifo(batch)) {
        let mut text = LineBuf::new();
        let _ = core::fmt::write(&mut text, format_args!("{line}\n"));
        session_print(session, text.as_bytes()).await;
    }
}

/// lsm6dso_stream_run() for this request, step after step, until the
/// request ends.
async fn serve_request(stream: &mut Lsm6dsoStream, int1: &mut Int1, buf: &mut [u8]) {
    let Some(number) = state(|s| s.live.map(|(n, _)| n)) else {
        return;
    };
    // lsm6dso_stream_submit() of a new request: batching not paused; its
    // first step at once.
    stream.submitted();
    let mut at = Instant::now();
    loop {
        if Instant::now() < at {
            let irq_active = stream.irq_active();
            let int1_wait = async {
                if irq_active {
                    int1.wait_active().await
                } else {
                    core::future::pending().await
                }
            };
            select(int1_wait, Timer::at(at)).await;
        }
        match live(number) {
            Request::Gone => {
                // The request was freed when it completed a batch after its
                // cancellation: the stream stops without a completion.
                if stream.active() {
                    let _ = stream.stop(&LSM6DSOX, int1).await;
                }
                LSM6DSOX_STREAM.release();
                return;
            }
            Request::Canceled => {
                let ret = stream.cancel(&LSM6DSOX_STREAM, &LSM6DSOX, int1).await;
                complete(number, ret).await;
                return;
            }
            Request::Live => {}
        }
        let poll = Duration::from_millis(STREAM_CANCEL_POLL_MS as u64);
        match stream
            .run(&LSM6DSOX_STREAM, &LSM6DSOX, int1, buf, false)
            .await
        {
            StreamRun::Idle => at = Instant::now() + poll,
            StreamRun::End(rc) => {
                complete(number, rc).await;
                return;
            }
            StreamRun::Batch(len) => {
                if live(number) == Request::Canceled {
                    // rtio_iodev_sqe_ok() of a canceled multishot request:
                    // freed with its buffer, a completion without one.
                    free(number);
                    at = Instant::now() + poll;
                } else {
                    process(&buf[..len]).await;
                    at = Instant::now();
                }
            }
        }
    }
}

/// A line of text for [`session_print`] (the longest line of the
/// processing is about 140 bytes).
struct LineBuf {
    buf: [u8; 192],
    len: usize,
}

impl LineBuf {
    const fn new() -> Self {
        Self {
            buf: [0; 192],
            len: 0,
        }
    }

    fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl core::fmt::Write for LineBuf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}
