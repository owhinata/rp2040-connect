// Copyright (c) 2023 Google LLC
//
// SPDX-License-Identifier: Apache-2.0
//
//! "sensor stream": cmd_sensor_stream() of common/compat/sensor_shell_stream.c
//! (a copy of Zephyr v4.5.0's drivers/sensor/sensor_shell_stream.c),
//! translated, on the firmware's stream request ([`StreamControl`]: the
//! C's RTIO context, its one streaming handle and the device's
//! submission). The batches of a running stream are printed by whoever
//! serves it, with [`crate::sensor_shell::Processor`].

use shell::{Shell, Terminal, shell_error, shell_info, shell_print};

use crate::errno::{EBUSY, ECANCELED, EINVAL, ENODEV};
use crate::sensor::{
    SENSOR_STREAM_DATA_DROP, SENSOR_STREAM_DATA_INCLUDE, SENSOR_STREAM_DATA_NOP,
    SENSOR_TRIG_DATA_READY, SENSOR_TRIG_DELTA, SENSOR_TRIG_DOUBLE_TAP, SENSOR_TRIG_FIFO_FULL,
    SENSOR_TRIG_FIFO_WATERMARK, SENSOR_TRIG_FREEFALL, SENSOR_TRIG_MOTION, SENSOR_TRIG_NEAR_FAR,
    SENSOR_TRIG_STATIONARY, SENSOR_TRIG_TAP, SENSOR_TRIG_THRESHOLD, SENSOR_TRIG_TIMER,
};
use crate::sensor_shell::{Part, print_line};

/// What "sensor stream" uses of the firmware.
#[allow(async_fn_in_trait)]
pub trait StreamControl {
    /// What [`StreamControl::lock`] gives: the lock held until it drops.
    type Guard;
    /// The command's lock (stream_lock): held by one command at a time,
    /// from the check of the existing stream to the submission.
    async fn lock(&self) -> Self::Guard;
    /// device_get_binding(): `None` for no ready device of that name,
    /// `Some(true)` for the sensor, `Some(false)` for another device.
    fn device_get_binding(&self, name: &[u8]) -> Option<bool>;
    /// The command's stream runs (sensor_shell_stream_running()): its
    /// handle names a request whose submission is still allocated. The
    /// submission is freed by its completion of an error (the driver's,
    /// or its refusal of the stream) or of its cancellation.
    fn running(&self) -> bool;
    /// "off": rtio_sqe_cancel() of the handle (a stream still running
    /// stops at its next step; nothing for one that has ended), and the
    /// handle cleared.
    fn stop(&mut self);
    /// sensor_stream() of the device with one trigger, its data option and
    /// the command's session (and the number of its terminal) as the
    /// processing context: sets the handle and submits. `Some(result)` when the submission completed at once
    /// (the driver refused it), `None` when the stream runs.
    fn stream(&mut self, sensor: bool, trigger: u32, opt: u32) -> Option<i32>;
}

/// The trigger words cmd_sensor_stream() knows, in its order.
const TRIGGERS: [(&[u8], u32); 12] = [
    (b"double_tap", SENSOR_TRIG_DOUBLE_TAP),
    (b"data_ready", SENSOR_TRIG_DATA_READY),
    (b"delta", SENSOR_TRIG_DELTA),
    (b"freefall", SENSOR_TRIG_FREEFALL),
    (b"motion", SENSOR_TRIG_MOTION),
    (b"near_far", SENSOR_TRIG_NEAR_FAR),
    (b"stationary", SENSOR_TRIG_STATIONARY),
    (b"threshold", SENSOR_TRIG_THRESHOLD),
    (b"fifo_wm", SENSOR_TRIG_FIFO_WATERMARK),
    (b"fifo_full", SENSOR_TRIG_FIFO_FULL),
    (b"tap", SENSOR_TRIG_TAP),
    (b"timer", SENSOR_TRIG_TIMER),
];

/// cmd_sensor_stream(): "<device> off" cancels the stream, "<device> on
/// <trigger> <incl|drop|nop>" starts one, or fails with -EBUSY while one
/// runs (which goes on), under the command's lock (two sessions' "on"
/// would otherwise both find no running stream, and the one the driver
/// refuses would leave its handle and session in place of the running
/// stream's). A refusal of the submission is the
/// processing's "Read failed: %d", printed on this session before the
/// command returns (the C's processing thread has the higher priority).
/// Returns 0, -EBUSY or the parsing's error.
pub async fn cmd_sensor_stream<T: Terminal, H: Copy, C: StreamControl>(
    sh: &mut Shell<T, H>,
    argv: &[&[u8]],
    ctl: &mut C,
) -> i32 {
    let _lock = ctl.lock().await;
    sensor_shell_stream(sh, argv, ctl).await
}

/// The command under its lock (the C's sensor_shell_stream()).
async fn sensor_shell_stream<T: Terminal, H: Copy, C: StreamControl>(
    sh: &mut Shell<T, H>,
    argv: &[&[u8]],
    ctl: &mut C,
) -> i32 {
    let word = |i: usize| argv.get(i).copied().unwrap_or(b"");
    let dev = argv.get(1).and_then(|name| ctl.device_get_binding(name));

    if argv.len() != 5 && argv.len() != 3 {
        print_line(
            sh,
            &[
                Part::S(b"Wrong number of arguments ("),
                Part::D(argv.len() as i64),
                Part::S(b")"),
            ],
        )
        .await;
        return -EINVAL;
    }
    let Some(sensor) = dev else {
        print_line(
            sh,
            &[
                Part::S(b"Device unknown ("),
                Part::S(word(1)),
                Part::S(b")"),
            ],
        )
        .await;
        return -ENODEV;
    };

    if word(2) == b"off" {
        if ctl.running() {
            shell_info!(sh, "Disabling existing stream");
        }
        ctl.stop();
        return 0;
    }
    if word(2) != b"on" {
        print_line(
            sh,
            &[
                Part::S(b"Unknown streaming operation ("),
                Part::S(word(2)),
                Part::S(b")"),
            ],
        )
        .await;
        return -EINVAL;
    }

    // "on" takes a trigger and its operation; three words are "off".
    if argv.len() != 5 {
        print_line(
            sh,
            &[
                Part::S(b"Wrong number of arguments ("),
                Part::D(argv.len() as i64),
                Part::S(b")"),
            ],
        )
        .await;
        return -EINVAL;
    }

    // A running stream goes on; its trigger is not touched.
    if ctl.running() {
        shell_error!(sh, "A stream is already running");
        return -EBUSY;
    }

    let Some(&(_, trigger)) = TRIGGERS.iter().find(|(name, _)| *name == word(3)) else {
        print_line(
            sh,
            &[
                Part::S(b"Invalid trigger ("),
                Part::S(word(3)),
                Part::S(b")"),
            ],
        )
        .await;
        return -EINVAL;
    };
    let opt = match word(4) {
        b"incl" => SENSOR_STREAM_DATA_INCLUDE,
        b"drop" => SENSOR_STREAM_DATA_DROP,
        b"nop" => SENSOR_STREAM_DATA_NOP,
        other => {
            print_line(
                sh,
                &[
                    Part::S(b"Unknown trigger op ("),
                    Part::S(other),
                    Part::S(b")"),
                ],
            )
            .await;
            return -EINVAL;
        }
    };

    shell_print!(sh, "Enabling stream...");
    if let Some(result) = ctl.stream(sensor, trigger, opt) {
        // sensor_shell_processing_callback() of the completion without a
        // buffer.
        if result != -ECANCELED && result < 0 {
            print_line(sh, &[Part::S(b"Read failed: "), Part::D(result as i64)]).await;
        }
    }
    0
}
