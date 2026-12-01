// Copyright (c) 2018 Diego Sueiro
//
// SPDX-License-Identifier: Apache-2.0
//
//! "sensor" (common/shell/sensor/sensor_shell.c: Zephyr v4.5.0's
//! drivers/sensor/sensor_shell.c with the LSM6DSO's FIFO attributes, and
//! common/compat/sensor_shell_stream.c's "sensor stream", as the FreeRTOS
//! build compiles them), translated: the subcommands "get", "attr_set",
//! "attr_get", "stream" and "trig" with the same argument counts, help
//! texts, output and return codes, and the dynamic subcommands of their
//! Tab completion (the devices, channels, attributes, "on"/"off", the
//! triggers and "incl"/"drop"/"nop"). "info" is configured out
//! (CONFIG_SENSOR_INFO is not set: an entry without a name, which the
//! shell skips). The handlers and the dynamic sets are crates/sensor's;
//! the device is the LSM6DSOX (src/lsm6dso_sensor).
//!
//! "sensor get" reads and prints in the command's task, and returns after
//! the result as the FreeRTOS build's does (which waits up to 2 s for its
//! processing thread). A second "sensor get" while one parses its words
//! gets "Another sensor reading in progress" (the C's mutex); one that
//! comes while another reads waits for it (the C's RTIO work queue runs
//! one read at a time).

use core::sync::atomic::AtomicBool;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use sensor::errno::EBUSY;
use sensor::sensor::SensorChanSpec;
use sensor::sensor_default_rtio::GenericFrame;
use sensor::sensor_shell::{self, GET_MAX_CHANNELS, SensorDevices, sub_sensor};
use sensor::sensor_shell_stream::cmd_sensor_stream;
use shell::{Entry, Subcmds, shell_error};

use super::{Cmd, Sh};
use crate::lsm6dso_sensor::rtio_stream::ShellStream;
use crate::lsm6dso_sensor::{shell_device_filter, shell_device_get_binding};

#[derive(Clone, Copy)]
pub enum Id {
    Get,
    AttrSet,
    AttrGet,
    Stream,
    Trig,
}

/// The sensors of the device sets: the LSM6DSOX while it is ready.
struct Sensors;

impl SensorDevices for Sensors {
    fn filter(idx: usize) -> Option<&'static str> {
        shell_device_filter(idx)
    }
}

/// sub_sensor, with the dynamic sets of crates/sensor.
static SUBCMDS: [Entry<Cmd>; 6] = sub_sensor::<Cmd, Sensors>([
    Cmd::Sensor(Id::Get),
    Cmd::Sensor(Id::AttrSet),
    Cmd::Sensor(Id::AttrGet),
    Cmd::Sensor(Id::Stream),
    Cmd::Sensor(Id::Trig),
]);

pub const SENSOR: Entry<Cmd> =
    Entry::cmd("sensor", Subcmds::Static(&SUBCMDS), "Sensor commands", None);

// The handlers --------------------------------------------------------------------

/// cmd_get_mutex: taken without waiting while "get" parses its words.
static CMD_GET_MUTEX: Mutex<CriticalSectionRawMutex, ()> = Mutex::new(());

/// The single read's frame (the buffer of the C's sensor_read_rtio pool),
/// one read at a time.
static READ: Mutex<CriticalSectionRawMutex, GenericFrame> = Mutex::new(GenericFrame::ZERO);

/// sensor_trigger_devices[0] holds the device.
static TRIGGER_DEVICE: AtomicBool = AtomicBool::new(false);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Get => cmd_get_sensor(sh, argv).await,
        Id::AttrSet => {
            let dev = shell_device_get_binding(argv[1]);
            sensor_shell::cmd_sensor_attr_set(sh, dev, argv).await
        }
        Id::AttrGet => {
            let dev = shell_device_get_binding(argv[1]);
            sensor_shell::cmd_sensor_attr_get(sh, dev, argv).await
        }
        Id::Stream => {
            let mut ctl = ShellStream::new(super::session(sh));
            cmd_sensor_stream(sh, argv, &mut ctl).await
        }
        Id::Trig => {
            let dev = argv.get(1).and_then(|name| shell_device_get_binding(name));
            sensor_shell::cmd_trig_sensor(sh, dev, argv, &TRIGGER_DEVICE).await
        }
    }
}

/// cmd_get_sensor(): the words under the mutex, then the read and its
/// processing.
async fn cmd_get_sensor(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let mut channels = [SensorChanSpec {
        chan_type: 0,
        chan_idx: 0,
    }; GET_MAX_CHANNELS];
    let dev = shell_device_get_binding(argv[1]);
    let count = {
        let Ok(_lock) = CMD_GET_MUTEX.try_lock() else {
            shell_error!(sh, "Another sensor reading in progress");
            return -EBUSY;
        };
        match sensor_shell::get_channels(sh, dev, argv, &mut channels).await {
            Ok(count) => count,
            Err(err) => return err,
        }
    };
    let Some(dev) = dev else {
        return 0;
    };
    let mut frame = READ.lock().await;
    sensor_shell::get_read(sh, dev, &channels[..count], &mut frame).await;
    0
}
