// SPDX-License-Identifier: MIT
//! The test's own checks: the C side's error translation, and that the
//! comparison sees a difference (the two sides on different modules).

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

#[test]
fn errno_translation() {
    // The host's values (Linux) to the board's.
    for (host, board) in [
        (-5, Errno::EIO),
        (-110, Errno::ETIMEDOUT),
        (-95, Errno::ENOTSUP),
        (-90, Errno::EMSGSIZE),
        (-71, Errno::EPROTO),
        (-125, Errno::ECANCELED),
        (-114, Errno::EALREADY),
        (-16, Errno::EBUSY),
        (-22, Errno::EINVAL),
        (-19, Errno::ENODEV),
    ] {
        assert_eq!(c_to_board(host), board.neg());
    }
    assert_eq!(c_to_board(0), 0);
    assert_eq!(c_to_board(7), 7);
}

#[test]
fn a_difference_is_seen() {
    let ops = [Op::request(NINA_CMD_GET_MACADDR, &[&[NINA_DUMMY]], 6)];
    let a = Setup::default();
    let b = Setup::new(
        Config::default(),
        Module {
            mac: [9; 6],
            ..Module::default()
        },
    );
    assert_eq!(run_c(&a, &ops), run_rust(&a, &ops));
    assert_ne!(run_c(&a, &ops), run_rust(&b, &ops));
    let slow = Setup::new(
        Config {
            idle_us: 1,
            cmd_ack_us: Some(1),
            ..Config::default()
        },
        Module::default(),
    );
    assert_ne!(run_c(&a, &ops), run_rust(&slow, &ops));
}
