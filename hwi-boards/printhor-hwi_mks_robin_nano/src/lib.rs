#![no_std]
#![allow(stable_features)]
extern crate alloc;
// `async-gcode` serves the input streams of the serial ports: without any of them it is not used,
// which cargo would report as an unused dependency
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")))]
use async_gcode as _;

cfg_if::cfg_if! {
    if #[cfg(feature = "mks_robin_nano_v1_2")] {
        mod board_stm32f1;
        use board_stm32f1 as board;
    } else if #[cfg(feature = "mks_robin_nano_v3_1")] {
        mod board_stm32f4;
        use board_stm32f4 as board;
    } else {
        compile_error!("MKS Robin Nano: select the board, `mks_robin_nano_v3_1` or `mks_robin_nano_v1_2`");
    }
}
#[cfg(any(feature = "mks_robin_nano_v1_2", feature = "mks_robin_nano_v3_1"))]
pub use board::Contract;
