#![no_std]
extern crate alloc;
// `async-gcode` serves the input streams of the serial ports: without any of them it is not used,
// which cargo would report as an unused dependency
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")))]
use async_gcode as _;

cfg_if::cfg_if! {
    if #[cfg(feature="nucleo64-f410rb")] {
        mod board_stm32f4;
        pub use board_stm32f4::Contract;
    }
    else if #[cfg(feature="nucleo64-l476rg")] {
        mod board_stm32l4;
        pub use board_stm32l4::Contract;
    }
}
