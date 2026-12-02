#![no_std]
#![allow(stable_features)]
extern crate alloc;

#[cfg(feature = "with-serial-usb")]
pub(crate) mod serial_usb;

cfg_if::cfg_if! {
    if #[cfg(feature = "skr_pico_v1")] {
        mod board_skr_pico;
        use board_skr_pico as board;
    }
    else if #[cfg(feature = "rp-2040")] {
        mod board_rp_2040;
        use board_rp_2040 as board;
    }
    else {
        compile_error!("You didn't specify any board (rp-2040 or skr_pico_v1)");
    }
}

pub use board::Contract;
