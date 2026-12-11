#[cfg(any(feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber"))]
mod mocked_adc;

pub(crate) mod mocked_pin;
#[cfg(any(feature = "with-probe", feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber", feature = "with-fan-layer", feature = "with-laser-or-spindle", feature = "with-fan-extra-1"))]
mod mocked_pwm;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        mod mocked_uart_unix_socket;
        pub use mocked_uart_unix_socket::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        mod mocked_uart;
        pub use mocked_uart::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        mod mocked_uart_sink;
        pub use mocked_uart_sink::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-spi")] {
        mod mocked_spi;
        #[allow(unused)]
        pub use mocked_spi::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-i2c")] {
        mod mocked_i2c;
        pub use mocked_i2c::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        mod mocked_sd_card;
        pub use mocked_sd_card::{MockedSDCardBlockDevice, sd_card_set_inserted};
    }
}

#[cfg(feature = "with-trinamic")]
mod mocked_trinamic;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        mod mocked_eeprom;
        pub use mocked_eeprom::MockedEeprom;
    }
}

mod mocked_wdt;

#[allow(unused)]
pub use mocked_pin::*;

pub use mocked_wdt::*;



#[cfg(feature = "with-spi")]
pub use mocked_spi::*;

#[cfg(feature = "with-trinamic")]
pub use mocked_trinamic::*;

#[cfg(any(feature = "with-probe", feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber", feature = "with-fan-layer", feature = "with-laser-or-spindle", feature = "with-fan-extra-1"))]
pub use mocked_pwm::*;

#[cfg(any(feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber"))]
pub use mocked_adc::*;