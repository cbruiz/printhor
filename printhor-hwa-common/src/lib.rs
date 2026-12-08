//! Common Hardware Abstraction types and traits
#![cfg_attr(not(feature = "std"), no_std)]
// `Result<_, ()>` is the convention of the HAL: the failure is logged where it happens and the
// caller (printhor, the boards) only needs to know that it failed
#![allow(clippy::result_unit_err)]
extern crate alloc;
extern crate core;

#[cfg(feature = "with-motion")]
pub mod kinematics;
pub mod math;

pub use printhor_hwa_common_macros::*;
pub use printhor_hwa_utils::*;
use strum::EnumCount;

// `micromath` serves the f32 and f64 backends. With `fixed-point-128-impl` too (it takes precedence,
// and `float-point-f32-impl` is a default feature), it is not used, which cargo would report as an
// unused dependency
#[cfg(all(
    any(
        feature = "fixed-point-128-impl",
        all(feature = "fixed-point-i64-impl", not(feature = "float-point-f64-impl"))
    ),
    any(
        feature = "float-point-f32-impl",
        feature = "float-point-f64-impl",
        feature = "float-point-f32-qfplib-impl"
    )
))]
use micromath as _;
// Likewise `printhor-qfplib`: empty on the host, and unused when a backend that takes precedence over
// `float-point-f32-qfplib-impl` is selected too
#[cfg(feature = "float-point-f32-qfplib-impl")]
use printhor_qfplib as _;
// Likewise the crate of `fixed-point-i64-impl` when a backend that takes precedence is selected too
#[cfg(all(
    feature = "fixed-point-i64-impl",
    any(feature = "fixed-point-128-impl", feature = "float-point-f64-impl")
))]
use fixed as _;

mod event_bus;
pub use event_bus::*;

mod defer_channel;
pub use defer_channel::*;

cfg_if::cfg_if! {
    if #[cfg(feature = "with-motion-broadcast")] {
        mod motion_broadcast;
        pub use motion_broadcast::*;
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2"))] {
        mod async_utils;
        pub use async_utils::*;
    }
}

mod persistent_state;
pub use persistent_state::PersistentState;

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))] {
        mod thermistor;
        pub use thermistor::*;
    }
}

mod contract;
mod event_bus_channel;
/// The step engine: a timer fed by circular DMA plays the step pulses (`isr_plan.md`, Phase 3)
#[cfg(feature = "with-motion")]
pub mod step_engine;
/// The step streams: a stream of step times per motor, on timers that run free
#[cfg(feature = "with-motion")]
pub mod step_streams;
pub mod soft_uart;
pub mod traits;
pub mod uart;
mod yield_now;
pub use yield_now::yield_now;

pub use contract::{HwiContext, HwiContract};

cfg_if::cfg_if! {
    if #[cfg(feature = "with-sd-card")] {
        pub mod sd_card;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-eeprom")] {
        pub mod eeprom;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "sd-card-spi")] {
        pub mod sd_card_spi;
    }
}

// The SD card needs its bus: the one of the board (printhor's `sd-card-uses-spi` or `sd-card-uses-sdio`)
#[cfg(all(feature = "with-sd-card", not(any(feature = "sd-card-spi", feature = "sd-card-sdio"))))]
compile_error!("with-sd-card needs the bus of the SD card of the board: `sd-card-uses-spi` (most boards) or `sd-card-uses-sdio` (MKS Robin Nano V1.2)");

pub use crate::math::CoordSel;
pub use event_bus_channel::*;

/// The extruders of the machine (Incubation beyond one): an E motor each, and a hot-end each with
/// `with-hot-end`, `T<n>` selecting the one that extrudes. A build-time parameter rather than a
/// feature: more than one sets `cfg(multi_extruder)` (see `build.rs`), so that their code is not
/// even compiled with one, the default. At most the drivers and heaters of the board
/// ([HwiContract::MAX_EXTRUDERS]). Only with an E axis.
#[cfg(feature = "with-e-axis")]
#[const_env::env_item("NUM_EXTRUDERS")]
pub const NUM_EXTRUDERS: usize = 1;

#[cfg(feature = "with-e-axis")]
const _: () = assert!(NUM_EXTRUDERS >= 1 && NUM_EXTRUDERS <= 8, "NUM_EXTRUDERS: from 1 to 8 extruders");
#[cfg(all(feature = "with-e-axis", multi_extruder))]
const _: () = assert!(NUM_EXTRUDERS > 1, "NUM_EXTRUDERS: cfg(multi_extruder) without more than one extruder");
#[cfg(all(feature = "with-e-axis", not(multi_extruder)))]
const _: () = assert!(NUM_EXTRUDERS == 1, "NUM_EXTRUDERS: more than one extruder without cfg(multi_extruder)");

/// Represents a logical channel where the request(s) come from
#[derive(strum::EnumCount, Clone, Copy, PartialEq, Debug)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[derive(Default)]
pub enum CommChannel {
    /// Communication through Serial USB
    #[cfg(feature = "with-serial-usb")]
    SerialUsb,
    /// Communication through Serial Port 1
    #[cfg(feature = "with-serial-port-1")]
    SerialPort1,
    /// Communication through Serial Port 2
    #[cfg(feature = "with-serial-port-2")]
    SerialPort2,
    /// This variant is mandatory. Used by integration tests or macro/automation.
    /// It means the source communication channel comes from programmatic and/or internal routines.
    #[default]
    Internal,
    /// This variant is mandatory. Used by SD prints. Output is discarded.
    Sink,
}

impl CommChannel {
    /// The channel named `name`: the value of the `DISPLAY_CHANNEL` (M117) and `HOST_CHANNEL` (M118)
    /// build parameters of the boards. `serial-usb`, `serial-port-1`, `serial-port-2` or `internal`
    /// (no port: only the log). A port not compiled in (its `with-serial-*` feature off) or an
    /// unknown name stops the build
    pub const fn from_name(name: &str) -> CommChannel {
        if const_str_eq(name, "serial-usb") {
            #[cfg(feature = "with-serial-usb")]
            return CommChannel::SerialUsb;
            #[cfg(not(feature = "with-serial-usb"))]
            panic!("channel `serial-usb` (DISPLAY_CHANNEL/HOST_CHANNEL) needs the feature `with-serial-usb`");
        } else if const_str_eq(name, "serial-port-1") {
            #[cfg(feature = "with-serial-port-1")]
            return CommChannel::SerialPort1;
            #[cfg(not(feature = "with-serial-port-1"))]
            panic!("channel `serial-port-1` (DISPLAY_CHANNEL/HOST_CHANNEL) needs the feature `with-serial-port-1`");
        } else if const_str_eq(name, "serial-port-2") {
            #[cfg(feature = "with-serial-port-2")]
            return CommChannel::SerialPort2;
            #[cfg(not(feature = "with-serial-port-2"))]
            panic!("channel `serial-port-2` (DISPLAY_CHANNEL/HOST_CHANNEL) needs the feature `with-serial-port-2`");
        } else if const_str_eq(name, "internal") {
            CommChannel::Internal
        } else {
            panic!("unknown channel (DISPLAY_CHANNEL/HOST_CHANNEL): serial-usb, serial-port-1, serial-port-2 or internal")
        }
    }
}

#[cfg(test)]
mod comm_channel_tests {
    use super::*;

    #[test]
    fn channels_by_name() {
        assert_eq!(CommChannel::from_name("internal"), CommChannel::Internal);
        #[cfg(feature = "with-serial-usb")]
        assert_eq!(CommChannel::from_name("serial-usb"), CommChannel::SerialUsb);
        #[cfg(feature = "with-serial-port-1")]
        assert_eq!(CommChannel::from_name("serial-port-1"), CommChannel::SerialPort1);
        #[cfg(feature = "with-serial-port-2")]
        assert_eq!(CommChannel::from_name("serial-port-2"), CommChannel::SerialPort2);
    }

    #[test]
    fn names_compare_by_bytes() {
        assert!(const_str_eq("serial-usb", "serial-usb"));
        assert!(!const_str_eq("serial-usb", "serial-us"));
        assert!(!const_str_eq("serial-port-1", "serial-port-2"));
        assert!(const_str_eq("", ""));
    }

    #[test]
    #[should_panic(expected = "unknown channel")]
    fn an_unknown_name_stops() {
        let _ = CommChannel::from_name("serial-port-9");
    }

    #[test]
    #[cfg(not(feature = "with-serial-usb"))]
    #[should_panic(expected = "needs the feature `with-serial-usb`")]
    fn a_port_not_compiled_in_stops_usb() {
        let _ = CommChannel::from_name("serial-usb");
    }

    #[test]
    #[cfg(not(feature = "with-serial-port-1"))]
    #[should_panic(expected = "needs the feature `with-serial-port-1`")]
    fn a_port_not_compiled_in_stops_port_1() {
        let _ = CommChannel::from_name("serial-port-1");
    }

    #[test]
    #[cfg(not(feature = "with-serial-port-2"))]
    #[should_panic(expected = "needs the feature `with-serial-port-2`")]
    fn a_port_not_compiled_in_stops_port_2() {
        let _ = CommChannel::from_name("serial-port-2");
    }
}

/// `a == b`, in a const context
const fn const_str_eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-usb")] {
        #[allow(unused)]
        pub const SERIAL_USB_OFFSET: usize = 1;
    }
    else {
        #[allow(unused)]
        pub const SERIAL_USB_OFFSET: usize = 0;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-1")] {
        #[allow(unused)]
        pub const SERIAL_PORT1_OFFSET: usize = SERIAL_USB_OFFSET + 1;
    }
    else {
        #[allow(unused)]
        pub const SERIAL_PORT1_OFFSET: usize = SERIAL_USB_OFFSET;
    }
}
cfg_if::cfg_if! {
    if #[cfg(feature = "with-serial-port-2")] {
        #[allow(unused)]
        pub const SERIAL_PORT2_OFFSET: usize = SERIAL_PORT1_OFFSET + 1;
        #[allow(unused)]
        pub const INTERNAL_PORT_OFFSET: usize = SERIAL_PORT2_OFFSET + 1;
    }
    else {
        #[allow(unused)]
        pub const SERIAL_PORT2_OFFSET: usize = SERIAL_PORT1_OFFSET;
        #[allow(unused)]
        pub const INTERNAL_PORT_OFFSET: usize = SERIAL_PORT2_OFFSET;
    }
}
impl CommChannel {
    ///
    /// Retrieves the communication channel instance associated with the specified index.
    ///
    /// # Arguments
    ///
    /// * `_idx` - An index that corresponds to a specific communication channel.
    ///
    /// # Returns
    ///
    /// Returns a `CommChannel` variant that matches the specified index.
    /// If the index does not correspond to any known communication channel,
    /// `CommChannel::Internal` is returned as a default.
    ///
    /// # Example
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::CommChannel;
    ///
    /// let idx = 0;
    /// let comm_channel = CommChannel::index(idx);
    ///
    /// match comm_channel {
    ///     #[cfg(feature = "with-serial-usb")]
    ///     CommChannel::SerialUsb => println!("Index corresponds to SerialUsb"),
    ///     #[cfg(feature = "with-serial-port-1")]
    ///     CommChannel::SerialPort1 => println!("Index corresponds to SerialPort1"),
    ///     #[cfg(feature = "with-serial-port-2")]
    ///     CommChannel::SerialPort2 => println!("Index corresponds to SerialPort2"),
    ///     CommChannel::Internal => println!("Index does not match any external channel, defaulting to Internal"),
    ///     CommChannel::Sink => println!("Index does not match any external channel, defaulting to Internal"),
    /// }
    /// ```
    ///
    pub const fn index(_idx: usize) -> CommChannel {
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-usb")] {
                if _idx == 0 {
                    return CommChannel::SerialUsb
                }
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-1")] {
                if _idx == SERIAL_USB_OFFSET {
                    return CommChannel::SerialPort1
                }
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature = "with-serial-port-2")] {
                if _idx == SERIAL_PORT1_OFFSET {
                    return CommChannel::SerialPort2
                }
            }
        }
        if _idx == Self::COUNT - 2 {
            CommChannel::Internal
        } else {
            CommChannel::Sink
        }
    }

    /// Retrieves the communication channel based on an index value.
    ///
    /// This method is used to obtain a `CommChannel` variant based on the provided
    /// index value. The index values are mapped to specific communication channels
    /// depending on the features enabled in the build configuration.
    ///
    /// # Arguments
    ///
    /// * `_idx` - An index value representing the communication channel to retrieve.
    ///
    /// # Returns
    ///
    /// This method returns a `CommChannel` variant corresponding to the provided index
    /// value. If the index value does not match any available communication channels,
    /// the `CommChannel::Internal` variant is returned.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use printhor_hwa_common as hwa;
    /// use hwa::CommChannel;
    ///
    /// // Assuming the appropriate feature flags are set:
    /// #[cfg(feature = "with-serial-usb")]
    /// let channel = CommChannel::index(0);
    /// #[cfg(feature = "with-serial-usb")]
    /// assert_eq!(channel, CommChannel::SerialUsb); // Example assuming `with-serial-usb` feature is enabled
    ///
    /// let internal_channel = CommChannel::index(CommChannel::index_of(CommChannel::Internal));
    /// assert_eq!(internal_channel, CommChannel::Internal);
    /// let sink_channel = CommChannel::index(CommChannel::index_of(CommChannel::Sink));
    /// assert_eq!(sink_channel, CommChannel::Sink);
    /// ```
    pub const fn index_of(channel: CommChannel) -> usize {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            CommChannel::SerialUsb => SERIAL_USB_OFFSET - 1,
            #[cfg(feature = "with-serial-port-1")]
            CommChannel::SerialPort1 => SERIAL_PORT1_OFFSET - 1,
            #[cfg(feature = "with-serial-port-2")]
            CommChannel::SerialPort2 => SERIAL_PORT1_OFFSET,
            CommChannel::Internal => Self::COUNT - 2,
            CommChannel::Sink => Self::COUNT - 1,
        }
    }

    /// Provides the number of communication channels available.
    ///
    /// The `count` method is useful to retrieve the total number of
    /// communication channels defined by the `CommChannel` enum.
    /// This count includes all variants of the enum based on the features
    /// enabled in the build configuration.
    ///
    /// # Examples
    ///
    /// ```rust
    /// use printhor_hwa_common as hwa;
    /// use hwa::CommChannel;
    ///
    /// let total_channels = CommChannel::count();
    /// println!("Total number of communication channels: {}", total_channels);
    /// ```
    ///
    /// # Returns
    ///
    /// This method returns a constant `usize` value representing the total
    /// number of communication channels available.
    pub const fn count() -> usize {
        Self::COUNT
    }
}

// A dummy empty structure to model whether a device is not necessary.
// This is zero-cost in memory but useful to maintain a common method signature across boards
#[derive(Default)]
pub struct NoDevice;
impl NoDevice {
    #[allow(unused)]
    pub const fn new() -> Self {
        Self {}
    }
}

/// Covers a device directly imported from HWI
pub struct HwiResource<D> {
    inner: D,
}

impl<D> HwiResource<D> {
    pub const fn new(inner: D) -> Self {
        Self { inner }
    }
}

impl<D> RawHwiResource for HwiResource<D> {
    type Resource = D;

    fn take(self) -> D {
        self.inner
    }
}

impl<D> core::ops::Deref for HwiResource<D> {
    type Target = D;
    fn deref(&self) -> &<Self as core::ops::Deref>::Target {
        &self.inner
    }
}

impl<D> Clone for HwiResource<D>
where
    D: Clone,
{
    fn clone(&self) -> Self {
        HwiResource::new(self.inner.clone())
    }
}

impl<D> Copy for HwiResource<D> where D: Copy {}

#[cfg(test)]
mod test {
    #[allow(unused)]
    use crate as hwa;

    #[test]
    fn setup() {
        let env = env_logger::Env::new().default_filter_or("info");
        use std::io::Write;
        let _ = env_logger::builder()
            .parse_env(env)
            .format(|buf, record| writeln!(buf, "{}: {}", record.level(), record.args()))
            .try_init();

        cfg_if::cfg_if! {
            if #[cfg(feature="fixed-point-128-impl")]  {
                hwa::info!("Using fixed point 128bits precision");
            }
            else if #[cfg(feature = "float-point-f64-impl")] {
                hwa::info!("Using floating point f64 precision");
            }
            else if #[cfg(feature = "fixed-point-i64-impl")] {
                hwa::info!("Using fixed point 64bits (Q31.32) precision");
            }
            else {
                // Assuming #[cfg(feature = "float-point-f32-impl")]
                hwa::info!("Using floating point f32 precision");
            }

        }
    }

    #[cfg(all(
        feature = "with-serial-usb",
        feature = "with-serial-port-1",
        feature = "with-serial-port-2"
    ))]
    #[test]
    fn test_some_objects() {
        let _nd = hwa::NoDevice::new();
        let ch1 = hwa::CoordSel::X;
        hwa::debug!("{:?}", ch1);
        let mut ch2 = ch1;
        assert_eq!(ch1, ch2);
        let ch3 = ch2;
        assert_eq!(ch2, ch3);
        ch2.set(hwa::CoordSel::Y, true);
        hwa::debug!("{:?}", ch2);
        assert_ne!(ch2, ch3);

        assert_eq!(hwa::CommChannel::count(), 5);

        let c0 = hwa::CommChannel::SerialUsb;
        let c1 = hwa::CommChannel::SerialPort1;
        let c2 = hwa::CommChannel::SerialPort2;
        let c3 = hwa::CommChannel::Internal;

        assert_eq!(c0, hwa::CommChannel::index(0));
        assert_eq!(c1, hwa::CommChannel::index(1));
        assert_eq!(c2, hwa::CommChannel::index(2));
        assert_eq!(c3, hwa::CommChannel::index(3));

        assert_eq!(0, hwa::CommChannel::index_of(c0));
        assert_eq!(1, hwa::CommChannel::index_of(c1));
        assert_eq!(2, hwa::CommChannel::index_of(c2));
        assert_eq!(3, hwa::CommChannel::index_of(c3));
    }
}
