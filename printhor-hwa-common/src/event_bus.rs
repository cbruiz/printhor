//! The state manager controller.
//!
//! This module provides a global asynchronous event bus.
use crate as hwa;
use core::fmt::Formatter;
use core::ops::{BitAnd, BitOr};
use hwa::event_bus_channel::{EventBusChannelController, EventBusSubscriber};
use printhor_hwa_utils::*;

#[const_env::env_item("EVENT_BUS_NUM_SUBSCRIBERS")]
const EVENT_BUS_NUM_SUBSCRIBERS: usize = 6;

pub type EventBusPubSubType<M> =
    embassy_sync::pubsub::PubSubChannel<M, EventFlags, 1, EVENT_BUS_NUM_SUBSCRIBERS, 1>;
/// An immediate publisher: unlike a regular one, it is not counted, so obtaining it never fails
pub type EventBusPublisherType<M> = embassy_sync::pubsub::ImmediatePublisher<
    'static,
    M,
    EventFlags,
    1,
    EVENT_BUS_NUM_SUBSCRIBERS,
    1,
>;
pub type EventBusSubscriberType<'a, M> =
    embassy_sync::pubsub::Subscriber<'a, M, EventFlags, 1, EVENT_BUS_NUM_SUBSCRIBERS, 1>;

//#region "Event Flags"

bitflags::bitflags! {
    /// The state of the system, as published on the event bus: one bit per state, each of its own
    /// (checked at build time). `EventFlags::empty()` stands for no state (no expectation).
    ///
    /// # Examples
    ///
    /// ```rust
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    ///
    /// let mut flags = EventFlags::empty();
    ///
    /// // Set the SYS_READY and ATX_ON flags
    /// flags.insert(EventFlags::SYS_READY | EventFlags::ATX_ON);
    ///
    /// // Check if a specific flag is set
    /// if flags.contains(EventFlags::SYS_READY) {
    ///     // Do something if the system is ready
    /// }
    ///
    /// // Remove a flag
    /// flags.remove(EventFlags::ATX_ON);
    /// ```
    #[derive(Clone, Copy, PartialEq)]
    pub struct EventFlags: u32 {
        /// The temperature of the hot-end (of the first extruder) is within its window
        const HOT_END_TEMP_OK   = 1 << 0;
        /// The temperature of the hot-bed is within its window
        const HOT_BED_TEMP_OK   = 1 << 1;
        /// Dry run (M37): the commands are interpreted, nothing is driven
        const DRY_RUN           = 1 << 2;
        /// The print job ended (its whole file)
        const JOB_COMPLETED     = 1 << 3;
        /// The print job is paused
        const JOB_PAUSED        = 1 << 4;
        /// A print job is running
        const JOB_PRINTING      = 1 << 5;
        /// The queue of moves is full
        const MOV_QUEUE_FULL    = 1 << 6;
        /// The queue of moves is empty
        const MOV_QUEUE_EMPTY   = 1 << 7;
        /// A move is running (cleared between two moves)
        const MOVING            = 1 << 8;
        /// A homing is running
        const HOMING            = 1 << 9;
        /// The TMC drivers are configured and healthy. Set from the start without `with-trinamic`
        /// (see [EventFlags::INITIAL]): the motion waits for it, so it must never be missing
        /// when nobody manages it
        const TMC_OK            = 1 << 10;
        /// The ATX power supply is on
        const ATX_ON            = 1 << 11;
        /// The start-up ended: the tasks run (see [EventFlags::SYS_BOOT_FAILURE] for whether it
        /// failed)
        const SYS_READY         = 1 << 12;
        /// The start-up failed and the firmware cannot recover from it (see [raise_init_failure]):
        /// every command is refused. Never cleared (not by `M999`): only a restart retries it
        const SYS_BOOT_FAILURE  = 1 << 13;
        /// The start-up is running
        const SYS_BOOTING       = 1 << 14;
        /// Alarm mode (`M112`, a fault): halted until `M999`
        const SYS_ALARM         = 1 << 15;
        /// The temperature of the chamber is within its window
        const CHAMBER_TEMP_OK   = 1 << 16;
        /// The temperature of the hot-end of each extra extruder is within its window
        /// (`NUM_EXTRUDERS` > 1): see [EventFlags::hot_end_temp_ok]
        #[cfg(multi_extruder)]
        const HOT_END_1_TEMP_OK = 1 << 17;
        #[cfg(multi_extruder)]
        const HOT_END_2_TEMP_OK = 1 << 18;
        #[cfg(multi_extruder)]
        const HOT_END_3_TEMP_OK = 1 << 19;
        #[cfg(multi_extruder)]
        const HOT_END_4_TEMP_OK = 1 << 20;
        #[cfg(multi_extruder)]
        const HOT_END_5_TEMP_OK = 1 << 21;
        #[cfg(multi_extruder)]
        const HOT_END_6_TEMP_OK = 1 << 22;
        #[cfg(multi_extruder)]
        const HOT_END_7_TEMP_OK = 1 << 23;
    }
}

// Every flag of [EventFlags] has a bit of its own: one bit, not shared with another flag. At build
// time (no cost on the machine)
const _: () = {
    let flags = <EventFlags as bitflags::Flags>::FLAGS;
    let mut seen = 0u32;
    let mut i = 0;
    while i < flags.len() {
        let bits = flags[i].value().bits();
        assert!(bits.is_power_of_two(), "EventFlags: a flag without exactly one bit");
        assert!(seen & bits == 0, "EventFlags: two flags share a bit");
        seen |= bits;
        i += 1;
    }
};

impl EventFlags {
    /// The flag of the temperature of the hot-end of the extruder `index` (0: [EventFlags::HOT_END_TEMP_OK])
    #[cfg(multi_extruder)]
    pub const fn hot_end_temp_ok(index: usize) -> EventFlags {
        match index {
            0 => EventFlags::HOT_END_TEMP_OK,
            i => EventFlags::from_bits_retain(EventFlags::HOT_END_1_TEMP_OK.bits() << (i - 1)),
        }
    }

    /// The status the event bus starts with. Without `with-trinamic` nothing manages the drivers:
    /// [EventFlags::TMC_OK] is set from the start (the motion waits for it). With it, the drivers
    /// task sets it once every driver is configured.
    pub const INITIAL: EventFlags = {
        #[cfg(feature = "with-trinamic")]
        {
            EventFlags::empty()
        }
        #[cfg(not(feature = "with-trinamic"))]
        {
            EventFlags::TMC_OK
        }
    };
}

//#region "Unrecoverable start-up failures"

/// A failure raised (see [raise_init_failure]): a single load to check it, for every command
static INIT_FAILED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// The first failure raised: what could not be set up. `None` until then (zero-initialized: `.bss`)
static INIT_FAILURE: embassy_sync::blocking_mutex::Mutex<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    core::cell::Cell<Option<&'static str>>,
> = embassy_sync::blocking_mutex::Mutex::const_new(
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex::new(),
    core::cell::Cell::new(None),
);

/// Records a failure of the start-up the firmware cannot recover from: something it could not set
/// up (`what`: e.g. "USB task", a task that could not be spawned). It is logged here; the caller
/// goes on without it, as if it were not there. From anywhere, also before the event bus exists
/// (the boards are set up first): once its start-up ends, the firmware publishes it as
/// [EventFlags::SYS_BOOT_FAILURE], alerts the display (`M117`) and refuses every command. The
/// first failure is the one reported. Never panics nor waits
pub fn raise_init_failure(what: &'static str) {
    hwa::error!("Unrecoverable initialization failure: {}", what);
    INIT_FAILURE.lock(|failure| {
        if failure.get().is_none() {
            failure.set(Some(what));
        }
    });
    INIT_FAILED.store(true, core::sync::atomic::Ordering::Release);
}

/// Whether a failure of the start-up was raised (see [raise_init_failure]). A single load
#[inline]
pub fn init_failed() -> bool {
    INIT_FAILED.load(core::sync::atomic::Ordering::Acquire)
}

/// The first failure of the start-up raised (see [raise_init_failure]), if any
pub fn init_failure() -> Option<&'static str> {
    match init_failed() {
        true => INIT_FAILURE.lock(|failure| failure.get()),
        false => None,
    }
}

//#endregion

#[cfg(feature = "with-defmt")]
impl defmt::Format for EventFlags {
    fn format(&self, fmt: defmt::Formatter) {
        let mut first = true;
        for (flag_name, _) in self.iter_names() {
            if !first {
                defmt::write!(fmt, " ");
            } else {
                first = false;
            }
            defmt::write!(fmt, "{}", flag_name)
        }
    }
}

impl core::fmt::Debug for EventFlags {
    fn fmt(&self, fmt: &mut Formatter<'_>) -> core::fmt::Result {
        let mut first = true;
        for (flag_name, _flag_bits) in self.iter_names() {
            if !first {
                core::write!(fmt, " ")?;
            } else {
                first = false;
            }
            core::write!(fmt, "{}", flag_name)?;
        }
        Ok(())
    }
}
//#endregion

//#region "Event Status"

/// Represents the status of an event with associated flags and mask.
///
/// The `EventStatus` structure holds two primary fields:
/// - `flags`: Contains the status of relevant bit values (set or unset) for the bits set in mask.
/// - `mask`: Defines which bits in the `flags` field are relevant for event matching.
#[derive(Clone, Copy)]
pub struct EventStatus {
    /// Contains the status of relevant bit values (set or unset) for the bits set in mask.
    pub flags: EventFlags,
    /// Defines which bits in the `flags` field are relevant for event matching.
    pub mask: EventFlags,
}

impl Default for EventStatus {
    /// No flag set nor relevant ([EventStatus::new])
    fn default() -> Self {
        Self::new()
    }
}

impl EventStatus {
    /// Updates the `flags` and `mask` of the current `EventStatus` by complementing and
    /// bitwise ANDing with the provided `flags` for `flags`, and bitwise ORing with the
    /// provided `flags` for `mask`.
    ///
    /// This method applies a bitwise AND between the current `flags` and the complement of
    /// the provided `flags`, and applies a bitwise OR between the current `mask` and the
    /// provided `flags`. This allows selective modification of the current event state and
    /// its relevance mask.
    ///
    /// # Parameters
    ///
    /// - `flags`: The `EventFlags` value to apply for the updates.
    ///
    /// # Returns
    ///
    /// A new `EventStatus` with updated `flags` and `mask` based on the provided `flags`.
    ///
    /// # Examples
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    /// use hwa::EventStatus;
    ///
    /// // Initial EventStatus with no flags set
    /// let mut event_status = EventStatus::new();
    ///
    /// // EventStatus updated to exclude certain flags and add to the mask
    /// let updated_event_status = event_status.and_not_containing(EventFlags::SYS_BOOTING);
    /// ```
    #[allow(unused)]
    #[inline]
    pub const fn new() -> Self {
        Self {
            flags: EventFlags::empty(),
            mask: EventFlags::empty(),
        }
    }

    /// Returns an `EventStatus` instance with all bits set in the `flags` and `mask` fields.
    ///
    /// This method initializes the `flags` field with the value provided by
    /// the `flags` parameter and sets the `mask` field with the same value.
    /// It essentially creates an `EventStatus` where all bits in `flags` are
    /// considered relevant for event checks.
    ///
    /// # Parameters
    ///
    /// - `flags`: An `EventFlags` value that represents the current state or
    ///   condition of the event, used to initialize both the `flags` and `mask` fields.
    ///
    /// # Returns
    ///
    /// An `EventStatus` instance where `flags` is set to the provided `EventFlags` value
    /// and `mask` is set to the same value, indicating that all bits in `flags` are relevant.
    ///
    /// # Examples
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    /// use hwa::EventStatus;
    ///
    /// // An event containging SYS_BOOTING flag
    /// let event_status = EventStatus::containing(EventFlags::SYS_BOOTING);
    /// ```
    #[inline]
    pub const fn containing(flags: EventFlags) -> Self {
        Self { flags, mask: flags }
    }

    /// Returns an `EventStatus` instance with the complement of the provided `flags` set in the `flags` field
    /// and the original `flags` set in the `mask` field.
    ///
    /// This method initializes the `flags` field with the complement of the value provided by
    /// the `flags` parameter and sets the `mask` field with the original value.
    /// It creates an `EventStatus` where all bits not in the provided `flags` are considered relevant
    /// for event checks.
    ///
    /// # Parameters
    ///
    /// - `flags`: An `EventFlags` value that represents the current state or
    ///   condition of the event, used to initialize the `flags` and `mask` fields.
    ///
    /// # Returns
    ///
    /// An `EventStatus` instance where `flags` is set to the complement of the provided `EventFlags` value
    /// and `mask` is set to the original value, indicating that all bits not in `flags` are relevant.
    ///
    /// # Examples
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    /// use hwa::EventStatus;
    ///
    /// // An event not containing the SYS_BOOTING flag
    /// let event_status = EventStatus::not_containing(EventFlags::SYS_BOOTING);
    /// ```
    #[inline]
    pub const fn not_containing(flags: EventFlags) -> Self {
        Self {
            flags: flags.complement(),
            mask: flags,
        }
    }

    /// Returns a new `EventStatus` instance with the complement of the provided `flags` bitwise AND
    /// with the current `flags` field, and the provided `flags` bitwise OR with the current `mask` field.
    ///
    /// This method computes a new `flags` field by taking the bitwise AND of the current `flags` and the
    /// complement of the provided `flags`. The `mask` field is updated by taking the bitwise OR of the
    /// current `mask` and the provided `flags`.
    ///
    /// # Parameters
    ///
    /// - `flags`: An `EventFlags` value that will be used to update the `flags` and `mask` fields.
    ///
    /// # Returns
    ///
    /// An `EventStatus` instance where the `flags` field is the result of the current `flags` AND the complement
    /// of the provided `EventFlags`, and the `mask` field is the result of the current `mask` OR the provided
    /// `EventFlags`.
    ///
    /// # Examples
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    /// use hwa::EventStatus;
    ///
    /// let current_status = EventStatus::containing(EventFlags::SYS_BOOTING)
    ///     .and_not_containing(EventFlags::SYS_READY);
    /// ```
    #[allow(unused)]
    #[inline]
    pub fn and_containing(&self, flags: EventFlags) -> Self {
        Self {
            flags: self.flags.bitor(flags),
            mask: self.mask.bitor(flags),
        }
    }

    /// Returns a new `EventStatus` instance with the provided `flags` removed from the current `flags` field,
    /// and the provided `flags` bitwise OR with the current `mask` field.
    ///
    /// This method computes a new `flags` field by taking the bitwise AND of the current `flags` and the
    /// complement of the provided `flags`. The `mask` field is updated by taking the bitwise OR of the
    /// current `mask` and the provided `flags`.
    ///
    /// # Parameters
    ///
    /// - `flags`: An `EventFlags` value that represents the current state or condition of the event,
    ///   which will be used to update the `flags` and `mask` fields.
    ///
    /// # Returns
    ///
    /// An `EventStatus` instance where the `flags` field is the result of the current `flags` AND the
    /// complement of the provided `EventFlags`, and the `mask` field is the result of the current `mask` OR
    /// the provided `EventFlags`.
    ///
    /// # Examples
    ///
    /// ```
    /// use printhor_hwa_common as hwa;
    /// use hwa::EventFlags;
    /// use hwa::EventStatus;
    ///
    /// let current_status = EventStatus::containing(EventFlags::SYS_BOOTING)
    ///     .and_not_containing(EventFlags::SYS_READY);
    /// ```
    #[allow(unused)]
    #[inline]
    pub fn and_not_containing(&self, flags: EventFlags) -> Self {
        Self {
            flags: self.flags.bitand(flags.complement()),
            mask: self.mask.bitor(flags),
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature="with-defmt")] {
        impl defmt::Format for EventStatus {
            fn format(&self, fmt: defmt::Formatter) {
                let mut first = true;
                for (flag_name, flag_bits) in self.mask.iter_names() {
                    if !first {
                        defmt::write!(fmt, " & ");
                    }
                    else {
                        first = false;
                    }
                    if self.flags.contains(flag_bits) {
                        defmt::write!(fmt, "{}", flag_name);
                    }
                    else {
                        defmt::write!(fmt, "!{}", flag_name);
                    }
                }
            }
        }
    }
}
impl core::fmt::Debug for EventStatus {
    fn fmt(&self, fmt: &mut Formatter<'_>) -> core::fmt::Result {
        let mut first = true;
        for (flag_name, flag_bits) in self.mask.iter_names() {
            if !first {
                core::write!(fmt, " & ")?;
            } else {
                first = false;
            }
            if self.flags.contains(flag_bits) {
                core::write!(fmt, "{}", flag_name)?;
            } else {
                core::write!(fmt, "!{}", flag_name)?;
            }
        }
        Ok(())
    }
}

//#endregion

//#region "Event Bus"

/// A struct representing a reference to the `Event Bus`.
///
/// The [GenericEventBus] provides various methods to interact with the internal pub-sub channel,
/// including publishing events, getting the current status, checking specific flags,
/// and subscribing to event notifications.
///
/// # Generics
///
/// * `H` is the MutexStrategy (an instance of the trait [AsyncMutexStrategy]) to choose the locking strategy.
/// * `M` is the MutexType (an instance of the trait [hwa::AsyncRawMutex]) of the inner pub-sub mechanism.
///
/// # Examples
///
/// ```rust
/// use printhor_hwa_common as hwa;
///
/// type ChannelControllerMutexType = hwa::AsyncCsMutexType;
/// type PubSubMutexType = hwa::AsyncCsMutexType;
/// type ResourceType = hwa::EventBusChannelController<PubSubMutexType>;
/// type MutexStrategyType = hwa::AsyncStandardStrategy<ChannelControllerMutexType, ResourceType>;
///
/// let _controller = hwa::GenericEventBus::new(
///     hwa::make_static_async_controller!(
///         "EventBus",
///         MutexStrategyType,
///         hwa::EventBusChannelController::new(
///             hwa::make_static_ref!(
///                 "EventBusChannel",
///                 hwa::EventBusPubSubType<PubSubMutexType>,
///                 hwa::EventBusPubSubType::new(),
///             )
///         ),
///     )
/// );
/// ```
///
/// # Fields
///
/// * `instance` - A reference to the controller wrapping the `GenericEventBus`.
pub struct GenericEventBus<H, M>
where
    H: AsyncMutexStrategy<Resource = EventBusChannelController<M>> + 'static,
    M: hwa::AsyncRawMutex + 'static,
{
    channel_controller: StaticAsyncController<H>,
}

impl<H, M> Clone for GenericEventBus<H, M>
where
    H: AsyncMutexStrategy<Resource = EventBusChannelController<M>> + 'static,
    M: hwa::AsyncRawMutex + 'static,
{
    fn clone(&self) -> Self {
        GenericEventBus::new(self.channel_controller.clone())
    }
}

impl<H, M> GenericEventBus<H, M>
where
    H: AsyncMutexStrategy<Resource = EventBusChannelController<M>> + 'static,
    M: hwa::AsyncRawMutex + 'static,
{
    pub const fn new(channel_controller: StaticAsyncController<H>) -> Self {
        Self { channel_controller }
    }

    /// Publishes an event to the event bus asynchronously, updating the status flags if there are changes.
    ///
    /// The method takes an `EventStatus` struct which contains the event flags and a mask. It computes
    /// the incoming bits, identifies changes against the current status, and updates the status flags
    /// accordingly. If there are changes, it publishes the new status immediately using the publisher.
    ///
    /// # Arguments
    ///
    /// * `event` - An `EventStatus` instance containing the event flags and mask.
    ///
    /// # Examples
    ///
    /// Basic usage:
    ///
    /// ```rust
    /// use printhor_hwa_common as hwa;
    /// use hwa::{GenericEventBus, EventFlags, EventStatus};
    ///
    /// // A Holdable mutex requires a Sync MutexType
    /// type ChannelControllerMutexType = hwa::AsyncCsMutexType;
    /// type PubSubMutexType = hwa::AsyncCsMutexType;
    /// type ResourceType = hwa::EventBusChannelController<PubSubMutexType>;
    /// type EventBusMutexStrategyType = hwa::AsyncHoldableStrategy<ChannelControllerMutexType, ResourceType>;
    ///
    /// async fn assumed_initialization(event_bus: GenericEventBus<EventBusMutexStrategyType, PubSubMutexType>) {
    ///     event_bus.publish_event(EventStatus::not_containing(EventFlags::SYS_READY)).await
    /// }
    /// // [...]
    /// async fn event_routine(event_bus: GenericEventBus<EventBusMutexStrategyType, PubSubMutexType>) {
    ///     // Update the event bus notifying that System is NOW ready
    ///     event_bus.publish_event(EventStatus::containing(EventFlags::SYS_READY)).await;
    /// }
    /// ```
    ///
    pub async fn publish_event(&self, event: EventStatus) {
        let mut req = self.channel_controller.lock().await;
        req.publish_event(event);
    }

    pub async fn get_status(&self) -> EventFlags {
        let req = self.channel_controller.lock().await;
        req.get_status()
    }

    /// Checks if the specified flags are set in the current status.
    ///
    /// This method locks the event bus instance, retrieves the current status,
    /// and checks if all bits specified in the `flags` argument are set.
    ///
    /// # Arguments
    ///
    /// * `flags` - An `EventFlags` instance containing the flags to check.
    ///
    /// # Returns
    ///
    /// `true` if all specified flags are set; `false` otherwise.
    ///
    /// # Examples
    ///
    /// Basic usage:
    ///
    /// ```rust
    /// use printhor_hwa_common as hwa;
    /// use hwa::{GenericEventBus, EventFlags, EventStatus};    ///
    ///
    /// type ChannelControllerMutexType = hwa::AsyncNoopMutexType;
    /// type PubSubMutexType = hwa::AsyncNoopMutexType;
    /// type ResourceType = hwa::EventBusChannelController<PubSubMutexType>;
    /// type EventBusMutexStrategyType = hwa::AsyncStandardStrategy<ChannelControllerMutexType, ResourceType>;
    ///
    ///
    /// async fn assumed_initialization(event_bus: GenericEventBus<EventBusMutexStrategyType, PubSubMutexType>) {
    ///     event_bus.publish_event(EventStatus::not_containing(EventFlags::SYS_READY)).await
    /// }
    ///
    /// async fn checking_routine(event_bus: GenericEventBus<EventBusMutexStrategyType, PubSubMutexType>) {
    ///     if event_bus.has_flags(EventFlags::SYS_READY).await {
    ///         // System is ready
    ///         // ...
    ///     }
    ///     else {
    ///         // System is not *CURRENTLY* ready
    ///         // ...
    ///     }
    /// }
    ///
    /// ```
    pub async fn has_flags(&self, flags: EventFlags) -> bool {
        let req = self.channel_controller.lock().await;
        req.get_status().bitand(flags).eq(&flags)
    }

    pub async fn subscriber(&self) -> EventBusSubscriber<'static, M> {
        let mut req = self.channel_controller.lock().await;
        match req.subscriber() {
            Ok(inner) => EventBusSubscriber::new(inner, req.get_status()),
            Err(_) => {
                // A static design limit (one subscriber per task, created at startup). Never
                // panics: the requesting task is parked, and the rest of the system goes on
                hwa::error!(
                    "[EventBus] Too many subscribers (max {}): task parked",
                    EVENT_BUS_NUM_SUBSCRIBERS
                );
                drop(req);
                core::future::pending().await
            }
        }
    }
}

#[cfg(test)]
mod test {

    use crate as hwa;
    use core::future;
    use core::future::Future;
    use hwa::{EventFlags, EventStatus};
    use std::sync::RwLock;
    use std::task::Poll;

    fn init_logging() {
        let env = env_logger::Env::new().default_filter_or("info");
        use std::io::Write;
        let _ = env_logger::builder()
            .parse_env(env)
            .format(|buf, record| writeln!(buf, "{}: {}", record.level(), record.args()))
            .try_init();
    }

    #[test]
    fn test_flags() {
        init_logging();
        let flags = EventFlags::all();
        hwa::info!("all flags: {:?}", flags);
        let event_status = EventStatus::not_containing(EventFlags::SYS_BOOTING);
        hwa::info!("event status: {:?}", event_status);
    }

    type ChannelControllerMutexType = hwa::AsyncCsMutexType;
    type PubSubMutexType = hwa::AsyncCsMutexType;
    type ResourceType = hwa::EventBusChannelController<PubSubMutexType>;
    type MutexStrategyType = hwa::AsyncHoldableStrategy<ChannelControllerMutexType, ResourceType>;

    #[futures_test::test]
    async fn test_manual() {
        use crate as printhor_hwa_utils;

        let controller = hwa::GenericEventBus::new(hwa::make_static_async_controller!(
            "EventBus",
            MutexStrategyType,
            hwa::EventBusChannelController::new(hwa::make_static_ref!(
                "EventBusChannel",
                hwa::EventBusPubSubType<PubSubMutexType>,
                hwa::EventBusPubSubType::new(),
            )),
        ));

        let cloned_controller = controller.clone();

        controller
            .publish_event(EventStatus::containing(EventFlags::SYS_ALARM))
            .await;
        let st1 = controller.get_status().await;
        let st2 = cloned_controller.get_status().await;
        assert_eq!(st1, st2, "State is common across EventBus cloned instance");
    }

    static EVENT_BUS: RwLock<Option<hwa::GenericEventBus<MutexStrategyType, PubSubMutexType>>> =
        RwLock::new(None);

    fn initialize() {
        let env = env_logger::Env::new().default_filter_or("info");
        use std::io::Write;
        let _ = env_logger::builder()
            .parse_env(env)
            .format(|buf, record| writeln!(buf, "{}: {}", record.level(), record.args()))
            .try_init();
        let mut global = EVENT_BUS.write().unwrap();

        if global.is_none() {
            global.replace(hwa::GenericEventBus::new(
                hwa::make_static_async_controller!(
                    "EventBus",
                    MutexStrategyType,
                    hwa::EventBusChannelController::new(hwa::make_static_ref!(
                        "EventBusChannel",
                        hwa::EventBusPubSubType<PubSubMutexType>,
                        hwa::EventBusPubSubType::new(),
                    )),
                ),
            ));
        }
    }

    #[futures_test::test]
    async fn test_event_bus() {
        init_logging();
        initialize();
        // A handle of its own: the lock is not held across the awaits
        let event_bus = EVENT_BUS.read().unwrap().as_ref().unwrap().clone();

        let event_status = EventStatus::new()
            .and_containing(EventFlags::SYS_BOOTING)
            .and_not_containing(EventFlags::SYS_BOOT_FAILURE);
        hwa::debug!("{:?}", event_status);
        hwa::debug!("{:?}", event_status);
        event_bus.publish_event(event_status).await;

        assert!(
            event_bus.has_flags(EventFlags::SYS_BOOTING).await,
            "StateChecks [1]: Initially, flag SYS_BOOTING is set"
        );
        assert!(
            !event_bus.has_flags(EventFlags::SYS_BOOT_FAILURE).await,
            "StateChecks [1]: Initially, flag SYS_BOOT_FAILURE is not set"
        );
        let mut subscriber = event_bus.subscriber().await;

        let the_flags = subscriber.get_status().await;
        assert_eq!(
            the_flags,
            EventFlags::INITIAL | EventFlags::SYS_BOOTING,
            "StateChecks [1]: flag SYS_BOOTING read from a lately created subscriber"
        );

        let the_flags = subscriber.get_status().await;
        assert_eq!(
            the_flags,
            EventFlags::INITIAL | EventFlags::SYS_BOOTING,
            "StateChecks [1]: Again, flag SYS_BOOTING read from a lately created subscriber (idempotence test)"
        );

        future::poll_fn(|cx| {
            {
                let pinned_subscriber_future1 =
                    core::pin::pin!(subscriber.ft_wait_while(EventFlags::SYS_BOOTING));
                let p1 = pinned_subscriber_future1.poll(cx);
                assert_eq!(
                    p1,
                    Poll::Pending,
                    "StateChecks [1]: Subscriber would wait WHILE SYS_BOOTING"
                );
            }

            {
                let pinned_subscriber_future2 =
                    core::pin::pin!(subscriber.ft_wait_until_reset(EventFlags::SYS_BOOTING));
                let p2 = pinned_subscriber_future2.poll(cx);
                assert_eq!(
                    p2,
                    Poll::Pending,
                    "StateChecks [1]: Subscriber would wait UNTIL SYS_BOOTING is reset"
                );
            }
            {
                let pinned_subscriber_future3 =
                    core::pin::pin!(subscriber.ft_wait_until(EventFlags::SYS_READY));
                let p3 = pinned_subscriber_future3.poll(cx);
                assert_eq!(
                    p3,
                    Poll::Pending,
                    "StateChecks [1]: Subscriber would wait UNTIL SYS_READY"
                );
                Poll::Ready(())
            }
        })
        .await;

        future::poll_fn(|cx| {
            let status = EventStatus::not_containing(EventFlags::SYS_BOOTING);
            let mut pinned_subscriber_future = core::pin::pin!(subscriber.ft_wait_for(status));
            let p1 = pinned_subscriber_future.as_mut().poll(cx);
            assert_eq!(
                p1,
                Poll::Pending,
                "StateChecks [1]: Subscriber would wait FOR !SYS_BOOTING"
            );

            {
                let mut pinned_publisher_future = core::pin::pin!(event_bus.publish_event(status));
                let p2 = pinned_publisher_future.as_mut().poll(cx);
                assert_ne!(
                    p2,
                    Poll::Pending,
                    "StateChecks [2]: Publisher allows to publish immediately !SYS_BOOTING"
                );
            }

            let p3 = pinned_subscriber_future.as_mut().poll(cx);
            assert_ne!(
                p3,
                Poll::Pending,
                "StateChecks [3]: Subscriber now does NOT wait FOR !SYS_BOOTING"
            );

            Poll::Ready(())
        })
        .await;
    }
}
