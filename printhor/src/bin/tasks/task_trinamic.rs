//! Supervision of the Trinamic drivers (as Klipper does): configures them whenever they can be
//! configured (powered) and are not, and checks them periodically. [EventFlags::TMC_OK] reports
//! that every driver is configured and healthy: the motion (moves and homing) waits for it.
//!
//! Every wait of this task is bounded: it never holds the motion driver for longer than
//! [TMC_OPERATION_TIMEOUT_MS], and never waits for it longer than [TMC_LOCK_TIMEOUT_MS] (e.g.
//! while a homing holds it, the check is just skipped).
//!
//! The health check reads one driver per period (round robin) and, by default, only while the
//! machine is idle ([TMC_CHECK_WHILE_MOVING]): on a bit-banged UART (MKS Robin Nano, 1200 baud)
//! a read takes ~100 ms of a task polling the line every few tens of microseconds, which would
//! compete with the motion planning (and its jitter would corrupt the bits). A short check also
//! keeps short the hold of the motion driver, which the motion start (unpark) and homing need.
use crate::hwa;
use crate::processing;
use embassy_time::{Duration, Timer, with_timeout};
use hwa::{EventFlags, EventStatus};

/// Period of the health check of a driver while the drivers are configured: one driver per
/// period (with 4 drivers, each one is checked every 2 s)
#[const_env::env_item("TMC_CHECK_PERIOD_MS")]
const TMC_CHECK_PERIOD_MS: u64 = 500;

/// Whether the drivers are checked while the machine moves. Off by default: see the module doc
#[const_env::env_item("TMC_CHECK_WHILE_MOVING")]
const TMC_CHECK_WHILE_MOVING: bool = false;

/// The machine is busy (not idle) while any of these is set
const MOTION_BUSY_FLAGS: EventFlags = EventFlags::MOVING.union(EventFlags::HOMING);

/// How long the machine must have been idle, without interruption, before a driver is checked
/// (ms). A job streamed to the machine leaves its motion queue empty for a moment between moves,
/// and a check holds the motion driver (one register read is ~13 ms at 9600 baud, up to its 1 s
/// deadline when the reply is lost): checked in those moments, the motion waited for it and the
/// replies, read while the planner and the stepper were busy, came out garbled (the driver was
/// then given up, and the motion stopped). See [IdleGate]
#[const_env::env_item("TMC_CHECK_IDLE_MS")]
const TMC_CHECK_IDLE_MS: u64 = 2000;

/// Whether the machine is idle: nothing queued nor moving (homing included)
#[inline]
fn is_idle(status: EventFlags) -> bool {
    status.contains(EventFlags::MOV_QUEUE_EMPTY) && !status.intersects(MOTION_BUSY_FLAGS)
}

/// For how long the machine has been idle without interruption, from samples of its status (one
/// per [TMC_IDLE_PERIOD_MS] while the task sleeps, see [sleep_while_configured])
pub(crate) struct IdleGate {
    /// When the current idle run was first seen (ms)
    since_ms: Option<u64>,
}

impl IdleGate {
    pub(crate) const fn new() -> Self {
        Self { since_ms: None }
    }

    /// Records whether the machine is `idle` at `now_ms`. Returns whether it has been idle at every
    /// sample for `min_ms` at least
    #[inline]
    pub(crate) fn sample(&mut self, idle: bool, now_ms: u64, min_ms: u64) -> bool {
        if !idle {
            self.since_ms = None;
            return false;
        }
        let since = *self.since_ms.get_or_insert(now_ms);
        now_ms.saturating_sub(since) >= min_ms
    }
}

/// Period between configuration attempts while a driver can not be configured
#[const_env::env_item("TMC_RETRY_PERIOD_MS")]
const TMC_RETRY_PERIOD_MS: u64 = 1000;

/// Period of the status watch while the drivers are not powered (or in alarm mode)
const TMC_IDLE_PERIOD_MS: u64 = 50;

/// Longest wait for the motion driver (which holds the drivers UART)
const TMC_LOCK_TIMEOUT_MS: u64 = 1000;

/// Longest configuration (or check) of every driver. A driver not answering takes
/// `INIT_ATTEMPTS` read deadlines (1 s) to be given up.
const TMC_OPERATION_TIMEOUT_MS: u64 = 15_000;

/// Longest check of a driver (two register reads at most, each bounded to 1 s)
const TMC_CHECK_TIMEOUT_MS: u64 = 3000;

/// Consecutive checks a driver must not answer before it is considered lost: a single UART
/// failure (noise) must not stop the motion
const TMC_CHECK_MAX_UNANSWERED: u8 = 3;

/// Set when the drivers have to be configured again (power cycle, new settings), so that a
/// configuration in progress (begun before) does not report them configured
static CONFIGURATION_REQUESTED: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// Requests the drivers to be configured again (e.g. `M80`, `M502`). The caller clears
/// [EventFlags::TMC_OK] right after: the task configures them as soon as they are powered.
pub fn request_configuration() {
    CONFIGURATION_REQUESTED.store(true, core::sync::atomic::Ordering::Release);
}

/// The axes whose run current (`M907`, `M501`) has to be written to their drivers
/// ([hwa::CoordSel] bits), by this task: the processor only waits for [CURRENTS_APPLIED], so the
/// state of the UART writes does not weigh on every task that executes G-code
/// (A critical section: the Cortex-M0+ has no atomic read-modify-write)
static CURRENTS_REQUESTED: critical_section::Mutex<core::cell::Cell<u32>> =
    critical_section::Mutex::new(core::cell::Cell::new(0));

/// Adds `bits` to the requested axes (see [CURRENTS_REQUESTED])
fn request_currents(bits: u32) {
    critical_section::with(|cs| {
        let requested = CURRENTS_REQUESTED.borrow(cs);
        requested.set(requested.get() | bits);
    })
}

/// Takes the requested axes (see [CURRENTS_REQUESTED])
fn take_requested_currents() -> u32 {
    critical_section::with(|cs| CURRENTS_REQUESTED.borrow(cs).replace(0))
}

/// Whether some run current is requested (see [CURRENTS_REQUESTED])
fn currents_requested() -> bool {
    critical_section::with(|cs| CURRENTS_REQUESTED.borrow(cs).get() != 0)
}

/// Whether the run currents last requested were written
static CURRENTS_APPLIED: hwa::PersistentState<hwa::AsyncCsMutexType, bool> = hwa::PersistentState::new();

/// Writes the run currents of the configuration to the drivers of `axes` (see
/// `TrinamicController::apply_currents`) and waits for it (bounded). Drivers not configured yet take
/// them with their next configuration (one in progress, begun before, is done again). Returns
/// whether they were written (or will be)
pub async fn apply_currents(event_bus: &hwa::types::EventBus, axes: hwa::CoordSel) -> bool {
    if !event_bus.has_flags(EventFlags::TMC_OK).await {
        request_configuration();
        return true;
    }
    CURRENTS_APPLIED.reset();
    request_currents(u32::from(axes.bits()));
    with_timeout(
        Duration::from_millis(crate::helpers::MOTION_READY_TIMEOUT_MS),
        CURRENTS_APPLIED.wait(),
    )
    .await
    .unwrap_or(false)
}

/// The outcome of an operation on the drivers, bounded by the timeouts
enum Outcome<T> {
    /// Completed
    Done(T),
    /// The motion driver was busy (e.g. homing): not attempted
    Busy,
    /// Took too long
    Timeout,
}

#[embassy_executor::task]
pub async fn task_trinamic(processor: processing::GCodeProcessor) {
    let event_bus = processor.event_bus.clone();
    // Whether a configuration failure has already been reported (once per failure streak)
    let mut failure_reported = false;
    // Consecutive unanswered checks of each driver (index of [TrinamicController::axes])
    let mut unanswered_checks = [0u8; 4];
    // The next driver to check (index of [TrinamicController::axes])
    let mut next_check: usize = 0;
    // The drivers are only checked once the machine has been idle for a while (see [IdleGate])
    let mut idle_gate = IdleGate::new();

    hwa::info!(
        "[task_trinamic] Started (health check: {})",
        if hwa::controllers::TrinamicController::can_read() { "on" } else { "off" }
    );

    // The power supply was switched on at boot (with-ps-on-default-on): the drivers reset while their
    // supply ramps up, so they are configured once it is stable, as after an M80
    #[cfg(all(feature = "with-ps-on", feature = "with-ps-on-default-on"))]
    Timer::after(Duration::from_millis(processing::PSU_POWERUP_DELAY_MS)).await;

    loop {
        let status = event_bus.get_status().await;
        #[cfg(feature = "with-ps-on")]
        let powered = status.contains(EventFlags::ATX_ON);
        #[cfg(not(feature = "with-ps-on"))]
        let powered = true;

        if !powered {
            // The drivers lose their configuration without power
            if status.contains(EventFlags::TMC_OK) {
                hwa::info!("[task_trinamic] Drivers not powered");
                clear_tmc_ok(&processor).await;
            }
            failure_reported = false;
            unanswered_checks = [0; 4];
            Timer::after(Duration::from_millis(TMC_IDLE_PERIOD_MS)).await;
            continue;
        }

        if !status.contains(EventFlags::TMC_OK) {
            unanswered_checks = [0; 4];
            // Not configured in alarm mode (e.g. after a driver fault): M999 first
            if status.contains(EventFlags::SYS_ALARM) {
                Timer::after(Duration::from_millis(TMC_IDLE_PERIOD_MS)).await;
                continue;
            }
            // Requests made from now on are not covered by this configuration
            CONFIGURATION_REQUESTED.store(false, core::sync::atomic::Ordering::Release);
            match configure(&processor).await {
                Outcome::Done(Ok(())) => {
                    // Unless the status changed meanwhile (power off, a new M80/M502 request)
                    if still_powered(&processor).await
                        && !CONFIGURATION_REQUESTED.load(core::sync::atomic::Ordering::Acquire)
                    {
                        hwa::info!("[task_trinamic] Drivers configured");
                        event_bus
                            .publish_event(EventStatus::containing(EventFlags::TMC_OK))
                            .await;
                        if failure_reported {
                            processor.write_all("echo: TMC drivers configured\n").await;
                        }
                        failure_reported = false;
                    }
                }
                Outcome::Done(Err(e)) => {
                    if !failure_reported {
                        report_configuration_failure(&processor, Some(e)).await;
                        failure_reported = true;
                    }
                    Timer::after(Duration::from_millis(TMC_RETRY_PERIOD_MS)).await;
                }
                Outcome::Timeout => {
                    if !failure_reported {
                        report_configuration_failure(&processor, None).await;
                        failure_reported = true;
                    }
                    Timer::after(Duration::from_millis(TMC_RETRY_PERIOD_MS)).await;
                }
                Outcome::Busy => {
                    Timer::after(Duration::from_millis(TMC_IDLE_PERIOD_MS)).await;
                }
            }
            continue;
        }

        // Configured: periodic health check. The status is watched meanwhile: a configuration
        // request (M80, M502), a run current request (M907) or a power off is attended at once
        let slept = sleep_while_configured(&processor, TMC_CHECK_PERIOD_MS, &mut idle_gate).await;
        let requested = take_requested_currents();
        if requested != 0 {
            let axes = hwa::CoordSel::from_bits_truncate(requested as _);
            let applied = match event_bus.has_flags(EventFlags::TMC_OK).await {
                true => match apply(&processor, axes).await {
                    Outcome::Done(result) => result.is_ok(),
                    // The motion driver is busy (homing): tried again in the next period
                    Outcome::Busy => {
                        request_currents(requested);
                        continue;
                    }
                    Outcome::Timeout => false,
                },
                // Unconfigured meanwhile: its configuration takes them
                false => true,
            };
            CURRENTS_APPLIED.signal(applied);
            continue;
        }
        if !slept || !hwa::controllers::TrinamicController::can_read() {
            continue;
        }
        let status = event_bus.get_status().await;
        let idle = idle_gate.sample(
            is_idle(status),
            embassy_time::Instant::now().as_millis(),
            TMC_CHECK_IDLE_MS,
        );
        if !idle && !TMC_CHECK_WHILE_MOVING {
            continue;
        }
        let axes = hwa::controllers::TrinamicController::axes();
        if axes.is_empty() {
            continue;
        }
        let index = next_check % axes.len();
        let axis = axes[index];
        next_check = (index + 1) % axes.len();
        match check(&processor, axis).await {
            Outcome::Done(health) => {
                if !health.fault.is_empty() {
                    // As Klipper: a driver shut down by a fault halts the machine
                    hwa::error!("[task_trinamic] Driver fault: {:?}", health.fault);
                    clear_tmc_ok(&processor).await;
                    processor.write_all("Error:TMC driver fault\n").await;
                    processor.emergency_stop("TMC driver fault").await;
                } else if !health.reset.is_empty() {
                    // The configuration is lost: configured again right away
                    hwa::warn!("[task_trinamic] Driver reset: {:?}. Configuring the drivers again", health.reset);
                    clear_tmc_ok(&processor).await;
                } else if !health.unanswered.is_empty() {
                    if count_unanswered(&mut unanswered_checks, index) {
                        hwa::error!("[task_trinamic] Driver not answering: {:?}", health.unanswered);
                        clear_tmc_ok(&processor).await;
                    }
                } else if let Some(streak) = unanswered_checks.get_mut(index) {
                    *streak = 0;
                }
            }
            Outcome::Timeout => {
                if count_unanswered(&mut unanswered_checks, index) {
                    hwa::error!("[task_trinamic] Driver check timed out: {:?}", axis);
                    clear_tmc_ok(&processor).await;
                }
            }
            // Retried in the next period
            Outcome::Busy => {}
        }
    }
}

/// Counts an unanswered check of the driver at `index`. Returns whether it is considered lost
/// ([TMC_CHECK_MAX_UNANSWERED] in a row)
fn count_unanswered(streaks: &mut [u8; 4], index: usize) -> bool {
    match streaks.get_mut(index) {
        Some(streak) => {
            *streak = streak.saturating_add(1);
            *streak >= TMC_CHECK_MAX_UNANSWERED
        }
        None => false,
    }
}

/// Sleeps `period_ms` while the drivers stay configured and powered, sampling the idleness of the
/// machine into `idle_gate`. Returns whether they did
async fn sleep_while_configured(
    processor: &processing::GCodeProcessor,
    period_ms: u64,
    idle_gate: &mut IdleGate,
) -> bool {
    let deadline = embassy_time::Instant::now() + Duration::from_millis(period_ms);
    while embassy_time::Instant::now() < deadline {
        Timer::after(Duration::from_millis(TMC_IDLE_PERIOD_MS)).await;
        if currents_requested() {
            return true;
        }
        let status = processor.event_bus.get_status().await;
        idle_gate.sample(is_idle(status), embassy_time::Instant::now().as_millis(), TMC_CHECK_IDLE_MS);
        if !status.contains(EventFlags::TMC_OK) || !still_powered(processor).await {
            return false;
        }
    }
    true
}

/// Whether the drivers are (still) powered
async fn still_powered(_processor: &processing::GCodeProcessor) -> bool {
    #[cfg(feature = "with-ps-on")]
    {
        _processor.event_bus.has_flags(EventFlags::ATX_ON).await
    }
    #[cfg(not(feature = "with-ps-on"))]
    {
        true
    }
}

async fn clear_tmc_ok(processor: &processing::GCodeProcessor) {
    processor
        .event_bus
        .publish_event(EventStatus::not_containing(EventFlags::TMC_OK))
        .await;
}

/// Configures every driver, bounded (see [Outcome])
async fn configure(
    processor: &processing::GCodeProcessor,
) -> Outcome<Result<(), hwa::controllers::TrinamicError>> {
    let motion_driver = processor.motion_planner.motion_driver();
    let mut driver = match with_timeout(
        Duration::from_millis(TMC_LOCK_TIMEOUT_MS),
        motion_driver.lock(),
    )
    .await
    {
        Ok(driver) => driver,
        Err(_) => return Outcome::Busy,
    };
    match with_timeout(
        Duration::from_millis(TMC_OPERATION_TIMEOUT_MS),
        driver.trinamic_controller.init(),
    )
    .await
    {
        Ok(result) => Outcome::Done(result),
        Err(_) => Outcome::Timeout,
    }
}

/// Writes the run currents of `axes`, bounded (see [Outcome])
async fn apply(
    processor: &processing::GCodeProcessor,
    axes: hwa::CoordSel,
) -> Outcome<Result<(), hwa::controllers::TrinamicError>> {
    let motion_driver = processor.motion_planner.motion_driver();
    let mut driver = match with_timeout(
        Duration::from_millis(TMC_LOCK_TIMEOUT_MS),
        motion_driver.lock(),
    )
    .await
    {
        Ok(driver) => driver,
        Err(_) => return Outcome::Busy,
    };
    match with_timeout(
        Duration::from_millis(TMC_OPERATION_TIMEOUT_MS),
        driver.trinamic_controller.apply_currents(axes),
    )
    .await
    {
        Ok(result) => Outcome::Done(result),
        Err(_) => Outcome::Timeout,
    }
}

/// Checks the driver of `axis`, bounded (see [Outcome])
async fn check(
    processor: &processing::GCodeProcessor,
    axis: hwa::CoordSel,
) -> Outcome<hwa::controllers::TrinamicHealth> {
    let motion_driver = processor.motion_planner.motion_driver();
    let mut driver = match with_timeout(
        Duration::from_millis(TMC_LOCK_TIMEOUT_MS),
        motion_driver.lock(),
    )
    .await
    {
        Ok(driver) => driver,
        Err(_) => return Outcome::Busy,
    };
    match with_timeout(
        Duration::from_millis(TMC_CHECK_TIMEOUT_MS),
        driver.trinamic_controller.check(axis),
    )
    .await
    {
        Ok(health) => Outcome::Done(health),
        Err(_) => Outcome::Timeout,
    }
}

/// Reports to every channel the drivers that could not be configured (`None`: timed out)
async fn report_configuration_failure(
    processor: &processing::GCodeProcessor,
    error: Option<hwa::controllers::TrinamicError>,
) {
    let mut msg = processing::LineBuf::<64>::new();
    msg.push_str("echo: TMC drivers not configured:");
    match error {
        Some(hwa::controllers::TrinamicError::Unconfigured(axes)) => {
            for axis in hwa::CoordSel::all_axis().iter() {
                if axes.contains(axis) {
                    msg.push_str(" ");
                    msg.push_str(axis.name());
                }
            }
        }
        Some(hwa::controllers::TrinamicError::BadSettings) => msg.push_str(" bad settings"),
        Some(_) => msg.push_str(" UART"),
        None => msg.push_str(" timeout"),
    }
    msg.push_str(". Retrying\n");
    hwa::error!("[task_trinamic] {}", msg.as_str());
    processor.write_all(msg.as_str()).await;
}

#[cfg(test)]
mod idle_gate_tests {
    use super::IdleGate;

    /// Samples every 50 ms (the task polling period) as the given runs of (idle, ms) and returns
    /// at which times (ms) a check would have been allowed
    fn allowed_at(runs: &[(bool, u64)], min_ms: u64) -> Vec<u64> {
        let (mut gate, mut t, mut out) = (IdleGate::new(), 0u64, Vec::new());
        for &(idle, duration) in runs {
            let end = t + duration;
            while t < end {
                t += 50;
                if gate.sample(idle, t, min_ms) {
                    out.push(t);
                }
            }
        }
        out
    }

    #[test]
    fn a_streamed_job_is_never_interrupted_by_a_driver_check() {
        // Regression (MKS Robin Nano, 2026-11-27): the motion queue of a job streamed over USB is
        // empty for a moment now and then (100-300 ms here). A check was started in one of those
        // moments: the motion waited for the driver UART and the replies came out garbled
        let mut job = Vec::new();
        for gap in [100u64, 300, 150, 250, 200, 300, 100] {
            job.push((false, 400));
            job.push((true, gap));
        }
        assert!(allowed_at(&job, 2000).is_empty());
        // Checked whenever it was seen idle (the former behaviour), the job was interrupted
        assert!(!allowed_at(&job, 0).is_empty());
    }

    #[test]
    fn the_drivers_are_checked_once_the_machine_rests() {
        // After the job, once idle for 2 s without interruption
        let allowed = allowed_at(&[(false, 1000), (true, 3000)], 2000);
        assert_eq!(allowed.first(), Some(&3050));
        // Any motion starts the wait again
        let allowed = allowed_at(&[(true, 1500), (false, 50), (true, 2500)], 2000);
        assert_eq!(allowed.first(), Some(&3600));
    }
}
