//! The Temperature controller task

use crate::{hwa, processing};
use embassy_time::{Duration, Ticker};
#[allow(unused)]
use hwa::math::Real;

/// Temperature control period (ms). Each period every heater is sampled, its safety conditions
/// checked and its PID updated.
const TEMPERATURE_CONTROL_PERIOD_MS: u64 = 500;

/// While autotuning, the temperatures are reported every this many control periods (2 s, as
/// Marlin does)
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
const AUTOTUNE_REPORT_PERIODS: u32 = 4;

// ── The hot-end fan ──────────────────────────────────────────────────────────────────────────
//
// The extra fan (FAN1) is the fan of the hot-end heat sink, as Klipper's `heater_fan` and Marlin's
// `E0_AUTO_FAN`: it keeps the heat break cold, so that the filament only melts in the nozzle (with
// it stopped the heat creeps up and the extruder jams). See [hot_end_fan_power]

/// The hot-end fan runs while the hot-end heats (it has a target) or is at or above this
/// temperature (ºC): Klipper's `heater_temp`, Marlin's `EXTRUDER_AUTO_FAN_TEMPERATURE`
#[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
#[const_env::env_item("HOT_END_FAN_TEMP")]
const HOT_END_FAN_TEMP: f32 = 50.0;

/// The power of the hot-end fan while it runs (%): Klipper's `fan_speed` × 100, Marlin's
/// `EXTRUDER_AUTO_FAN_SPEED` × 100 / 255. Below 100 it starts at full power (Klipper's
/// `kick_start_time`). `M106 P1` can raise it, not lower it
#[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
#[const_env::env_item("HOT_END_FAN_POWER")]
const HOT_END_FAN_POWER: u8 = 100;

#[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
const _: () = assert!(
    HOT_END_FAN_POWER > 0 && HOT_END_FAN_POWER <= 100,
    "HOT_END_FAN_POWER: a power in (0, 100] %"
);

/// The power (%) of the hot-end fan for a control period, as Klipper's `heater_fan`:
///
/// * Full power on a shutdown (a heater fault, `M112`: `SYS_ALARM`), as its `shutdown_speed`: the
///   hot-end is still hot once its heater is off.
/// * `power` while the hot-end heats (`heating`: a target, an autotune) or is at or above `on_temp`
///   (a NaN, a failed sensor, too). The period it starts, at full power (`kick_start_time`: one
///   period instead of Klipper's 0.1 s).
/// * Off otherwise.
///
/// `last`: the power of the previous period
#[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
fn hot_end_fan_power(temp: f32, heating: bool, shutdown: bool, last: u8, on_temp: f32, power: u8) -> u8 {
    if shutdown {
        100
    } else if heating || !(temp < on_temp) {
        if last == 0 { 100 } else { power }
    } else {
        0
    }
}

///
/// # Asynchronous Task Entry Point
///
/// The temperature control task. Every [TEMPERATURE_CONTROL_PERIOD_MS] milliseconds:
///
/// 1. Updates every heater (hot-end, hot-bed and chamber, if enabled): temperature sampling, safety checks
///    and PID control.
/// 2. When a heater reports a fault (thermal runaway, MAXTEMP, MINTEMP, heating failed...), halts
///    the machine (see [processing::GCodeProcessor::emergency_stop]) and reports the error to the
///    hosts with the Marlin format (`Error:...`), which host software recognizes.
/// 3. While `SYS_ALARM` is set (by any source, e.g. `M112`), keeps every heater shut down.
/// 4. Drives the hot-end fan (the extra fan, with `with-fan-extra-1`): see [hot_end_fan_power].
/// 5. Reports the PID autotune (`M303`) as Marlin does: each relay cycle, the temperatures every
///    [AUTOTUNE_REPORT_PERIODS] periods, and the outcome, to the channel that asked for it; its
///    response (`ok`) then completes.
#[embassy_executor::task(pool_size = 1)]
pub async fn task_temperature(processor: processing::GCodeProcessor) {
    hwa::info!("[task_temperature] Started");

    let event_bus = processor.event_bus.clone();
    #[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
    let mut hot_end_fan: u8 = 0;
    let mut ticker = Ticker::every(Duration::from_millis(TEMPERATURE_CONTROL_PERIOD_MS));
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    let mut periods: u32 = 0;

    loop {
        ticker.next().await;
        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        {
            periods = periods.wrapping_add(1);
        }
        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        #[allow(unused_mut)]
        let mut autotune_channel: Option<hwa::CommChannel> = None;

        #[cfg(test)]
        if crate::tasks::task_integration::INTEGRATION_STATUS.signaled() {
            hwa::info!("[task_temperature] Ending gracefully");
            return ();
        }

        #[allow(unused_mut)]
        let mut fault: Option<(&'static str, hwa::controllers::HeaterFault)> = None;

        #[cfg(feature = "with-hot-end")]
        {
            let (f, running) = control_heater(&processor, &processor.hot_end, &event_bus, "").await;
            fault = fault.or(f.map(|f| ("0", f)));
            autotune_channel = autotune_channel.or(running);
        }

        // The hot-ends of the other extruders (Marlin's heater ids 1, 2...)
        #[cfg(all(feature = "with-hot-end", multi_extruder))]
        for (heater, id) in processor.extra_hot_ends.iter().zip(["1", "2", "3", "4", "5", "6", "7"]) {
            let (f, running) = control_heater(&processor, heater, &event_bus, "").await;
            fault = fault.or(f.map(|f| (id, f)));
            autotune_channel = autotune_channel.or(running);
        }

        #[cfg(feature = "with-hot-bed")]
        {
            let (f, running) = control_heater(&processor, &processor.hot_bed, &event_bus, "bed").await;
            fault = fault.or(f.map(|f| ("-1", f)));
            autotune_channel = autotune_channel.or(running);
        }

        // The chamber (Marlin's heater id -2, `DEFAULT_chamberKp`)
        #[cfg(feature = "with-chamber")]
        {
            let (f, running) = control_heater(&processor, &processor.chamber, &event_bus, "chamber").await;
            fault = fault.or(f.map(|f| ("-2", f)));
            autotune_channel = autotune_channel.or(running);
        }

        // The hot-end fan. Its power is the floor of the extra fan: `M106 P1` sets it higher, not
        // lower (see `FAN_EXTRA1_AUTO_POWER`). Applied every period, also over a manual setting
        // that raced with it
        #[cfg(all(feature = "with-hot-end", feature = "with-fan-extra-1"))]
        {
            use core::sync::atomic::Ordering;
            #[allow(unused_mut)]
            let (mut temp, mut heating) = {
                let mut h = processor.hot_end.lock().await;
                (h.get_current_temp(), h.get_target_temp() > 0.0 || h.is_autotuning())
            };
            // With more than one extruder, the hottest hot-end (one fan for all of them)
            #[cfg(multi_extruder)]
            for h in processor.extra_hot_ends.iter() {
                let mut h = h.lock().await;
                temp = temp.max(h.get_current_temp());
                heating |= h.get_target_temp() > 0.0 || h.is_autotuning();
            }
            let shutdown = fault.is_some() || event_bus.has_flags(hwa::EventFlags::SYS_ALARM).await;
            hot_end_fan = hot_end_fan_power(temp, heating, shutdown, hot_end_fan, HOT_END_FAN_TEMP, HOT_END_FAN_POWER);
            processing::FAN_EXTRA1_AUTO_POWER.store(hot_end_fan, Ordering::Relaxed);
            let manual = processing::FAN_EXTRA1_MANUAL_POWER.load(Ordering::Relaxed);
            processor.fan_extra1.lock().await.set_power(manual.max(hot_end_fan));
        }

        // While autotuning, the temperatures (as Marlin, the host gets no response meanwhile)
        #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
        if let Some(channel) = autotune_channel {
            if periods % AUTOTUNE_REPORT_PERIODS == 0 {
                let mut report = processing::LineBuf::<{ processing::M105_CAPACITY }>::new();
                processor.push_temperatures(&mut report).await;
                report.push_str("\n");
                processor.write(channel, report.as_str()).await;
            }
        }

        if let Some((heater_id, f)) = fault {
            // Heap-free: the emergency path must not depend on the heap
            use core::fmt::Write;
            let mut reason = processing::LineBuf::<96>::new();
            let _ = write!(reason, "{}, system stopped! Heater_ID: {}", f.description(), heater_id);
            processor.emergency_stop(reason.as_str()).await;
        } else if event_bus.has_flags(hwa::EventFlags::SYS_ALARM).await {
            processor.shutdown_heaters().await;
        }
    }
}

/// One control period of a heater: samples it, checks its safety and updates its PID (see
/// [hwa::controllers::HeaterController::update]), then reports its autotune (`defaults`: see
/// [report_autotune]). Returns its fault, if any, and the channel of its autotune while it runs.
/// One code for both heaters: compiled once when they are of the same type (most boards)
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
#[inline(never)]
async fn control_heater<HA, HP>(
    processor: &processing::GCodeProcessor,
    heater: &hwa::StaticAsyncController<
        hwa::AsyncStandardStrategy<hwa::types::ControllerMutexType, hwa::controllers::HeaterController<HA, HP>>,
    >,
    event_bus: &hwa::types::EventBus,
    defaults: &str,
) -> (Option<hwa::controllers::HeaterFault>, Option<hwa::CommChannel>)
where
    HA: hwa::AsyncMutexStrategy + 'static,
    HA::Resource: hwa::traits::UnifiedAdc16 + 'static,
    HP: hwa::SyncMutexStrategy + 'static,
    HP::Resource: hwa::traits::Pwm + 'static,
    <HP::Resource as hwa::traits::Pwm>::Channel: Copy,
    <HP::Resource as hwa::traits::Pwm>::Duty: core::fmt::Debug + Copy + Ord + Into<u32> + From<u16> + TryFrom<u32>,
{
    let mut h = heater.lock().await;
    let fault = h.update(event_bus).await;
    let events = h.take_autotune_events();
    let running = h.autotune_channel();
    drop(h);
    if let Some(end) = report_autotune(processor, defaults, events, running).await {
        heater.lock().await.complete_autotune(&end).await;
    }
    (fault, running)
}

/// Reports the autotune events of a heater (see [hwa::controllers::HeaterController::take_autotune_events])
/// as Marlin does, to the channel that asked for it. `defaults` names the heater in the
/// `#define DEFAULT_<defaults>Kp` lines (Marlin: empty for the hot-end, `bed` for the bed).
/// `running` is the channel of the autotune of the heater, while it runs. Returns the end of
/// the autotune, if it ended: its response is to be completed then.
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
async fn report_autotune(
    processor: &processing::GCodeProcessor,
    defaults: &str,
    events: (
        Option<hwa::controllers::AutotuneCycle>,
        Option<hwa::controllers::AutotuneEnd>,
    ),
    running: Option<hwa::CommChannel>,
) -> Option<hwa::controllers::AutotuneEnd> {
    use hwa::controllers::AutotuneOutcome;
    type Line = processing::LineBuf<AUTOTUNE_LINE_CAPACITY>;
    let f = |v: Real| v.to_f64() as f32;
    let (cycle, end) = events;
    let channel = match (&cycle, &end) {
        (_, Some(end)) => end.request.channel,
        (Some(_), None) => running?,
        (None, None) => return None,
    };
    if let Some(cycle) = cycle {
        // ` bias: 92 d: 92 min: 196.56 max: 203.75[ Ku: 51.98 Tu: 22.37]`
        let mut line = Line::new();
        line.push_str(" bias: ");
        line.push_i32(cycle.bias.round().to_i32().unwrap_or(0));
        line.push_str(" d: ");
        line.push_i32(cycle.d.round().to_i32().unwrap_or(0));
        line.push_str(" min: ");
        line.push_fixed2(f(cycle.min));
        line.push_str(" max: ");
        line.push_fixed2(f(cycle.max));
        if let Some(e) = &cycle.estimate {
            line.push_str(" Ku: ");
            line.push_fixed2(f(e.ku));
            line.push_str(" Tu: ");
            line.push_fixed2(f(e.tu));
        }
        line.push_str("\n");
        processor.write(channel, line.as_str()).await;
        if let Some(e) = &cycle.estimate {
            processor.write(channel, cycle.rule.report()).await;
            processor.write(channel, "\n").await;
            processor.write(channel, gains_line(" Kp: ", " Ki: ", " Kd: ", e.kp, e.ki, e.kd).as_str()).await;
        }
    }
    let end = end?;
    match end.outcome {
        AutotuneOutcome::Done { kp, ki, kd, settled } => {
            if !settled {
                processor
                    .write(channel, "echo:PID Autotune: the oscillation did not settle, the result may be inaccurate\n")
                    .await;
            }
            processor
                .write(
                    channel,
                    "PID Autotune finished! Put the last Kp, Ki and Kd constants from below into Configuration.h\n",
                )
                .await;
            for (name, value) in [("Kp ", kp), ("Ki ", ki), ("Kd ", kd)] {
                let mut line = Line::new();
                line.push_str("#define DEFAULT_");
                line.push_str(defaults);
                line.push_str(name);
                line.push_fixed2(f(value));
                line.push_str("\n");
                processor.write(channel, line.as_str()).await;
            }
        }
        AutotuneOutcome::Overshoot => {
            processor.write(channel, "PID Autotune failed! Temperature too high\n").await
        }
        AutotuneOutcome::Timeout => processor.write(channel, "PID Autotune failed! timeout\n").await,
        AutotuneOutcome::NoOscillation => {
            processor.write(channel, "PID Autotune failed! No oscillation\n").await
        }
        AutotuneOutcome::Interrupted => {
            processor.write(channel, "PID Autotune failed! Interrupted\n").await
        }
    }
    Some(end)
}

/// ` Kp: 1.00 Ki: 2.00 Kd: 3.00`
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
fn gains_line(
    p: &str,
    i: &str,
    d: &str,
    kp: Real,
    ki: Real,
    kd: Real,
) -> processing::LineBuf<AUTOTUNE_LINE_CAPACITY> {
    let mut line = processing::LineBuf::<AUTOTUNE_LINE_CAPACITY>::new();
    for (name, value) in [(p, kp), (i, ki), (d, kd)] {
        line.push_str(name);
        line.push_fixed2(value.to_f64() as f32);
    }
    line.push_str("\n");
    line
}

/// The longest autotune report line: ` bias: 255 d: 255 min: <n> max: <n> Ku: <n> Tu: <n>`
/// (10 chars per number at most)
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
const AUTOTUNE_LINE_CAPACITY: usize = 7 + 11 + 4 + 11 + 6 + 10 + 6 + 10 + 5 + 10 + 5 + 10 + 1;

#[cfg(all(test, feature = "with-hot-end", feature = "with-fan-extra-1"))]
mod tests {
    use super::hot_end_fan_power as power;

    /// As Klipper's `heater_fan`: on with a target or hot, at full power on a shutdown
    #[test]
    fn the_hot_end_fan_runs_as_a_heater_fan() {
        // Cold, no target: off
        assert_eq!(power(25.0, false, false, 0, 50.0, 100), 0);
        // A target, still cold: on (Klipper; Marlin waits for the temperature)
        assert_eq!(power(25.0, true, false, 0, 50.0, 100), 100);
        // At the temperature, or above, with no target: on
        assert_eq!(power(50.0, false, false, 100, 50.0, 100), 100);
        assert_eq!(power(180.0, false, false, 100, 50.0, 100), 100);
        // Cooled down below it: off
        assert_eq!(power(49.9, false, false, 100, 50.0, 100), 0);
        // A failed sensor: on
        assert_eq!(power(f32::NAN, false, false, 0, 50.0, 100), 100);
        // A shutdown: full power, even cold
        assert_eq!(power(25.0, false, true, 0, 50.0, 60), 100);
    }

    /// Below full power it starts at full power for one period (Klipper's `kick_start_time`)
    #[test]
    fn the_hot_end_fan_kick_starts() {
        assert_eq!(power(60.0, false, false, 0, 50.0, 60), 100);
        assert_eq!(power(60.0, false, false, 100, 50.0, 60), 60);
        assert_eq!(power(60.0, false, false, 60, 50.0, 60), 60);
    }
}
