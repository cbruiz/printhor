//! The calibration of a thermistor circuit (Verify > Heaters, its ⓘ): the user measures one thing
//! with a multimeter, and this works out the pull-up resistance printhor must use
//! (`HOT_END_THERM_PULL_UP_RESISTANCE`, ...) for its reading to agree with it.
//!
//! printhor reads a thermistor ratiometrically: a pull-up `Rp` from the reference of the ADC (3.3
//! V) to the ADC pin, the thermistor from the pin to ground, so the sample `s` (of 4095) gives
//! `R = Rp · s / (4095 − s)` whatever the reference is. The pull-up is the only part of the circuit
//! to adjust: a measurement that tells the real resistance `R'` of the thermistor gives the pull-up
//! `Rp · R' / R` that reads it.
//!
//! What can be measured ([Measurement]):
//! - the resistance of the thermistor, unplugged, with an ohmmeter right after a reading (the same
//!   temperature): the precise one, it depends on no voltage;
//! - the voltage at the thermistor (the ADC pin), plugged in, with the supply of the pull-up:
//!   `R' = Rp · V / (Vs − V)`. At room temperature the thermistor (about 100 kΩ) is far above the
//!   pull-up (4.7 kΩ): `Vs − V` is about 0.15 V, so every 10 mV of error are about 7 % of resistance
//!   (1.5 °C). Measured with the same multimeter, its gain error cancels out: the supply measured
//!   too is precise; the board's reference instead (the internal one of its MCU, or a nominal 3.3
//!   V) is not;
//! - the supply of the pull-up: only when the board measured the reference of its ADC (STM32G0,
//!   L4, F4: `vref` in `M802`), a pull-up fed from another supply than the ADC's: `R' = Rp · Vpin /
//!   (Vs − Vpin)`, `Vpin` as the board measured it. A coarse check (the multimeter and the internal
//!   reference agree within about 1 %); without a measured reference, the supply changes nothing
//!   (ratiometric).

use crate::verify::Thermistor;

/// What the user measures with the multimeter
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Measurement {
    /// The supply of the pull-up (the 3.3 V of the board), the board powered
    Supply,
    /// The voltage at the thermistor (its ADC pin), plugged in, the board powered
    AdcVoltage,
    /// The resistance of the thermistor, unplugged from the board
    Resistance,
}

/// Why a measurement gives no pull-up
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The reading has no resistance to compare with (open, shorted or not read)
    NoReading,
    /// The firmware does not report the voltages of its ADC (before printhor 0.1.0)
    NoAdcReport,
    /// The board does not measure the reference of its ADC: the supply cannot be compared (nor
    /// does it change the resistance, which is ratiometric)
    Ratiometric,
    /// The measurement cannot be right: zero, negative, or a voltage at or above the supply
    Impossible,
}

/// What to do with the pull-up
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Advice {
    /// Keep the one in use: the difference is within the resistor tolerance (1 %) or within the
    /// accuracy of the measurement
    Keep,
    /// Use the pull-up the measurement gives
    Change,
    /// Far from the one in use (below half or above double): rather a wrong measurement, or a
    /// model (beta, nominal resistance) that is not the thermistor's
    Implausible,
}

/// What a measurement says
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    /// The pull-up in use and the one that reads the measurement (Ω, rounded)
    pub pull_up_now: f64,
    pub pull_up: f64,
    /// The resistance of the thermistor the measurement tells (Ω) and its temperature (°C, with
    /// the model in use), and the temperature printhor reads now
    pub resistance: f64,
    pub celsius: f64,
    pub celsius_now: f64,
    /// The real temperature of what reads 200 °C today, with the pull-up of the measurement (°C)
    pub real_at_200: f64,
    /// The accuracy of the temperature the measurement tells (± °C): a multimeter (0.5 %, or two
    /// readings of the same one) and the reference of the board (1 % measured, 3 % nominal)
    pub uncertainty: f64,
}

impl Calibration {
    /// The relative change of the pull-up (0.05: +5 %)
    pub fn change(&self) -> f64 {
        self.pull_up / self.pull_up_now - 1.0
    }

    pub fn advice(&self) -> Advice {
        if !(0.5..=2.0).contains(&(self.pull_up / self.pull_up_now)) {
            Advice::Implausible
        } else if self.change().abs() < 0.01 || (self.celsius - self.celsius_now).abs() <= self.uncertainty {
            Advice::Keep
        } else {
            Advice::Change
        }
    }
}

/// The temperature (°C) of a resistance with the β model of the thermistor
pub fn celsius(t: &Thermistor, resistance: f64) -> f64 {
    1.0 / ((resistance / t.r25).ln() / t.beta + 1.0 / 298.15) - 273.15
}

/// The resistance (Ω) of the thermistor at a temperature, with its β model
pub fn resistance_at(t: &Thermistor, celsius: f64) -> f64 {
    t.r25 * (t.beta * (1.0 / (celsius + 273.15) - 1.0 / 298.15)).exp()
}

/// The supply the voltages default to (V): the reference of the board (`M802`), else 3.3 V
pub fn board_supply(t: &Thermistor) -> f64 {
    t.reference_mv.map_or(3.3, |mv| mv / 1000.0)
}

/// The pull-up that makes printhor read what was measured: `value` is the voltage (V) of
/// [Measurement::Supply] or [Measurement::AdcVoltage], or the resistance (Ω) of
/// [Measurement::Resistance]. `supply` is the supply of the pull-up measured with the same
/// multimeter for [Measurement::AdcVoltage] (`None`: the board's, less precise)
pub fn calibrate(t: &Thermistor, measurement: Measurement, value: f64, supply: Option<f64>) -> Result<Calibration, Refusal> {
    let read = t.resistance;
    if !(read.is_finite() && read > 0.0 && t.pull_up > 0.0 && t.r25 > 0.0 && t.beta > 0.0) {
        return Err(Refusal::NoReading);
    }
    if !(value.is_finite() && value > 0.0) || supply.is_some_and(|s| !(s.is_finite() && s > 0.0)) {
        return Err(Refusal::Impossible);
    }
    // The resistance a pin voltage gives with a supply (None: impossible)
    let divider = |pin: f64, supply: f64| (pin > 0.0 && pin < supply).then(|| t.pull_up * pin / (supply - pin));
    // The temperature spread of an error of `delta` volts in the gap between the supply and the pin
    let spread = |pin: f64, supply: f64, delta: f64| match (divider(pin - delta, supply), divider(pin + delta, supply)) {
        (Some(low), Some(high)) => (celsius(t, low) - celsius(t, high)).abs() / 2.0,
        // The error reaches the supply: no accuracy at all
        _ => f64::INFINITY,
    };
    let (real, uncertainty) = match measurement {
        Measurement::Resistance => {
            // An ohmmeter: about 1 %
            let spread = (celsius(t, value * 0.99) - celsius(t, value * 1.01)).abs() / 2.0;
            (value, spread)
        }
        Measurement::AdcVoltage => {
            let (vs, delta) = match supply {
                // Two readings of the same multimeter: its gain cancels out, its resolution remains
                Some(vs) => (vs, 0.002),
                None => (board_supply(t), board_supply(t) * if t.reference_measured { 0.01 } else { 0.03 }),
            };
            (divider(value, vs).ok_or(Refusal::Impossible)?, spread(value, vs, delta))
        }
        Measurement::Supply => {
            let pin = t.adc_mv.ok_or(Refusal::NoAdcReport)? / 1000.0;
            if !t.reference_measured {
                return Err(Refusal::Ratiometric);
            }
            (divider(pin, value).ok_or(Refusal::Impossible)?, spread(pin, value, value * 0.01))
        }
    };
    let pull_up = (t.pull_up * real / read).round();
    let at_200 = resistance_at(t, 200.0) * pull_up / t.pull_up;
    Ok(Calibration {
        pull_up_now: t.pull_up,
        pull_up,
        resistance: real,
        celsius: celsius(t, real),
        celsius_now: celsius(t, read),
        real_at_200: celsius(t, at_200),
        uncertainty,
    })
}

/// A number as a multimeter shows it and a user types it: a decimal comma or point, an optional
/// unit (`V`, `Ω`, `ohm`) and an optional `k` (thousands: `4.7k`, `105 kΩ`)
pub fn parse_value(text: &str) -> Option<f64> {
    let text = text.trim().replace(',', ".");
    let lower = text.to_lowercase();
    // `Ω` lowercases to `ω` (the ohm sign `Ω` too)
    let number = lower.trim_end_matches(['v', '\u{3c9}']).trim_end_matches("ohm").trim_end();
    let (number, scale) = match number.strip_suffix('k') {
        Some(n) => (n.trim_end(), 1000.0),
        None => (number, 1.0),
    };
    number.parse::<f64>().ok().filter(|v| v.is_finite()).map(|v| v * scale)
}

/// The build-time parameter of the pull-up of a heater (`T`, `B` or `C` of `M802`)
pub fn pull_up_param(heater: char) -> &'static str {
    match heater {
        'B' => "HOT_BED_THERM_PULL_UP_RESISTANCE",
        'C' => "CHAMBER_THERM_PULL_UP_RESISTANCE",
        _ => "HOT_END_THERM_PULL_UP_RESISTANCE",
    }
}

#[cfg(test)]
mod tests {
    // 3.141 V is the user's measurement, not π
    #![allow(clippy::approx_constant)]
    use super::*;

    /// The user's SKR Mini E3 V3 hot-end: 111945 Ω (22.48 °C) with a 4.7 kΩ pull-up
    fn skr(reference_mv: Option<f64>, measured: bool) -> Thermistor {
        Thermistor {
            heater: 'T',
            resistance: 111945.0,
            celsius: 22.48,
            r25: 100000.0,
            beta: 3950.0,
            pull_up: 4700.0,
            sample: Some(3930.0),
            adc_mv: reference_mv.map(|r| r * 3930.0 / 4095.0),
            reference_mv,
            reference_measured: measured,
        }
    }

    #[test]
    fn the_model_goes_both_ways() {
        let t = skr(None, false);
        assert!((celsius(&t, 100000.0) - 25.0).abs() < 1e-9);
        assert!((celsius(&t, 111945.0) - 22.48).abs() < 0.01);
        assert!((resistance_at(&t, celsius(&t, 6700.0)) - 6700.0).abs() < 1e-6);
    }

    #[test]
    fn the_resistance_unplugged_gives_the_pull_up() {
        let t = skr(None, false);
        let c = calibrate(&t, Measurement::Resistance, 105000.0, None).unwrap();
        // 4700 · 105000 / 111945
        assert_eq!(c.pull_up, 4408.0);
        assert!((c.change() + 0.0621).abs() < 0.001);
        assert!((c.celsius - 23.9).abs() < 0.1 && (c.celsius_now - 22.48).abs() < 0.01);
        assert!(c.uncertainty < 0.3, "an ohmmeter: {}", c.uncertainty);
        assert_eq!(c.advice(), Advice::Change);
        // What reads 200 °C today is hotter: the pull-up was too high
        assert!(c.real_at_200 > 200.0 + 3.0, "{}", c.real_at_200);
        // The same resistance: nothing to change
        assert_eq!(calibrate(&t, Measurement::Resistance, 111500.0, None).unwrap().advice(), Advice::Keep);
        // A tenth of it: not this thermistor, or a wrong measurement
        assert_eq!(calibrate(&t, Measurement::Resistance, 11000.0, None).unwrap().advice(), Advice::Implausible);
    }

    /// The user's case: 3.141 V at the thermistor. With the nominal 3.3 V it would be 92.8 kΩ
    /// (a 3898 Ω pull-up), but the 3.3 V is only nominal: too imprecise to change anything. With
    /// the supply measured too, it says which one it is
    #[test]
    fn the_adc_voltage_needs_a_precise_supply() {
        let nominal = skr(Some(3300.0), false);
        let c = calibrate(&nominal, Measurement::AdcVoltage, 3.141, None).unwrap();
        assert_eq!(c.pull_up, 3898.0);
        assert!(c.uncertainty > 5.0, "a nominal supply: {}", c.uncertainty);
        assert_eq!(c.advice(), Advice::Keep);
        // The supply measured with the same multimeter: 3.300 V, the pull-up is 3898 Ω
        let c = calibrate(&nominal, Measurement::AdcVoltage, 3.141, Some(3.300)).unwrap();
        assert_eq!((c.pull_up, c.advice()), (3898.0, Advice::Change));
        assert!((c.celsius - 26.68).abs() < 0.05 && c.uncertainty < 0.5, "{} ± {}", c.celsius, c.uncertainty);
        // ... 3.273 V: the board is right
        let c = calibrate(&nominal, Measurement::AdcVoltage, 3.141, Some(3.273)).unwrap();
        assert_eq!(c.advice(), Advice::Keep);
        assert!((c.pull_up - 4700.0).abs() < 10.0, "{}", c.pull_up);
        // The reference the board measured (3.273 V) agrees with the voltage too
        let measured = skr(Some(3273.0), true);
        let c = calibrate(&measured, Measurement::AdcVoltage, 3.141, None).unwrap();
        assert_eq!(c.advice(), Advice::Keep);
        // At or above the supply, or nothing measured
        assert_eq!(calibrate(&nominal, Measurement::AdcVoltage, 3.3, None), Err(Refusal::Impossible));
        assert_eq!(calibrate(&nominal, Measurement::AdcVoltage, 3.141, Some(3.0)), Err(Refusal::Impossible));
        assert_eq!(calibrate(&nominal, Measurement::AdcVoltage, 0.0, None), Err(Refusal::Impossible));
    }

    #[test]
    fn the_supply_is_compared_with_the_reference_the_board_measured() {
        let measured = skr(Some(3273.0), true);
        // The same supply: ratiometric, nothing to change
        let c = calibrate(&measured, Measurement::Supply, 3.273, None).unwrap();
        assert_eq!((c.pull_up, c.advice()), (4700.0, Advice::Keep));
        // 20 mV apart: within the accuracy of the multimeter and the internal reference
        assert_eq!(calibrate(&measured, Measurement::Supply, 3.293, None).unwrap().advice(), Advice::Keep);
        // Without a measured reference, or without the voltages of the ADC (an older firmware)
        assert_eq!(calibrate(&skr(Some(3300.0), false), Measurement::Supply, 3.3, None), Err(Refusal::Ratiometric));
        assert_eq!(calibrate(&skr(None, false), Measurement::Supply, 3.3, None), Err(Refusal::NoAdcReport));
        // Below the pin: impossible
        assert_eq!(calibrate(&measured, Measurement::Supply, 3.0, None), Err(Refusal::Impossible));
    }

    #[test]
    fn values_are_read_as_typed() {
        assert_eq!(parse_value("3,141"), Some(3.141));
        assert_eq!(parse_value(" 3.141 V "), Some(3.141));
        assert_eq!(parse_value("105k"), Some(105000.0));
        assert_eq!(parse_value("4,7 k\u{3a9}"), Some(4700.0));
        assert_eq!(parse_value("98765 ohm"), Some(98765.0));
        assert_eq!(parse_value("98765\u{2126}"), Some(98765.0));
        assert_eq!(parse_value(""), None);
        assert_eq!(parse_value("abc"), None);
        assert_eq!(parse_value("inf"), None);
    }

    #[test]
    fn a_failed_reading_gives_nothing() {
        let open = Thermistor { resistance: f64::NAN, ..skr(None, false) };
        assert_eq!(calibrate(&open, Measurement::Resistance, 100000.0, None), Err(Refusal::NoReading));
        assert_eq!(calibrate(&skr(None, false), Measurement::Resistance, -1.0, None), Err(Refusal::Impossible));
        assert_eq!(pull_up_param('T'), "HOT_END_THERM_PULL_UP_RESISTANCE");
        assert_eq!(pull_up_param('B'), "HOT_BED_THERM_PULL_UP_RESISTANCE");
        assert_eq!(pull_up_param('C'), "CHAMBER_THERM_PULL_UP_RESISTANCE");
    }
}
