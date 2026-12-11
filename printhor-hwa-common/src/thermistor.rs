//! This module provides the `ThermistorProperties` struct, which holds essential parameters
//! for calculating the temperature from a thermistor sensor. The parameters include the pull-up resistor value,
//! the thermistor's nominal resistance, and the thermistor's Beta value.
//!
//! # Overview
//!
//! A thermistor is a type of resistor whose resistance varies significantly with temperature.
//! The `ThermistorProperties` struct encapsulates three critical attributes necessary
//! for calculating temperature from a thermistor: the pull-up resistor, the thermistor's
//! nominal resistance, and its Beta constant. These parameters are typically used in
//! temperature calculation formulas such as the Steinhart-Hart equation.
//!
//! # Example
//!
//! ```rust
//! use printhor_hwa_common as hwa;
//! use hwa::ThermistorProperties;
//!
//! // Create a new instance of ThermistorProperties with specific values
//! let thermistor = ThermistorProperties::new(10000.0, 10000.0, 3950.0);
//!
//! println!("Pull-up Resistor: {} Ohms", thermistor.r_pullup);
//! println!("Nominal Resistance: {} Ohms", thermistor.r_nominal);
//! println!("Beta Value: {}", thermistor.beta);
//! ```
//!
//! # Fields
//!
//! * `r_pullup`: The resistance of the pull-up resistor in Ohms. This resistor is part of a voltage divider circuit with the thermistor.
//! * `r_nominal`: The nominal resistance of the thermistor at a specific temperature (usually 25°C) in Ohms.
//! * `beta`: The Beta constant of the thermistor, which is used in the Steinhart-Hart equation or Beta parameterization to calculate the temperature.

/// The `ThermistorProperties` struct holds essential parameters for calculating the temperature
/// from a thermistor sensor, including the pull-up resistor value, the thermistor's nominal
/// resistance, and the thermistor's Beta value.
///
/// # Fields
///
/// * `r_pullup`: The resistance of the pull-up resistor in Ohms. This resistor is part of a
///   voltage divider circuit with the thermistor.
/// * `r_nominal`: The nominal resistance of the thermistor at a specific temperature (usually 25°C)
///   in Ohms.
/// * `beta`: The Beta constant of the thermistor, which is used in the Steinhart-Hart equation or
///   Beta parameterization to calculate the temperature.
pub struct ThermistorProperties {
    // Pull-up resistor in Ohms
    pub r_pullup: f32,
    // The nominal resistance of the thermistor in Ohms at a specific temperature (usually 25°C)
    pub r_nominal: f32,
    // Thermistor Beta value
    pub beta: f32,
}

impl ThermistorProperties {
    pub const fn new(r_pullup: f32, r_nominal: f32, beta: f32) -> Self {
        Self {
            r_pullup,
            r_nominal,
            beta,
        }
    }
}

/// The waker of a conversion that an interrupt completes (the boards whose ADC driver has no
/// asynchronous read of their own)
pub use embassy_sync::waitqueue::AtomicWaker;

/// The ADC reference (VDDA or VREF+, the full scale of a sample) in millivolts, from a sample of
/// the internal reference of the MCU (VREFINT) and its factory calibration: `cal`, the sample it
/// gave with a reference of `cal_mv` (3000 mV on the STM32G0 and L4, 3300 mV on the F4).
///
/// `Err(())` when the calibration or the reading are not plausible (an erased calibration, a
/// reference out of what an MCU runs on): the board then assumes its nominal reference.
pub fn reference_mv_from_vrefint(cal: u16, cal_mv: u32, sample: u16) -> Result<u16, ()> {
    // VREFINT is about 1.21 V: about 1500 (at 3.3 V) to 1650 (at 3.0 V) of 4095
    if !(1000..=2600).contains(&cal) || sample == 0 {
        return Err(());
    }
    let mv = (cal_mv * u32::from(cal) + u32::from(sample) / 2) / u32::from(sample);
    match mv {
        1600..=3700 => Ok(mv as u16),
        _ => Err(()),
    }
}

#[cfg(test)]
mod tests {
    use crate as hwa;
    use hwa::ThermistorProperties;

    #[test]
    fn the_reference_comes_from_the_internal_reference_and_its_calibration() {
        // A G0 calibrated at 3.0 V (VREFINT_CAL 1655) on a 3.273 V supply: VREFINT reads 1517
        assert_eq!(hwa::reference_mv_from_vrefint(1655, 3000, 1517), Ok(3273));
        // An F4 calibrated at 3.3 V, on 3.3 V: the calibration itself
        assert_eq!(hwa::reference_mv_from_vrefint(1500, 3300, 1500), Ok(3300));
        // An erased calibration, no reading, or a reference no MCU runs on
        assert_eq!(hwa::reference_mv_from_vrefint(0xFFFF, 3000, 1517), Err(()));
        assert_eq!(hwa::reference_mv_from_vrefint(0, 3000, 1517), Err(()));
        assert_eq!(hwa::reference_mv_from_vrefint(1655, 3000, 0), Err(()));
        assert_eq!(hwa::reference_mv_from_vrefint(1655, 3000, 100), Err(()));
        assert_eq!(hwa::reference_mv_from_vrefint(1655, 3000, 4095), Err(()));
    }

    #[test]
    fn test_thermistor_properties() {
        let thermistor = ThermistorProperties::new(10000.0, 10000.0, 3950.0);
        log::info!("Pull-up Resistor: {} Ohms", thermistor.r_pullup);
        log::info!("Nominal Resistance: {} Ohms", thermistor.r_nominal);
        log::info!("Beta Value: {}", thermistor.beta);
        assert_eq!(thermistor.r_pullup, 10000.0);
        assert_eq!(thermistor.r_nominal, 10000.0);
        assert_eq!(thermistor.beta, 3950.0);
    }
}
