//! TODO: This feature is still in incubation
use crate::hwa;
use hwa::AsyncMutexStrategy;
use hwa::StaticAsyncController;
use hwa::traits::UnifiedAdc16;

/// A controller for managing ADCs.
pub struct GenericAdcController<H>
where
    H: AsyncMutexStrategy + 'static,
    H::Resource: hwa::traits::UnifiedAdc16 + 'static,
{
    adc: StaticAsyncController<H>,
    adc_pin: <H::Resource as UnifiedAdc16>::SamplePin,
    default_sample: u16,
    /// Volts per ADC unit
    v_ratio: f32,
    /// Whether the board measured its reference (else it is the nominal one)
    reference_measured: bool,
}

impl<H> GenericAdcController<H>
where
    H: AsyncMutexStrategy + 'static,
    H::Resource: hwa::traits::UnifiedAdc16 + 'static,
{
    pub fn new(
        adc: StaticAsyncController<H>,
        adc_pin: <H::Resource as UnifiedAdc16>::SamplePin,
        default_sample: u16,
    ) -> Self {
        Self {
            adc,
            adc_pin,
            default_sample,
            v_ratio: 1.0f32,
            reference_measured: false,
        }
    }

    /// Takes the reference of the ADC: measured by the board (once: the supply of the MCU does not
    /// change), or else the nominal one of the contract (`v_ref_default` millivolts for a sample
    /// of `default_sample`)
    pub async fn init(&mut self, v_ref_default: u16) {
        hwa::debug!("Initializing ADC...");
        let measured = self.adc.lock().await.read_reference_mv().await;
        (self.v_ratio, self.reference_measured) = match measured {
            Ok(mv) => (f32::from(mv) / (4095.0f32 * 1000.0f32), true),
            Err(()) => (f32::from(v_ref_default) / (f32::from(self.default_sample) * 1000.0f32), false),
        };
        hwa::info!(
            "ADC Initialized: reference {:?} mV ({}) | v_ratio = {:?} volts/adc_unit",
            self.reference_mv() as u32,
            if self.reference_measured { "measured" } else { "nominal" },
            hwa::math::Real::from_f32(self.v_ratio),
        );
    }

    /// The voltage of a sample, in millivolts
    pub fn millivolts(&self, sample: u16) -> f32 {
        f32::from(sample) * self.v_ratio * 1000.0f32
    }

    /// The reference (the full scale: a sample of 4095), in millivolts
    pub fn reference_mv(&self) -> f32 {
        self.millivolts(4095)
    }

    /// Whether the board measured its reference (else it is the nominal one)
    pub fn reference_measured(&self) -> bool {
        self.reference_measured
    }

    pub async fn read_sample(&mut self) -> u16 {
        let mut adc_mg = self.adc.lock().await;
        adc_mg.read_adc(&mut self.adc_pin).await
    }
}
