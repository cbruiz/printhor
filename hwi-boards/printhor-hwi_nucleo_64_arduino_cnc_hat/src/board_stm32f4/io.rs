//! IO device wrappers for nucleo64-F410RB (STM32F410RB)
#[allow(unused)]
use printhor_hwa_common as hwa;
#[allow(unused)]
use hwa::math;
#[cfg(feature = "with-serial-usb")]
compile_error!("Not supported");

#[cfg(feature = "with-serial-port-1")]
pub(crate) mod serial_port_1 {
    #[allow(unused)]
    use embedded_io_async::{BufRead, Read};
    use printhor_hwa_common as hwa;
    #[allow(unused)]
    use hwa::HwiContract;

    pub struct SerialPort1RxInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialPort1RxInputStream {
        pub fn new(receiver: embassy_stm32::usart::RingBufferedUartRx<'static>) -> Self {

            Self {
                receiver
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort1RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {

            let mut buff: [u8; 1] = [0; 1];

            match self.receiver.read_exact(&mut buff[..]).await {
                Ok(_r) => {
                    Some(Ok(buff[0]))
                },
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {

        }
    }
}

#[cfg(feature = "with-serial-port-2")]
#[cfg(feature = "with-serial-port-2")]
pub mod serial_port_2 {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;

    pub struct SerialPort2RxInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialPort2RxInputStream {
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {
            type BufferType = [u8; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE];

            hwa::info!("Creating ring_buffered uart");

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "UartPort1RXRingBuff",
                    BufferType,
                    [0; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE]
                )),
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort2RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            use embedded_io_async::Read;

            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read_exact(&mut buff).await {
                Ok(_r) => Some(Ok(buff[0])),
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {
            //TODO
        }
    }
}

#[cfg(feature = "with-i2c")]
pub struct MotionI2c {
    pwm: pwm_pca9685::Pca9685<embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::Master>>,
    state: [pwm_pca9685::ChannelOnOffControl; 16],
}

#[cfg(feature = "with-i2c")]
impl MotionI2c {
    pub async fn new(pwm: embassy_stm32::i2c::I2c<'static, embassy_stm32::mode::Async, embassy_stm32::i2c::Master>) -> Self {

        let address = pwm_pca9685::Address::from((false, false, false, false, false, false));
        let pwm = pwm_pca9685::Pca9685::new(pwm, address).unwrap();

        // For PCA9685 with internal RC resonator (innacurate), according to specs,
        // PRESCALE can be computed as:
        //  PRESCALE = (25_000_000f32 - (25.0f32 * 4096.0f32)) / (50.0f32 * 4096.0f32);
        // Ideally PRESCALE IS 121.57031250, so 121 rounding
        // However, measuring with oscilloscope, prescale=126 shows a constant 20.07ms period
        const PRESCALE:u8 = 126;
        hwa::info!("[MotionI2c] I2C Prescale: {}", PRESCALE);

        let mut instance = Self {
            pwm,
            state: [pwm_pca9685::ChannelOnOffControl{
                on: 0,
                off: 0,
                full_on: false,
                full_off: false,
            }; 16],
        };
        for _servo in hwa::math::CoordSel::all_axis().iter() {
            instance.set_angle(_servo, &math::ZERO);
        }
        let cmd_timeout = embassy_time::Duration::from_millis(10);

        let got_timeout =
            if embassy_time::with_timeout(cmd_timeout, instance.pwm.disable()).await.is_err() {
                true
            }
            else {
                if embassy_time::with_timeout(cmd_timeout, instance.pwm.set_prescale(PRESCALE)).await.is_err() {
                    true
                }
                else {
                    if embassy_time::with_timeout(cmd_timeout, instance.pwm.enable()).await.is_err() {
                        true
                    }
                    else {
                        if embassy_time::with_timeout(cmd_timeout, instance.apply()).await.is_err() {
                            true
                        }
                        else {
                            false
                        }
                    }
                }
            };
        if got_timeout {
            hwa::warn!("[MotionI2c] Timeout initializing I2C");
        }
        instance
    }

    pub fn set_angle(&mut self, axis: hwa::math::CoordSel, angle: &hwa::math::Real) -> bool {
        //Theoretically, should be:
        // cnt_min (1ms := -90º) = (4096 / 20) + 0.5 - 1 = 204.3
        // cnt_max (2ms := +90º) = 2 * (4095) / 20 + 0.5 -1 = 409.0
        // but your mileage may vary, because (100, ..., 300, .. 500) is the best accuracy result
        // with some analog servos (tested with TowerPro SG90 and brand-less MG90S)
        const PULSE_CENTER: hwa::math::Real = hwa::make_real!(309.0);
        const CNT_BY_ANGLE: hwa::math::Real = hwa::make_real!(2.1944444444);
        // Saturating: an out of range or NaN angle never panics (NaN is 0, then clamped)
        let pwm = (((*angle) * CNT_BY_ANGLE) + PULSE_CENTER).round().int()
            .clamp(110, 500) as u16;
        let index = axis.index();
        if index < 16 {
            #[cfg(feature = "debug-motion-broadcast")]
            hwa::info!("[MotionI2c] set PWM [{:?}] [{:?}] = {:?} -> {:?}", angle, index, self.state[index].off, pwm );
            if self.state[index].off != pwm {
                self.state[index].off = pwm;
                true
            }
            else {
                false
            }
        }
        else {
            false
        }
    }

    pub async fn apply(&mut self) {
        let _ = self.pwm.set_all_channels(&self.state).await;
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-coolant")] {
        /// On/off output with the PWM interface: the coolant enable of the CNC shield (A3: PB0, a
        /// digital input of the shield). Any duty greater than zero turns the output on
        pub struct OnOffPwm {
            pin: embassy_stm32::gpio::Output<'static>,
            duty: u32,
            enabled: bool,
        }

        impl OnOffPwm {
            pub fn new(pin: embassy_stm32::gpio::Output<'static>) -> Self {
                Self { pin, duty: 0, enabled: false }
            }

            fn apply(&mut self) {
                if self.enabled && self.duty > 0 {
                    self.pin.set_high();
                } else {
                    self.pin.set_low();
                }
            }
        }

        impl printhor_hwa_common::traits::Pwm for OnOffPwm {
            type Channel = ();
            type Time = u32;
            type Duty = u32;

            fn disable(&mut self, _channel: Self::Channel) {
                self.enabled = false;
                self.apply();
            }

            fn enable(&mut self, _channel: Self::Channel) {
                self.enabled = true;
                self.apply();
            }

            fn get_period(&self) -> Self::Time {
                0
            }

            fn get_duty(&self, _channel: Self::Channel) -> Self::Duty {
                self.duty
            }

            fn get_max_duty(&self) -> Self::Duty {
                100
            }

            fn set_duty(&mut self, _channel: Self::Channel, duty: Self::Duty) {
                self.duty = duty.min(100);
                self.apply();
            }

            fn set_period<P>(&mut self, _period: P)
            where
                P: Into<Self::Time>,
            {
            }
        }
    }
}

/// ADC for the thermistors. The ADC of the F4 (v2) has no asynchronous DMA read in embassy: blocking
/// conversions (a few microseconds each), averaged, yielding between them so the other tasks run
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
pub mod adc {
    use printhor_hwa_common as hwa;

    /// Number of conversions averaged per sample (the F4 ADC has no hardware oversampling)
    const AVERAGED_SAMPLES: u32 = 8;

    pub struct AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
    {
        adc: embassy_stm32::adc::Adc<'static, T>,
    }

    impl<T> AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
    {
        pub fn new(adc_peripheral: embassy_stm32::Peri<'static, T>) -> Self {
            let mut config = embassy_stm32::adc::AdcConfig::default();
            config.resolution = Some(embassy_stm32::adc::Resolution::BITS12);
            Self {
                adc: embassy_stm32::adc::Adc::new_with_config(adc_peripheral, config),
            }
        }
    }

    impl<T> hwa::traits::UnifiedAdc16 for AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
    {
        type VRefPin = ();
        type SamplePin = embassy_stm32::adc::AnyAdcChannel<'static, T>;

        fn read_adc(&mut self, pin: &mut Self::SamplePin) -> impl core::future::Future<Output = u16> {
            async move {
                // Long sample time: the thermistor inputs are high impedance (4.7K pull-up + RC)
                let mut sum = 0u32;
                for _ in 0..AVERAGED_SAMPLES {
                    sum += self.adc.blocking_read(pin, embassy_stm32::adc::SampleTime::CYCLES480) as u32;
                    hwa::yield_now().await;
                }
                (sum / AVERAGED_SAMPLES) as u16
            }
        }
    }
}
