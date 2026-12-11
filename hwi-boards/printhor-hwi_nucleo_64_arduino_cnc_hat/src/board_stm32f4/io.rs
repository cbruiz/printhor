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
        // UNAVOIDABLE-PANIC: Pca9685::new only fails on an invalid address, and this one is the fixed
        // base address (0x40, every address pin low): it never fails, and there is no driver to return
        // without it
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

/// ADC for the thermistors (hot-end PC2, bed PC3).
///
/// The F4 ADC (v2) has no one-shot asynchronous read in embassy-stm32 (only continuous,
/// ring-buffered modes): each conversion is started here and awaited on its end of conversion
/// interrupt (`ADC`, lowest priority), so the CPU is free while it converts ((480 + 12) cycles at
/// 25 MHz ~= 20 us). The average of 16 conversions, rounded.
///
/// The reference (VDDA, the full scale) is measured through the internal reference (VREFINT,
/// channel 17, sampled 20 us: at least 10 us) and its factory calibration (VREFIN_CAL, at 3.3 V):
/// `M802` reports the voltages of the board as they are.
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))]
pub mod adc {
    use printhor_hwa_common as hwa;
    use embassy_stm32::adc::AdcChannel;
    use embassy_stm32::interrupt::InterruptExt;
    use embassy_stm32::interrupt::typelevel::Interrupt;

    /// Number of conversions averaged per sample (the F4 ADC has no hardware oversampling)
    const AVERAGED_SAMPLES: u32 = 16;

    /// Long sample time: the thermistor inputs are high impedance (4.7K pull-up + RC), and
    /// VREFINT needs 10 us at least
    const SAMPLE_TIME: embassy_stm32::adc::SampleTime = embassy_stm32::adc::SampleTime::CYCLES480;

    /// VREFIN_CAL: what VREFINT read at 30 ºC with VDDA = 3.3 V (datasheet, "Internal
    /// reference voltage calibration values")
    const VREFINT_CAL_ADDRESS: usize = 0x1FFF_7A2A;
    const VREFINT_CAL_MV: u32 = 3300;

    static END_OF_CONVERSION: hwa::AtomicWaker = hwa::AtomicWaker::new();

    /// The end of conversion interrupt of the ADCs: wakes the task that waits for it
    pub struct EndOfConversion;

    impl embassy_stm32::interrupt::typelevel::Handler<embassy_stm32::interrupt::typelevel::ADC> for EndOfConversion {
        unsafe fn on_interrupt() {
            let r = embassy_stm32::pac::ADC1;
            if r.sr().read().eoc() {
                r.cr1().modify(|w| w.set_eocie(false));
                END_OF_CONVERSION.wake();
            }
        }
    }

    embassy_stm32::bind_interrupts!(struct AdcIrqs {
        ADC => EndOfConversion;
    });

    pub struct AdcWrapper<T>
    where
        T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
    {
        adc: embassy_stm32::adc::Adc<'static, T>,
    }

    impl AdcWrapper<embassy_stm32::peripherals::ADC1> {
        pub fn new(adc_peripheral: embassy_stm32::Peri<'static, embassy_stm32::peripherals::ADC1>) -> Self {
            // The ADC prescaler is derived from PCLK2 to keep the kernel clock in range
            let mut config = embassy_stm32::adc::AdcConfig::default();
            config.resolution = Some(embassy_stm32::adc::Resolution::BITS12);
            let adc = embassy_stm32::adc::Adc::new_with_config(adc_peripheral, config);
            let _ = AdcIrqs;
            embassy_stm32::interrupt::ADC.set_priority(embassy_stm32::interrupt::Priority::P15);
            embassy_stm32::interrupt::typelevel::ADC::unpend();
            unsafe { embassy_stm32::interrupt::typelevel::ADC::enable() };
            Self { adc }
        }

        /// One conversion of `channel` (0 to 18), awaiting its end of conversion interrupt
        async fn convert(channel: u8) -> u16 {
            let r = embassy_stm32::pac::ADC1;
            r.sqr1().modify(|w| w.set_l(0));
            r.sqr3().modify(|w| w.set_sq(0, channel));
            match channel {
                0..=9 => r.smpr2().modify(|w| w.set_smp(usize::from(channel), SAMPLE_TIME)),
                _ => r.smpr1().modify(|w| w.set_smp(usize::from(channel.min(18) - 10), SAMPLE_TIME)),
            }
            r.sr().modify(|w| {
                w.set_eoc(false);
                w.set_ovr(false);
                w.set_strt(false);
            });
            r.cr2().modify(|w| {
                w.set_adon(true);
                w.set_cont(false);
                w.set_dma(false);
                w.set_eocs(embassy_stm32::pac::adc::vals::Eocs::EACH_CONVERSION);
            });
            r.cr1().modify(|w| w.set_eocie(true));
            r.cr2().modify(|w| w.set_swstart(true));
            core::future::poll_fn(|cx| {
                END_OF_CONVERSION.register(cx.waker());
                match r.sr().read().eoc() {
                    // Reading the data clears EOC
                    true => core::task::Poll::Ready(r.dr().read().data()),
                    false => core::task::Poll::Pending,
                }
            })
            .await
        }

        /// The rounded average of [AVERAGED_SAMPLES] conversions of `channel`
        async fn average(channel: u8) -> u16 {
            let mut sum = 0u32;
            for _ in 0..AVERAGED_SAMPLES {
                sum += u32::from(Self::convert(channel).await);
            }
            ((sum + AVERAGED_SAMPLES / 2) / AVERAGED_SAMPLES) as u16
        }
    }

    impl hwa::traits::UnifiedAdc16 for AdcWrapper<embassy_stm32::peripherals::ADC1> {
        type VRefPin = ();
        type SamplePin = embassy_stm32::adc::AnyAdcChannel<'static, embassy_stm32::peripherals::ADC1>;

        fn read_reference_mv(&mut self) -> impl core::future::Future<Output = Result<u16, ()>> {
            async move {
                let channel = AdcChannel::<embassy_stm32::peripherals::ADC1>::degrade_adc(self.adc.enable_vrefint()).get_hw_channel();
                // VREFINT starts up in 10 us
                embassy_time::Timer::after_micros(20).await;
                let calibration = unsafe { core::ptr::read_volatile(VREFINT_CAL_ADDRESS as *const u16) };
                hwa::reference_mv_from_vrefint(calibration, VREFINT_CAL_MV, Self::average(channel).await)
            }
        }

        fn read_adc(&mut self, pin: &mut Self::SamplePin) -> impl core::future::Future<Output = u16> {
            Self::average(pin.get_hw_channel())
        }
    }
}
