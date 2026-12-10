//! IO wrappers for SKR Mini E3 V3 (STM32G0B1RE)
#[allow(unused)]
use printhor_hwa_common as hwa;
#[cfg(feature = "with-serial-usb")]
pub(crate) mod serial_usb {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;
    use super::super::device::SerialUsbDriver;

    pub type SerialUsbDeviceSender = embassy_usb::class::cdc_acm::Sender<'static, SerialUsbDriver>;
    pub type SerialUsbDeviceReceiver = embassy_usb::class::cdc_acm::Receiver<'static, SerialUsbDriver>;

    pub struct SerialUsbDevice {
        pub builder: Option<embassy_usb::Builder<'static, SerialUsbDriver>>,
        pub sender: SerialUsbDeviceSender,
        pub receiver: SerialUsbDeviceReceiver,
    }

    #[embassy_executor::task(pool_size = 1)]
    pub async fn usb_task(mut usb: embassy_usb::UsbDevice<'static, SerialUsbDriver>) -> ! {
        hwa::debug!("Running usb task...");
        usb.run().await;
    }

    impl SerialUsbDevice {
        pub fn new(driver: SerialUsbDriver) -> Self {
            let mut config = embassy_usb::Config::new(0xc0de, 0xcafe);
            config.manufacturer = Some("Printhor");
            config.product = Some("Printhor USBSerial");
            config.serial_number = Some("printhor0");

            config.device_class = 0xEF;
            config.device_sub_class = 0x02;
            config.device_protocol = 0x01;
            config.composite_with_iads = true;
            type UsbConfigDescriptorType = [u8; 256];
            let config_descriptor = hwa::make_static_ref!(
                "UsbConfigDescriptor",
                UsbConfigDescriptorType,
                [0; 256]
            );
            type UsbBOSDescriptorType = [u8; 256];
            let bos_descriptor = hwa::make_static_ref!(
                "UsbBOSDescriptor",
                UsbBOSDescriptorType,
                [0; 256]
            );
            type UsbMSOSDescriptorType = [u8; 256];
            let m_sos_descriptor = hwa::make_static_ref!(
                "UsbMSOSDescriptor",
                UsbMSOSDescriptorType,
                [0; 256]
            );
            type UsbControlBuffType = [u8; 64];
            let control_buf = hwa::make_static_ref!(
                "UsbMSOSDescriptor",
                UsbControlBuffType,
                [0; 64]
            );

            let state = hwa::make_static_ref!(
                "UsbCDCACMState",
                embassy_usb::class::cdc_acm::State,
                embassy_usb::class::cdc_acm::State::new(),
            );

            let mut builder = embassy_usb::Builder::new(
                driver,
                config,
                config_descriptor,
                bos_descriptor,
                m_sos_descriptor,
                control_buf,
            );

            // Create classes on the builder.
            let class = embassy_usb::class::cdc_acm::CdcAcmClass::new(&mut builder, state, 64);

            let (sender, receiver) = class.split();

            Self {
                builder: Some(builder),
                sender,
                receiver,
            }
        }

        pub fn spawn(&mut self, spawner: embassy_executor::Spawner) {
            self.builder
                .take()
                // The builder is taken: the task is spawned once (its pool is never busy). Should it
                // be, an unrecoverable failure of the start-up: the port stays silent
                .map(|builder| match usb_task(builder.build()) {
                    Ok(token) => spawner.spawn(token),
                    Err(_) => hwa::raise_init_failure("USB task"),
                });
        }

        pub fn split(self) -> (SerialUsbDeviceReceiver, SerialUsbDeviceSender) {
            (self.receiver, self.sender)
        }
    }

    pub struct SerialUsbRxInputStream {
        receiver: embassy_usb::class::cdc_acm::Receiver<'static, super::super::device::SerialUsbDriver>,
        buffer: [u8; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
        bytes_read: u8,
        current_byte_index: u8,
    }

    impl SerialUsbRxInputStream {
        pub fn new(receiver: SerialUsbDeviceReceiver) -> Self {
            Self {
                receiver,
                buffer: [0; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
                bytes_read: 0,
                current_byte_index: 0,
            }
        }
    }

    impl async_gcode::ByteStream for SerialUsbRxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            if self.current_byte_index < self.bytes_read {
                let byte = self.buffer[self.current_byte_index as usize];
                self.current_byte_index += 1;
                Some(Ok(byte))
            } else {
                self.current_byte_index = 0;
                self.bytes_read = 0;
                self.receiver.wait_connection().await;

                let r = self.receiver.read_packet(&mut self.buffer).await;
                match r {
                    Ok(n) => {
                        self.bytes_read = n as u8;
                        if n > 0 {
                            let byte = self.buffer[self.current_byte_index as usize];
                            self.current_byte_index += 1;
                            Some(Ok(byte))
                        } else {
                            None
                        }
                    }
                    Err(_e) => None,
                }
            }
        }

        async fn recovery_check(&mut self) { }
    }
}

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
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {

            type BufferType = [u8; <crate::Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE];

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "SerialPort1RXRingBuff",
                    BufferType,
                    [0; <crate::Contract as HwiContract>::SERIAL_PORT1_RX_BUFFER_SIZE]
                )),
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
pub(crate) mod serial_port_2 {
    #[allow(unused)]
    use embedded_io_async::{BufRead, Read};
    use printhor_hwa_common as hwa;
    #[allow(unused)]
    use hwa::HwiContract;

    pub struct SerialPort2RxInputStream {
        receiver: embassy_stm32::usart::RingBufferedUartRx<'static>,
    }

    impl SerialPort2RxInputStream {
        pub fn new(receiver: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>) -> Self {
            type BufferType = [u8; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE];

            Self {
                receiver: receiver.into_ring_buffered(hwa::make_static_ref!(
                    "SerialPort2RXRingBuff",
                    BufferType,
                    [0; <crate::Contract as HwiContract>::SERIAL_PORT2_RX_BUFFER_SIZE]
                )),
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort2RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            let mut buff: [u8; 1] = [0; 1];
            loop {
                match self.receiver.read_exact(&mut buff[..]).await {
                    Ok(_r) => return Some(Ok(buff[0])),
                    // Line errors (framing/noise/overrun) are recoverable: embassy restarts
                    // the ring-buffered RX on the next read. Drop the byte instead of EOF.
                    Err(_e) => hwa::warn!("SerialPort2 rx error: {:?}", _e),
                }
            }
        }

        async fn recovery_check(&mut self) {

        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(feature = "with-trinamic")] {

        pub struct TrinamicUartWrapper {
            rx: embassy_stm32::usart::UartRx<'static, embassy_stm32::mode::Async>,
            tx: embassy_stm32::usart::UartTx<'static, embassy_stm32::mode::Async>,
        }

        impl TrinamicUartWrapper {
            pub fn new(inner: crate::board::device::TrinamicUart) -> Self {

                let (tx, rx) = inner.split();
                Self {
                    rx,
                    tx,
                }
            }
        }
        impl hwa::traits::TrinamicUartTrait for TrinamicUartWrapper {

            /// The addresses strapped on the board: X 0, Y 2, Z 1, E 3 (as Marlin's and Klipper's
            /// configurations of the board; measured too, with `M122`: the steps of PB10, the STEP
            /// of Y, move the counter of the driver at address 2)
            fn get_tmc_address(&self, _coord: hwa::CoordSel) -> Result<u8, ()> {
                #[cfg(feature="with-x-axis")]
                if _coord == hwa::CoordSel::X {
                    return Ok(0)
                }
                #[cfg(feature="with-y-axis")]
                if _coord == hwa::CoordSel::Y {
                    return Ok(2)
                }
                #[cfg(feature="with-z-axis")]
                if _coord == hwa::CoordSel::Z {
                    return Ok(1)
                }
                #[cfg(feature="with-e-axis")]
                if _coord == hwa::CoordSel::E {
                    return Ok(3)
                }
                hwa::error!("[TrinamicUartWrapper] Uknown TMC stepper axis activation requested: {:?}", _coord);
                return Err(())
            }

            async fn read_until_idle(&mut self, buffer: &mut [u8]) -> Result<usize, printhor_hwa_common::uart::SerialError> {
                match embassy_time::with_timeout(embassy_time::Duration::from_secs(1), self.rx.read_until_idle(buffer)).await {
                    Ok(Ok(x)) => {
                        hwa::debug!("[TrinamicUartWrapper] Ok read: {} bytes", x);
                        Ok(x)
                    },
                    Ok(Err(_error)) => {
                        hwa::debug!("[TrinamicUartWrapper] Error: {}", _error);
                        Err(hwa::uart::SerialError::Framing)
                    },
                    Err(_) => {
                        hwa::debug!("[TrinamicUartWrapper] Timeout");
                        Err(hwa::uart::SerialError::Timeout)
                    }
                 }
            }

            async fn write(&mut self,buffer: &[u8]) -> Result<(), hwa::uart::SerialError> {
                Ok(self.tx.write(buffer).await.map_err(|_| {hwa::uart::SerialError::Framing})?)
            }

            async fn flush(&mut self) -> Result<(), hwa::uart::SerialError> {
                Ok(self.tx.flush().await.map_err(|_| {hwa::uart::SerialError::Framing})?)
            }
        }
    }
}

cfg_if::cfg_if! {
    if #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed"))] {
        /// ADC for the thermistors (TH0: PA0, THB: PC4).
        ///
        /// Conversions go through DMA (DMA1_CH1, which has its own interrupt line): with the long
        /// sample time and 16x hardware oversampling one conversion takes
        /// 16 * (160.5 + 12.5) cycles / 32 MHz ~= 87 us, which a blocking read would busy-wait,
        /// stalling every other task of the executor (e.g. the homing step train). With DMA the
        /// task yields until the transfer completes.
        ///
        /// The reference (VDDA, the full scale) is measured through the internal reference
        /// (VREFINT, sampled 5 us: at least 4 us) and its factory calibration (at 3.0 V): `M802`
        /// reports the voltages of the board as they are, not of a nominal 3.3 V.
        pub mod adc {
            use embassy_stm32::adc::AdcChannel;
            use printhor_hwa_common as hwa;

            embassy_stm32::bind_interrupts!(struct AdcDmaIrqs {
                DMA1_CHANNEL1 => embassy_stm32::dma::InterruptHandler<embassy_stm32::peripherals::DMA1_CH1>;
            });

            /// Long sample time: the thermistor inputs are high impedance (4.7K pull-up + RC filter)
            const SAMPLE_TIME: embassy_stm32::adc::SampleTime =
                embassy_stm32::adc::SampleTime::CYCLES160_5;

            pub struct AdcWrapper<T>
            where
                T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
            {
                adc: embassy_stm32::adc::Adc<'static, T>,
                dma: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA1_CH1>,
            }

            impl<T> AdcWrapper<T>
            where
                T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
            {
                pub fn new(
                    adc_peripheral: embassy_stm32::Peri<'static, T>,
                    dma: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA1_CH1>,
                ) -> Self {
                    let mut config = embassy_stm32::adc::AdcConfig::default();
                    // The ADC kernel clock must not exceed 35 MHz: PCLK (64 MHz) / 2
                    config.clock = Some(embassy_stm32::adc::Clock::Sync {
                        div: embassy_stm32::adc::CkModePclk::DIV2,
                    });
                    config.resolution = Some(embassy_stm32::adc::Resolution::BITS12);
                    // 16x oversampling with 4 bits shift: 12 bits result with less noise
                    config.averaging = Some(embassy_stm32::adc::Averaging::Samples16);
                    Self {
                        adc: embassy_stm32::adc::Adc::new_with_config(adc_peripheral, config),
                        dma,
                    }
                }
            }

            impl<T> hwa::traits::UnifiedAdc16 for AdcWrapper<T>
            where
                T: embassy_stm32::adc::Instance<Regs = embassy_stm32::pac::adc::Adc>,
                embassy_stm32::peripherals::DMA1_CH1: embassy_stm32::adc::RxDma<T>,
                embassy_stm32::adc::VrefInt: embassy_stm32::adc::AdcChannel<T>,
            {
                type VRefPin = ();
                type SamplePin = embassy_stm32::adc::AnyAdcChannel<'static, T>;

                fn read_reference_mv(&mut self) -> impl core::future::Future<Output = Result<u16, ()>> {
                    async move {
                        let vrefint = self.adc.enable_vrefint();
                        let calibration = vrefint.calibrated_value();
                        let mut channel = vrefint.degrade_adc();
                        let mut reading = [0u16; 1];
                        self.adc
                            .read(
                                self.dma.reborrow(),
                                AdcDmaIrqs,
                                [(&mut channel, SAMPLE_TIME)].into_iter(),
                                &mut reading,
                            )
                            .await;
                        hwa::reference_mv_from_vrefint(calibration, embassy_stm32::adc::VREF_CALIB_MV, reading[0])
                    }
                }

                fn read_adc(&mut self, pin: &mut Self::SamplePin) -> impl core::future::Future<Output = u16> {
                    async move {
                        let mut reading = [0u16; 1];
                        self.adc
                            .read(
                                self.dma.reborrow(),
                                AdcDmaIrqs,
                                [(pin, SAMPLE_TIME)].into_iter(),
                                &mut reading,
                            )
                            .await;
                        reading[0]
                    }
                }
            }
        }
    }
}

/// The laser PWM: the TTL input of a laser module on the Neopixel1 header (GND, PA8, PWR), from
/// LPTIM2 (`LPTIM2_OUT`, AF5). Not from TIM1 (PA8's other timer output, `TIM1_CH1`): TIM1 is the
/// step engine's (`step-engine-dma`), whose Z STEP pin (PB0) has no other timer with a DMA request.
///
/// - **The PWM** (RM0444, LPTIM): the output rises when the counter matches `CMP` and falls when
///   it matches `ARR`, with `WAVPOL` positive: high for `ARR - CMP` clocks of the `ARR + 1` of a
///   period. `CMP` must stay below `ARR`, so a duty of `d` clocks (1 to `ARR`) is `CMP = ARR - d`.
///   The output rests low with `WAVPOL` positive, the LPTIM enabled or not.
/// - **Off** (a duty of 0, or disabled): PA8 a GPIO output, low. The PWM can not make 0 % (one
///   clock high at least), and a laser left on is the failure that matters. `CMP` goes to one clock
///   too: PA8 back to the LPTIM by mistake (a read-modify-write of `GPIOA_MODER` elsewhere) would
///   only pulse 15.6 ns per period.
/// - **100 %**: `ARR` clocks of `ARR + 1` (99.99 % at 5 kHz).
/// - **A new duty plays from the next period** (200 µs at 5 kHz): `CMP` is preloaded, as TIM1's
///   compares were. Its write crosses into the LPTIM's clock domain: the next one waits for `CMPOK`
///   (a few PCLK clocks: LPTIM2 runs on PCLK, `LPTIM2SEL`).
/// - **Not embassy's `lptim::pwm::Pwm`** (0.6): on the LPTIM v1 it writes the duty as `CMP` with
///   `WAVPOL` positive (a duty of 0 is ~100 %), writes `CFGR` with the LPTIM enabled (RM0444: only
///   when disabled), asserts the duty (a panic), and does not wait for `CMPOK`.
#[cfg(feature = "with-laser-or-spindle")]
pub mod laser {
    use embassy_stm32::lptim::pwm::{Output, PwmPin};
    use embassy_stm32::lptim::timer::Timer;
    use embassy_stm32::pac;
    use embassy_stm32::peripherals::{LPTIM2, PA8};
    use embassy_stm32::time::Hertz;
    use printhor_hwa_common as hwa;

    /// The polls of an `ARROK` or a `CMPOK`: a few clocks of the LPTIM's kernel (PCLK), with room
    const SYNC_POLLS: u32 = 1024;

    /// The writes of `ARR` or `CMP` that `configure` tries before it gives up on one (see [write_synced])
    const WRITE_TRIES: u32 = 3;

    /// The longest period, in clocks of the counter: its duty (up to the whole period) in 16 bits
    const MAX_PERIOD: u32 = u16::MAX as u32;

    /// The output of the laser PWM: its only one (the channel of [hwa::traits::Pwm])
    #[derive(Clone, Copy)]
    pub struct LaserChannel;

    /// The laser PWM (see the module)
    pub struct LaserPwm {
        timer: Timer<'static, LPTIM2>,
        _pin: PwmPin<'static, LPTIM2, Output>,
        /// The frequency it plays: the one asked for, as the clock and the prescaler allow
        frequency: Hertz,
        /// `ARR`: a period is `ARR + 1` clocks of the counter
        arr: u16,
        /// The duty: the clocks high of a period, up to `ARR + 1`
        duty: u16,
        enabled: bool,
        /// PA8 on the LPTIM (otherwise a GPIO output, low)
        on: bool,
        /// `CMP` as last written
        cmp: u16,
    }

    impl LaserPwm {
        /// The laser PWM at `frequency`, off. The names of the parameters label the resources in
        /// Printhor Studio's catalog (`studio-extract`)
        pub fn new(tim: embassy_stm32::Peri<'static, LPTIM2>, pwm_out: embassy_stm32::Peri<'static, PA8>, frequency: Hertz) -> Self {
            // LPTIM2 clocked and reset first: its output rests low (`WAVPOL` positive)
            let timer = Timer::new(tim);
            // PA8 low, then on `LPTIM2_OUT` (embassy checks the alternate function at build time),
            // and back to a GPIO output, low, until a duty is set
            let pin: PwmPin<'static, LPTIM2, Output> = PwmPin::new(pwm_out);
            set_pin(false);
            let mut pwm = Self {
                timer,
                _pin: pin,
                frequency,
                arr: 0,
                duty: 0,
                enabled: false,
                on: false,
                cmp: 0,
            };
            pwm.configure(frequency);
            pwm
        }

        /// The prescaler and `ARR` of `frequency`, then the counter started, with the duty as it is
        fn configure(&mut self, frequency: Hertz) {
            let regs = pac::LPTIM2;
            let clock = self.timer.get_clock_frequency().0;
            let ticks = clock / frequency.0.max(1);
            // The smallest prescaler (a power of two, up to 128) that fits the period
            let mut shift = 0u8;
            while shift < 7 && (ticks >> shift) > MAX_PERIOD {
                shift += 1;
            }
            // Two clocks at least: `CMP` below `ARR`
            let period = (ticks >> shift).clamp(2, MAX_PERIOD);
            self.arr = (period - 1) as u16;
            self.frequency = Hertz(clock / (period << shift));
            // Off meanwhile
            set_pin(false);
            self.on = false;
            // `CFGR` with the LPTIM disabled, `ARR` and `CMP` with it enabled (RM0444). `CFGR` from
            // its reset value: PWM (`WAVE` 0), `WAVPOL` positive, the internal clock, a software
            // start; `CMP` and `ARR` preloaded (updated at the end of a period)
            regs.cr().write(|w| w.set_enable(false));
            regs.cfgr().write(|w| {
                w.set_presc(pac::lptim::vals::Presc::from_bits(shift));
                w.set_preload(true);
            });
            regs.cr().write(|w| w.set_enable(true));
            // The LPTIM is enabled two clocks of its counter after `ENABLE` (RM0444 26.4.13), and
            // `ARR` and `CMP` written before are lost: `ARR` would stay at its reset value (1), below
            // any `CMP`, and the output would never rise
            cortex_m::asm::delay((4u32 << shift) + 32);
            let arr = self.arr;
            write_synced(|| regs.arr().write(|w| w.set_arr(arr)), |isr| isr.arrok(), |icr| icr.set_arrokcf(true));
            // One clock high: what PA8 plays until a duty is set
            let cmp = self.arr - 1;
            write_synced(|| regs.cmp().write(|w| w.set_cmp(cmp)), |isr| isr.cmpok(0), |icr| icr.set_cmpokcf(0, true));
            self.cmp = cmp;
            regs.cr().write(|w| {
                w.set_enable(true);
                w.set_cntstrt(true);
            });
            self.apply();
        }

        /// The duty and the enable to `CMP` and PA8: `CMP` first when it turns on, PA8 first when it
        /// turns off
        fn apply(&mut self) {
            if self.enabled && self.duty > 0 {
                self.write_cmp(self.arr - self.duty.min(self.arr));
                if !self.on {
                    set_pin(true);
                    self.on = true;
                }
            } else {
                if self.on {
                    set_pin(false);
                    self.on = false;
                }
                self.write_cmp(self.arr - 1);
            }
        }

        /// `CMP`, unless it holds it already
        fn write_cmp(&mut self, cmp: u16) {
            if cmp != self.cmp {
                pac::LPTIM2.cmp().write(|w| w.set_cmp(cmp));
                let _ = sync(|isr| isr.cmpok(0), |icr| icr.set_cmpokcf(0, true));
                self.cmp = cmp;
            }
        }
    }

    /// PA8 on `LPTIM2_OUT` (`on`), or a GPIO output, low. A read-modify-write of `GPIOA_MODER`: the
    /// laser PWM is reached in a critical section (`types::LaserMutexType`), and no other code
    /// changes the modes of GPIOA after boot
    fn set_pin(on: bool) {
        let mode = match on {
            true => pac::gpio::vals::Moder::ALTERNATE,
            false => {
                // Its output register low, whatever wrote it
                pac::GPIOA.bsrr().write(|w| w.set_br(8, true));
                pac::gpio::vals::Moder::OUTPUT
            }
        };
        pac::GPIOA.moder().modify(|w| w.set_moder(8, mode));
    }

    /// Waits for a write of `ARR` or `CMP` to reach the LPTIM's clock domain (`ok`), a few PCLK
    /// clocks, then clears its flag (`clear`). Bounded: a write lost is a period with the former
    /// value, not a hang. Returns whether it reached it
    fn sync(ok: impl Fn(pac::lptim::regs::Isr) -> bool, clear: impl FnOnce(&mut pac::lptim::regs::Icr)) -> bool {
        let regs = pac::LPTIM2;
        let mut polls = SYNC_POLLS;
        while polls > 0 && !ok(regs.isr().read()) {
            polls -= 1;
        }
        let done = ok(regs.isr().read());
        regs.icr().write(clear);
        done
    }

    /// A write of `ARR` or `CMP` (`write`), again while its flag does not come (the LPTIM not yet
    /// enabled ignores it: no write is pending then), [WRITE_TRIES] times at most
    fn write_synced(
        write: impl Fn(),
        ok: impl Fn(pac::lptim::regs::Isr) -> bool + Copy,
        clear: impl Fn(&mut pac::lptim::regs::Icr) + Copy,
    ) {
        for _ in 0..WRITE_TRIES {
            write();
            if sync(ok, clear) {
                return;
            }
        }
    }

    impl hwa::traits::Pwm for LaserPwm {
        type Channel = LaserChannel;
        /// The frequency
        type Time = Hertz;
        /// The clocks high of a period
        type Duty = u16;

        fn disable(&mut self, _channel: LaserChannel) {
            self.enabled = false;
            self.apply();
        }

        fn enable(&mut self, _channel: LaserChannel) {
            self.enabled = true;
            self.apply();
        }

        fn get_period(&self) -> Hertz {
            self.frequency
        }

        fn get_duty(&self, _channel: LaserChannel) -> u16 {
            self.duty
        }

        /// A whole period
        fn get_max_duty(&self) -> u16 {
            self.arr + 1
        }

        fn set_duty(&mut self, _channel: LaserChannel, duty: u16) {
            self.duty = duty.min(self.arr + 1);
            self.apply();
        }

        fn set_period<P>(&mut self, period: P)
        where
            P: Into<Hertz>,
        {
            self.configure(period.into());
        }
    }
}
