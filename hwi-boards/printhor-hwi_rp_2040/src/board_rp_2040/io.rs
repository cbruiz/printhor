#[cfg(feature = "with-serial-usb")]
pub(crate) use crate::serial_usb;

#[cfg(feature = "with-serial-port-1")]
pub mod serial_port_1 {
    use embedded_io_async::ErrorType;
    use printhor_hwa_common as hwa;
    #[allow(unused)]
    use hwa::HwiContract;

    type UartRxDevice = embassy_rp::uart::UartRx<'static, embassy_rp::uart::Async>;

    type UartTxDevice = embassy_rp::uart::UartTx<'static, embassy_rp::uart::Async>;

    pub struct SerialPort1TxAdapter {
        sender: UartTxDevice,
    }

    impl SerialPort1TxAdapter {
        pub const fn new(sender: UartTxDevice) -> Self {
            Self {
                sender
            }
        }
    }

    impl ErrorType for SerialPort1TxAdapter { type Error = embassy_rp::uart::Error; }

    impl embedded_io_async::Write for SerialPort1TxAdapter {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            let len = buf.len();
            self.sender.write(buf).await?;
            Ok(len)
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    pub struct SerialPort1RxInputStream {
        receiver: UartRxDevice,
    }

    impl SerialPort1RxInputStream {
        pub fn new(receiver: UartRxDevice) -> Self {

            Self {
                receiver,
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort1RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            //use embedded_io_async::Read;

            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read(&mut buff).await {
                Ok(_r) => {
                    hwa::trace!("read {}", buff[0] as char);
                    Some(Ok(buff[0]))
                },
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {
            // Optional. Needed when io is susceptible to need reestablished or reset
        }
    }
}
#[cfg(feature = "with-serial-port-2")]
pub mod serial_port_2 {
    use embedded_io_async::ErrorType;
    use printhor_hwa_common as hwa;
    #[allow(unused)]
    use hwa::HwiContract;

    type UartRxDevice = embassy_rp::uart::UartRx<'static, embassy_rp::uart::Async>;

    type UartTxDevice = embassy_rp::uart::UartTx<'static, embassy_rp::uart::Async>;

    pub struct SerialPort2TxAdapter {
        sender: UartTxDevice,
    }
    
    impl SerialPort2TxAdapter {
        pub const fn new(sender: UartTxDevice) -> Self {
            Self {
                sender
            }
        }
    }

    impl ErrorType for SerialPort2TxAdapter { type Error = embassy_rp::uart::Error; }

    impl embedded_io_async::Write for SerialPort2TxAdapter {
        async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
            let len = buf.len();
            self.sender.write(buf).await?;
            Ok(len)
        }

        async fn flush(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    pub struct SerialPort2RxInputStream {
        receiver: UartRxDevice,
    }

    impl SerialPort2RxInputStream {
        pub fn new(receiver: UartRxDevice) -> Self {
            Self {
                receiver,
            }
        }
    }

    impl async_gcode::ByteStream for SerialPort2RxInputStream {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            #[allow(unused)]
            use embedded_io_async::Read;
            let mut buff: [u8; 1] = [0; 1];
            match self.receiver.read(&mut buff).await {
                Ok(_r) => {
                    hwa::trace!("read {}", buff[0] as char);
                    Some(Ok(buff[0]))
                },
                Err(_e) => None,
            }
        }

        async fn recovery_check(&mut self) {
            // Optional. Needed when io is susceptible to need reestablished or reset
        }
    }
}
#[cfg(feature = "with-i2c")]
pub mod motion_i2c {
    use printhor_hwa_common as hwa;
    use hwa::HwiContract;
    use embassy_time::{Duration, Instant, with_timeout};
    use embedded_hal_async::i2c::{ErrorKind, ErrorType, Operation, SevenBitAddress};

    pub type I2cBus = embassy_rp::i2c::I2c<'static, embassy_rp::peripherals::I2C0, embassy_rp::i2c::Async>;

    /// The longest transfer: the 16 channels of a PCA9685 (register address + 64 bytes)
    const MAX_TRANSFER_BYTES: u64 = 70;

    /// After a timeout, the transfers fail at once during this time (the bus is down): the
    /// callers do not wait the timeout again and again
    const BUS_DOWN_BACKOFF: Duration = Duration::from_secs(1);

    /// The errors of [BoundedI2c]
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    #[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
    pub enum BoundedI2cError {
        /// The transfer ended with an error (e.g. no acknowledge: no device)
        Bus(embassy_rp::i2c::Error),
        /// The transfer did not end in time (e.g. SCL held low): the controller was reset
        Timeout,
        /// Not attempted: the bus timed out less than [BUS_DOWN_BACKOFF] ago
        BusDown,
    }

    impl embedded_hal_async::i2c::Error for BoundedI2cError {
        fn kind(&self) -> ErrorKind {
            match self {
                BoundedI2cError::Bus(e) => embedded_hal_async::i2c::Error::kind(e),
                BoundedI2cError::Timeout | BoundedI2cError::BusDown => ErrorKind::Other,
            }
        }
    }

    /// The I2C bus with every transfer bounded in time. The embassy-rp driver has no timeout: a
    /// bus held low (a device stuck in a transfer, a missing pull-up) would block its user forever.
    /// On a timeout, the bus is recovered (see [recover_bus]) and the controller is reset and
    /// configured again (`reinit`), and the transfers fail at once for [BUS_DOWN_BACKOFF]
    pub struct BoundedI2c {
        bus: I2cBus,
        reinit: fn() -> I2cBus,
        timeout: Duration,
        down_until: Option<Instant>,
    }

    impl BoundedI2c {
        /// `bus` at `frequency_hz`. `reinit` recovers the bus and creates the driver again
        pub fn new(bus: I2cBus, frequency_hz: u32, reinit: fn() -> I2cBus) -> Self {
            // Twice the longest transfer (9 clocks per byte), plus 2 ms
            let transfer_us = MAX_TRANSFER_BYTES * 9 * 1_000_000 / frequency_hz.max(1) as u64;
            Self {
                bus,
                reinit,
                timeout: Duration::from_micros(2 * transfer_us + 2_000),
                down_until: None,
            }
        }

        fn check_up(&mut self) -> Result<(), BoundedI2cError> {
            match self.down_until {
                Some(until) if Instant::now() < until => Err(BoundedI2cError::BusDown),
                _ => {
                    self.down_until = None;
                    Ok(())
                }
            }
        }

        /// The outcome of a bounded transfer (`None`: timed out)
        fn finish(
            &mut self,
            outcome: Option<Result<(), embassy_rp::i2c::Error>>,
        ) -> Result<(), BoundedI2cError> {
            match outcome {
                Some(result) => result.map_err(BoundedI2cError::Bus),
                None => {
                    hwa::warn!("[BoundedI2c] Transfer timeout: resetting the bus");
                    // The transfer was cut in the middle: the controller state is unknown
                    self.bus = (self.reinit)();
                    self.down_until = Some(Instant::now() + BUS_DOWN_BACKOFF);
                    Err(BoundedI2cError::Timeout)
                }
            }
        }
    }

    impl ErrorType for BoundedI2c {
        type Error = BoundedI2cError;
    }

    impl embedded_hal_async::i2c::I2c<SevenBitAddress> for BoundedI2c {
        async fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Self::Error> {
            self.check_up()?;
            let outcome = with_timeout(self.timeout, embedded_hal_async::i2c::I2c::read(&mut self.bus, address, read)).await.ok();
            self.finish(outcome)
        }

        async fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Self::Error> {
            self.check_up()?;
            let outcome = with_timeout(self.timeout, embedded_hal_async::i2c::I2c::write(&mut self.bus, address, write)).await.ok();
            self.finish(outcome)
        }

        async fn write_read(&mut self, address: u8, write: &[u8], read: &mut [u8]) -> Result<(), Self::Error> {
            self.check_up()?;
            let outcome = with_timeout(self.timeout, embedded_hal_async::i2c::I2c::write_read(&mut self.bus, address, write, read)).await.ok();
            self.finish(outcome)
        }

        async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
            self.check_up()?;
            let outcome = with_timeout(self.timeout, embedded_hal_async::i2c::I2c::transaction(&mut self.bus, address, operations)).await.ok();
            self.finish(outcome)
        }
    }

    /// Frees a bus held by a device (I2C-bus specification, 3.1.16): a device cut in the middle of
    /// a transfer keeps SDA low until it gets the clocks of the rest of its byte (9 at most), then
    /// a STOP condition resets every device. The pins are driven as open drain GPIOs meanwhile
    /// (~0.2 ms, blocking). A bus whose SCL is held low can not be recovered
    pub fn recover_bus(
        scl: embassy_rp::Peri<'static, embassy_rp::gpio::AnyPin>,
        sda: embassy_rp::Peri<'static, embassy_rp::gpio::AnyPin>,
        frequency_hz: u32,
    ) {
        use embassy_rp::gpio::{Level, OutputOpenDrain};
        let half_period = Duration::from_micros((500_000 / frequency_hz.max(1) as u64).max(5));
        let mut scl = OutputOpenDrain::new(scl, Level::High);
        let mut sda = OutputOpenDrain::new(sda, Level::High);
        scl.set_pullup(true);
        sda.set_pullup(true);
        embassy_time::block_for(half_period);
        for _ in 0..9 {
            if sda.is_high() {
                break;
            }
            scl.set_low();
            embassy_time::block_for(half_period);
            scl.set_high();
            embassy_time::block_for(half_period);
        }
        // STOP: SDA rises while SCL is high
        scl.set_low();
        sda.set_low();
        embassy_time::block_for(half_period);
        scl.set_high();
        embassy_time::block_for(half_period);
        sda.set_high();
        embassy_time::block_for(half_period);
        if scl.is_low() || sda.is_low() {
            hwa::warn!("[BoundedI2c] The bus is still held low");
        }
    }

    /// A PCA9685 (16 servo channels at 50 Hz) on I2C0: the motion broadcast sender. Each axis
    /// drives the channel of its index, as on the Nucleo-64 boards
    pub struct MotionI2c {
        pwm: pwm_pca9685::Pca9685<BoundedI2c>,
        state: [pwm_pca9685::ChannelOnOffControl; 16],
    }

    impl MotionI2c {
        /// Sets every servo to the homing point and starts the PWM. Every transfer is bounded
        /// ([BoundedI2c]): a missing PCA9685 or a broken bus does not hold the start-up
        pub async fn new(i2c: BoundedI2c) -> Self {
            let address = pwm_pca9685::Address::from((false, false, false, false, false, false));
            // UNAVOIDABLE-PANIC: Pca9685::new only fails on an invalid address, and this one is the fixed
            // base address (0x40, every address pin low): it never fails, and there is no driver to return
            // without it
            let pwm = pwm_pca9685::Pca9685::new(i2c, address).unwrap();

            // 25 MHz / (4096 * (126 + 1)) ~= 48 Hz: the period of the analog servos
            const PRESCALE: u8 = 126;

            let mut instance = Self {
                pwm,
                state: [pwm_pca9685::ChannelOnOffControl {
                    on: 0,
                    off: 0,
                    full_on: false,
                    full_off: false,
                }; 16],
            };

            if let Ok(space_center) = crate::Contract.project_to_space(&crate::Contract::DEFAULT_WORLD_ORIGIN_WU) {
                space_center.foreach_values(|coord, angle| {
                    instance.set_angle(coord, angle);
                });
            }

            let started = match instance.pwm.disable().await {
                Ok(()) => match instance.pwm.set_prescale(PRESCALE).await {
                    Ok(()) => instance.pwm.enable().await,
                    Err(e) => Err(e),
                },
                Err(e) => Err(e),
            };
            match started {
                Ok(()) => instance.apply().await,
                Err(_) => hwa::warn!("[MotionI2c] Unable to start the PCA9685"),
            }
            instance
        }

        /// Sets the angle (degrees, 0: centre) of the servo of `axis`. Whether it changed
        pub fn set_angle(&mut self, axis: hwa::CoordSel, angle: &hwa::math::Real) -> bool {
            // Counts (of 4096 per period) of the centre and per degree. In theory 1-2 ms is
            // -90..+90º (204-409 counts), but (100..300..500) suits better the usual analog servos
            // (TowerPro SG90, MG90S)
            const PULSE_CENTER: hwa::math::Real = hwa::make_real!(309.0);
            const CNT_BY_ANGLE: hwa::math::Real = hwa::make_real!(2.1944444444);
            // Saturating: an out of range or NaN angle never panics (NaN is 0, then clamped)
            let pwm = ((*angle * CNT_BY_ANGLE) + PULSE_CENTER).round().int().clamp(110, 500) as u16;
            let index = axis.index();
            if index < 16 && self.state[index].off != pwm {
                self.state[index].off = pwm;
                true
            } else {
                false
            }
        }

        /// Sends the channels (bounded in time, see [BoundedI2c])
        pub async fn apply(&mut self) {
            if self.pwm.set_all_channels(&self.state).await.is_err() {
                hwa::debug!("[MotionI2c] Unable to send the channels");
            }
        }

        pub async fn reset(&mut self) {}
    }
}
