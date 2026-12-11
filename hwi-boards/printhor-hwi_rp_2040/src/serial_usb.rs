//! The USB device of the RP2040 boards: a CDC-ACM serial port (the G-code host) and the reset
//! interface of the Pico SDK, so that `picotool` reboots a running board in BOOTSEL mode to flash it
//! without a debug probe nor pressing its buttons (see [reset_interface] and `flash-picotool.sh`)
use printhor_hwa_common as hwa;
use hwa::HwiContract;
/// The USB device driver of the RP2040
pub type SerialUsbDriver = embassy_rp::usb::Driver<'static, embassy_rp::peripherals::USB>;

/// The transmission side of the CDC-ACM serial port: the replies of the G-code processor.
///
/// It may be used from either core (`with-motion-core`: the motion commands run on core 1 and
/// reply from there), always through the lock of its controller
pub struct SerialUsbSender(embassy_usb::class::cdc_acm::Sender<'static, SerialUsbDriver>);

impl SerialUsbSender {
    /// Writes a packet (at most the max packet size of the endpoint)
    pub async fn write_packet(&mut self, data: &[u8]) -> Result<(), embassy_usb::driver::EndpointError> {
        self.0.write_packet(data).await
    }
}

// Safety: the only part of the embassy-usb sender that is not thread safe is the waker cell of the
// control state it shares with the CDC-ACM control handler (line coding/DTR changes), which
// `write_packet`, the only method exposed, never touches: it only uses the IN endpoint (the
// embassy-rp one: interrupt driven, its wakers are atomic). The callers are serialized by the
// controller lock
unsafe impl Send for SerialUsbSender {}
pub type SerialUsbReceiver = embassy_usb::class::cdc_acm::Receiver<'static, SerialUsbDriver>;

pub struct SerialUsbDevice {
    builder: Option<embassy_usb::Builder<'static, SerialUsbDriver>>,
    sender: SerialUsbSender,
    receiver: SerialUsbReceiver,
}

#[embassy_executor::task(pool_size = 1)]
async fn serial_usb_task(mut usb: embassy_usb::UsbDevice<'static, SerialUsbDriver>) -> ! {
    hwa::debug!("Running serial usb task...");
    usb.run().await;
}

impl SerialUsbDevice {
    /// A CDC-ACM serial port (the G-code host) and the reset interface of the Pico SDK, so that
    /// `picotool` can reboot the board in BOOTSEL mode to flash it (see [reset_interface])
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
        let config_descriptor =
            hwa::make_static_ref!("UsbConfigDescriptor", UsbConfigDescriptorType, [0; 256]);
        type UsbBOSDescriptorType = [u8; 256];
        let bos_descriptor =
            hwa::make_static_ref!("UsbBOSDescriptor", UsbBOSDescriptorType, [0; 256]);
        type UsbMSOSDescriptorType = [u8; 256];
        let m_sos_descriptor =
            hwa::make_static_ref!("UsbMSOSDescriptor", UsbMSOSDescriptorType, [0; 256]);
        type UsbControlBuffType = [u8; 64];
        let control_buf =
            hwa::make_static_ref!("UsbControlBuffer", UsbControlBuffType, [0; 64]);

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

        let class = embassy_usb::class::cdc_acm::CdcAcmClass::new(
            &mut builder, state, <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE as u16
        );

        reset_interface::add(
            &mut builder,
            hwa::make_static_ref!(
                "UsbResetInterface",
                reset_interface::ResetInterfaceHandler,
                reset_interface::ResetInterfaceHandler::new(),
            ),
        );

        let (sender, receiver) = class.split();
        let sender = SerialUsbSender(sender);

        Self {
            builder: Some(builder),
            sender,
            receiver,
        }
    }

    pub fn spawn(&mut self, spawner: embassy_executor::Spawner) {
        if let Some(builder) = self.builder.take() {
            // The builder is taken: each task is spawned once (its pool is never busy). Should it
            // be, an unrecoverable failure of the start-up: the port stays silent
            match serial_usb_task(builder.build()) {
                Ok(token) => spawner.spawn(token),
                Err(_) => hwa::raise_init_failure("USB task"),
            }
            match reset_interface::reset_task() {
                Ok(token) => spawner.spawn(token),
                Err(_) => hwa::raise_init_failure("USB reset task"),
            }
        }
    }

    pub fn split(self) -> (SerialUsbReceiver, SerialUsbSender) {
        (self.receiver, self.sender)
    }
}

/// The reset interface of the Pico SDK (`pico_stdio_usb`): a vendor interface (class 0xFF,
/// subclass 0x00, protocol 0x01) whose class requests reboot the RP2040 in BOOTSEL mode (the
/// USB boot loader of its ROM) or in the application. `picotool` uses it to flash a running
/// board without pressing its BOOT and RESET buttons:
///
/// `picotool load -f --vid 0xc0de --pid 0xcafe -x -t elf <firmware>`
pub mod reset_interface {
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use embassy_usb::control::{OutResponse, Recipient, Request, RequestType};

    const CLASS_VENDOR: u8 = 0xff;
    const RESET_INTERFACE_SUBCLASS: u8 = 0x00;
    const RESET_INTERFACE_PROTOCOL: u8 = 0x01;
    /// Reboot in BOOTSEL mode. `wValue`: bits 0-6, the interfaces of the boot loader to
    /// disable (1: the mass storage, 2: PICOBOOT); bit 8, whether bits 9-15 are the GPIO of
    /// an activity LED
    const RESET_REQUEST_BOOTSEL: u8 = 0x01;
    /// Reboot in the application (flash)
    const RESET_REQUEST_FLASH: u8 = 0x02;

    /// Time from the acceptance of a request to the reboot: the host completes the control
    /// transfer first. The Pico SDK reboots in BOOTSEL mode at once, and the transfer then
    /// fails on the host: libusb on macOS can hang on it (picotool never returns)
    const REBOOT_DELAY_MS: u64 = 50;

    #[derive(Clone, Copy)]
    enum Reboot {
        Bootsel { gpio_activity_mask: u32, disable_interface_mask: u32 },
        Application,
    }

    static REBOOT_REQUEST: Signal<CriticalSectionRawMutex, Reboot> = Signal::new();

    /// Performs the accepted reboot request
    #[embassy_executor::task(pool_size = 1)]
    pub async fn reset_task() -> ! {
        let reboot = REBOOT_REQUEST.wait().await;
        embassy_time::Timer::after_millis(REBOOT_DELAY_MS).await;
        match reboot {
            Reboot::Bootsel { gpio_activity_mask, disable_interface_mask } => {
                // Does not return: the ROM reboots the chip in its USB boot loader
                embassy_rp::rom_data::reset_to_usb_boot(gpio_activity_mask, disable_interface_mask);
                cortex_m::peripheral::SCB::sys_reset()
            }
            Reboot::Application => cortex_m::peripheral::SCB::sys_reset(),
        }
    }

    pub struct ResetInterfaceHandler {
        interface: u8,
    }

    impl ResetInterfaceHandler {
        pub const fn new() -> Self {
            Self { interface: 0xff }
        }
    }

    impl embassy_usb::Handler for ResetInterfaceHandler {
        fn control_out(&mut self, req: Request, _data: &[u8]) -> Option<OutResponse> {
            if req.request_type != RequestType::Class
                || req.recipient != Recipient::Interface
                || req.index != self.interface as u16
            {
                return None;
            }
            match req.request {
                RESET_REQUEST_BOOTSEL => {
                    REBOOT_REQUEST.signal(Reboot::Bootsel {
                        gpio_activity_mask: match req.value & 0x100 != 0 {
                            true => 1u32 << (req.value >> 9),
                            false => 0,
                        },
                        disable_interface_mask: (req.value & 0x7f) as u32,
                    });
                    Some(OutResponse::Accepted)
                }
                RESET_REQUEST_FLASH => {
                    REBOOT_REQUEST.signal(Reboot::Application);
                    Some(OutResponse::Accepted)
                }
                _ => Some(OutResponse::Rejected),
            }
        }
    }

    /// Adds the interface to the device
    pub fn add(
        builder: &mut embassy_usb::Builder<'static, super::SerialUsbDriver>,
        handler: &'static mut ResetInterfaceHandler,
    ) {
        {
            let mut function = builder.function(
                CLASS_VENDOR, RESET_INTERFACE_SUBCLASS, RESET_INTERFACE_PROTOCOL,
            );
            let mut interface = function.interface();
            handler.interface = interface.interface_number().0;
            interface.alt_setting(
                CLASS_VENDOR, RESET_INTERFACE_SUBCLASS, RESET_INTERFACE_PROTOCOL, None,
            );
        }
        builder.handler(handler);
    }
}

pub struct SerialUsbInputStream {
    receiver: SerialUsbReceiver,
    buffer: [u8; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
    bytes_read: u8,
    current_byte_index: u8,
}

impl SerialUsbInputStream {
    pub fn new(receiver: SerialUsbReceiver) -> Self {
        Self {
            receiver,
            buffer: [0; <crate::Contract as HwiContract>::SERIAL_USB_PACKET_SIZE],
            bytes_read: 0,
            current_byte_index: 0,
        }
    }
}

impl async_gcode::ByteStream for SerialUsbInputStream {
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

            match self.receiver.read_packet(&mut self.buffer).await {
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

    async fn recovery_check(&mut self) {}
}
