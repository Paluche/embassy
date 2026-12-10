//! REWRITE ME

#![macro_use]

use core::future::{Future, poll_fn};
use core::marker::PhantomData;
use core::task::Poll;

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;
pub use embedded_hal_1::spi::{MODE_0, MODE_1, MODE_2, MODE_3, Mode, Phase, Polarity};

use crate::gpio::{Flex, OutputDrive, Pull};
use crate::interrupt::typelevel::Interrupt;
use crate::mode::{Async, Blocking, Mode as PeriMode};
use crate::pac::spi::vals;
use crate::{interrupt, pac};

/// REWRITE ME
const DISCONNECTED: u32 = u32::MAX;

/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Frequency {
    /// REWRITE ME
    K125,
    /// REWRITE ME
    K250,
    /// REWRITE ME
    K500,
    /// REWRITE ME
    M1,
    /// REWRITE ME
    M2,
    /// REWRITE ME
    M4,
}

impl From<Frequency> for vals::Frequency {
    fn from(frequency: Frequency) -> Self {
        match frequency {
            Frequency::K125 => Self::K125,
            Frequency::K250 => Self::K250,
            Frequency::K500 => Self::K500,
            Frequency::M1 => Self::M1,
            Frequency::M2 => Self::M2,
            Frequency::M4 => Self::M4,
        }
    }
}

/// Bit order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BitOrder {
    /// Most significant bit first.
    MsbFirst,
    /// Least significant bit first.
    LsbFirst,
}

/// REWRITE ME
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Frequency
    pub frequency: Frequency,

    /// SPI mode
    pub mode: Mode,

    /// Bit order
    pub bit_order: BitOrder,

    /// Overread character.
    ///
    /// When doing bidirectional transfers, if the TX buffer is shorter than the RX buffer,
    /// this byte will be transmitted in the MOSI line for the left-over bytes.
    pub orc: u8,

    /// Drive strength for the SCK line.
    pub sck_drive: OutputDrive,

    /// Drive strength for the MOSI line.
    pub mosi_drive: OutputDrive,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Frequency::M1,
            mode: MODE_0,
            bit_order: BitOrder::MsbFirst,
            orc: 0x00,
            sck_drive: OutputDrive::HighDrive,
            mosi_drive: OutputDrive::HighDrive,
        }
    }
}

// REWRITE ME
#[cfg(feature = "defmt")]
impl defmt::Format for Config {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(
            f,
            "Config {{ frequency: {}, mode: {}, bit_order: {}, orc: {=u8:#x}, sck_drive: {}, mosi_drive: {} }}",
            self.frequency,
            defmt::Debug2Format(&self.mode),
            self.bit_order,
            self.orc,
            self.sck_drive,
            self.mosi_drive,
        )
    }
}

/// SPI error.
///
/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {}

impl core::fmt::Display for Error {
    fn fmt(&self, _f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {}
    }
}

impl core::error::Error for Error {}

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let r = T::info().regs;
        if r.intenset().read().ready() {
            // REWRITE ME
            r.intenclr().write(|w| w.set_ready(true));
            T::state().waker.wake();
        }
    }
}

/// SPI driver.
pub struct Spi<'d, M: PeriMode> {
    info: &'static Info,
    state: &'static State,
    orc: u8,
    _sck: Option<Flex<'d>>,
    _mosi: Option<Flex<'d>>,
    _miso: Option<Flex<'d>>,
    _p: PhantomData<M>,
}

impl<'d> Spi<'d, Async> {
    /// Create a new SPI driver.
    pub fn new<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let this = Self::new_inner(
            spi,
            Some(Flex::new(sck)),
            Some(Flex::new(mosi)),
            Some(Flex::new(miso)),
            config,
        );
        Self::enable_interrupt::<T>();
        this
    }

    /// REWRITE ME
    pub fn new_txonly<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let this = Self::new_inner(spi, Some(Flex::new(sck)), Some(Flex::new(mosi)), None, config);
        Self::enable_interrupt::<T>();
        this
    }

    /// REWRITE ME
    pub fn new_rxonly<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let this = Self::new_inner(spi, Some(Flex::new(sck)), None, Some(Flex::new(miso)), config);
        Self::enable_interrupt::<T>();
        this
    }

    fn enable_interrupt<T: Instance>() {
        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };
    }

    /// REWRITE ME
    pub async fn read(&mut self, data: &mut [u8]) -> Result<(), Error> {
        for word in data {
            *word = self.exchange(self.orc, false).await;
        }
        Ok(())
    }

    /// REWRITE ME
    pub async fn write(&mut self, data: &[u8]) -> Result<(), Error> {
        for &word in data {
            self.exchange(word, false).await;
        }
        Ok(())
    }

    /// REWRITE ME
    pub async fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        for index in 0..read.len().max(write.len()) {
            let received = self
                .exchange(write.get(index).copied().unwrap_or(self.orc), false)
                .await;
            if let Some(word) = read.get_mut(index) {
                *word = received;
            }
        }
        Ok(())
    }

    /// REWRITE ME
    pub async fn transfer_in_place(&mut self, data: &mut [u8]) -> Result<(), Error> {
        for word in data {
            *word = self.exchange(*word, false).await;
        }
        Ok(())
    }
}

impl<'d> Spi<'d, Blocking> {
    /// Create a new blocking SPI driver.
    pub fn new_blocking<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Self {
        Self::new_inner(
            spi,
            Some(Flex::new(sck)),
            Some(Flex::new(mosi)),
            Some(Flex::new(miso)),
            config,
        )
    }

    /// REWRITE ME
    pub fn new_blocking_txonly<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        mosi: Peri<'d, impl MosiPin<T>>,
        config: Config,
    ) -> Self {
        Self::new_inner(spi, Some(Flex::new(sck)), Some(Flex::new(mosi)), None, config)
    }

    /// REWRITE ME
    pub fn new_blocking_rxonly<T: Instance>(
        spi: Peri<'d, T>,
        sck: Peri<'d, impl SckPin<T>>,
        miso: Peri<'d, impl MisoPin<T>>,
        config: Config,
    ) -> Self {
        Self::new_inner(spi, Some(Flex::new(sck)), None, Some(Flex::new(miso)), config)
    }
}

impl<'d, M: PeriMode> Spi<'d, M> {
    fn new_inner<T: Instance>(
        _spi: Peri<'d, T>,
        mut sck: Option<Flex<'d>>,
        mut mosi: Option<Flex<'d>>,
        mut miso: Option<Flex<'d>>,
        config: Config,
    ) -> Self {
        let r = T::info().regs;

        // REWRITE ME
        let idle_high = config.mode.polarity == Polarity::IdleHigh;
        for pin in [&mut sck, &mut mosi].into_iter().flatten() {
            match idle_high {
                true => pin.set_high(),
                false => pin.set_low(),
            }
        }
        if let Some(sck) = &mut sck {
            sck.set_as_input_output(Pull::None, config.sck_drive);
        }
        if let Some(mosi) = &mut mosi {
            mosi.set_as_input_output(Pull::None, config.mosi_drive);
        }
        if let Some(miso) = &mut miso {
            miso.set_as_input(Pull::None);
        }

        r.pselsck().write_value(psel(&sck));
        r.pselmosi().write_value(psel(&mosi));
        r.pselmiso().write_value(psel(&miso));

        r.intenclr().write(|w| w.0 = u32::MAX);

        let mut spi = Self {
            info: T::info(),
            state: T::state(),
            orc: config.orc,
            _sck: sck,
            _mosi: mosi,
            _miso: miso,
            _p: PhantomData,
        };
        spi.set_config(&config);

        r.enable().write(|w| w.set_enable(vals::Enable::Enabled));

        spi
    }

    /// Reconfigure the driver at runtime.
    pub fn set_config(&mut self, config: &Config) {
        let r = self.info.regs;
        r.config().write(|w| {
            w.set_order(match config.bit_order {
                BitOrder::MsbFirst => vals::Order::MsbFirst,
                BitOrder::LsbFirst => vals::Order::LsbFirst,
            });
            w.set_cpol(match config.mode.polarity {
                Polarity::IdleHigh => vals::Cpol::ActiveLow,
                Polarity::IdleLow => vals::Cpol::ActiveHigh,
            });
            w.set_cpha(match config.mode.phase {
                Phase::CaptureOnFirstTransition => vals::Cpha::Leading,
                Phase::CaptureOnSecondTransition => vals::Cpha::Trailing,
            });
        });
        r.frequency().write(|w| w.set_frequency(config.frequency.into()));
        self.orc = config.orc;
    }

    /// REWRITE ME
    fn exchange(&mut self, byte: u8, blocking: bool) -> impl Future<Output = u8> + '_ {
        let r = self.info.regs;
        // REWRITE ME
        r.events_ready().write_value(0);
        r.txd().write(|w| w.set_txd(byte));
        poll_fn(move |cx| {
            loop {
                if !blocking {
                    self.state.waker.register(cx.waker());
                }
                // REWRITE ME
                if r.events_ready().read() != 0 {
                    r.events_ready().write_value(0);
                    return Poll::Ready(r.rxd().read().rxd());
                }
                if !blocking {
                    r.intenset().write(|w| w.set_ready(true));
                    return Poll::Pending;
                }
            }
        })
    }

    /// REWRITE ME
    fn blocking_exchange(&mut self, byte: u8) -> u8 {
        embassy_futures::block_on(self.exchange(byte, true))
    }

    /// REWRITE ME
    pub fn blocking_read(&mut self, data: &mut [u8]) -> Result<(), Error> {
        for word in data {
            *word = self.blocking_exchange(self.orc);
        }
        Ok(())
    }

    /// REWRITE ME
    pub fn blocking_write(&mut self, data: &[u8]) -> Result<(), Error> {
        for &word in data {
            self.blocking_exchange(word);
        }
        Ok(())
    }

    /// REWRITE ME
    pub fn blocking_transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Error> {
        for index in 0..read.len().max(write.len()) {
            let received = self.blocking_exchange(write.get(index).copied().unwrap_or(self.orc));
            if let Some(word) = read.get_mut(index) {
                *word = received;
            }
        }
        Ok(())
    }

    /// REWRITE ME
    pub fn blocking_transfer_in_place(&mut self, data: &mut [u8]) -> Result<(), Error> {
        for word in data {
            *word = self.blocking_exchange(*word);
        }
        Ok(())
    }

    /// REWRITE ME
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        Ok(())
    }
}

/// REWRITE ME
fn psel(pin: &Option<Flex<'_>>) -> u32 {
    match pin {
        Some(pin) => pin.pin.pin() as u32,
        None => DISCONNECTED,
    }
}

impl<'d, M: PeriMode> Drop for Spi<'d, M> {
    fn drop(&mut self) {
        let r = self.info.regs;
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.enable().write(|w| w.set_enable(vals::Enable::Disabled));
        r.pselsck().write_value(DISCONNECTED);
        r.pselmosi().write_value(DISCONNECTED);
        r.pselmiso().write_value(DISCONNECTED);
    }
}

/// REWRITE ME
pub(crate) struct Info {
    pub(crate) regs: pac::spi::Spi,
}

/// REWRITE ME
pub(crate) struct State {
    waker: AtomicWaker,
}

impl State {
    pub(crate) const fn new() -> Self {
        Self {
            waker: AtomicWaker::new(),
        }
    }
}

pub(crate) trait SealedInstance {
    fn info() -> &'static Info;
    fn state() -> &'static State;
}

/// REWRITE ME
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Interrupt for this peripheral.
    type Interrupt: interrupt::typelevel::Interrupt;
}

pin_trait!(
    /// SCK pin trait.
    SckPin,
    Instance
);

pin_trait!(
    /// MOSI pin trait.
    MosiPin,
    Instance
);

pin_trait!(
    /// MISO pin trait.
    MisoPin,
    Instance
);

macro_rules! impl_spi {
    ($type:ident, $pac_type:ident, $irq:ident) => {
        impl crate::spi::SealedInstance for peripherals::$type {
            fn info() -> &'static crate::spi::Info {
                static INFO: crate::spi::Info = crate::spi::Info { regs: pac::$pac_type };
                &INFO
            }
            fn state() -> &'static crate::spi::State {
                static STATE: crate::spi::State = crate::spi::State::new();
                &STATE
            }
        }
        impl crate::spi::Instance for peripherals::$type {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
}

impl<'d, M: PeriMode> SetConfig for Spi<'d, M> {
    type Config = Config;
    type ConfigError = ();
    fn set_config(&mut self, config: &Self::Config) -> Result<(), Self::ConfigError> {
        Spi::set_config(self, config);
        Ok(())
    }
}

mod eh02 {
    use super::*;

    impl<'d, M: PeriMode> embedded_hal_02::blocking::spi::Transfer<u8> for Spi<'d, M> {
        type Error = Error;
        fn transfer<'w>(&mut self, words: &'w mut [u8]) -> Result<&'w [u8], Self::Error> {
            self.blocking_transfer_in_place(words)?;
            Ok(words)
        }
    }

    impl<'d, M: PeriMode> embedded_hal_02::blocking::spi::Write<u8> for Spi<'d, M> {
        type Error = Error;

        fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
            self.blocking_write(words)
        }
    }
}

impl embedded_hal_1::spi::Error for Error {
    fn kind(&self) -> embedded_hal_1::spi::ErrorKind {
        match *self {}
    }
}

impl<'d, M: PeriMode> embedded_hal_1::spi::ErrorType for Spi<'d, M> {
    type Error = Error;
}

impl<'d, M: PeriMode> embedded_hal_1::spi::SpiBus<u8> for Spi<'d, M> {
    fn flush(&mut self) -> Result<(), Self::Error> {
        self.blocking_flush()
    }

    fn read(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.blocking_read(words)
    }

    fn write(&mut self, words: &[u8]) -> Result<(), Self::Error> {
        self.blocking_write(words)
    }

    fn transfer(&mut self, read: &mut [u8], write: &[u8]) -> Result<(), Self::Error> {
        self.blocking_transfer(read, write)
    }

    fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Self::Error> {
        self.blocking_transfer_in_place(words)
    }
}

impl<'d> embedded_hal_async::spi::SpiBus<u8> for Spi<'d, Async> {
    async fn flush(&mut self) -> Result<(), Error> {
        Ok(())
    }

    async fn read(&mut self, words: &mut [u8]) -> Result<(), Error> {
        Spi::read(self, words).await
    }

    async fn write(&mut self, data: &[u8]) -> Result<(), Error> {
        Spi::write(self, data).await
    }

    async fn transfer(&mut self, rx: &mut [u8], tx: &[u8]) -> Result<(), Error> {
        Spi::transfer(self, rx, tx).await
    }

    async fn transfer_in_place(&mut self, words: &mut [u8]) -> Result<(), Error> {
        Spi::transfer_in_place(self, words).await
    }
}
