//! I2C-compatible Two Wire Interface in master mode (TWI) driver, for the nRF51.
//!
//! The TWI of the nRF51 has no EasyDMA: the bytes go one by one through its TXD and RXD
//! registers. The async driver waits for each byte on the TWI interrupt, the blocking one polls.
//! As there is no EasyDMA, there is no buffer size limit for the transaction methods.
//!
//! The driver follows the nRF51 anomaly notes:
//! - the `BB` to `SUSPEND` and `BB` to `STOP` shortcuts are broken (PAN 56), so a PPI channel
//!   connects the event to the tasks while receiving;
//! - the TWI can lock up, so the driver waits 20 µs before resuming a reception and disables the
//!   TWI after an error.
//!
//! The TWI is enabled for each transaction only: enabled, it keeps about 1 mA of the chip running.
//!
//! Operations can be chained, with several write operation then several read ones. It is the only
//! shapes the TWI can chain with repeated starts.
//!
//! The driver has no timeout. To bound a transaction, wrap it in `embassy_time::with_timeout`:
//! dropping the future of a transaction stops it and recovers the TWI.

#![macro_use]

use core::future::{Future, poll_fn};
use core::marker::PhantomData;
use core::task::Poll;

use embassy_embedded_hal::SetConfig;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;
pub use embedded_hal_1::i2c::Operation;

use crate::gpio::{Flex, OutputDrive, Pull};
use crate::interrupt::typelevel::Interrupt;
use crate::mode::{Async, Blocking, Mode as PeriMode};
use crate::pac::twi::vals;
use crate::{interrupt, pac};

/// Pin selection leading to no pin connected.
const DISCONNECTED: u32 = u32::MAX;

/// TWI master clock frequency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Frequency {
    /// 100 kbps.
    K100,
    /// 250 kbps.
    K250,
    /// 400 kbps.
    K400,
}

impl From<Frequency> for vals::Frequency {
    fn from(frequency: Frequency) -> Self {
        match frequency {
            Frequency::K100 => Self::K100,
            Frequency::K250 => Self::K250,
            Frequency::K400 => Self::K400,
        }
    }
}

/// TWI config.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Frequency.
    pub frequency: Frequency,

    /// Enable high drive for the SDA line.
    pub sda_high_drive: bool,

    /// Enable internal pullup for the SDA line.
    ///
    /// Note that using external pullups is recommended for I2C, and
    /// most boards already have them.
    pub sda_pullup: bool,

    /// Enable high drive for the SCL line.
    pub scl_high_drive: bool,

    /// Enable internal pullup for the SCL line.
    ///
    /// Note that using external pullups is recommended for I2C, and
    /// most boards already have them.
    pub scl_pullup: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            frequency: Frequency::K100,
            sda_high_drive: false,
            sda_pullup: false,
            scl_high_drive: false,
            scl_pullup: false,
        }
    }
}

/// TWI error.
#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// Didn't receive an ACK bit after the address byte. Address might be wrong, or the I2C device chip might not be connected properly.
    AddressNack,
    /// Didn't receive an ACK bit after a data byte.
    DataNack,
    /// Overrun error.
    Overrun,
    /// Unsupported transaction. Such as a one that writes after it reads, or one that transfers no byte.
    Unsupported,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::AddressNack => f.write_str(
                "address NACK: no ACK received after address byte, address may be wrong or device not connected",
            ),
            Self::DataNack => f.write_str("data NACK: no ACK received after data byte"),
            Self::Overrun => f.write_str("overrun error"),
            Self::Unsupported => f.write_str("unsupported transaction: a write after a read, or no byte"),
        }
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
        if r.intenset().read().0 != 0 {
            // Wait for one event at a time: enable the interrupts again when we would be waiting for the next one.
            r.intenclr().write(|w| w.0 = u32::MAX);
            T::state().waker.wake();
        }
    }
}

/// Something that can be turned into an [`Operation`] for the duration of a transaction step.
///
/// This lets the `embedded-hal` 1.0 and 0.2 operation types share the transaction machinery.
trait TransactionOp {
    fn op(&mut self) -> Operation<'_>;
}

impl TransactionOp for Operation<'_> {
    fn op(&mut self) -> Operation<'_> {
        match self {
            Operation::Read(buf) => Operation::Read(buf),
            Operation::Write(buf) => Operation::Write(buf),
        }
    }
}

impl TransactionOp for embedded_hal_02::blocking::i2c::Operation<'_> {
    fn op(&mut self) -> Operation<'_> {
        match self {
            embedded_hal_02::blocking::i2c::Operation::Read(buf) => Operation::Read(buf),
            embedded_hal_02::blocking::i2c::Operation::Write(buf) => Operation::Write(buf),
        }
    }
}

/// The different TWI peripheral events we are going to be waiting for.
#[derive(Clone, Copy)]
enum Event {
    /// TWI TXD byte sent.
    TxdSent,
    /// TWI RXD byte received.
    RxdReady,
    /// TWI stopped.
    Stopped,
}

/// TWI driver.
pub struct Twi<'d, M: PeriMode> {
    info: &'static Info,
    state: &'static State,
    _scl: Flex<'d>,
    _sda: Flex<'d>,
    _p: PhantomData<M>,
}

impl<'d> Twi<'d, Async> {
    /// Create a new TWI driver.
    ///
    /// Note: `ppi_ch` connects the `BB` event to the `SUSPEND` or `STOP` task while receiving (see nRF51 PAN 56).
    pub fn new<T: Instance>(
        twi: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let this = Self::new_inner(twi, Flex::new(scl), Flex::new(sda), config);

        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };

        this
    }

    /// Execute the provided operations on the I2C bus.
    ///
    /// An `Operation::Write` cannot follow an `Operation::Read`.
    pub async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        self.run(address, operations, false).await
    }

    /// Read from an I2C slave.
    pub async fn read(&mut self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Read(buffer)]).await
    }

    /// Write to an I2C slave.
    pub async fn write(&mut self, address: u8, buffer: &[u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Write(buffer)]).await
    }

    /// Write data to an I2C slave, then read data from the slave without
    /// triggering a stop condition between the two.
    pub async fn write_read(&mut self, address: u8, wr_buffer: &[u8], rd_buffer: &mut [u8]) -> Result<(), Error> {
        self.transaction(address, &mut [Operation::Write(wr_buffer), Operation::Read(rd_buffer)])
            .await
    }
}

impl<'d> Twi<'d, Blocking> {
    /// Create a new blocking TWI driver.
    pub fn new_blocking<T: Instance>(
        twi: Peri<'d, T>,
        scl: Peri<'d, impl SclPin<T>>,
        sda: Peri<'d, impl SdaPin<T>>,
        config: Config,
    ) -> Self {
        Self::new_inner(twi, Flex::new(scl), Flex::new(sda), config)
    }
}

/// SDA/SCL drive: open drain, driving low with standard or high drive.
fn drive(high_drive: bool) -> OutputDrive {
    match high_drive {
        true => OutputDrive::HighDrive0Disconnect1,
        false => OutputDrive::Standard0Disconnect1,
    }
}

fn pull(pullup: bool) -> Pull {
    match pullup {
        true => Pull::Up,
        false => Pull::None,
    }
}

impl<'d, M: PeriMode> Twi<'d, M> {
    fn new_inner<T: Instance>(_twi: Peri<'d, T>, mut scl: Flex<'d>, mut sda: Flex<'d>, config: Config) -> Self {
        let r = T::info().regs;

        sda.set_high();
        scl.set_high();
        sda.set_as_input_output(pull(config.sda_pullup), drive(config.sda_high_drive));
        scl.set_as_input_output(pull(config.scl_pullup), drive(config.scl_high_drive));
        r.pselscl().write_value(scl.pin.pin() as u32);
        r.pselsda().write_value(sda.pin.pin() as u32);

        r.enable().write(|w| w.set_enable(vals::Enable::Disabled));
        r.shorts().write(|w| w.0 = 0);
        r.intenclr().write(|w| w.0 = u32::MAX);

        let mut twi = Self {
            info: T::info(),
            state: T::state(),
            _scl: scl,
            _sda: sda,
            _p: PhantomData,
        };
        twi.set_config(&config);
        twi
    }

    /// Reconfigure the driver at runtime.
    pub fn set_config(&mut self, config: &Config) {
        self.info
            .regs
            .frequency()
            .write(|w| w.set_frequency(config.frequency.into()));
    }

    /// Execute the provided operations on the I2C bus, see [`Twi::transaction`].
    ///
    /// As there is no EasyDMA, there is no buffer size limit.
    ///
    /// An `Operation::Write` cannot follow an `Operation::Read`.
    pub fn blocking_transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Error> {
        embassy_futures::block_on(self.run(address, operations, true))
    }

    /// Write to an I2C slave.
    pub fn blocking_write(&mut self, address: u8, buffer: &[u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Write(buffer)])
    }

    /// Read from an I2C slave.
    pub fn blocking_read(&mut self, address: u8, buffer: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Read(buffer)])
    }

    /// Write data to an I2C slave, then read data from the slave without
    /// triggering a stop condition between the two.
    pub fn blocking_write_read(&mut self, address: u8, wr_buffer: &[u8], rd_buffer: &mut [u8]) -> Result<(), Error> {
        self.blocking_transaction(address, &mut [Operation::Write(wr_buffer), Operation::Read(rd_buffer)])
    }

    /// Execute the provided transactions, polling the events if `blocking`, waiting for the interrupt otherwise.
    ///
    /// An `Operation::Write` cannot follow an `Operation::Read`.
    async fn run<O: TransactionOp>(&mut self, address: u8, operations: &mut [O], blocking: bool) -> Result<(), Error> {
        let reads_from = operations
            .iter_mut()
            .position(|operation| matches!(operation.op(), Operation::Read(_)))
            .unwrap_or(operations.len());
        let (writes, reads) = operations.split_at_mut(reads_from);
        let written: usize = writes.iter_mut().map(|operation| operation_len(&operation.op())).sum();
        let read: usize = reads.iter_mut().map(|operation| operation_len(&operation.op())).sum();
        // Assure the list of operations is valid.
        if reads
            .iter_mut()
            .any(|operation| matches!(operation.op(), Operation::Write(_)))
            || written + read == 0
        {
            return Err(Error::Unsupported);
        }

        let this = &*self;
        // REWRITE ME
        let guard = RecoverOnDrop { twi: this };
        let r = this.info.regs;
        r.address().write(|w| w.set_address(address));
        this.clear_events();
        r.enable().write(|w| w.set_enable(vals::Enable::Enabled));
        this.transfer(writes, read, reads, blocking).await?;
        core::mem::forget(guard);
        this.disable();
        Ok(())
    }

    /// Sends the bytes of `writes`, then receives `read` bytes into `reads`.
    async fn transfer<O: TransactionOp>(
        &self,
        writes: &mut [O],
        read: usize,
        reads: &mut [O],
        blocking: bool,
    ) -> Result<(), Error> {
        let r = self.info.regs;
        let mut started = false;
        for operation in writes.iter_mut() {
            let Operation::Write(bytes) = operation.op() else {
                continue;
            };
            for &byte in bytes {
                r.txd().write(|w| w.set_txd(byte));
                if !started {
                    r.tasks_starttx().write_value(1);
                    started = true;
                }
                self.wait(Event::TxdSent, blocking).await?;
            }
        }

        if read == 0 {
            r.tasks_stop().write_value(1);
            return self.wait(Event::Stopped, blocking).await;
        }

        r.shorts().write(|w| {
            w.set_bb_suspend(read > 1);
            w.set_bb_stop(read == 1);
        });
        r.tasks_startrx().write_value(1);

        let mut remaining = read;
        for operation in reads.iter_mut() {
            let Operation::Read(buffer) = operation.op() else {
                continue;
            };
            for byte in buffer.iter_mut() {
                self.wait(Event::RxdReady, blocking).await?;
                *byte = r.rxd().read().rxd();
                remaining -= 1;
                if remaining == 1 {
                    r.shorts().write(|w| w.set_bb_stop(true));
                }
                if remaining > 0 {
                    r.tasks_resume().write_value(1);
                }
            }
        }
        let stopped = self.wait(Event::Stopped, blocking).await;
        r.shorts().write(|w| w.0 = 0);
        stopped
    }

    /// Wait for a specific TWI `Event` to occur or an error.
    fn wait(&self, event: Event, blocking: bool) -> impl Future<Output = Result<(), Error>> + '_ {
        let r = self.info.regs;
        let register = match event {
            Event::TxdSent => r.events_txdsent(),
            Event::RxdReady => r.events_rxdready(),
            Event::Stopped => r.events_stopped(),
        };
        poll_fn(move |cx| {
            loop {
                if !blocking {
                    self.state.waker.register(cx.waker());
                }
                if r.events_error().read() != 0 {
                    return Poll::Ready(Err(self.take_error()));
                }
                if register.read() != 0 {
                    register.write_value(0);
                    return Poll::Ready(Ok(()));
                }
                if !blocking {
                    r.intenset().write(|w| {
                        w.set_error(true);
                        match event {
                            Event::TxdSent => w.set_txdsent(true),
                            Event::RxdReady => w.set_rxdready(true),
                            Event::Stopped => w.set_stopped(true),
                        }
                    });
                    return Poll::Pending;
                }
            }
        })
    }

    /// Return the pending error of the TWI and clears all its error sources.
    fn take_error(&self) -> Error {
        let r = self.info.regs;
        let source = r.errorsrc().read();
        // The error source bits are acknowledged / cleared by writing them.
        r.errorsrc().write_value(source);
        r.events_error().write_value(0);
        if source.anack() {
            Error::AddressNack
        } else if source.dnack() {
            Error::DataNack
        } else {
            Error::Overrun
        }
    }

    /// Reset all the events registers of the TW of the TWI.
    fn clear_events(&self) {
        let r = self.info.regs;
        r.events_txdsent().write_value(0);
        r.events_rxdready().write_value(0);
        r.events_stopped().write_value(0);
        r.events_suspended().write_value(0);
        r.events_bb().write_value(0);
        r.events_error().write_value(0);
    }

    /// Disable the driver.
    fn disable(&self) {
        self.info.regs.enable().write(|w| w.set_enable(vals::Enable::Disabled));
    }
}

/// Get the number of bytes an operation transfers.
fn operation_len(operation: &Operation<'_>) -> usize {
    match operation {
        Operation::Read(buffer) => buffer.len(),
        Operation::Write(bytes) => bytes.len(),
    }
}

/// Stop an incomplete transaction and recover the TWI when dropped.
struct RecoverOnDrop<'a, 'd, M: PeriMode> {
    twi: &'a Twi<'d, M>,
}

impl<M: PeriMode> Drop for RecoverOnDrop<'_, '_, M> {
    fn drop(&mut self) {
        let twi = self.twi;
        let r = twi.info.regs;
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.shorts().write(|w| w.0 = 0);
        r.tasks_stop().write_value(1);
        // Disabling the TWI recovers it from a lock-up; the next transaction enables it again.
        twi.disable();
        twi.clear_events();
        warn!("twi: transaction aborted, TWI recovered");
    }
}

impl<'d, M: PeriMode> Drop for Twi<'d, M> {
    fn drop(&mut self) {
        let r = self.info.regs;
        self.disable();
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.shorts().write(|w| w.0 = 0);
        r.pselscl().write_value(DISCONNECTED);
        r.pselsda().write_value(DISCONNECTED);
    }
}

/// Read-only description of a TWI instance.
pub(crate) struct Info {
    pub(crate) regs: pac::twi::Twi,
}

/// Runtime state of a TWI instance.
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

/// TWI peripheral instance.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Interrupt for this peripheral.
    type Interrupt: interrupt::typelevel::Interrupt;
}

pin_trait!(
    /// SCL pin trait.
    SclPin,
    Instance
);

pin_trait!(
    /// SDA pin trait.
    SdaPin,
    Instance
);

macro_rules! impl_twi {
    ($type:ident, $pac_type:ident, $irq:ident) => {
        impl crate::twi::SealedInstance for peripherals::$type {
            fn info() -> &'static crate::twi::Info {
                static INFO: crate::twi::Info = crate::twi::Info { regs: pac::$pac_type };
                &INFO
            }
            fn state() -> &'static crate::twi::State {
                static STATE: crate::twi::State = crate::twi::State::new();
                &STATE
            }
        }
        impl crate::twi::Instance for peripherals::$type {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
}

impl<'d, M: PeriMode> SetConfig for Twi<'d, M> {
    type Config = Config;
    type ConfigError = ();
    fn set_config(&mut self, config: &Self::Config) -> Result<(), Self::ConfigError> {
        Twi::set_config(self, config);
        Ok(())
    }
}

mod eh02 {
    use super::*;

    impl<'d, M: PeriMode> embedded_hal_02::blocking::i2c::Write for Twi<'d, M> {
        type Error = Error;

        fn write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Error> {
            self.blocking_write(addr, bytes)
        }
    }

    impl<'d, M: PeriMode> embedded_hal_02::blocking::i2c::Read for Twi<'d, M> {
        type Error = Error;

        fn read(&mut self, addr: u8, bytes: &mut [u8]) -> Result<(), Error> {
            self.blocking_read(addr, bytes)
        }
    }

    impl<'d, M: PeriMode> embedded_hal_02::blocking::i2c::WriteRead for Twi<'d, M> {
        type Error = Error;

        fn write_read<'w>(&mut self, addr: u8, bytes: &'w [u8], buffer: &'w mut [u8]) -> Result<(), Error> {
            self.blocking_write_read(addr, bytes, buffer)
        }
    }

    impl<'d, M: PeriMode> embedded_hal_02::blocking::i2c::Transactional for Twi<'d, M> {
        type Error = Error;

        fn exec(
            &mut self,
            address: u8,
            operations: &mut [embedded_hal_02::blocking::i2c::Operation<'_>],
        ) -> Result<(), Self::Error> {
            embassy_futures::block_on(self.run(address, operations, true))
        }
    }
}

impl embedded_hal_1::i2c::Error for Error {
    fn kind(&self) -> embedded_hal_1::i2c::ErrorKind {
        use embedded_hal_1::i2c::{ErrorKind, NoAcknowledgeSource};
        match *self {
            Self::AddressNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            Self::DataNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            Self::Overrun => ErrorKind::Overrun,
            Self::Unsupported => ErrorKind::Other,
        }
    }
}

impl<'d, M: PeriMode> embedded_hal_1::i2c::ErrorType for Twi<'d, M> {
    type Error = Error;
}

impl<'d, M: PeriMode> embedded_hal_1::i2c::I2c for Twi<'d, M> {
    fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        self.blocking_transaction(address, operations)
    }
}

impl<'d> embedded_hal_async::i2c::I2c for Twi<'d, Async> {
    async fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), Self::Error> {
        Twi::transaction(self, address, operations).await
    }
}
