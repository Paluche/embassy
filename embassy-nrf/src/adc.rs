//! REWRITE ME

#![macro_use]

use core::future::{Future, poll_fn};
use core::marker::PhantomData;
use core::task::Poll;

use embassy_hal_internal::Peri;
use embassy_sync::waitqueue::AtomicWaker;

use crate::gpio::Flex;
use crate::interrupt::typelevel::Interrupt;
use crate::mode::{Async, Blocking, Mode as PeriMode};
use crate::pac::adc::vals;
use crate::{interrupt, pac, peripherals};

/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Resolution {
    /// 8 bits.
    _8bit,
    /// REWRITE ME
    _9bit,
    /// REWRITE ME
    _10bit,
}

/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reference {
    /// REWRITE ME
    Vbg,
    /// REWRITE ME
    SupplyOneHalf,
    /// REWRITE ME
    SupplyOneThird,
}

/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Prescaling {
    /// REWRITE ME
    None,
    /// REWRITE ME
    TwoThirds,
    /// REWRITE ME
    OneThird,
}

/// REWRITE ME
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum SupplyPrescaling {
    /// REWRITE ME
    TwoThirds,
    /// REWRITE ME
    OneThird,
}

/// ADC config.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// REWRITE ME
    pub resolution: Resolution,
    /// REWRITE ME
    pub reference: Reference,
}

impl Default for Config {
    /// REWRITE ME
    fn default() -> Self {
        Self {
            resolution: Resolution::_10bit,
            reference: Reference::Vbg,
        }
    }
}

/// Interrupt handler.
pub struct InterruptHandler {
    _private: (),
}

impl interrupt::typelevel::Handler<interrupt::typelevel::ADC> for InterruptHandler {
    unsafe fn on_interrupt() {
        let r = pac::ADC;
        if r.intenset().read().end() {
            r.intenclr().write(|w| w.set_end(true));
            WAKER.wake();
        }
    }
}

static WAKER: AtomicWaker = AtomicWaker::new();

/// REWRITE ME
pub struct ChannelConfig<'d> {
    inpsel: vals::Inpsel,
    psel: vals::Psel,
    /// REWRITE ME
    _pin: Option<Flex<'d>>,
}

impl<'d> ChannelConfig<'d> {
    /// REWRITE ME
    pub fn new(input: Peri<'d, impl Input>, prescaling: Prescaling) -> Self {
        let psel = input.psel();
        Self {
            inpsel: match prescaling {
                Prescaling::None => vals::Inpsel::AnalogInputNoPrescaling,
                Prescaling::TwoThirds => vals::Inpsel::AnalogInputTwoThirdsPrescaling,
                Prescaling::OneThird => vals::Inpsel::AnalogInputOneThirdPrescaling,
            },
            psel,
            _pin: Some(Flex::new(input)),
        }
    }

    /// REWRITE ME
    pub fn vdd(prescaling: SupplyPrescaling) -> Self {
        Self {
            inpsel: match prescaling {
                SupplyPrescaling::TwoThirds => vals::Inpsel::SupplyTwoThirdsPrescaling,
                SupplyPrescaling::OneThird => vals::Inpsel::SupplyOneThirdPrescaling,
            },
            psel: vals::Psel::Disabled,
            _pin: None,
        }
    }
}

/// ADC driver.
pub struct Adc<'d, M: PeriMode> {
    config: Config,
    _p: Peri<'d, peripherals::ADC>,
    _mode: PhantomData<M>,
}

impl<'d> Adc<'d, Async> {
    /// REWRITE ME
    pub fn new(
        adc: Peri<'d, peripherals::ADC>,
        _irq: impl interrupt::typelevel::Binding<interrupt::typelevel::ADC, InterruptHandler> + 'd,
        config: Config,
    ) -> Self {
        let this = Self::new_inner(adc, config);

        interrupt::typelevel::ADC::unpend();
        unsafe { interrupt::typelevel::ADC::enable() };

        this
    }

    /// REWRITE ME
    pub async fn sample(&mut self, channel: &ChannelConfig<'_>) -> u16 {
        self.run(channel, false).await
    }
}

impl<'d> Adc<'d, Blocking> {
    /// REWRITE ME
    pub fn new_blocking(adc: Peri<'d, peripherals::ADC>, config: Config) -> Self {
        Self::new_inner(adc, config)
    }
}

impl<'d, M: PeriMode> Adc<'d, M> {
    fn new_inner(adc: Peri<'d, peripherals::ADC>, config: Config) -> Self {
        let r = pac::ADC;
        r.enable().write(|w| w.set_enable(vals::Enable::Disabled));
        r.intenclr().write(|w| w.0 = u32::MAX);
        Self {
            config,
            _p: adc,
            _mode: PhantomData,
        }
    }

    /// Reconfigure the driver at runtime.
    pub fn set_config(&mut self, config: &Config) {
        self.config = *config;
    }

    /// REWRITE ME
    pub fn blocking_sample(&mut self, channel: &ChannelConfig<'_>) -> u16 {
        embassy_futures::block_on(self.run(channel, true))
    }

    /// REWRITE ME
    fn run(&mut self, channel: &ChannelConfig<'_>, blocking: bool) -> impl Future<Output = u16> + '_ {
        let r = pac::ADC;
        r.config().write(|w| {
            w.set_res(match self.config.resolution {
                Resolution::_8bit => vals::Res::_8bit,
                Resolution::_9bit => vals::Res::_9bit,
                Resolution::_10bit => vals::Res::_10bit,
            });
            w.set_inpsel(channel.inpsel);
            w.set_refsel(match self.config.reference {
                Reference::Vbg => vals::Refsel::Vbg,
                Reference::SupplyOneHalf => vals::Refsel::SupplyOneHalfPrescaling,
                Reference::SupplyOneThird => vals::Refsel::SupplyOneThirdPrescaling,
            });
            w.set_psel(channel.psel);
            w.set_extrefsel(vals::Extrefsel::None);
        });
        r.enable().write(|w| w.set_enable(vals::Enable::Enabled));
        r.events_end().write_value(0);
        r.tasks_start().write_value(1);

        // REWRITE ME
        let stop = StopOnDrop;
        poll_fn(move |cx| {
            let _ = &stop;
            loop {
                if !blocking {
                    WAKER.register(cx.waker());
                }
                // REWRITE ME
                if r.events_end().read() != 0 {
                    r.events_end().write_value(0);
                    return Poll::Ready(r.result().read().result());
                }
                if !blocking {
                    r.intenset().write(|w| w.set_end(true));
                    return Poll::Pending;
                }
            }
        })
    }
}

/// REWRITE ME
struct StopOnDrop;

impl Drop for StopOnDrop {
    fn drop(&mut self) {
        let r = pac::ADC;
        r.intenclr().write(|w| w.set_end(true));
        r.tasks_stop().write_value(1);
        r.enable().write(|w| w.set_enable(vals::Enable::Disabled));
    }
}

impl<'d, M: PeriMode> Drop for Adc<'d, M> {
    fn drop(&mut self) {
        let r = pac::ADC;
        r.intenclr().write(|w| w.0 = u32::MAX);
        r.tasks_stop().write_value(1);
        r.enable().write(|w| w.set_enable(vals::Enable::Disabled));
    }
}

pub(crate) trait SealedInput {
    fn psel(&self) -> vals::Psel;
}

/// REWRITE ME
#[allow(private_bounds)]
pub trait Input: SealedInput + crate::gpio::Pin {}

macro_rules! impl_adc_input {
    ($pin:ident, $ch:ident) => {
        impl crate::adc::SealedInput for peripherals::$pin {
            fn psel(&self) -> crate::pac::adc::vals::Psel {
                crate::pac::adc::vals::Psel::$ch
            }
        }
        impl crate::adc::Input for peripherals::$pin {}
    };
}
