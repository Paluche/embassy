//! REWRITE ME

#![no_std]
#![no_main]

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::spi::{self, Spi};
use embassy_nrf::{bind_interrupts, peripherals};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    TWISPI1 => spi::InterruptHandler<peripherals::TWISPI1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());
    info!("running!");

    let mut config = spi::Config::default();
    config.frequency = spi::Frequency::M4;
    let mut spi = Spi::new(p.TWISPI1, p.P0_29, p.P0_04, p.P0_28, Irqs, config);
    let mut cs = Output::new(p.P0_03, Level::High, OutputDrive::Standard);

    let mut id = [0u8; 4];
    cs.set_low();
    unwrap!(spi.transfer(&mut id, &[0x9F]).await);
    cs.set_high();

    info!("JEDEC ID: {=[u8]:x}", id[1..]);
}
