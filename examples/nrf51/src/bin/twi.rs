//! Example on how to read a 24C/24LC i2c eeprom.
//!
//! Connect SDA to P0.03, SCL to P0.04

#![no_std]
#![no_main]

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::twi::{self, Twi};
use embassy_nrf::{bind_interrupts, peripherals};
use panic_probe as _;

const ADDRESS: u8 = 0x50;

bind_interrupts!(struct Irqs {
    TWISPI0 => twi::InterruptHandler<peripherals::TWISPI0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());
    info!("Initializing TWI...");
    let config = twi::Config::default();
    let mut twi = Twi::new(p.TWISPI0, p.P0_04, p.P0_03, Irqs, config);

    info!("Reading...");

    let mut buf = [0u8; 16];
    unwrap!(twi.write_read(ADDRESS, &[0x00], &mut buf).await);

    info!("Read: {=[u8]:x}", buf);
}
