//! REWRITE ME

#![no_std]
#![no_main]

use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_nrf::adc::{self, Adc, ChannelConfig};
use embassy_nrf::bind_interrupts;
use embassy_time::Timer;
use panic_probe as _;

bind_interrupts!(struct Irqs {
    ADC => adc::InterruptHandler;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());
    let mut adc = Adc::new(p.ADC, Irqs, adc::Config::default());
    // REWRITE ME
    let vdd = ChannelConfig::vdd(adc::SupplyPrescaling::OneThird);
    let ain2 = ChannelConfig::new(p.P0_01, adc::Prescaling::OneThird);

    loop {
        let vdd_mv = u32::from(adc.sample(&vdd).await) * 3600 / 1023;
        let ain2_mv = u32::from(adc.sample(&ain2).await) * 3600 / 1023;
        info!("VDD: {} mV, AIN2: {} mV", vdd_mv, ain2_mv);
        Timer::after_secs(1).await;
    }
}
