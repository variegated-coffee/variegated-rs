//! Four common-anode RGB LEDs on an LP5813A, set to red, green, blue and white.
//!
//! Wiring, RP2350:
//! - I2C0: SDA on GP4, SCL on GP5, with pull-ups.
//! - GP6 drives the LP5813's EN pin.
//! - The LEDs are in the 4-scan matrix: LED *k* has its anode on OUT*k*, and its green, red
//!   and blue cathodes on the matrix positions `x0`, `x1` and `x2`. Red on `x1` is what TI
//!   recommends.
//!
//! Once the colours are set, the chip holds them on its own. The loop after that only polls
//! for faults, because the chip has no interrupt pin.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{self, I2c};
use embassy_rp::{bind_interrupts, peripherals::I2C0};
use embassy_time::Timer;
use variegated_lp5813::{
    BoostVoltage, Color, DriveMode, Lp5813, Lp5813Rgb, LsdThreshold, MaxCurrent, Out, Rgb,
    RgbLayout, Variant,
};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // EN starts the boost converter and the chip's digital core. It has to stay high for the
    // whole program -- EN low loses every register -- so the pin is held, not dropped.
    let _en = Output::new(p.PIN_6, Level::High);
    Timer::after_millis(1).await;

    let i2c = I2c::new_async(p.I2C0, p.PIN_5, p.PIN_4, Irqs, i2c::Config::default());
    let mut chip = Lp5813::new(i2c, Variant::A);
    chip.reset().await.unwrap();
    chip.enable().await.unwrap();

    // 4.5 V leaves headroom over a blue die's forward voltage, the sink and the scan switch.
    let mut config = *chip.config();
    config.boost = BoostVoltage::from_decivolts(45).unwrap();
    config.max_current = MaxCurrent::Ma25_5;
    config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
    config.lsd_threshold = LsdThreshold::V0_65;
    chip.configure(config).await.unwrap();

    let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
    let mut leds = Lp5813Rgb::new(chip, layout);

    // Green and blue dies are usually more efficient than red, so white needs them turned
    // down. These are the datasheet example's ratios; tune them for the actual LEDs.
    leds.set_balance(Rgb::new(255, 204, 204)).await.unwrap();
    leds.enable().await.unwrap();

    // One transfer for all four.
    leds.set_colors(&[
        Rgb::new(255, 0, 0),
        Rgb::new(0, 255, 0),
        Rgb::new(0, 0, 255),
        Rgb::WHITE,
    ])
    .await
    .unwrap();
    defmt::info!("colours set");

    loop {
        Timer::after_secs(1).await;
        let faults = leds.faults().await.unwrap();
        if faults.open.contains(&true) || faults.short.contains(&true) || faults.thermal {
            defmt::warn!("fault: {}", faults);
        }
    }
}
