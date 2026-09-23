//! Three autonomous RGB animations on an LP5813A. The chip runs them on its own; after
//! `start` the host has nothing more to do.
//!
//! - LED 1 breathes white.
//! - LED 2 turns through the colour wheel.
//! - LED 3 builds up slowly, then flashes twice.
//!
//! LED 0 is left off.
//!
//! Wiring is the same as `rgb_colors`:
//! - I2C0: SDA on GP4, SCL on GP5.
//! - GP6 drives EN.
//! - Four common-anode LEDs in the 4-scan matrix, with green, red and blue on `x0`, `x1`
//!   and `x2`.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{self, I2c};
use embassy_rp::{bind_interrupts, peripherals::I2C0};
use embassy_time::Timer;
use variegated_lp5813::{
    BoostVoltage, Color, Curve, DriveMode, Lp5813, Lp5813Rgb, LsdThreshold, MaxCurrent, Out, Rgb,
    RgbAnimation, RgbAnimationBuilder, RgbLayout, TimeCode, Variant,
};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

const BREATHING: usize = 1;
const WHEEL: usize = 2;
const FLASHING: usize = 3;

/// Off to white and back, easing in and out. White has all three dies at the same level,
/// so the exponential curve this LED gets below cannot shift its hue.
fn breathe() -> RgbAnimation {
    RgbAnimationBuilder::starting_at(Rgb::BLACK)
        .fade_to(Rgb::WHITE, TimeCode::Ms1520)
        .hold(TimeCode::Ms360)
        .fade_to(Rgb::BLACK, TimeCode::Ms1520)
        .hold(TimeCode::Ms540)
        .build()
        .unwrap()
}

/// Around the hue circle at full saturation. Each segment ramps exactly one die, so the
/// linear curve keeps every point in between on the rim of the wheel.
fn colour_wheel() -> RgbAnimation {
    const RED: Rgb = Rgb::new(255, 0, 0);
    let step = TimeCode::Ms1070;
    RgbAnimationBuilder::starting_at(RED)
        .fade_to(Rgb::new(255, 255, 0), step)
        .fade_to(Rgb::new(0, 255, 0), step)
        .fade_to(Rgb::new(0, 255, 255), step)
        .fade_to(Rgb::new(0, 0, 255), step)
        .fade_to(Rgb::new(255, 0, 255), step)
        .fade_to(RED, step)
        .build()
        .unwrap()
}

/// A two-second swell to half brightness, then two short full-brightness flashes, then a
/// second of darkness before it starts over. The flashes are jumps, not fades.
fn build_up_then_double_flash() -> RgbAnimation {
    const COLOUR: Rgb = Rgb::new(255, 96, 0);
    const HALF: Rgb = Rgb::new(128, 48, 0);
    RgbAnimationBuilder::starting_at(Rgb::BLACK)
        .fade_to(HALF, TimeCode::Ms2060)
        .jump_to(COLOUR)
        .hold(TimeCode::Ms90)
        .jump_to(Rgb::BLACK)
        .hold(TimeCode::Ms180)
        .jump_to(COLOUR)
        .hold(TimeCode::Ms90)
        .jump_to(Rgb::BLACK)
        .end_pause(TimeCode::Ms1070)
        .build()
        .unwrap()
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // EN low loses every register, so the pin is held for the whole program.
    let _en = Output::new(p.PIN_6, Level::High);
    Timer::after_millis(1).await;

    let i2c = I2c::new_async(p.I2C0, p.PIN_5, p.PIN_4, Irqs, i2c::Config::default());
    let mut chip = Lp5813::new(i2c, Variant::A);
    chip.reset().await.unwrap();
    chip.enable().await.unwrap();

    let mut config = *chip.config();
    config.boost = BoostVoltage::from_decivolts(45).unwrap();
    config.max_current = MaxCurrent::Ma25_5;
    config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
    config.lsd_threshold = LsdThreshold::V0_65;
    chip.configure(config).await.unwrap();

    let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
    let mut leds = Lp5813Rgb::new(chip, layout);
    leds.set_balance(Rgb::new(255, 204, 204)).await.unwrap();
    leds.enable().await.unwrap();

    // Giving an LED an animation hands it to its animation engines.
    leds.set_animation(BREATHING, &breathe()).await.unwrap();
    leds.set_animation(WHEEL, &colour_wheel()).await.unwrap();
    leds.set_animation(FLASHING, &build_up_then_double_flash()).await.unwrap();
    leds.set_curve(BREATHING, Curve::Exponential).await.unwrap();

    // One command starts all nine engines together, and one oscillator keeps them together.
    leds.start().await.unwrap();
    defmt::info!("animations running");

    loop {
        Timer::after_secs(1).await;
        let faults = leds.faults().await.unwrap();
        if faults.open.contains(&true) || faults.short.contains(&true) || faults.thermal {
            defmt::warn!("fault: {}", faults);
        }
    }
}
