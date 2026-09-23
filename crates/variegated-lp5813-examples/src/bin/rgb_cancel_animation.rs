//! Cancelling animations on an LP5813A, one LED at a time and all at once.
//!
//! All four LEDs start out breathing, each in its own colour. Then, five seconds apart:
//! 1. LED 1's animation is cancelled by giving it a colour instead: it goes dark, and the
//!    other three keep breathing, undisturbed.
//! 2. LED 1 gets its animation back. That needs a `start`, and `start` is chip-wide, so all
//!    four restart together from the beginning of their patterns.
//! 3. Every animation is cancelled at once with `stop`.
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
    BoostVoltage, Color, DriveMode, Lp5813, Lp5813Rgb, LsdThreshold, MaxCurrent, Out, Rgb,
    RgbAnimation, RgbAnimationBuilder, RgbLayout, TimeCode, Variant,
};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

const COLOURS: [Rgb; 4] = [
    Rgb::new(255, 0, 0),
    Rgb::new(0, 255, 0),
    Rgb::new(0, 0, 255),
    Rgb::new(255, 255, 255),
];

/// Off to `colour` and back, forever.
fn breathe(colour: Rgb) -> RgbAnimation {
    RgbAnimationBuilder::starting_at(Rgb::BLACK)
        .fade_to(colour, TimeCode::Ms1070)
        .fade_to(Rgb::BLACK, TimeCode::Ms1070)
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

    for (i, colour) in COLOURS.into_iter().enumerate() {
        leds.set_animation(i, &breathe(colour)).await.unwrap();
    }
    leds.start().await.unwrap();
    defmt::info!("all four breathing");
    Timer::after_secs(5).await;

    // Cancel one: a colour takes the LED off its animation. Black turns it off; any other
    // colour would hold it there instead.
    leds.set_color(1, Rgb::BLACK).await.unwrap();
    defmt::info!("LED 1 cancelled, the rest still breathing");
    Timer::after_secs(5).await;

    // Bring it back. The pattern registers still hold the animation, but handing the LED
    // back to its engines only takes effect on a start -- which restarts every LED.
    leds.set_animation(1, &breathe(COLOURS[1])).await.unwrap();
    leds.start().await.unwrap();
    defmt::info!("LED 1 back, all four restarted together");
    Timer::after_secs(5).await;

    // Cancel all of them: output stops immediately, on every LED at once.
    leds.stop().await.unwrap();
    defmt::info!("all stopped");

    loop {
        Timer::after_secs(1).await;
        let faults = leds.faults().await.unwrap();
        if faults.open.contains(&true) || faults.short.contains(&true) || faults.thermal {
            defmt::warn!("fault: {}", faults);
        }
    }
}
