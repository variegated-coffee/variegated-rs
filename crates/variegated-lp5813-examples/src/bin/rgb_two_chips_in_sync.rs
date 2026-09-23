//! Eight RGB LEDs on two LP5813s, running one animation as if they were one chip.
//!
//! Two things keep separate chips together:
//! - **One clock.** Chip A drives its 6 MHz oscillator out on SYNC, and chip B takes it in.
//!   Without that, each chip's animation timing comes from its own oscillator, and the two
//!   drift apart visibly within minutes.
//! - **One start.** The start command goes to the broadcast address, which both chips
//!   answer, so both begin on the same I2C transfer.
//!
//! The animation makes any drift easy to see: each LED runs the colour wheel one step ahead
//! of the one before it, so the eight together show a rainbow that turns. While the chips
//! stay in sync, the rainbow keeps its shape across the boundary between LEDs 3 and 4.
//!
//! Wiring, RP2350:
//! - I2C0: SDA on GP4, SCL on GP5, shared by both chips.
//! - GP6 drives both chips' EN pins.
//! - Chip A is an LP5813A (0x50-0x53) and chip B an LP5813B (0x54-0x57). Broadcast is at
//!   0x6C-0x6F.
//! - SYNC of chip A is wired to SYNC of chip B, and to nothing else.
//! - Each chip has four common-anode LEDs in the 4-scan matrix, with green, red and blue on
//!   `x0`, `x1` and `x2`.

#![no_std]
#![no_main]

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{self, I2c};
use embassy_rp::{bind_interrupts, peripherals::I2C0};
use embassy_sync::blocking_mutex::raw::NoopRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::Timer;
use variegated_lp5813::{
    BoostVoltage, Color, DriveMode, Error, Lp5813, Lp5813Rgb, LsdThreshold,
    MaxCurrent, Out, Rgb, RgbAnimation, RgbAnimationBuilder, RgbLayout, SyncMode, TimeCode,
    Variant,
};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    I2C0_IRQ => i2c::InterruptHandler<I2C0>;
});

/// The colour wheel's six corners, in order around it.
const WHEEL: [Rgb; 6] = [
    Rgb::new(255, 0, 0),
    Rgb::new(255, 255, 0),
    Rgb::new(0, 255, 0),
    Rgb::new(0, 255, 255),
    Rgb::new(0, 0, 255),
    Rgb::new(255, 0, 255),
];

/// Once around the wheel, starting `offset` corners in. Each LED gets the same timing, so
/// the offsets hold for as long as the chips' clocks agree.
fn wheel_from(offset: usize) -> RgbAnimation {
    let mut builder = RgbAnimationBuilder::starting_at(WHEEL[offset % 6]);
    for step in 1..=6 {
        builder = builder.fade_to(WHEEL[(offset + step) % 6], TimeCode::Ms1070);
    }
    builder.build().unwrap()
}

/// Everything short of `start` for one chip: its configuration, and the wheel on each of
/// its LEDs from `first_offset` on.
async fn set_up<I: embedded_hal_async::i2c::I2c>(
    i2c: I,
    variant: Variant,
    sync: SyncMode,
    first_offset: usize,
) -> Result<Lp5813Rgb<I>, Error<I::Error>> {
    let mut chip = Lp5813::new(i2c, variant);
    chip.reset().await?;
    chip.enable().await?;

    let mut config = *chip.config();
    config.boost = BoostVoltage::from_decivolts(45).unwrap();
    config.max_current = MaxCurrent::Ma25_5;
    config.drive_mode = DriveMode::tcm(&Out::ALL).unwrap();
    config.lsd_threshold = LsdThreshold::V0_65;
    config.sync = sync;
    chip.configure(config).await?;

    let layout = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue]).unwrap();
    let mut leds = Lp5813Rgb::new(chip, layout);
    leds.set_balance(Rgb::new(255, 204, 204)).await?;
    leds.enable().await?;
    for i in 0..4 {
        leds.set_animation(i, &wheel_from(first_offset + i)).await?;
    }
    Ok(leds)
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // EN low loses every register, so the pin is held for the whole program.
    let _en = Output::new(p.PIN_6, Level::High);
    Timer::after_millis(1).await;

    // One bus, three handles: chip A, chip B, and the broadcast address.
    let bus = I2c::new_async(p.I2C0, p.PIN_5, p.PIN_4, Irqs, i2c::Config::default());
    let bus = Mutex::<NoopRawMutex, _>::new(bus);

    // Chip A drives the clock and chip B follows it. Configure the source first, so the
    // follower never runs on a SYNC input with nothing driving it.
    let mut a = set_up(I2cDevice::new(&bus), Variant::A, SyncMode::Output, 0).await.unwrap();
    let mut b = set_up(I2cDevice::new(&bus), Variant::B, SyncMode::Input, 4).await.unwrap();

    Lp5813::broadcast(I2cDevice::new(&bus)).start().await.unwrap();
    defmt::info!("both chips started");

    loop {
        Timer::after_secs(1).await;
        for (name, leds) in [("A", &mut a), ("B", &mut b)] {
            let faults = leds.faults().await.unwrap();
            if faults.open.contains(&true) || faults.short.contains(&true) || faults.thermal {
                defmt::warn!("chip {}: fault: {}", name, faults);
            }
        }
    }
}
