//! The EyeSPI HMI board's button lights: an RGB LED behind each of the six panel buttons.
//!
//! Two LP5813s on the Qwiic bus drive them. The **A** lights buttons 1-3 and the **B** buttons
//! 4-6, each through the LEDs whose anodes are on its OUT0, OUT1 and OUT2. The LEDs are
//! ASMT-YTC7-0AA02s, whose three dies have pins of their own; the board ties each LED's anodes
//! to one scan line and puts green, red and blue on the matrix positions x0, x1 and x2, red on
//! x1 as TI recommends. See the constants below for how the chips are set up for them.
//!
//! **What** each light shows is decided by the panel host on the button task, and published on
//! [`BUTTON_LIGHTS`]; the rule itself is [`variegated_menu_content::panel::lights`], where it
//! is host-tested. This task only renders it: the palette, the animation shapes, and the chips.
//!
//! **Breathing and the hold effects run on the chips' own animation engines**, not on this
//! task. The A drives its oscillator out on SYNC and the B follows it, and every start goes to
//! the broadcast address, so the six lights breathe as one panel rather than two that drift.
//! The price is that a start is chip-wide: writing any animation restarts every breathing LED,
//! so a scene change -- the machine waking, a hold beginning -- restarts the breath with it.
//! That was the choice made over rendering frames from here. `variegated-lp5813`'s README lists
//! what is still unverified about the chips, and one item there bears on this task directly:
//! whether switching a light between solid and animated disturbs the others.

use embassy_futures::select::{select, Either};
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::i2c::I2c;
use variegated_menu_content::panel::lights::{ButtonLight, Effect, Tone, BUTTONS};
use variegated_hal::SyncSendRawMutex;
use variegated_lp5813::{
    BoostVoltage, ClampVoltage, ClampWindow, Color, Deghost, DriveMode, Error, Lp5813,
    Lp5813Broadcast, Lp5813Rgb, LsdThreshold, MaxCurrent, Out, PatternRepeat, Rgb, RgbAnimation,
    RgbAnimationBuilder, RgbFaults, RgbLayout, SyncMode, TimeCode,
};

use crate::QwiicI2CDevice;

/// What each button's light shows, published by the button task whenever it changes.
pub static BUTTON_LIGHTS: Watch<SyncSendRawMutex, [ButtonLight; BUTTONS], 1> = Watch::new();

/// LEDs per chip: the A has buttons 1-3, the B 4-6.
const LEDS_PER_CHIP: usize = 3;

/// How often the chips are checked for faults and for having been reset underneath us.
const HEALTH_PERIOD: Duration = Duration::from_secs(1);

// ----------------------------------------------------------------------------------------
// The LEDs: Broadcom (Avago) ASMT-YTC7-0AA02, a tricolour PLCC-6 with each die on its own
// anode and cathode pins. From its data sheet:
//
//                     red (AlInGaP)   green / blue (InGaN)
//   DC current max    50 mA           25 mA
//   peak current max  100 mA          100 mA        (10 % duty, 1 kHz)
//   Vf @ 20 mA        1.8 / 2.1 / 2.5 2.8 / 3.1 / 3.6 V   (min / typ / max)
//   Iv @ 20 mA, typ   330 mcd         840 / 160 mcd
//
// The current figures are **absolute maximum ratings**: limits never to be reached, not
// operating points. With three dies lit, the derating curve holds green and blue at 25 mA to
// about 45 C ambient, falling to about 5 mA at 100 C.
//
// The 100 mA peak rating does not apply here. It is specified at 10 % duty and 1 kHz, and the
// matrix drives each die at a third of every 24 kHz frame -- not that condition -- so every
// pulse is held to the DC rating instead.
// ----------------------------------------------------------------------------------------

/// Full-scale sink current: 25.5 mA, the chip's lower range, ±5 % device to device.
///
/// The lower range because the upper one, 51 mA, is over the green and blue dies' absolute
/// maximum across half its codes. Within this range what keeps them under it is the balance
/// below, whose green and blue codes are capped -- see the check there.
const MAX_CURRENT: MaxCurrent = MaxCurrent::Ma25_5;

// The caps below derate for **85 C ambient**: the LP5813's own rated maximum, past which the
// driver is out of specification and derating the LEDs further buys nothing. Behind an espresso
// machine's panel, 55 C was not a safe assumption.
//
// Read off the data sheet's three-die derating curve (figure 4a), rounded down, and taking
// every pulse as DC rather than leaning on the matrix's third-duty to average it -- that would
// rest on the board's thermal resistance, which nothing here knows. Each cap then leaves room
// for the LP5813's +5 % current tolerance under the derated figure.
//
// The cost is light: around 9 mA the dies give roughly half what they do at 20 mA (figure 3).

/// The most current code green or blue may be given: 90, or 9.0 mA.
///
/// InGaN derates from 25 mA at ~46 C to ~3.5 mA at 100 C, which is ~9.5 mA at 85 C; 9.0 mA is
/// 9.45 mA at +5 %.
const INGAN_MAX_CODE: u8 = 90;

/// The most current code red may be given: 150, or 15.0 mA.
///
/// AlInGaP derates from 50 mA at ~32 C to ~6 mA at 100 C, which is ~15.7 mA at 85 C; 15.0 mA
/// is 15.75 mA at +5 %.
const ALINGAP_MAX_CODE: u8 = 150;

/// VOUT, 4.2 V.
///
/// It has to cover the worst green or blue die (Vf 3.6 V max at 20 mA, and less at the 9.5 mA
/// they are actually given), the sink's headroom (0.11 V at 25.5 mA), and the scan switch,
/// which carries all three dies of the LED it is lighting (at most 3 x 25.5 mA x 1.4 ohm,
/// 0.11 V): 3.82 V at the outside, and 4.2 V leaves 0.4 V over that.
///
/// Not higher, because short detection compares a cathode against a fraction of VOUT. A red
/// die at its 1.8 V minimum leaves its cathode at 2.4 V; at 4.2 V that is 0.57 of VOUT, under
/// the 0.65 threshold below with room, where at 4.5 V it would be 0.60.
const BOOST_DECIVOLTS: u8 = 42;

/// Short detection at 0.65 x VOUT, TI's recommendation and the only threshold the red dies
/// clear with margin -- see [`BOOST_DECIVOLTS`].
const LSD_THRESHOLD: LsdThreshold = LsdThreshold::V0_65;

/// The de-ghosting clamp: during line changes, at VOUT - 1.5 V.
///
/// Below the lowest forward voltage on the board, red's 1.8 V, so the clamp itself can never
/// light a die, and as deep as that allows so it discharges the most.
const DEGHOST: Deghost = Deghost::Enabled { window: ClampWindow::LineChange, voltage: ClampVoltage::Minus1_5V };

/// Each colour's full-scale current code, for a white that looks white.
///
/// From the typical intensities above and the standard luminance weights of red, green and
/// blue in a white (0.213, 0.715, 0.072): the current each die needs is its weight over its
/// efficacy, which normalised to green is red 0.76, green 1, blue 0.53. Scaled so green sits
/// at [`INGAN_MAX_CODE`]; red, at 68, is well inside [`ALINGAP_MAX_CODE`].
///
/// **A starting point, to be tuned on the board.** Green's intensity bin spans 560-1125 mcd,
/// a factor of two, though each reel is from a single bin. Tune it downwards from here, or
/// raise red up to its cap, but never any colour past its cap -- the check below refuses to
/// build that.
const BALANCE: Rgb = Rgb::new(68, 60, 48);

// Brightness only ever scales the balance down, so capping the balance caps every current
// this task can set.
const _: () = assert!(
    BALANCE.r <= ALINGAP_MAX_CODE && BALANCE.g <= INGAN_MAX_CODE && BALANCE.b <= INGAN_MAX_CODE,
    "each colour is held under its derated current at 85 C ambient, with the LP5813's +5 % \
     tolerance on top; see INGAN_MAX_CODE and ALINGAP_MAX_CODE"
);

// The palette. Starting points, to be tuned against the real LEDs behind the real buttons.
const WHITE: Rgb = Rgb::WHITE;
const LIGHT_YELLOW: Rgb = Rgb::new(255, 200, 64);
const LIGHT_GREEN: Rgb = Rgb::new(96, 255, 96);
const RED: Rgb = Rgb::new(255, 0, 0);

fn colour(tone: Tone) -> Rgb {
    match tone {
        Tone::Sleep => WHITE,
        Tone::Heating => LIGHT_YELLOW,
        Tone::Ready => LIGHT_GREEN,
        Tone::Unavailable | Tone::Stop => RED,
    }
}

/// `colour` at roughly 30 %.
fn dimmed(colour: Rgb) -> Rgb {
    let scale = |c: u8| ((c as u16 * 77) / 255) as u8;
    Rgb::new(scale(colour.r), scale(colour.g), scale(colour.b))
}

/// Asleep: slow, and fully dark between breaths.
fn sleep_breath(colour: Rgb) -> RgbAnimation {
    RgbAnimationBuilder::starting_at(dimmed(colour))
        .fade_to(colour, TimeCode::Ms2060)
        .hold(TimeCode::Ms540)
        .fade_to(dimmed(colour), TimeCode::Ms2060)
        .hold(TimeCode::Ms1070)
        .build()
        .expect("four segments fit")
}

/// Awake and idle: a shallower, quicker breath that never goes dark, so a machine that is on
/// never looks like one that is asleep.
fn standby_breath(colour: Rgb) -> RgbAnimation {
    RgbAnimationBuilder::starting_at(dimmed(colour))
        .fade_to(colour, TimeCode::Ms1520)
        .hold(TimeCode::Ms360)
        .fade_to(dimmed(colour), TimeCode::Ms1520)
        .build()
        .expect("three segments fit")
}

/// A hold under way: up from dark to full over the time it still has to go, then held there.
fn hold_rising(colour: Rgb, ramp_ms: u16) -> RgbAnimation {
    RgbAnimationBuilder::starting_at(Rgb::BLACK)
        .fade_to(colour, TimeCode::at_least(ramp_ms).unwrap_or(TimeCode::Ms8050))
        .repeat(PatternRepeat::times(1).expect("1 is a count"))
        .build()
        .expect("one segment fits")
}

/// A hold that fired: two flashes, then dark.
fn hold_confirmed(colour: Rgb) -> RgbAnimation {
    RgbAnimationBuilder::starting_at(colour)
        .hold(TimeCode::Ms90)
        .jump_to(Rgb::BLACK)
        .hold(TimeCode::Ms90)
        .jump_to(colour)
        .hold(TimeCode::Ms90)
        .jump_to(Rgb::BLACK)
        .repeat(PatternRepeat::times(1).expect("1 is a count"))
        .build()
        .expect("seven segments fit")
}

/// How to put one light on its LED.
enum Render {
    Colour(Rgb),
    Animation(RgbAnimation),
}

fn render(light: ButtonLight) -> Render {
    let colour = colour(light.tone);
    match light.effect {
        Effect::Off => Render::Colour(Rgb::BLACK),
        Effect::Solid => Render::Colour(colour),
        Effect::Breathing if light.tone == Tone::Sleep => Render::Animation(sleep_breath(colour)),
        Effect::Breathing => Render::Animation(standby_breath(colour)),
        Effect::HoldRising { ramp_ms } => Render::Animation(hold_rising(colour, ramp_ms)),
        Effect::HoldConfirmed => Render::Animation(hold_confirmed(colour)),
    }
}

/// The three LEDs one chip drives: the first three of the common-anode matrix.
fn layout() -> RgbLayout<LEDS_PER_CHIP> {
    let four = RgbLayout::common_anode([Color::Green, Color::Red, Color::Blue])
        .expect("each colour once");
    let [first, second, third, _] = *four.leds();
    RgbLayout::new([first, second, third]).expect("distinct channels")
}

/// Brings one chip from whatever state it is in to lit-and-dark: reset, configured for three
/// scan lines, currents written, LEDs enabled.
///
/// Three scan lines, not four: nothing is wired to OUT3's anode positions, and scanning only
/// the three that are gives each LED a third of the frame instead of a quarter.
async fn set_up<I: I2c>(leds: &mut Lp5813Rgb<I, LEDS_PER_CHIP>, sync: SyncMode, name: &str) -> Result<(), Error<I::Error>> {
    // DIAGNOSTIC, for bringing up the EyeSPI HMI board: which step a failure happened in.
    // Remove once the board is up.
    let mut step = "reset";
    let result = async {
        let channels = leds.layout().channels();
        let chip = leds.chip_mut();
        chip.reset().await?;
        step = "enable";
        chip.enable().await?;

        let mut config = *chip.config();
        config.boost = BoostVoltage::from_decivolts(BOOST_DECIVOLTS).expect("4.2 V is in range");
        config.max_current = MAX_CURRENT;
        config.drive_mode = DriveMode::tcm(&[Out::Out0, Out::Out1, Out::Out2]).expect("distinct scan lines");
        config.lsd_threshold = LSD_THRESHOLD;
        config.deghost = DEGHOST;
        // Every light on the exponential curve: fades read as even steps, and the one breath
        // that fades to black -- the sleep breath -- is white, which the curve cannot tint.
        config.exponential = channels;
        config.sync = sync;
        step = "configure";
        chip.configure(config).await?;

        step = "set_balance";
        leds.set_balance(BALANCE).await?;
        step = "enable LEDs";
        leds.enable().await
    }
    .await;
    if result.is_err() {
        defmt::warn!("HMI LEDs: LP5813 {} failed at {}", name, step);
    }
    result
}

/// Both chips and the broadcast address, and what they are showing.
struct Panel {
    chips: [Lp5813Rgb<QwiicI2CDevice, LEDS_PER_CHIP>; 2],
    broadcast: Lp5813Broadcast<QwiicI2CDevice>,
    /// What each LED was last set to show, or `None` for "unknown, write it".
    shown: [Option<ButtonLight>; BUTTONS],
}

impl Panel {
    /// Both chips from scratch. The A first: it drives the clock the B follows, and the B
    /// should never be left following a SYNC line nothing is driving.
    async fn set_up(&mut self) -> Result<(), Error<<QwiicI2CDevice as embedded_hal_async::i2c::ErrorType>::Error>> {
        let [a, b] = &mut self.chips;
        set_up(a, SyncMode::Output, "A").await?;
        set_up(b, SyncMode::Input, "B").await?;
        self.shown = [None; BUTTONS];
        Ok(())
    }

    /// Writes every light that differs from what is showing, then starts all animations
    /// together if any was written.
    async fn show(&mut self, wanted: &[ButtonLight; BUTTONS]) -> Result<(), Error<<QwiicI2CDevice as embedded_hal_async::i2c::ErrorType>::Error>> {
        let mut animated = false;
        for (button, light) in wanted.iter().enumerate() {
            if self.shown[button] == Some(*light) {
                continue;
            }
            let leds = &mut self.chips[button / LEDS_PER_CHIP];
            let led = button % LEDS_PER_CHIP;
            match render(*light) {
                Render::Colour(colour) => leds.set_color(led, colour).await?,
                Render::Animation(animation) => {
                    leds.set_animation(led, &animation).await?;
                    animated = true;
                }
            }
            self.shown[button] = Some(*light);
        }
        if animated {
            self.broadcast.start().await?;
        }
        Ok(())
    }
}

/// Runs the button lights.
#[embassy_executor::task]
pub async fn hmi_led_task(
    a: Lp5813<QwiicI2CDevice>,
    b: Lp5813<QwiicI2CDevice>,
    broadcast: Lp5813Broadcast<QwiicI2CDevice>,
    checkin: variegated_checkin::CheckinHandle,
) {
    let mut panel = Panel {
        chips: [Lp5813Rgb::new(a, layout()), Lp5813Rgb::new(b, layout())],
        broadcast,
        shown: [None; BUTTONS],
    };
    let mut receiver = BUTTON_LIGHTS
        .receiver()
        .expect("the button lights watch has a receiver slot for the LED task");

    let mut wanted = [ButtonLight::OFF; BUTTONS];
    let mut set_up = false;
    let mut faults: [Option<RgbFaults<LEDS_PER_CHIP>>; 2] = [None, None];
    let mut next_health_check = Instant::now();

    defmt::info!("HMI LED task started");

    loop {
        checkin.good();

        if !set_up {
            match panel.set_up().await {
                Ok(()) => {
                    defmt::info!("HMI LEDs: both LP5813s set up");
                    set_up = true;
                }
                // Retried a health period later rather than on the next pass, which would be
                // at once: a board that is not answering should not have the bus hammered.
                Err(e) => {
                    defmt::warn!("HMI LEDs: set-up failed: {}", defmt::Debug2Format(&e));
                    next_health_check = Instant::now() + HEALTH_PERIOD;
                }
            }
        }

        // A failed write forgets what is showing, so the next pass writes all of it again
        // rather than trusting a half-applied scene.
        if set_up
            && let Err(e) = panel.show(&wanted).await
        {
            defmt::warn!("HMI LEDs: update failed: {}", defmt::Debug2Format(&e));
            panel.shown = [None; BUTTONS];
        }

        // Faults are polled -- the chips have no interrupt line -- and a chip that has lost
        // `chip_en` has been reset underneath us, by a boost thermal shutdown or a brown-out,
        // and needs setting up again from the start.
        if set_up && Instant::now() >= next_health_check {
            next_health_check = Instant::now() + HEALTH_PERIOD;
            for (index, leds) in panel.chips.iter_mut().enumerate() {
                match leds.chip_mut().is_alive().await {
                    Ok(true) => {}
                    Ok(false) => {
                        defmt::warn!("HMI LEDs: LP5813 {} lost its configuration; setting up again", index);
                        set_up = false;
                    }
                    Err(e) => defmt::warn!("HMI LEDs: LP5813 {} unreachable: {}", index, defmt::Debug2Format(&e)),
                }
                if let Ok(now) = leds.faults().await
                    && faults[index] != Some(now)
                {
                    defmt::info!("HMI LEDs: LP5813 {} faults: {}", index, now);
                    faults[index] = Some(now);
                }
            }
            if !set_up {
                continue;
            }
        }

        match select(receiver.changed(), Timer::at(next_health_check)).await {
            Either::First(lights) => wanted = lights,
            Either::Second(()) => {}
        }
    }
}
