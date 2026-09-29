//! What the light behind each of a panel's six buttons shows.
//!
//! For a panel with RGB button LEDs -- the GS3's EyeSPI HMI board. It moved here from
//! `variegated-gs3-panel` with the rest of the panel's behaviour: it is a rule, and a rule is
//! where the bugs are. A panel without button lights says so in its profile
//! ([`crate::MenuProfile::button_lights`]) and never asks.
//!
//! The caller measures and this decides. Whether a button does anything, whether a function
//! slot can run, and how long a hold has to go are all worked out by the host, which owns the
//! press table and the hold timer; [`button_lights`] only turns them into a [`ButtonLight`] per
//! button. The colours and animation shapes belong to the firmware, which is the only place
//! that knows the LEDs and their balance -- a [`Tone`] is a role, not a colour.

use variegated_controller_types::{BoilerControlMode, DualBoilerSingleGroupControllerBoilers, Status};

/// Buttons on the panel. Index *n* is button *n + 1*.
pub const BUTTONS: usize = 6;
/// The function buttons, 1-4, run routine slots 0-3 on the idle screen.
pub const FUNCTION_BUTTONS: usize = 4;
/// The button that starts and stops a brew, and opens the menu when held: button 5.
pub const BREW_BUTTON: usize = 4;
/// The water button, which captures the dose when held on the idle screen: button 6.
pub const WATER_BUTTON: usize = 5;

/// Whether the machine can be pulled on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Readiness {
    /// At temperature.
    Ready,
    /// Still heating.
    Heating {
        /// How long until ready, if anything knows.
        eta_seconds: Option<u32>,
    },
}

/// Whether the machine is ready to pull, from its boilers.
///
/// **Every boiler on temperature control, not just the brew one**: a steam boiler still
/// climbing means no steam, and a panel that said READY would be answering a narrower
/// question than the word does. One function, so the GS3's screen and its button lights --
/// which both ask -- cannot give two answers.
pub fn readiness(status: &Status) -> Readiness {
    /// How far below its setpoint a boiler is still heating rather than ready.
    ///
    /// Two degrees, and asymmetric: a boiler above its setpoint is overshooting, which is what
    /// a PID does on the way to settling, and is not a reason to withhold the word.
    const HEATING_BAND_C: f32 = 2.0;

    let boilers = [
        DualBoilerSingleGroupControllerBoilers::BrewBoiler,
        DualBoilerSingleGroupControllerBoilers::SteamBoiler,
    ];
    let heating = boilers.into_iter().filter_map(|b| status.get_boiler_status(b.as_index())).any(|boiler| {
        matches!(boiler.control_state.mode, BoilerControlMode::Temperature)
            && boiler.temperature.is_some_and(|temperature| {
                temperature < boiler.control_state.values.target_temperature - HEATING_BAND_C
            })
    });

    if heating {
        // No estimate: nothing in the firmware models a boiler's approach, and a number
        // invented here would be read as one that had been measured.
        Readiness::Heating { eta_seconds: None }
    } else {
        Readiness::Ready
    }
}

/// Whether the machine is running.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Power {
    /// Off, or in power-save standby: the machine is not heating.
    Sleep,
    /// On, heating or ready.
    On(Readiness),
}

/// The role a light is playing, which the firmware turns into a colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Tone {
    /// The machine is asleep.
    Sleep,
    /// On and still heating.
    Heating,
    /// On and ready to brew.
    Ready,
    /// A function button whose routine slot cannot run.
    Unavailable,
    /// The button that stops the brew in progress.
    Stop,
}

/// How a light shows its tone.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Effect {
    /// Dark: the button does nothing here.
    Off,
    /// Steadily lit.
    Solid,
    /// Breathing, as the machine rests.
    Breathing,
    /// A hold is under way: fading up over `ramp_ms`, when the hold fires.
    HoldRising {
        /// How long the hold still has to go, from the moment it was recognised.
        ramp_ms: u16,
    },
    /// The hold just fired: a double flash.
    HoldConfirmed,
}

/// What one button's light shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ButtonLight {
    /// How.
    pub effect: Effect,
    /// In which role.
    pub tone: Tone,
}

impl ButtonLight {
    /// Dark.
    pub const OFF: ButtonLight = ButtonLight { effect: Effect::Off, tone: Tone::Sleep };
}

/// Where a hold is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum HoldPhase {
    /// Held, and `ramp_ms` from firing.
    Rising {
        /// See [`Effect::HoldRising`].
        ramp_ms: u16,
    },
    /// Fired just now.
    Confirmed,
}

/// A hold that will do something when it fires.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Hold {
    /// The button being held, 0-5.
    pub button: usize,
    /// How far along.
    pub phase: HoldPhase,
}

/// Everything the lights depend on, resolved by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Scene {
    /// Whether the machine is running, and if so whether it is ready.
    pub power: Power,
    /// On the idle screen: no menu, no brew, no routine.
    pub idle: bool,
    /// A brew is in progress.
    pub brewing: bool,
    /// Whether each button does anything on the current screen.
    pub live: [bool; BUTTONS],
    /// Whether each function button's routine slot holds a routine that can run now.
    pub function_available: [bool; FUNCTION_BUTTONS],
    /// A hold under way or just fired, if it is one that does something.
    pub hold: Option<Hold>,
}

/// The six lights for `scene`.
///
/// In order of precedence:
/// 1. A hold shows on its own button, in the tone that button would otherwise have.
/// 2. Asleep, every button breathes.
/// 3. Idle, every button that does something breathes in the machine's tone -- except a
///    function button whose slot cannot run, which is solid [`Tone::Unavailable`].
/// 4. Anywhere else, the brew button is solid [`Tone::Stop`] while brewing, other buttons that
///    do something are solid in the machine's tone, and the rest are dark.
pub fn button_lights(scene: &Scene) -> [ButtonLight; BUTTONS] {
    let mut lights = [ButtonLight::OFF; BUTTONS];
    for (button, light) in lights.iter_mut().enumerate() {
        *light = resting(scene, button);
    }
    if let Some(hold) = scene.hold
        && let Some(light) = lights.get_mut(hold.button)
    {
        light.effect = match hold.phase {
            HoldPhase::Rising { ramp_ms } => Effect::HoldRising { ramp_ms },
            HoldPhase::Confirmed => Effect::HoldConfirmed,
        };
        // A hold on a button that would otherwise be dark still needs a colour to show in.
        if light.tone == Tone::Sleep && scene.power != Power::Sleep {
            light.tone = machine_tone(scene.power);
        }
    }
    lights
}

/// What `button` shows with no hold on it.
fn resting(scene: &Scene, button: usize) -> ButtonLight {
    let lit = |effect, tone| ButtonLight { effect, tone };
    if scene.power == Power::Sleep {
        return lit(Effect::Breathing, Tone::Sleep);
    }
    let tone = machine_tone(scene.power);
    if scene.idle {
        return match scene.function_available.get(button) {
            Some(false) => lit(Effect::Solid, Tone::Unavailable),
            _ if scene.live[button] => lit(Effect::Breathing, tone),
            _ => ButtonLight::OFF,
        };
    }
    if scene.brewing && button == BREW_BUTTON {
        return lit(Effect::Solid, Tone::Stop);
    }
    if scene.live[button] { lit(Effect::Solid, tone) } else { ButtonLight::OFF }
}

/// Heating or ready, for a machine that is on.
fn machine_tone(power: Power) -> Tone {
    match power {
        Power::On(Readiness::Ready) => Tone::Ready,
        Power::On(Readiness::Heating { .. }) => Tone::Heating,
        Power::Sleep => Tone::Sleep,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const READY: Power = Power::On(Readiness::Ready);
    const HEATING: Power = Power::On(Readiness::Heating { eta_seconds: Some(40) });

    fn idle(power: Power) -> Scene {
        Scene {
            power,
            idle: true,
            brewing: false,
            live: [true; BUTTONS],
            function_available: [true; FUNCTION_BUTTONS],
            hold: None,
        }
    }

    fn effects(lights: &[ButtonLight; BUTTONS]) -> [Effect; BUTTONS] {
        lights.map(|l| l.effect)
    }

    fn tones(lights: &[ButtonLight; BUTTONS]) -> [Tone; BUTTONS] {
        lights.map(|l| l.tone)
    }

    #[test]
    fn asleep_everything_breathes_white() {
        // Even buttons that do nothing asleep, and a function slot that could not run.
        let scene = Scene {
            live: [false, false, true, false, true, false],
            function_available: [false; FUNCTION_BUTTONS],
            ..idle(Power::Sleep)
        };
        let lights = button_lights(&scene);
        assert_eq!(effects(&lights), [Effect::Breathing; BUTTONS]);
        assert_eq!(tones(&lights), [Tone::Sleep; BUTTONS]);
    }

    #[test]
    fn idle_breathes_in_the_machine_tone() {
        assert_eq!(tones(&button_lights(&idle(HEATING))), [Tone::Heating; BUTTONS]);
        let ready = button_lights(&idle(READY));
        assert_eq!(tones(&ready), [Tone::Ready; BUTTONS]);
        assert_eq!(effects(&ready), [Effect::Breathing; BUTTONS]);
    }

    #[test]
    fn an_unavailable_function_button_is_solid_red_on_idle() {
        let scene = Scene { function_available: [true, false, true, false], ..idle(READY) };
        let lights = button_lights(&scene);
        let red = ButtonLight { effect: Effect::Solid, tone: Tone::Unavailable };
        assert_eq!(lights[1], red);
        assert_eq!(lights[3], red);
        assert_eq!(lights[0].effect, Effect::Breathing);
        // Only the function buttons have slots.
        assert_eq!(lights[BREW_BUTTON].effect, Effect::Breathing);
    }

    #[test]
    fn a_dead_button_is_dark_on_idle() {
        let scene = Scene { live: [true, true, true, true, true, false], ..idle(READY) };
        assert_eq!(button_lights(&scene)[WATER_BUTTON], ButtonLight::OFF);
    }

    #[test]
    fn brewing_the_stop_button_is_red_and_the_rest_steady() {
        let scene = Scene {
            idle: false,
            brewing: true,
            live: [true, true, true, true, true, false],
            // Irrelevant off the idle screen, where the function buttons are -/+/next/Return.
            function_available: [false; FUNCTION_BUTTONS],
            ..idle(READY)
        };
        let lights = button_lights(&scene);
        assert_eq!(lights[BREW_BUTTON], ButtonLight { effect: Effect::Solid, tone: Tone::Stop });
        assert_eq!(lights[WATER_BUTTON], ButtonLight::OFF);
        for light in &lights[..FUNCTION_BUTTONS] {
            assert_eq!(*light, ButtonLight { effect: Effect::Solid, tone: Tone::Ready });
        }
    }

    #[test]
    fn in_a_menu_live_buttons_are_steady_and_dead_ones_dark() {
        let scene = Scene {
            idle: false,
            live: [true, true, true, true, false, false],
            ..idle(HEATING)
        };
        let lights = button_lights(&scene);
        assert_eq!(effects(&lights)[..4], [Effect::Solid; 4]);
        assert_eq!(tones(&lights)[..4], [Tone::Heating; 4]);
        assert_eq!(lights[4..], [ButtonLight::OFF; 2]);
    }

    #[test]
    fn a_hold_shows_on_its_button_in_that_buttons_tone() {
        let rising = Some(Hold { button: BREW_BUTTON, phase: HoldPhase::Rising { ramp_ms: 950 } });
        let asleep = button_lights(&Scene { hold: rising, ..idle(Power::Sleep) });
        assert_eq!(
            asleep[BREW_BUTTON],
            ButtonLight { effect: Effect::HoldRising { ramp_ms: 950 }, tone: Tone::Sleep }
        );
        assert_eq!(asleep[0].effect, Effect::Breathing);

        let dose = Some(Hold { button: WATER_BUTTON, phase: HoldPhase::Confirmed });
        let lights = button_lights(&Scene { hold: dose, ..idle(READY) });
        assert_eq!(lights[WATER_BUTTON], ButtonLight { effect: Effect::HoldConfirmed, tone: Tone::Ready });
    }

    #[test]
    fn a_confirmation_outlives_the_screen_it_changed() {
        // The menu hold fires and the menu opens, where button 5 does nothing: the flash
        // still has a colour.
        let scene = Scene {
            idle: false,
            live: [true, true, true, true, false, false],
            hold: Some(Hold { button: BREW_BUTTON, phase: HoldPhase::Confirmed }),
            ..idle(HEATING)
        };
        assert_eq!(
            button_lights(&scene)[BREW_BUTTON],
            ButtonLight { effect: Effect::HoldConfirmed, tone: Tone::Heating }
        );
    }
}
