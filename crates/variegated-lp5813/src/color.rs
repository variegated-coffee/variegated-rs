//! The chip as up to four RGB LEDs rather than twelve channels.

use embedded_hal_async::i2c::I2c;

use crate::{Animation, Channel, ChannelMask, DeviceConfig, Error, Lp5813};

/// A colour, 8 bits per component.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Rgb {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
}

impl Rgb {
    /// All off.
    pub const BLACK: Rgb = Rgb::new(0, 0, 0);
    /// All full.
    pub const WHITE: Rgb = Rgb::new(255, 255, 255);

    /// The colour `(r, g, b)`.
    pub const fn new(r: u8, g: u8, b: u8) -> Rgb {
        Rgb { r, g, b }
    }

    const fn components(self) -> [u8; 3] {
        [self.r, self.g, self.b]
    }
}

#[cfg(feature = "embedded-graphics")]
impl From<embedded_graphics_core::pixelcolor::Rgb888> for Rgb {
    fn from(c: embedded_graphics_core::pixelcolor::Rgb888) -> Rgb {
        use embedded_graphics_core::pixelcolor::RgbColor;
        Rgb::new(c.r(), c.g(), c.b())
    }
}

#[cfg(feature = "embedded-graphics")]
impl From<Rgb> for embedded_graphics_core::pixelcolor::Rgb888 {
    fn from(c: Rgb) -> Self {
        Self::new(c.r, c.g, c.b)
    }
}

#[cfg(feature = "rgb")]
impl From<rgb::RGB8> for Rgb {
    fn from(c: rgb::RGB8) -> Rgb {
        Rgb::new(c.r, c.g, c.b)
    }
}

#[cfg(feature = "rgb")]
impl From<Rgb> for rgb::RGB8 {
    fn from(c: Rgb) -> Self {
        rgb::RGB8::new(c.r, c.g, c.b)
    }
}

/// The three animations that play one RGB LED, with identical timing. Build one with
/// [`crate::RgbAnimationBuilder`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RgbAnimation {
    /// The red die's animation.
    pub red: Animation,
    /// The green die's animation.
    pub green: Animation,
    /// The blue die's animation.
    pub blue: Animation,
}

/// One of the three dies in an RGB LED.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Color {
    /// Red.
    Red,
    /// Green.
    Green,
    /// Blue.
    Blue,
}

/// The channels one RGB LED's dies are on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RgbLed {
    /// The red die.
    pub red: Channel,
    /// The green die.
    pub green: Channel,
    /// The blue die.
    pub blue: Channel,
}

impl RgbLed {
    const fn channels(&self) -> [Channel; 3] {
        [self.red, self.green, self.blue]
    }

    /// The LED's three channels.
    pub const fn mask(&self) -> ChannelMask {
        ChannelMask::of(&self.channels())
    }
}

/// How an LED's brightness follows its PWM value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Curve {
    /// Brightness proportional to PWM. The reset state.
    #[default]
    Linear,
    /// Perceptually even steps, which makes fades look smoother, especially near black.
    ///
    /// Each die follows the curve separately. A fade between two mixed colours therefore
    /// passes through other hues on the way, which linear avoids. A fade in which all dies
    /// share one level, such as white to black, is unaffected.
    Exponential,
}

/// Why an [`RgbLayout`] could not be built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LayoutError {
    /// Two dies are on the same channel.
    SharedChannel(Channel),
    /// A colour order names the same colour twice.
    RepeatedColor(Color),
}

/// Where each of `N` RGB LEDs is wired.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RgbLayout<const N: usize> {
    leds: [RgbLed; N],
}

impl<const N: usize> RgbLayout<N> {
    /// A layout of arbitrarily wired LEDs, provided no channel is used twice.
    pub const fn new(leds: [RgbLed; N]) -> Result<Self, LayoutError> {
        let mut seen = 0u16;
        let mut i = 0;
        while i < N {
            let channels = leds[i].channels();
            let mut c = 0;
            while c < 3 {
                let bit = 1 << channels[c].index();
                if seen & bit != 0 {
                    return Err(LayoutError::SharedChannel(channels[c]));
                }
                seen |= bit;
                c += 1;
            }
            i += 1;
        }
        Ok(RgbLayout { leds })
    }

    /// The LEDs, in index order.
    pub const fn leds(&self) -> &[RgbLed; N] {
        &self.leds
    }

    /// Every channel the layout uses.
    pub fn channels(&self) -> ChannelMask {
        self.leds.iter().fold(ChannelMask::EMPTY, |mask, led| mask | led.mask())
    }
}

impl RgbLayout<4> {
    /// Four common-anode RGB LEDs in the 4-scan matrix. LED *k* has its anode on OUT*k*, and
    /// its three cathodes are the matrix digits 0, 1 and 2, carrying the colours in `order`.
    ///
    /// TI recommends red on digit 1, so a typical board is `[Green, Red, Blue]`: LED 0 is
    /// then green on `A0`, red on `A1` and blue on `A2`.
    pub const fn common_anode(order: [Color; 3]) -> Result<Self, LayoutError> {
        let [a, b, c] = order;
        if a as u8 == b as u8 || a as u8 == c as u8 {
            return Err(LayoutError::RepeatedColor(a));
        }
        if b as u8 == c as u8 {
            return Err(LayoutError::RepeatedColor(b));
        }
        let (red, green, blue) = (digit(order, Color::Red), digit(order, Color::Green), digit(order, Color::Blue));
        let mut leds = [RgbLed { red: Channel::A0, green: Channel::A0, blue: Channel::A0 }; 4];
        let mut k = 0;
        while k < 4 {
            let base = 4 + 3 * k;
            leds[k] = RgbLed {
                red: Channel::ALL[base + red],
                green: Channel::ALL[base + green],
                blue: Channel::ALL[base + blue],
            };
            k += 1;
        }
        Ok(RgbLayout { leds })
    }
}

/// Where `color` sits in an order that holds each colour once.
const fn digit(order: [Color; 3], color: Color) -> usize {
    if order[0] as u8 == color as u8 {
        0
    } else if order[1] as u8 == color as u8 {
        1
    } else {
        2
    }
}

/// Fault flags, per LED.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct RgbFaults<const N: usize> {
    /// A thermal shutdown occurred.
    pub thermal: bool,
    /// The chip rejected the drive mode configuration.
    pub config_error: bool,
    /// LEDs with at least one die detected open.
    pub open: [bool; N],
    /// LEDs with at least one die detected shorted.
    pub short: [bool; N],
}

/// Which register run a per-channel value goes to.
#[derive(Clone, Copy)]
enum Run {
    ManualDc,
    ManualPwm,
    AutoDc,
}

/// An LP5813 driven as `N` RGB LEDs, addressed by index.
///
/// Dot current and PWM are split by purpose:
/// - **Current** carries the per-colour balance ([`Self::set_balance`]) scaled by each LED's
///   brightness ([`Self::set_brightness`]). It is written to both the manual and the
///   autonomous current registers, so a colour looks the same set by hand or animated.
/// - **PWM** carries the colour, at the full 8 bits whatever the brightness.
///
/// Set the chip up first: `chip_en` and a [`crate::DriveMode`] that can light the layout,
/// usually TCM on all four OUTs. [`Self::enable`] then lights the layout. The chip is
/// reachable through [`Self::chip_mut`] for anything this does not cover.
///
/// An LED shows a set colour or plays an animation, and the last call decides which:
/// [`Self::set_color`] and [`Self::set_colors`] set colours, and [`Self::set_animation`]
/// hands the LED to its animation engines. The mode change is a configuration update,
/// which is sent only when the mode actually changes.
pub struct Lp5813Rgb<I2C, const N: usize = 4> {
    chip: Lp5813<I2C>,
    layout: RgbLayout<N>,
    balance: Rgb,
    brightness: [u8; N],
}

impl<I2C, const N: usize> Lp5813Rgb<I2C, N> {
    /// Drives `chip` as the LEDs in `layout`, at white balance and full brightness. Sends
    /// nothing.
    pub fn new(chip: Lp5813<I2C>, layout: RgbLayout<N>) -> Self {
        Lp5813Rgb { chip, layout, balance: Rgb::WHITE, brightness: [255; N] }
    }

    /// The layout.
    pub fn layout(&self) -> &RgbLayout<N> {
        &self.layout
    }

    /// The chip.
    pub fn chip(&self) -> &Lp5813<I2C> {
        &self.chip
    }

    /// The chip, for anything the RGB layer does not cover.
    pub fn chip_mut(&mut self) -> &mut Lp5813<I2C> {
        &mut self.chip
    }

    /// Gives the chip back.
    pub fn into_inner(self) -> Lp5813<I2C> {
        self.chip
    }

    fn led<E>(&self, i: usize) -> Result<RgbLed, Error<E>> {
        self.layout.leds.get(i).copied().ok_or(Error::OutOfRange)
    }

    /// LED `i`'s dot currents: the balance scaled by its brightness, rounded.
    fn currents(&self, i: usize) -> [u8; 3] {
        self.balance.components().map(|c| ((c as u16 * self.brightness[i] as u16 + 127) / 255) as u8)
    }
}

impl<I2C: I2c, const N: usize> Lp5813Rgb<I2C, N> {
    /// Enables the layout's channels and writes every LED's currents. Fails without writing
    /// anything if the drive mode cannot light one of them.
    ///
    /// Nothing lights until a colour is set: PWM resets to 0.
    pub async fn enable(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.enable_channels(self.layout.channels()).await?;
        self.write_currents(0..N).await
    }

    /// Disables the layout's channels.
    pub async fn disable(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.disable_channels(self.layout.channels()).await
    }

    /// Sets each colour's full-scale current, as a fraction of the chip's maximum current,
    /// for every LED. This is where differing die efficiencies are balanced out.
    pub async fn set_balance(&mut self, balance: Rgb) -> Result<(), Error<I2C::Error>> {
        self.balance = balance;
        self.write_currents(0..N).await
    }

    /// Scales LED `i`'s currents, leaving its colour's full PWM resolution intact.
    pub async fn set_brightness(&mut self, i: usize, brightness: u8) -> Result<(), Error<I2C::Error>> {
        self.led(i)?;
        self.brightness[i] = brightness;
        self.write_currents(i..i + 1).await
    }

    /// Shows `color` on LED `i`, taking it off its animation if it was running one.
    ///
    /// If the LED is already showing a set colour, this is one write. Taking it off an
    /// animation also costs a configuration update, sent after the colour so the LED never
    /// shows a stale one.
    pub async fn set_color(&mut self, i: usize, color: Rgb) -> Result<(), Error<I2C::Error>> {
        let led = self.led(i)?;
        let mut image = [None; 16];
        place(&mut image, &led, color.components());
        self.write_image(Run::ManualPwm, &image).await?;
        self.update_config(|c| c.autonomous = c.autonomous & !led.mask()).await
    }

    /// Shows a colour on every LED, in as few transfers as the layout allows: one for the
    /// common-anode layout, plus a single configuration update if any LED was animated.
    pub async fn set_colors(&mut self, colors: &[Rgb; N]) -> Result<(), Error<I2C::Error>> {
        let mut image = [None; 16];
        for (led, color) in self.layout.leds.iter().zip(colors) {
            place(&mut image, led, color.components());
        }
        self.write_image(Run::ManualPwm, &image).await?;
        let all = self.layout.channels();
        self.update_config(|c| c.autonomous = c.autonomous & !all).await
    }

    /// Gives LED `i` an animation, which plays from the next [`Self::start`].
    ///
    /// The LED stays dark until then. A start while other LEDs are already animating
    /// restarts them too, so set every animation first and start once.
    pub async fn set_animation(&mut self, i: usize, animation: &RgbAnimation) -> Result<(), Error<I2C::Error>> {
        let led = self.led(i)?;
        self.chip.set_animation(led.red, &animation.red).await?;
        self.chip.set_animation(led.green, &animation.green).await?;
        self.chip.set_animation(led.blue, &animation.blue).await?;
        self.update_config(|c| c.autonomous = c.autonomous | led.mask()).await
    }

    /// Sets the dimming curve for LED `i`. It applies to set colours and animations alike.
    pub async fn set_curve(&mut self, i: usize, curve: Curve) -> Result<(), Error<I2C::Error>> {
        let mask = self.led(i)?.mask();
        self.update_config(|c| {
            c.exponential = match curve {
                Curve::Linear => c.exponential & !mask,
                Curve::Exponential => c.exponential | mask,
            }
        })
        .await
    }

    /// Applies `change` to the chip's configuration, and sends it only if it changed.
    async fn update_config(&mut self, change: impl FnOnce(&mut DeviceConfig)) -> Result<(), Error<I2C::Error>> {
        let mut config = *self.chip.config();
        change(&mut config);
        if config == *self.chip.config() {
            return Ok(());
        }
        self.chip.configure(config).await
    }

    /// Starts every autonomous LED's animation, or restarts it with the latest patterns. All
    /// three dies of an LED start on this one command and run from one clock, so they stay
    /// in step.
    pub async fn start(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.start().await
    }

    /// Stops LED output immediately. See [`Lp5813::stop`].
    pub async fn stop(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.stop().await
    }

    /// Freezes every animation.
    pub async fn pause(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.pause().await
    }

    /// Resumes paused animations.
    pub async fn resume(&mut self) -> Result<(), Error<I2C::Error>> {
        self.chip.resume().await
    }

    /// Reads the fault flags and attributes them to LEDs.
    pub async fn faults(&mut self) -> Result<RgbFaults<N>, Error<I2C::Error>> {
        let faults = self.chip.faults().await?;
        let hit = |flags: ChannelMask| self.layout.leds.map(|led| !(flags & led.mask()).is_empty());
        Ok(RgbFaults {
            thermal: faults.thermal,
            config_error: faults.config_error,
            open: hit(faults.open),
            short: hit(faults.short),
        })
    }

    async fn write_currents(&mut self, leds: core::ops::Range<usize>) -> Result<(), Error<I2C::Error>> {
        let mut image = [None; 16];
        for i in leds {
            place(&mut image, &self.layout.leds[i], self.currents(i));
        }
        self.write_image(Run::ManualDc, &image).await?;
        self.write_image(Run::AutoDc, &image).await
    }

    /// Writes every set value in `image`, indexed by channel, one burst per consecutive run.
    async fn write_image(&mut self, run: Run, image: &[Option<u8>; 16]) -> Result<(), Error<I2C::Error>> {
        let mut i = 0;
        while i < image.len() {
            let len = image[i..].iter().take_while(|v| v.is_some()).count();
            if len == 0 {
                i += 1;
                continue;
            }
            let mut values = [0u8; 16];
            for (value, set) in values.iter_mut().zip(&image[i..i + len]) {
                *value = set.unwrap_or_default();
            }
            let (first, values) = (Channel::ALL[i], &values[..len]);
            match run {
                Run::ManualDc => self.chip.write_manual_dc(first, values).await?,
                Run::ManualPwm => self.chip.write_manual_pwm(first, values).await?,
                Run::AutoDc => self.chip.write_auto_dc(first, values).await?,
            }
            i += len;
        }
        Ok(())
    }
}

/// Puts one LED's red, green and blue values at its channels in a per-channel image.
fn place(image: &mut [Option<u8>; 16], led: &RgbLed, values: [u8; 3]) {
    for (ch, value) in led.channels().into_iter().zip(values) {
        image[ch.index()] = Some(value);
    }
}
