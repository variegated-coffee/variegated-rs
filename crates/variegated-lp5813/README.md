# variegated-lp5813

Async `no_std` driver for the TI LP5813: a boost converter, four outputs that drive up to
twelve LEDs by time-cross-multiplexing, and an autonomous animation engine per LED.

## What it covers

- **All four address variants** (A-D), plus a write-only **broadcast** handle
  (`Lp5813::broadcast`) that reaches every LP581x on the bus at once. Reads from the broadcast
  address can't be expressed, because several chips would answer.
- **Every drive topology:** direct, TCM with 1-4 scan lines, and mix. `DriveMode` rejects the
  combinations the chip would flag, and `DriveMode::available_channels` says which LEDs a
  wiring can light. The driver refuses to enable any other LED.
- **The whole configuration** as one `DeviceConfig`:
  - boost voltage and full-scale current;
  - PWM frequency, per-LED exponential curve and per-LED phase alignment;
  - scan blank time and SYNC direction;
  - the de-ghosting clamp;
  - open/short detection responses and the short threshold.
- **Manual dimming:** per-LED dot current and PWM, singly or as one burst.
- **Autonomous animation:**
  - typed patterns (`Animation`, `Aeu`, `TimeCode`);
  - start, stop, pause and resume;
  - read-back of the pattern, of the live PWM and phase, and a consistent `snapshot`.
- **Diagnostics:** open, short, thermal and configuration flags, clearing, `is_alive` for
  detecting a silent reset, and `probe`.
- **The register map**, public in `registers`.

On top of that sit two conveniences, both of which compile down to the calls above:

- **`AnimationBuilder`** describes a pattern as keyframes (`fade_to`, `hold`, `jump_to`) and
  packs up to twelve segments into the chip's three AEUs. **`RgbAnimationBuilder`** does the
  same with colours, producing the three per-die animations with identical timing.
- **`Lp5813Rgb`** drives the chip as RGB LEDs addressed by index, over an `RgbLayout` that says
  where each die is. `RgbLayout::common_anode` covers the usual 4-scan board. Current carries
  per-colour balance times per-LED brightness, and PWM carries the colour, so dimming never
  costs colour resolution.
- **Colour conversions** from and to embedded-graphics' `Rgb888` (feature
  `embedded-graphics`) and the `rgb` crate's `RGB8`, as used by smart-leds (feature `rgb`).

## Examples

RP2350 examples live in the sibling crate `variegated-lp5813-examples`. They're a separate
crate so the driver's host tests don't depend on `embassy-rp`.
- `rgb_colors` sets the four LEDs to red, green, blue and white.
- `rgb_animations` runs three autonomous animations: a white breath, a colour wheel, and a
  build-up with a double flash.
- `rgb_cancel_animation` cancels one LED's animation while the others keep running, brings
  it back, and then stops all of them.
- `rgb_two_chips_in_sync` runs an LP5813A and an LP5813B on one bus as eight LEDs. Chip A
  clocks chip B over SYNC, and one broadcast `start` starts both.

To run one, pick a runner from the root `.cargo/config.toml`, then:

```text
cargo run -p variegated-lp5813-examples --bin rgb_animations
```

## Things to know

- **EN is the board's business.** The driver only speaks I2C. Wait about 1 ms after EN goes
  high before the first transfer. EN low loses every register.
- **Configuration is two-phase.** `configure` writes the configuration registers and then
  sends the update command, which is what makes them take effect. Manual DC and PWM take
  effect immediately. Animation patterns take effect on `start`.
- **The driver keeps a copy of what it wrote.** It assumes a freshly made handle faces a chip
  in its reset state. If the chip may have been configured before, call `reset` or `resync`
  first.
- **One chip takes four I2C addresses**, one per 256-register page: variant A is 0x50-0x53,
  and broadcast is 0x6C-0x6F. 0x50-0x57 is also where 24-series EEPROMs, and by default the
  FDC1004, live.
- **The reset write reports lost arbitration, and the chip has still reset.** Measured on an
  RP2350: the chip's `chip_en` reads cleared straight afterwards and the bus is fine. `reset`
  takes that one error from that one write as success, after reading `chip_en` back on a
  single chip. On the broadcast address it can't read back, so it takes the error unchecked.
- **Transfers never cross a page boundary.** The documentation doesn't say whether
  auto-increment crosses one, so the driver splits there. Only the LED_A0 and LED_D1
  animation blocks straddle a boundary.

## Unverified on hardware

The documentation is silent or self-contradictory on these points. The driver takes the
reading in brackets:

- **Auto-increment across a page boundary.** (Assumed not to work; the driver splits.)
- **Where `stop` leaves the chip.** (STANDBY per the state diagram. The register map says
  INITIAL, in which case `chip_en` reads 0 afterwards.)
- **Repeat count 0**, for both the pattern and an AEU. (Passed through as written.)
- **Whether the start and end pauses repeat** with each pattern iteration.
- **Whether the update command covers `DEV_CONFIG_11` and `DEV_CONFIG_12`.** The register map
  says it covers 0x001-0x00B. (`configure` always sends it.)
- **Whether I2C works with EN low** in boost-bypass mode.
- **Whether an update command disturbs animations already running.** Switching one LED
  between set colour and animation is a configuration update. The documentation doesn't say
  whether that leaves the other LEDs' engines alone, restarts them, or stops them.
  (Assumed to leave them alone; `rgb_cancel_animation` shows which it is.)
- **A SYNC input with no clock on it.** (Assumed to fall back to the internal oscillator.)
- **LED names follow the pins regardless of scan order.** This drives
  `DriveMode::available_channels`.
