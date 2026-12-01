# Building and flashing

Every machine has two processors, and each runs its own firmware:

- the **application processor**, an RP2350 (Cortex-M33), which runs the machine. It is
  flashed with probe-rs over SWD.
- the **comms processor**, an ESP32-C6 (RISC-V), which handles Wi-Fi, Bluetooth and the web
  interface. It is flashed with espflash over USB.

The two talk over the inter-processor link.

**The application firmware depends on your machine, so you pick one.** There are two, and
each is built for its own board's pin map, so the firmware has to match the board it is
flashed onto. The comms firmware is the same on both machines.

| Your machine                                                 | Application processor | Comms processor |
|--------------------------------------------------------------|---|---|
| La Marzocco GS3 (dual boiler), on the GS3 carrier board      | `variegated-gs3-firmware` | `variegated-comms-firmware` |
| Rancilio Silvia (single boiler), on the Silvia carrier board | `variegated-silvia-firmware` | `variegated-comms-firmware` |

A plain clone is all it takes: nothing has to be checked out next to this repository. The
forks it depends on are pinned git dependencies; see [Pinned forks](#pinned-forks).

## Prerequisites

- **Rust, via rustup.** Each half of the workspace pins its own toolchain in a
  `rust-toolchain.toml`:
  - the repository root: stable `1.95.0`, with the `thumbv8m.main-none-eabihf` target;
  - `firmwares/variegated-comms-firmware/`: `nightly-2026-07-29`, with `rust-src` and the
    `riscv32imac-unknown-none-elf` target.

  Run `rustup toolchain install` once in each of those two directories to install them.
- **For the application firmware:** [probe-rs](https://probe.rs), and a Femtoprobe (or another
  SWD probe; see [Flashing](#flashing)).
- **For the comms firmware:** [espflash](https://github.com/esp-rs/espflash), Node.js with
  npm, and a GitHub token with `read:packages` (the frontend's `@variegated-coffee` packages
  are published to GitHub Packages, which requires a token even for public packages).

## The application firmware: GS3 or Silvia

### Building

From the repository root, build the firmware for your machine:

```bash
cargo build --release -p variegated-gs3-firmware       # La Marzocco GS3
cargo build --release -p variegated-silvia-firmware    # Rancilio Silvia
```

The target comes from `.cargo/config.toml`, so `--target` is not needed. The ELF lands in
`target/thumbv8m.main-none-eabihf/release/<firmware name>`.

`cargo build --release` without `-p` builds both firmwares, along with every other RP2350
crate in `default-members`. That is how a change is checked, but you only flash one.

Each firmware's `default` feature set *is* its machine's configuration, so a plain build
needs no `--features`. The pin and sensor map is `board-cfg.toml` in the firmware's
directory, wired in by its `build.rs`.

**Never use `cargo build --workspace`.** The workspace spans both architectures, and
`--workspace` tries to build `esp-hal` for the Cortex-M33.

### Flashing

With the probe connected, run cargo from your machine's firmware directory:

```bash
# La Marzocco GS3
cd firmwares/variegated-gs3-firmware && cargo run --release

# Rancilio Silvia
cd firmwares/variegated-silvia-firmware && cargo run --release
```

The runner is `./probe-runner.sh`, set in that directory's `.cargo/config.toml`. It:

1. looks for exactly one Femtoprobe in `probe-rs list`, and stops if it finds none or
   several;
2. disables the RP2350's watchdog through the probe (`probe-rs write b32 0x400d8000 0x0`);
3. runs `probe-rs run --chip RP235x --protocol swd`, which flashes the image, resets the
   chip, and streams its defmt log until you press Ctrl-C.

With any other SWD probe, call probe-rs directly on your machine's ELF:

```bash
probe-rs run --chip RP235x --protocol swd \
    target/thumbv8m.main-none-eabihf/release/variegated-gs3-firmware     # or variegated-silvia-firmware
```

### GS3: which carrier and front panel

The GS3 firmware runs on two revisions of the carrier board, R0D and R1A. The front panel's
buttons come either from the HMI module or from the R0D's own panel parts: its button
expander, LED driver and LCD expander. Together, that makes three cases:

| Carrier | Front panel | Build |
|---|---|---|
| R0D | HMI module | The default feature set, which includes `eyespi-hmi` |
| R1A | HMI module | The default feature set, which includes `eyespi-hmi` |
| R0D | The R0D's own panel | Without `eyespi-hmi`; see [Building a non-default GS3](#building-a-non-default-gs3) |

**R1A has to use the HMI module.** It has no on-board MCP23017, and that is what the R0D's
own panel reads its buttons through. The only other way to give an R1A buttons would be a
backpack board, which has not been made yet. So the two features that drive the R0D's own
panel, `character-display` and `pwm-leds`, apply to an R0D without the HMI module and to
nothing else.

### GS3 features

| Feature | Default | What it does |
|---|:-:|---|
| `rp235xb` | ✓ | Selects the RP2350B, which the board uses. `rp235xa` and `rp2040` select other chips; nothing builds them. |
| `tft-display` | ✓ | The NV3007 TFT and its panel renderer. |
| `eyespi-hmi` | ✓ | Uses the HMI module as the front panel, for its buttons and their lights. Required on R1A. Without it, the R0D's own panel is used. See [The front panel](#the-front-panel-hmi-module-or-r0d-panel). |
| `gear-pump` | ✓ | The gear-pump upgrade: its speed is set by PWM, its RPM is read from its tachometer, and the stock rotary pump is held off. Without it, the stock rotary pump is switched on and off. The flow meter is read either way. |
| `belka` | ✓ | Readings from a Belka Portal (a BLE conductivity and temperature sensor), relayed by the comms processor. |
| `bluetooth-group-1-scale` | ✓ | A Bluetooth scale under group 1, reached through the comms processor. |
| `sd-card-storage` | ✓ | The shot log on a microSD card. |
| `character-display` | | R0D without the HMI module only. The 2x16 HD44780 LCD on the R0D's LCD expander (MCP23017, I2C 0x21). |
| `pwm-leds` | | R0D without the HMI module only. The breathing front-panel LEDs on the R0D's TLC59108 (I2C 0x40). |
| `pwm-steam-valve` | | PWM rather than on/off control of the steam valve, on R0D or R1A and with either front panel. The valve is driven by commands (`SetSteamValveOpenness`) and routine steps. On an R0D without the HMI module, the on-board button also cycles it through its positions. |
| `gravity` | | A Gravity scale over I2C. Build coverage only: the machine takes its weight from the Bluetooth scale. |

Two rules are enforced with `compile_error!`, because cargo features cannot express them:

- `gravity` and `bluetooth-group-1-scale` are mutually exclusive: the group has one scale.
- `eyespi-hmi` excludes `character-display` and `pwm-leds`, which drive parts of the R0D's
  own panel.

#### The front panel: HMI module or R0D panel

`eyespi-hmi` decides which board the six front-panel buttons are read from, and what lights
them. The TFT works the same way with either.

| | HMI module (`eyespi-hmi`, the default): R0D or R1A | R0D's own panel (without `eyespi-hmi`): R0D only |
|---|---|---|
| Buttons | The module's MCP23008, at 0x20 on the Qwiic bus (I2C0), with its interrupt on GPIO 21 | The R0D's MCP23017, at 0x20 on the internal bus (I2C1), with its interrupt on GPIO 20 |
| Button lights | RGB per button, from the module's two LP5813s | None per button. The R0D's TLC59108 LEDs breathe with `pwm-leds`, and are switched off without it |
| Character LCD | None | The 2x16 LCD with `character-display`. Without it, the LCD expander's display lines are driven low |
| R0D's on-board button (pin 7 of its button MCP23017) | Not read | Cycles the steam valve with `pwm-steam-valve`, and is not read otherwise |
| R0D's TLC59108 and LCD expander | Not touched | Initialised, then driven or parked as above |

### Building a non-default GS3

Adding an optional feature to the default set only needs `--features`. For example, either
carrier with the HMI module and a PWM steam valve:

```bash
cargo build --release -p variegated-gs3-firmware --features pwm-steam-valve
```

Dropping a default feature means passing `--no-default-features` and listing the rest of the
default set. For example, an R0D using its own panel, with breathing LEDs and a PWM steam
valve:

```bash
cargo build --release -p variegated-gs3-firmware --no-default-features \
    --features rp235xb,tft-display,gear-pump,belka,bluetooth-group-1-scale,sd-card-storage,pwm-leds,pwm-steam-valve
```

A machine with the stock pump leaves `gear-pump` out of the list in the same way.

### Silvia features

| Feature | Default | What it does |
|---|:-:|---|
| `rp235xb` | ✓ | Selects the RP2350B, which the board uses. `rp235xa` and `rp2040` select other chips; nothing builds them. |
| `bluetooth-group-1-scale` | ✓ | A Bluetooth scale under the group, reached through the comms processor. |
| `sd-card-pio-spi` | ✓ | The shot log on an SD card, in SPI mode on a PIO SPI master: both hardware SPI peripherals are already taken, by the display and the ADC bus. Enabled by `sd-card-pio-spi-trace`. |
| `sd-card-pio-spi-trace` | ✓ | Bring-up tracing: every SD command, response and data token goes to the debug log. Implies `sd-card-pio-spi`. **In the default set temporarily**, while the card is brought up on hardware, and to be removed once it identifies reliably. It produces thousands of lines per filesystem operation. |
| `gravity` | | The I2C load cell on the Qwiic connector. Build coverage only, as on the GS3. |

`gravity` and `bluetooth-group-1-scale` are mutually exclusive here too. To build the card
support without the tracing:

```bash
cargo build --release -p variegated-silvia-firmware --no-default-features \
    --features rp235xb,bluetooth-group-1-scale,sd-card-pio-spi
```

### Build-time settings

These are set in `[env]` in `.cargo/config.toml`. There are three copies of that file: the
repository root's and one in each RP2350 firmware's directory. Cargo reads the one nearest
the *current directory*, so the copies are kept identical. If you change one, change all
three.

| Variable | Value | Meaning |
|---|---|---|
| `CHRONO_TZ_TIMEZONE_FILTER` | `^(Europe/Stockholm\|UTC\|Etc/UTC)$` | Which time zones are compiled into the firmware. Building for a machine elsewhere means widening it; an exported value overrides the file. `variegated-timekeeping`'s host test pins what the default filter resolves to, so a wider filter fails that test. |
| `DEFMT_LOG` | `debug` | The defmt log level compiled in. |
| `EMBASSY_EXECUTOR_TASK_ARENA_SIZE` | `262144` | The embassy executor's task arena, in bytes. |

## The comms firmware: ESP32-C6

### Building

The first time, install the web frontend's dependencies. The firmware embeds the frontend:

```bash
cd firmwares/variegated-comms-firmware/frontend
export NPM_TOKEN=$(gh auth token)    # or any GitHub token with read:packages
npm ci
```

Then build, either through the script or from the crate's directory:

```bash
scripts/build-comms-firmware.sh      # from the repository root; reports warning counts

cd firmwares/variegated-comms-firmware
cargo build --profile comms-release
```

**It has to be built from its own directory**, which is what the script does.
`firmwares/variegated-comms-firmware/` has its own `rust-toolchain.toml` (the nightly) and
`.cargo/config.toml` (the RISC-V target and `-Z build-std`). Both cargo and rustup find
these by walking up from the current directory, so
`cargo build -p variegated-comms-firmware` from the root gets stable and the Cortex-M33
target, and fails. `firmwares/variegated-comms-firmware/scripts/cargo.sh` runs any cargo
command from the right directory.

`comms-release` rather than `--release`: only the root manifest's profiles count, and
`release` there belongs to the RP2350. The ELF lands in
`target/riscv32imac-unknown-none-elf/comms-release/variegated-comms-firmware`.

On each build where the firmware or the frontend has changed, the firmware's `build.rs`:

1. regenerates `frontend/src/schemas/schemas.ts` from the Rust wire types, then
2. runs `npm run build` (`tsc && vite build`) in `frontend/`.

`src/http.rs` embeds the resulting `frontend/dist` with `include_bytes!`. So the frontend
always matches the wire types, and a frontend that fails to type-check fails the firmware
build.

### Flashing

Connect the ESP32-C6's USB port, then:

```bash
cd firmwares/variegated-comms-firmware
cargo run --profile comms-release
```

The runner, set in that directory's `.cargo/config.toml`, is
`espflash flash --monitor --chip esp32c6 --log-format defmt --output-format oneline`. It
flashes the image and stays attached to show the defmt log. espflash finds the serial port
itself, and asks which one to use if there are several.

No Wi-Fi credentials are compiled in. They are held by the application processor and pushed
to the comms processor over the link. A machine with none stored joins no network until it
is provisioned over Improv (BLE).

### Features and build-time switches

The comms firmware has no optional cargo features. Its `default` set only selects the
ESP32-C6 in the `esp-*` crates. What varies between builds is set through the environment:

| Variable | Default | Meaning |
|---|---|---|
| `VARIEGATED_DEBUG_ALLOW_TCP_COMMANDS` | `1`, from the crate's `.cargo/config.toml` | When set, the debug server accepts commands over TCP. That path is unauthenticated and unencrypted; when the variable is unset, the code is not in the binary at all. Whether it is set is all that counts, not its value. Because the crate's config sets it, every build from that directory has the TCP path; leaving it out means deleting that line. Commands over USB are always enabled. |
| `VARIEGATED_FRONTEND_SKIP` | unset | Skip `npm run build`. An existing `frontend/dist` is then embedded as it is, and the build fails if there is none. |
| `VARIEGATED_SCHEMA_SKIP` | unset | Skip both the schema regeneration and the frontend build: for read-only checkouts and sandboxes. |
| `DEFMT_LOG` | `info` | The defmt log level compiled in. |

## Checking a change

| Script | What it checks |
|---|---|
| `scripts/build-firmware.sh` | Both RP2350 firmwares, in their default and several alternative configurations, plus the LP5813 driver's examples. |
| `scripts/build-comms-firmware.sh` | The comms firmware. |
| `scripts/test-host.sh` | Every host-testable suite. |
| `scripts/test-mbedtls.sh` | The shot-upload crate against real MbedTLS, in a Linux container. Needs Docker. |

The build scripts print warning and error counts per configuration, and the expectation is
zero of both. See "Zero warnings is part of the definition of done" in `CLAUDE.md`.

## Pinned forks

Four dependencies come from forks, pinned by commit in the root `Cargo.toml` (`[patch.crates-io]`) and
in the comms firmware's manifest:

| Crate | Repository | Why |
|---|---|---|
| `sdio` | [variegated-coffee/sdio](https://github.com/variegated-coffee/sdio), branch `spi-mode-fixes` | SPI mode does not work as published. |
| `exfat-slim` | [variegated-coffee/exfat-slim](https://github.com/variegated-coffee/exfat-slim), branch `variegated-pin` | Upstream's unpublished 0.6.0, which fixes a write-allocation bug in 0.5.0. |
| `esp-radio` | [variegated-coffee/esp-radio](https://github.com/variegated-coffee/esp-radio) | esp-radio 0.18.0 moved to bt-hci 0.10, which `trouble-host` 0.8 needs. |
| `esphome-device` | [variegated-coffee/esphome-device-rs](https://github.com/variegated-coffee/esphome-device-rs) | Not published to crates.io. |

The comments beside each entry in `Cargo.toml` explain in full. To move one forward, push
the change to the fork and update its `rev`; cargo updates `Cargo.lock` on the next build.
