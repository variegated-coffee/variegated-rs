#!/usr/bin/env bash
# Build the RP2350 firmware configurations that gate this branch and report the
# warning/error counts for each.
#
# **The contract is zero warnings and zero errors in all of them**, not a high-water mark.
# See "Zero warnings is part of the definition of done" in CLAUDE.md: any non-zero number
# below is a regression, in this repo or in a dependency, and is to be found rather than
# recorded here. When one rises, find out whose it is before anything else --
# `scripts/warning-report.py` reports a crate's *own* count, which is the one that must
# stay at zero. A dependency upgrade moving the totals is ordinary; a firmware
# contributing to them is not.
#
# Two configurations are NOT covered here and must be run by hand -- the comms firmware,
# via `scripts/build-comms-firmware.sh`, and the controller-lib host tests, which turn
# `hardware` and `defmt` off and so compile a different program:
#
#   cargo test-aarch64 -p variegated-controller-lib \
#       --no-default-features --features std,serde,double_boiler,single_group
#
# **This script's exit status is part of the gate**, which is what `RC` accumulates.
# `set -e` is deliberately absent: every build must run even after one fails, or the
# printed counts are incomplete.
#
# Usage: scripts/build-firmware.sh [output-dir]
set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$REPO/target/firmware-build-logs}"
mkdir -p "$OUT"

TARGET=thumbv8m.main-none-eabihf
RC=0

run() {
    local name="$1"; shift
    local log="$OUT/$name.log"
    # From the repo root, not a package directory: each firmware is its own workspace
    # member and is named with `-p`. Running here also means the root `.cargo/config.toml`
    # is the one that applies, so the arena size these builds get is the one a plain
    # root-level `cargo build` gets.
    ( cd "$REPO" && cargo build --target "$TARGET" "$@" ) >"$log" 2>&1
    local rc=$?
    local warns errs
    # `grep -c` exits 1 when the count is 0. That is not a failure here and must not
    # become one -- it is exactly the inversion `build-comms-firmware.sh` had.
    warns=$(grep -cE '^warning' "$log")
    errs=$(grep -cE '^error' "$log")
    echo "$name: exit=$rc warnings=$warns errors=$errs log=$log"
    # Both conditions, because they are not the same thing: cargo can fail without a
    # line matching `^error` (a linker or toolchain failure), and a log with `^error`
    # lines is a failed build whatever cargo said.
    if [ "$rc" -ne 0 ] || [ "$errs" -ne 0 ]; then
        RC=1
    fi
}

# Each firmware crate's `default` feature set *is* its machine's configuration, so the
# plain builds need no `--features` at all.
run gs3 -p variegated-gs3-firmware
run gs3_pwm_steam_valve -p variegated-gs3-firmware --features=pwm-steam-valve
run silvia -p variegated-silvia-firmware
# `character-display` is not part of the GS3's default set, so without this line the
# HD44780 driver and its renderer would not be compiled by any gate build -- and an
# optional feature nothing builds is one that rots. `pwm-leds` is named too even though it
# is now a default, so that this line keeps saying which optional peripherals it exists to
# cover rather than quietly depending on the default set to carry one of them.
run gs3_optional_peripherals -p variegated-gs3-firmware --features=character-display,pwm-leds
# Also not covered, and newly so: the `not(pwm-leds)` arm in `main.rs` that parks the
# TLC59108's eight channels off. Since `pwm-leds` joined the default set every gate build
# compiles the animation instead, and reaching the parking arm needs
# `--no-default-features` plus the whole set spelled out by hand -- the same shape of hole
# as `gravity` below. Three lines, but they are the ones that run on a machine built
# without the LEDs.
# The Silvia without its card, which `sd-card-pio-spi` joining the default set would
# otherwise leave uncovered -- exactly the shape of hole as `pwm-leds` above. It is the build
# that reaches every `#[cfg(not(feature = "sd-card-pio-spi"))]` twin: the three `None`s the
# controller gets, the transceiver's three parked arms, and the debug ops that answer "this
# build has no SD storage". It caught a real dead-code warning on the first pass.
#
# It now carries a second job. `gravity` left the Silvia's default set when
# `bluetooth-group-1-scale` replaced it, so this is the only build that compiles the I2C load
# cell, its Qwiic bus and that bus's interrupt struct -- and the only one that reaches the
# `not(gravity)` twins, since it is the counterpart to every other line here.
run silvia_no_sd_gravity -p variegated-silvia-firmware --no-default-features --features=rp235xb,gravity
# The GS3's `gravity`. Mutually exclusive with the default `bluetooth-group-1-scale`, so it
# needs `--no-default-features` and the rest of the set spelled out by hand.
#
# This was a documented hole in the gate, and it had already done what holes do: the feature's
# `PeripheralDefinition` was missing `support_timer`, so `--features gravity` had stopped
# compiling at all, and nothing noticed because nothing built it. Both machines' Gravity paths
# are now covered.
run gs3_gravity -p variegated-gs3-firmware --no-default-features \
    --features=rp235xb,tft-display,gear-pump,belka,sd-card-storage,pwm-leds,gravity
# The GS3 with the EyeSPI HMI board: buttons from its MCP23008, lights from its two LP5813s,
# and the carrier's own panel parts left alone. Refuses `pwm-leds`, which is in the default
# set, so this spells the rest of the set out by hand like `gs3_gravity` above. The only build
# that compiles `hmi_leds.rs` and every `eyespi-hmi` arm in `buttons.rs` and `main.rs`.
run gs3_eyespi_hmi -p variegated-gs3-firmware --no-default-features \
    --features=rp235xb,tft-display,gear-pump,belka,bluetooth-group-1-scale,sd-card-storage,eyespi-hmi

# The LP5813 driver's two RP2350 examples, compiled and linked. They are not default members
# and so this is the only build that sees them; see the note in the root `Cargo.toml` for why.
run lp5813_examples -p variegated-lp5813-examples

exit $RC
