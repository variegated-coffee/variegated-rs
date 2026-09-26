#![no_std]
#![no_main]

mod rotary;
mod display;

extern crate alloc;

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;
use core::fmt::Debug;
use core::pin::Pin;
use defmt::{info, unwrap, warn};
use heapless::index_map::FnvIndexMap;
#[cfg(feature = "gravity")]
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::{Executor, Spawner};
use embassy_rp::gpio::Level::{High, Low};
use embassy_rp::gpio::{Input, Output, Pull};
use embassy_rp::{dma, pio, pwm, spi, uart, usb, watchdog, Peri};
// Split out of the list above: the only things naming `i2c` are the Qwiic bus and its
// interrupt, and both go with the Gravity.
#[cfg(feature = "gravity")]
use embassy_rp::i2c;
use embassy_rp::spi::{Async, Phase, Polarity, Spi};
use embedded_alloc::LlffHeap as Heap;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::mutex::Mutex;
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};
use variegated_ads124s08::{WaitStrategy, ADS124S08};
use variegated_checkin::watch;
use variegated_hal::{Boiler, Group, WithTask, PeripheralRegistry, SensorReading};
use variegated_hal::gpio::gpio_binary_heating_element::{GpioBinaryHeatingElement, GpioBinaryHeatingElementControl};
use variegated_hal::noop::NoopOutputPin;
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDevice;
use embassy_rp::pwm::InputMode;
use embassy_rp::uart::BufferedUart;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_sync::watch::{Watch};
use embassy_time::{Delay, Duration, Timer};
use variegated_adc_tools::ConversionParameters;
use variegated_controller_lib::single_boiler_single_group::{SingleBoilerSingleGroupPersistentConfiguration, SingleBoilerSingleGroupController};
use variegated_ads124s08::registers::{IDACMagnitude, IDACMux, Mux, PGAGain, ReferenceInput};
use variegated_hal::adc::ads124s08::Ads124S08Sensor;
use variegated_hal::adc::ads124s08::MeasurementType::{RatiometricLowSide, SingleEnded};
use variegated_hal::machine_mechanism::single_boiler_mechanism::{SingleBoilerBrewMechanism, SingleBoilerMechanism, SingleBoilerServiceMechanism};
use embassy_rp::bind_interrupts;
#[cfg(feature = "gravity")]
use embassy_rp::i2c::I2c;
use embassy_rp::pio::Pio;
use embassy_rp::pio_programs::rotary_encoder::{PioEncoder, PioEncoderProgram};
use embassy_sync::pubsub::{PubSubChannel, Subscriber};
use futures::future::join_all;
use w25q32jv::W25q32jv;
// The trait is aliased because `RoutineRepository` is taken here by the mutex alias below,
// which is what the rest of this firmware passes around. `storage_task` needs the trait in
// scope to call `optimize_storage`.
use variegated_controller_lib::routine::{
    create_blind_basket_hydraulic_calibration_routine,
    create_open_group_hydraulic_calibration_routine, SequentialStorageRoutineRepository,
    RoutineRepository as RoutineRepositoryTrait,
};
// `ScheduleStore` is the trait; the alias below shadows nothing, but it is imported under its
// own name here to match how `RoutineRepository` is handled directly above.
use variegated_controller_lib::schedule::{run_schedule, ScheduleStore as ScheduleStoreTrait, SequentialStorageScheduleStore};
use variegated_controller_lib::settings::SettingsStorage;
use variegated_controller_types::{Configuration, DutyCycleType, FlowRateType, InputCommand, InputVolumeType, MachineCommand, MachineDefinition, PressureType, RPMType, Status, StorageCommand, TemperatureType, WeightType, BoilerDefinition, GroupDefinition, BoilerType, SensorCapability, ActuatorCapability, ControlModeCapability, PeripheralDefinition, PeripheralType};
use variegated_controller_types::SingleGroupControllerGroups::SingleGroup;
#[cfg(feature = "gravity")]
use variegated_gravity_driver::{Gravity, Channel as GravityChannel};
use variegated_hal::gpio::gpio_command_sender::{GpioCommandSender, GpioStatusLambdaCommandSender};
use variegated_hal::gpio::gpio_pwm_frequency_counter::GpioTransformingFrequencyCounter;
use variegated_hal::gpio::gpio_binary_solenoid_valve::GpioBinarySolenoidValve;
use variegated_hal::scale::ScaleController;
// The cross-executor raw mutex. Not otherwise needed on this single-core board, but
// `BluetoothScaleController`'s `Send` futures rule out `NoopRawMutex` -- see the note on
// `BLUETOOTH_SCALE_COMMAND_CHANNEL`.
use variegated_hal::SyncSendRawMutex;
#[cfg(feature = "gravity")]
use variegated_hal::scale::gravity;
#[cfg(feature = "gravity")]
use variegated_hal::scale::gravity::{GravityController, GravityDevice, GravityStatusProvider};
#[cfg(feature = "bluetooth-group-1-scale")]
use variegated_hal::scale::bluetooth::{
    BluetoothScale, BluetoothScaleController, BluetoothScaleStatusProvider, BluetoothScaleUpdate,
};
use variegated_instrumentation::{define_counters, define_indicators, PerformanceCounters, PerformanceIndicators};
use variegated_comms::esp_transceiver_main;
use variegated_controller_types::shot_upload::ShotUploadConfig;
use variegated_controller_types::wifi::StoredWifiCredentials;
// The snapshot payload types are gone from here: building a `DebugStateSnapshot` is now
// `variegated_debug::snapshot`'s job, and this binary supplies only the three values it
// alone knows.
use variegated_controller_types::debug::DebugEvent;
use variegated_controller_types::debug_command::{AppDebugOp, DebugCommand};
use variegated_debug::bus;
use variegated_debug::checkin::CheckinReporter;
use variegated_debug::sampler::{set_sample_interval_ms, Sampler};
use variegated_debug::usb_cdc::{self, DebugUsbResources};
use crate::rotary::{UIStatus};

#[cfg(feature = "gravity")]
pub const GRAVITY_PERIPHERAL_ID: u16 = 0x5C1E;

/// The scale under the group, owned by the comms processor.
///
/// **This must equal `BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID` in the comms firmware's
/// `config.rs`.** The two firmwares are separate binaries on separate chips, so the compiler
/// cannot check it; a mismatch is silent, and shows up as weights that arrive over the UART
/// and are dropped by the dispatcher for want of a matching id.
///
/// The id names a *role*, not a make of scale -- whatever sits under this machine's spout,
/// ACAIA or Bookoo. It is `GROUP_1` in the shared vocabulary even though this machine has
/// only one group, because the number has to agree across both processors and the web UI.
#[cfg(feature = "bluetooth-group-1-scale")]
pub const BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID: u16 = 0xB5C0;

/// A Bluetooth input device -- a dial or keypad that drives this machine's UI.
///
/// **This must equal `BLUETOOTH_INPUT_DEVICE_PERIPHERAL_ID` in the comms firmware's
/// `config.rs`.** The two firmwares are separate binaries on separate chips, so the compiler
/// cannot check it; a mismatch is silent, and shows up as a dial that pairs, connects, and
/// then moves nothing.
///
/// Not behind a feature, unlike the scales above. Those name hardware either fitted to this
/// machine or not, and the build says which. An input device is an accessory: whether one
/// exists is expressed by whether the user has associated one, and the role has to be
/// offered in the association UI before they can.
pub const BLUETOOTH_INPUT_DEVICE_PERIPHERAL_ID: u16 = 0xBA1D;

// The group has one scale, and the two implementations cannot share it.
//
// It is not just that `Group` has a single `scale_controller` and a single
// `output_weight_sensor` -- an ordering could pick a winner for those. It is that
// `GravityDevice` and `BluetoothScale` are both *senders* on `OUTPUT_WEIGHT_SIGNAL`,
// and a `Watch` keeps whatever was written last. Two producers at different rates
// would interleave into a weight series belonging to neither scale, and brew-by-weight
// would read it as one. That failure is invisible until a shot goes wrong, so it is
// refused at compile time instead.
#[cfg(all(feature = "gravity", feature = "bluetooth-group-1-scale"))]
compile_error!(
    "features `gravity` and `bluetooth-group-1-scale` are mutually exclusive: both publish \
     to the group's weight watch, and the group has only one scale. Pick one."
);

/// Whichever scale this build's group actually has, for consumers that care about "the
/// group scale" rather than about a particular make of one -- the display's connection
/// indicator being the only one today.
#[cfg(feature = "bluetooth-group-1-scale")]
pub const GROUP_SCALE_PERIPHERAL_ID: u16 = BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID;
#[cfg(all(feature = "gravity", not(feature = "bluetooth-group-1-scale")))]
pub const GROUP_SCALE_PERIPHERAL_ID: u16 = GRAVITY_PERIPHERAL_ID;

// Beside the trait it implements. `CommsDeviceDispatcher` carries an `Option` per comms-fed
// device, so this machine names one type whether or not it has a Bluetooth scale -- the
// scale arm is simply `None` in a `gravity` build.
use variegated_controller_lib::external_sensor_dispatcher::CommsDeviceDispatcher;

// The shot-log request path. Ungated, unlike the SD types below: `esp_transceiver_task`
// names these in its signature and that signature exists in every build -- the arms are
// `None` when there is no card, which is what makes the transceiver answer a request with
// `CardNotPresent` rather than drop it.
use variegated_controller_lib::shot_log_query::{ShotLogQuery, ShotLogReply};
#[cfg(feature = "sd-card-pio-spi")]
use variegated_controller_lib::sd_card::probe_volume_start;
#[cfg(feature = "sd-card-pio-spi")]
use variegated_controller_lib::sd_card_pio_spi::{
    mount_pio_spi_sd_card, new_pio_spi_sd_card_device_with_pins, reacquire_pio_spi_sd_card,
    SdCardPioSpiBlockDevice, SdCardPioSpiShotLogStorage,
};
#[cfg(feature = "sd-card-pio-spi")]
use variegated_controller_lib::shot_log_storage::{
    format_card, handle_shot_log_query, run_self_test, ShotLogStorage, ShotLogStorageError,
};

variegated_board_cfg::aliased_bind_interrupts!(struct Irqs {
    // Buffered, not DMA. The ESP link carries a byte stream whose frames are delimited by
    // COBS sentinels, not by length, and a DMA read has to be told a length up front -- so
    // it delivered nothing until a fixed block was full, which held complete keypresses
    // hostage to unrelated traffic. `BufferedUart`'s ISR drains the FIFO into a ring and
    // hands the reader whatever has arrived. See `variegated_comms`'s reader loop.
    EspIrq => uart::BufferedInterruptHandler<Esp32PeripheralsUart>;
    RotaryEncoderPioIrq => pio::InterruptHandler<RotaryEncoderPeripheralsPio>;
    // embassy-rp 0.10 made async DMA interrupt-driven, so every DMA channel
    // passed to `Spi::new` needs a handler. All RP2350 channels share DMA_IRQ_0,
    // and they must be bound in this struct because only one struct may bind a
    // given interrupt and each constructor wants a single type covering every
    // interrupt it uses.
    //
    // Channels track the `dma_tx`/`dma_rx` entries in board-cfg.toml:
    //   CH0/CH1 internal_spi_bus, CH2/CH3 display, CH6/CH7 sd_card (PIO data
    //   path). CH4/CH5 were the esp32 uart's and are now free: that link is a
    //   `BufferedUart`, which is interrupt-driven and takes no DMA channel.
    DmaIrq => dma::InterruptHandler<embassy_rp::peripherals::DMA_CH0>,
              dma::InterruptHandler<embassy_rp::peripherals::DMA_CH1>,
              dma::InterruptHandler<embassy_rp::peripherals::DMA_CH2>,
              dma::InterruptHandler<embassy_rp::peripherals::DMA_CH3>,
              dma::InterruptHandler<embassy_rp::peripherals::DMA_CH6>,
              dma::InterruptHandler<embassy_rp::peripherals::DMA_CH7>;
    UsbIrq => usb::InterruptHandler<embassy_rp::peripherals::USB>;
    // Bound unconditionally, like the DMA channels above: the board has a card slot and a
    // free PIO block whether or not this build uses them, and `bind_interrupts!` is not
    // somewhere a `cfg` can be threaded cleanly.
    SdCardPioIrq => pio::InterruptHandler<SdCardPeripheralsPio>;
});

// The Qwiic bus's interrupt, in a struct of its own.
//
// The SD card's binding above says a `cfg` cannot be threaded cleanly *into*
// `aliased_bind_interrupts!`, and that is still true -- but a second invocation can be gated
// as a whole, which is what this is. It is legal only because nothing else binds the I2C
// interrupt; two structs binding one interrupt would not be.
//
// Worth the extra struct rather than binding unconditionally, because the alternative is a
// `QwiicI2cBusPeripherals` that no build without the Gravity ever constructs -- dead code
// naming pins this board would then leave alone.
//
// A `//` comment, not a `///` one: a doc comment on a macro invocation is discarded, and the
// compiler says so.
#[cfg(feature = "gravity")]
variegated_board_cfg::aliased_bind_interrupts!(struct QwiicIrqs {
    QwiicI2cIrq => i2c::InterruptHandler<QwiicI2cBusPeripheralsI2C>;
});

/// Ring capacity for each direction of the ESP link's `BufferedUart`.
///
/// The RX figure is the one with a justification. It is the slack the reader has to spend
/// elsewhere before the far end has to be flow-controlled: at 576 kbaud 8N1 the link carries
/// 57.6 kB/s, so 1024 bytes is about 17.8 ms, against the 0.55 ms the 32-byte hardware FIFO
/// gave when this link read through DMA. The reader spends that slack inside one very large
/// `match` on every decoded message, which is exactly when bytes used to be at risk.
///
/// TX shares the figure for symmetry rather than from a measurement. A ring smaller than the
/// largest frame is still correct -- `write_all` simply blocks until the ISR has drained
/// enough -- and outbound frames reach roughly 4 kB at the shot-log listing's budget, so no
/// plausible ring holds one whole. 1024 is margin, not a threshold.
const ESP_UART_BUF_LEN: usize = 1024;
static ESP_UART_TX_BUF: StaticCell<[u8; ESP_UART_BUF_LEN]> = StaticCell::new();
static ESP_UART_RX_BUF: StaticCell<[u8; ESP_UART_BUF_LEN]> = StaticCell::new();

/// The shot-log storage task's three channel ends, as the transceiver sees them.
///
/// Bundled rather than passed one by one because `#[embassy_executor::task]` accepts at most
/// **sixteen** arguments -- `TaskFn` is implemented up to `T15` in embassy-executor 0.10 --
/// and adding the Bluetooth scale's two took this task to eighteen. The failure gives no hint
/// of the cause: every argument type-checks and the macro reports only "task futures must
/// resolve to `()` or `!`".
///
/// These three were the group to take, not an arbitrary three. All are `Some` exactly when
/// this build has the PIO card and `None` otherwise, so they were never independent -- the
/// call site already built them as one tuple.
struct ShotLogLink {
    query_sender: Option<embassy_sync::channel::Sender<'static, SyncSendRawMutex, ShotLogQuery, 1>>,
    reply_receiver: Option<embassy_sync::channel::Receiver<'static, SyncSendRawMutex, ShotLogReply, 1>>,
    event_receiver: Option<embassy_sync::channel::Receiver<'static, SyncSendRawMutex, variegated_controller_types::ShotLogEvent, 2>>,
}

/// A peripheral the comms processor owns, from this side: where its readings go in, and where
/// its commands come out.
///
/// One struct because the two halves are one peripheral. `dispatcher` is unconditional -- a
/// build with no Bluetooth scale still needs a type for it, and gets one with every arm
/// `None` -- while `scale_command_receiver` is `Some` only when there is a scale to command.
struct CommsPeripheralLink {
    dispatcher: &'static CommsDeviceDispatcher,
    scale_command_receiver: Option<embassy_sync::channel::Receiver<'static, SyncSendRawMutex, (variegated_controller_types::PeripheralId, variegated_controller_types::ScaleOp), 4>>,
}

// Embassy task wrapper for ESP transceiver (single-boiler)
#[embassy_executor::task]
async fn esp_transceiver_task(esp_p: Esp32Peripherals, status_receiver: StatusSubscriber, configuration_receiver: ConfigurationSubscriber, routine_repository: &'static RoutineRepository, command_sender: embassy_sync::channel::Sender<'static, SyncSendRawMutex, variegated_controller_types::MachineCommand, 10>, machine_definition: MachineDefinition, debug_command_sender: embassy_sync::channel::Sender<'static, CriticalSectionRawMutex, DebugCommand, 4>, comms_peripherals: CommsPeripheralLink, bluetooth_scan_receiver: embassy_sync::channel::Receiver<'static, SyncSendRawMutex, u16, 2>, wifi_credentials_receiver: embassy_sync::watch::Receiver<'static, SyncSendRawMutex, StoredWifiCredentials, 2>, wifi_provisioning_receiver: embassy_sync::channel::Receiver<'static, SyncSendRawMutex, u32, 2>, shot_upload_config_receiver: embassy_sync::watch::Receiver<'static, SyncSendRawMutex, ShotUploadConfig, 2>, shot_log: ShotLogLink, input_command_sender: embassy_sync::channel::Sender<'static, SyncSendRawMutex, InputCommand, 4>, bond_store: &'static BondStoreMutex) {
    let CommsPeripheralLink { dispatcher, scale_command_receiver } = comms_peripherals;
    let ShotLogLink {
        query_sender: shot_log_query_sender,
        reply_receiver: shot_log_reply_receiver,
        event_receiver: shot_log_event_receiver,
    } = shot_log;
    // One binding for both the UART and the debug relay's byte budget, so the two cannot
    // drift apart.
    //
    // **576 kbaud with hardware flow control, because the far end is not configurable.**
    // `variegated-comms-firmware`'s `config::uart_config` hardcodes exactly this rate and
    // `HwFlowControl { cts: Enabled, rts: Enabled(122) }`, and wires GPIO18/GPIO19 as the
    // flow-control pair. Nothing negotiates a rate -- `ProtocolConfig` carries a protocol
    // version and maximum counts, nothing about the wire -- so a mismatch here is not a
    // slower link, it is no link at all.
    //
    // This board ran `Uart::new` at 115200 with no flow control, against a comms processor
    // at 576 k. The two ends disagreed by a factor of five, which is why this machine had
    // no Wi-Fi, no frontend, no Bluetooth and no clock.
    //
    // Both processors are on the same APEC SoM, so this UART and its RTS/CTS lines are
    // SoM-internal and identical to the dual-boiler's. The carrier is not involved; the
    // pins were already declared in `board-cfg.toml` and carried through
    // `Esp32Peripherals`, and simply were not passed.
    let baudrate = 576_000;
    let mut config = uart::Config::default();
    config.baudrate = baudrate;

    // Argument order is tx, rx, **rts, cts** -- the pair is easy to transpose, and doing so
    // deadlocks the link rather than failing to build. The two buffers that follow are
    // **tx then rx**, which is the opposite order to the DMA channels this used to take.
    let uart = BufferedUart::new_with_rtscts(
        esp_p.uart,
        esp_p.tx_pin,
        esp_p.rx_pin,
        esp_p.rts_pin,
        esp_p.cts_pin,
        Irqs,
        ESP_UART_TX_BUF.init([0; ESP_UART_BUF_LEN]),
        ESP_UART_RX_BUF.init([0; ESP_UART_BUF_LEN]),
        config
    );

    let (uart_tx, uart_rx) = uart.split();
    // The scale arm is `Some` in a `bluetooth-group-1-scale` build and `None` in a `gravity`
    // one, where the scale is on I2C and driven locally with no commands crossing the link.
    // The brew-sensor arm is always `None`: that is the Belka Portal, which is the GS3's.
    // `SM` is `SyncSendRawMutex` because the scale-command channel cannot be anything else --
    // see the note on `BLUETOOTH_SCALE_COMMAND_CHANNEL` -- and one parameter covers the scan
    // receiver too.
    // The three shot-log arms -- query, reply and unsolicited events -- come in as
    // `Option`s from the caller. They are `Some` when this build has the PIO card and
    // `None` otherwise, in which case the transceiver refuses shot-log requests outright
    // rather than forwarding them to a storage task that does not exist.
    // One slot for nine futures: `esp_transceiver_main` is a `join5` with a nested `join4`
    // inside this single task, and `watch` here can only see the outermost one being
    // polled. Splitting them needs handles threaded into `variegated-comms`, which is a
    // later change to that crate; until then this row means "the link task is being woken",
    // not "all nine arms are alive".
    watch(
        MONITOR.claim(CheckinId::EspTransceiver),
        esp_transceiver_main::<_, _, CommsDeviceDispatcher, _, SyncSendRawMutex, _, _, _, _, _>(uart_tx, uart_rx, baudrate, status_receiver, configuration_receiver, routine_repository, command_sender, machine_definition, Some(dispatcher), debug_command_sender, scale_command_receiver, None, Some(bluetooth_scan_receiver), shot_log_query_sender, shot_log_reply_receiver, shot_log_event_receiver, Some(wifi_credentials_receiver), Some(wifi_provisioning_receiver), Some(shot_upload_config_receiver), Some(input_command_sender), Some(bond_store)),
    ).await;
}

#[variegated_board_cfg::board_cfg("display_peripherals")]
struct DisplayPeripherals {
    spi: Peri<'static, ()>,
    sclk_pin: Peri<'static, ()>,
    mosi_pin: Peri<'static, ()>,
    miso_pin: Peri<'static, ()>,
    cs_pin: Peri<'static, ()>,
    dc_pin: Peri<'static, ()>,
    rst_pin: Peri<'static, ()>,
    dma_tx: Peri<'static, ()>,
    dma_rx: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("internal_spi_bus_peripherals")]
struct InternalSpiBusPeripherals {
    spi: Peri<'static, ()>,
    sclk_pin: Peri<'static, ()>,
    mosi_pin: Peri<'static, ()>,
    miso_pin: Peri<'static, ()>,
    dma_tx: Peri<'static, ()>,
    dma_rx: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("settings_flash_peripherals")]
struct SettingsFlashPeripherals {
    pin_cs: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("watchdog_peripherals")]
struct WatchdogPeripherals {
    watchdog: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("rotary_encoder_peripherals")]
struct RotaryEncoderPeripherals {
    pin_clk: Peri<'static, ()>,
    pin_dt: Peri<'static, ()>,
    pin_sw: Peri<'static, ()>,
    pio: Peri<'static, ()>,
}

/// The SD card's own PIO block, six GPIOs and two DMA channels.
///
/// Declared unconditionally rather than behind `sd-card-pio-spi`, for the same reason the
/// interrupts are: naming the fields is what takes these pins out of `Peripherals`, and a
/// build without the card must not hand them to something else and then differ from the
/// build with it.
#[variegated_board_cfg::board_cfg("sd_card_peripherals")]
// Narrowly, and only in the build that has no card: the struct is deliberately declared in
// both, so silencing this unconditionally would stop the compiler reporting it if the
// build that *does* have a card ever stopped constructing it.
#[cfg_attr(not(feature = "sd-card-pio-spi"), allow(dead_code))]
struct SdCardPeripherals {
    pio: Peri<'static, ()>,
    pin_sck: Peri<'static, ()>,
    pin_mosi: Peri<'static, ()>,
    pin_miso: Peri<'static, ()>,
    pin_cs: Peri<'static, ()>,
    pin_det: Peri<'static, ()>,
    dma_rx: Peri<'static, ()>,
    dma_tx: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("ads124s08_peripherals")]
struct Ads124S08Peripherals {
    pin_drdy: Peri<'static, ()>,
    pin_cs: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("button_peripherals")]
struct ButtonPeripherals {
    pin_brew: Peri<'static, ()>,
    // PIN_14 per board-cfg.toml: the hot-water button exists on the panel but nothing
    // reads it yet, so the machine has no water-dispense trigger of its own. Kept rather
    // than deleted because declaring the field is what takes PIN_14 out of `Peripherals`;
    // dropping it silently frees the pin, which is a hardware decision and not a warning
    // fix. Compare `UIState::DispensingWater`, unreachable for the same reason.
    #[allow(dead_code)]
    pin_water: Peri<'static, ()>,
    pin_steam: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("pump_peripherals")]
struct PumpPeripherals {
    pwm_speed: Peri<'static, ()>,
    pin_speed: Peri<'static, ()>,
    pwm_tacho_out: Peri<'static, ()>,
    pin_tacho_out: Peri<'static, ()>,
    pin_dir: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("flow_meter_peripherals")]
struct FlowMeterPeripherals {
    pwm_flow_meter: Peri<'static, ()>,
    pin_flow_meter: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("mechanism_peripherals")]
struct MechanismPeripherals {
    pin_he: Peri<'static, ()>,
    pin_solenoid: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("esp32_peripherals")]
struct Esp32Peripherals {
    uart: Peri<'static, ()>,
    tx_pin: Peri<'static, ()>,
    rx_pin: Peri<'static, ()>,
    cts_pin: Peri<'static, ()>,
    rts_pin: Peri<'static, ()>,
}

// Gated with the Gravity, which is the only device this board puts on the Qwiic bus. The
// GS3's copy is unconditional because its Qwiic bus also carries the RTC; here, a build
// without the load cell has nothing to talk to and the whole bus goes with it.
#[cfg(feature = "gravity")]
#[variegated_board_cfg::board_cfg("qwiic_i2c_bus_peripherals")]
struct QwiicI2cBusPeripherals {
    i2c: Peri<'static, ()>,
    sda_pin: Peri<'static, ()>,
    scl_pin: Peri<'static, ()>,
}

#[variegated_board_cfg::board_cfg("usb_debug_peripherals")]
struct UsbDebugPeripherals {
    usb: Peri<'static, ()>,
}

type InternalBus = Mutex<NoopRawMutex, Spi<'static, InternalSpiBusPeripheralsSpi, spi::Async>>;
#[cfg(feature = "gravity")]
type QwiicI2CBus = Mutex<NoopRawMutex, i2c::I2c<'static, QwiicI2cBusPeripheralsI2C, i2c::Async>>;
/// The repository, and the mutex the rest of the firmware knows it by.
///
/// The alias deliberately shadows `variegated_controller_lib::routine::RoutineRepository`,
/// the trait, which is why every module here imports that as `RoutineRepositoryTrait`.
/// Keeping the name is what lets the rotary UI, the display, the list menu and the
/// transceiver task follow a change of implementation without being touched.
type RoutineRepositoryType = SequentialStorageRoutineRepository<'static, NoopRawMutex, SettingsFlashType>;
// The outer mutex, not the inner one: `esp_transceiver_main` names this and the status and
// configuration subscribers with a single raw-mutex parameter, so it moved with them -- see
// the note on `COMMAND_CHANNEL`. The flash mutex inside is untouched and stays `NoopRawMutex`.
type RoutineRepository = Mutex<SyncSendRawMutex, RoutineRepositoryType>;
/// The schedule store, and the mutex the controller and the scheduler share it through.
///
/// The store's own flash mutex stays `NoopRawMutex` -- one executor, one core. The mutex the
/// two share is `ScheduleStoreMutex` below, which moved with the controller's family.
type ScheduleStoreType = SequentialStorageScheduleStore<'static, NoopRawMutex, SettingsFlashType>;
/// Bluetooth pairing keys, in the settings range under a key of their own.
///
/// Handed to the transceiver rather than to the controller: the controller gates on an
/// *association* and publishes it inside `Configuration`, but has no use for the keys. See
/// the note on `bond_store` in `esp_transceiver_main`.
type BondStoreType = variegated_controller_lib::settings::SequentialStorageSettingsStorage<'static, NoopRawMutex, SettingsFlashType, variegated_controller_types::bluetooth::BluetoothBonds>;
// Outer mutex only, for `RoutineRepository`'s reason directly above.
type BondStoreMutex = Mutex<SyncSendRawMutex, BondStoreType>;
// Outer mutex only, for `RoutineRepository`'s reason above.
type ScheduleStoreMutex = Mutex<SyncSendRawMutex, ScheduleStoreType>;
type AdsMutex = Mutex<NoopRawMutex, ADS124S08<SpiDevice<'static, NoopRawMutex, Spi<'static, InternalSpiBusPeripheralsSpi, Async>, Output<'static>>, Input<'static>, Delay>>;
#[cfg(feature = "gravity")]
type GravityMutex = Mutex<NoopRawMutex, Gravity<I2cDevice<'static, NoopRawMutex, I2c<'static, QwiicI2cBusPeripheralsI2C, i2c::Async>>>>;
/// The external SPI NOR chip, named once because four things now sit on it: the settings
/// stores, the routine repository, the schedule store, and the flash mutex itself. The map of
/// which range is which is `variegated_controller_lib::settings`.
type SettingsFlashType = W25q32jv<SpiDevice<'static, NoopRawMutex, Spi<'static, InternalSpiBusPeripheralsSpi, Async>, Output<'static>>, NoopOutputPin, NoopOutputPin>;
type SettingsFlashMutex = Mutex<NoopRawMutex, SettingsFlashType>;
/// Where `OptimizeRoutineStorage` goes, so the erase-and-rewrite does not run in the
/// control loop. See `storage_task`.
type StorageCommandChannel = Channel<SyncSendRawMutex, StorageCommand, 4>;

// Five consumers exist: the brew button, the rotary UI, the display, the ESP
// transceiver, and the debug snapshot task. `subscriber()` is `.unwrap()`ed at every
// call site, so running out is a boot panic rather than a degradation -- keep this
// equal to the number of `status_channel.subscriber()` calls in `main_task`.
const STATUS_RECEIVERS: usize = 5;
type StatusChannel = PubSubChannel<SyncSendRawMutex, Status, 1, STATUS_RECEIVERS, 1>;
type StatusSubscriber = Subscriber<'static, SyncSendRawMutex, Status, 1, STATUS_RECEIVERS, 1>;

const CONFIGURATION_RECEIVERS: usize = 4;
type ConfigurationChannel = PubSubChannel<SyncSendRawMutex, Configuration, 1, CONFIGURATION_RECEIVERS, 1>;
type ConfigurationSubscriber = Subscriber<'static, SyncSendRawMutex, Configuration, 1, CONFIGURATION_RECEIVERS, 1>;

/// Millilitres of water per flow-meter pulse, for this machine's meter.
///
/// Lifted verbatim from the flow-rate transformer this firmware has always used, so the
/// reported rate is unchanged to the bit. What the three factors individually stand for is
/// not recorded anywhere; they are left as a product rather than folded into one literal so
/// that whoever does know can still recognise them. Recalibrating means replacing the whole
/// product with a measured value.
///
/// About 0.0255 ml/pulse, i.e. ~39200 pulses per litre. That is a far finer meter than the
/// GS3's ~2790 pulses per litre, so this constant is not transferable between the two
/// firmwares.
///
/// Both the input flow rate and the total input volume are derived from the same pulse
/// stream and so must use this one value; see where the counter is constructed in
/// `main_task`.
const ML_PER_PULSE: f32 = 0.043 * 0.6667 * 0.89;



// Performance Counters - Track events by incrementing
define_counters! {
    enum CounterId {
        BoilerTemperatureReading = 0,
        BoilerPressureReading = 1,
    }
}

// Performance Indicators - Track current state by setting values
define_indicators! {
    enum IndicatorId {
        BoilerTemperatureReadingTimeMs = 0,
        BoilerPressureReadingTimeMs = 1,
        /// Time to draw one frame into the OLED's buffer, in milliseconds.
        DisplayRenderTimeMs = 2,
        /// Time to push that frame to the OLED over SPI, in milliseconds.
        ///
        /// Unlike the GS3's panel there is no delta path here -- `oled_async` writes the
        /// whole 1 KB buffer every frame -- so this should be near-constant, and a change
        /// in it means something about the bus changed rather than something about the
        /// screen.
        DisplayFlushTimeMs = 3,
    }
}

// Sized from `COUNT` rather than a literal. The literal is the trap in this mechanism:
// adding a variant without widening the array does not fail to compile, it panics at boot
// -- either in `Sampler::new`, which asserts the name count matches, or in `handle()`'s
// bounds check.
static COUNTERS: PerformanceCounters<{ CounterId::COUNT }> = PerformanceCounters::new();
static INDICATORS: PerformanceIndicators<{ IndicatorId::COUNT }> = PerformanceIndicators::new();

// Check-in slots. Ten of these are arms of the `join_all` in `main_task`, which is the
// reason the whole mechanism exists: they share one task's poll frame, so the executor
// cannot tell one of them wedging from all of them running, and the watchdog -- fed from
// inside the controller's own loop, one of these very arms -- would keep being fed.
//
// **The periods are deliberately generous.** Nothing on-device reads them; they are a hint
// the host uses to colour a row, and this firmware has never measured its own loop
// cadences, so a tight number here would be a guess that cries wolf. `_` means
// event-driven, which is the honest answer wherever the loop only runs when work arrives
// -- or where the real period is simply not known yet. Tighten them from what Checkpoint 1
// actually shows, not from what the source appears to promise.
variegated_checkin::define_checkins! {
    pub enum CheckinId {
        /// The 100 ms control loop. Also the only thing that feeds the watchdog.
        Controller = 0 => 1_000,
        /// PT100 over the shared ADS124S08. Shares a bus lease with the pressure sensor,
        /// so its cadence is whatever contention leaves it.
        TempSensor = 1 => 2_000,
        /// The pressure transducer, on the same ADS and the same lease.
        PressureSensor = 2 => 2_000,
        /// 100 ms pulse-counting window.
        FlowMeter = 3 => 1_000,
        /// The same counter, on the pump.
        PumpFrequencyCounter = 4 => 1_000,
        /// 10 ms GPIO poll for the brew switch.
        BrewAction = 5 => 1_000,
        /// The same, for steam.
        SteamAction = 6 => 1_000,
        /// Parked on a `select4` of the encoder, the button and two channels.
        RotaryAction = 7 => _,
        /// Soft PWM. Reports every second *within* a phase rather than once per three-second
        /// cycle, because the window worth watching is between energising the element and
        /// de-energising it. See `CHECKIN_INTERVAL` in `gpio_binary_heating_element`.
        HeatingElement = 8 => 3_000,
        /// I2C scale, 100 ms poll, reporting through its reconnect backoff rather than
        /// either side of it. Stays `NotStarted` on a machine with no scale fitted, which is
        /// what that variant is for.
        GravityDevice = 9 => 15_000,
        /// The inter-processor link: nine futures inside one task, all under this one row
        /// until they get their own.
        EspTransceiver = 10 => 5_000,
        /// The UI.
        Display = 11 => _,
        /// USB CDC; idle until a host attaches.
        DebugUsb = 12 => _,
        /// 500 ms sampler.
        DebugSampler = 13 => 2_000,
        /// 1 Hz snapshot.
        DebugSnapshot = 14 => 3_000,
        /// Drains injected debug commands, with a `HEARTBEAT` timeout so it turns over on a
        /// machine no host is attached to.
        DebugCommand = 15 => 15_000,
        /// SD shot-log storage. A fifth `HEARTBEAT` arm on its `select` lets it report
        /// while idle -- without one it parks indefinitely on a machine nobody has pulled a
        /// shot on, and this row could not tell that from a task wedged mid-transfer.
        ///
        /// Claimed even in a build without the card. The row then reads `NotStarted`
        /// forever, which is what that variant is for, and `CheckinId::COUNT` stays the
        /// same number in both builds -- a monitor whose width depended on a feature would
        /// make two firmwares' debug output disagree about which row is which.
        ShotLogStorage = 16 => 15_000,
        /// Routine storage optimization. Silent for weeks at a time, so it reports on a
        /// `HEARTBEAT` timeout rather than only when a command arrives -- a row that ticks
        /// only on work could not tell an idle machine from one wedged on the flash mutex
        /// partway through an erase, which is the single thing that would hang this task.
        Storage = 17 => 15_000,
        /// The schedule runner. Wakes five seconds past each minute, so it reports well
        /// inside this window whether or not anything is scheduled.
        ///
        /// Reports `PreconditionUnmet` until the clock is set, which on this board means
        /// until Wi-Fi and SNTP have landed -- unlike the dual-boiler, this machine has no
        /// battery-backed RTC, so schedules cannot fire on a machine that boots offline.
        /// That row saying `Warning` on a machine with no network is correct, not a fault.
        Scheduler = 18 => 90_000,
        /// The Bluetooth group scale. Purely event driven -- readings arrive on a channel
        /// and connection state is told to it -- so there is no cadence to hold it to, and
        /// a scale nobody has associated yet is silent rather than late.
        ///
        /// Claimed even in a `gravity` build, for `ShotLogStorage`'s reason above: the row
        /// then reads `NotStarted` forever, and `CheckinId::COUNT` stays the same number in
        /// both builds. `GravityDevice = 9` is claimed unconditionally for the same reason,
        /// and the two are never both running.
        BluetoothScale = 19 => _,
    }
}

static MONITOR: variegated_checkin::Monitor<{ CheckinId::COUNT }> =
    variegated_checkin::Monitor::new();

#[global_allocator]
static HEAP: Heap = Heap::empty();
static EXECUTOR0: StaticCell<Executor> = StaticCell::new();
#[cortex_m_rt::entry]
fn main() -> ! {
    let executor0 = EXECUTOR0.init(Executor::new());
    executor0.run(|spawner| {
        spawner.spawn(unwrap!(main_task(spawner)))
    });
}

static SPI_BUS: StaticCell<InternalBus> = StaticCell::new();
#[cfg(feature = "gravity")]
static QWIIC_I2C_BUS: StaticCell<QwiicI2CBus> = StaticCell::new();
static ADS: StaticCell<AdsMutex> = StaticCell::new();
#[cfg(feature = "gravity")]
static GRAVITY: StaticCell<GravityMutex> = StaticCell::new();
static ROUTINE_REPOSITORY: StaticCell<RoutineRepository> = StaticCell::new();
static SCHEDULE_STORE: StaticCell<ScheduleStoreMutex> = StaticCell::new();
static STORAGE_COMMAND_CHANNEL: StaticCell<StorageCommandChannel> = StaticCell::new();
/// The machine definition, for the rotary menu.
///
/// `list_menu` needs it to decide whether a routine's prerequisites can be met, and it is
/// built after that task's types are named. Read only where a routine list is fetched --
/// alongside the repository lock already taken there -- never per frame.
pub static MACHINE_DEFINITION_REF: Mutex<CriticalSectionRawMutex, Option<&'static MachineDefinition>> =
    Mutex::new(None);
static TEMP_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<TemperatureType>, 3>> = StaticCell::new();
static PRESSURE_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<PressureType>, 3>> = StaticCell::new();
static OUTPUT_WEIGHT_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<WeightType>, 3>> = StaticCell::new();
static OUTPUT_FLOW_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<FlowRateType>, 3>> = StaticCell::new();
static HE_SIGNAL: StaticCell<Signal<CriticalSectionRawMutex, DutyCycleType>> = StaticCell::new();
static PUMP_RPM_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<RPMType>, 3>> = StaticCell::new();
static FLOW_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<FlowRateType>, 3>> = StaticCell::new();
/// The flow meter's accumulated total, in millilitres since boot. Same pulse stream as
/// `FLOW_SIGNAL` -- the counter derives both -- so the two share `ML_PER_PULSE`.
static INPUT_VOLUME_SIGNAL: StaticCell<Watch<NoopRawMutex, SensorReading<InputVolumeType>, 3>> = StaticCell::new();
#[cfg(feature = "gravity")]
static GRAVITY_CONNECTED_SIGNAL: StaticCell<Signal<NoopRawMutex, bool>> = StaticCell::new();
#[cfg(feature = "gravity")]
static GRAVITY_STATUS_PROVIDER: StaticCell<GravityStatusProvider> = StaticCell::new();

// The Bluetooth group scale's statics. Readings arrive on the update channel from the
// dispatcher, connection state on the signal, and commands leave on the command channel.
#[cfg(feature = "bluetooth-group-1-scale")]
static BLUETOOTH_GROUP_1_SCALE_UPDATE_CHANNEL: StaticCell<Channel<CriticalSectionRawMutex, BluetoothScaleUpdate, 10>> = StaticCell::new();
#[cfg(feature = "bluetooth-group-1-scale")]
static BLUETOOTH_GROUP_1_SCALE_CONNECTED_SIGNAL: StaticCell<Signal<NoopRawMutex, bool>> = StaticCell::new();
#[cfg(feature = "bluetooth-group-1-scale")]
static BLUETOOTH_GROUP_1_SCALE_STATUS_PROVIDER: StaticCell<BluetoothScaleStatusProvider<'static>> = StaticCell::new();
/// Tare and timer commands: the controller sends here and `esp_transceiver_main` drains it.
///
/// `SyncSendRawMutex` rather than this board's usual `NoopRawMutex`, and not because the two
/// ends are on different cores -- they are not. `ScaleController` is an `#[async_trait]`, so
/// every method's future is boxed as `dyn Future + Send`, and that makes
/// `BluetoothScaleController` require `M: RawMutex + Sync`, which `NoopRawMutex` is not.
/// `esp_transceiver_main` has one raw-mutex parameter covering this receiver and the scan
/// receiver together, so `BLUETOOTH_SCAN_CHANNEL` below had to follow it here.
#[cfg(feature = "bluetooth-group-1-scale")]
static BLUETOOTH_SCALE_COMMAND_CHANNEL: StaticCell<Channel<SyncSendRawMutex, (variegated_controller_types::PeripheralId, variegated_controller_types::ScaleOp), 4>> = StaticCell::new();
static MECHANISM_MUTEX: StaticCell<Mutex<CriticalSectionRawMutex, SingleBoilerMechanism>> = StaticCell::new();
/// The controller's command queue, and with it the raw mutex every other channel the
/// controller or the transceiver touches has to use.
///
/// `SyncSendRawMutex` rather than the `NoopRawMutex` this board used everywhere else, and
/// the reason is one link in a chain rather than anything about cores. `ScaleController` is
/// an `#[async_trait]`, so every method's future is boxed as `dyn Future + Send`; that makes
/// `BluetoothScaleController` require `M: RawMutex + Sync`, which `NoopRawMutex` -- a
/// `PhantomData<*mut ()>` by construction -- is not. `esp_transceiver_main` then takes a
/// *single* raw-mutex parameter covering the scale-command receiver alongside the scan,
/// shot-log, Wi-Fi and shot-upload arms, and `SingleBoilerSingleGroupController` takes one
/// covering this channel alongside the scan and provisioning senders. So the whole family
/// moves together or not at all.
///
/// The cost is real but small: an `AtomicRawMutex` where an uncontended no-op used to be, on
/// a board with one core and one executor. The GS3 has been on `SyncSendRawMutex` throughout
/// for its own reason -- it is genuinely dual-core -- so this also stops the two firmwares
/// disagreeing about a detail neither has a machine-specific reason to differ on.
static COMMAND_CHANNEL: StaticCell<Channel<SyncSendRawMutex, MachineCommand, 10>> = StaticCell::new();
/// Accepted Bluetooth scan requests, carrying the duration in milliseconds. The
/// controller sends and the transceiver drains; both live on this board's single
/// executor, so nothing here needs a cross-core mutex on its own account.
///
/// `SyncSendRawMutex` because it shares both of the raw-mutex parameters that decided
/// `COMMAND_CHANNEL`; see the note there.
static BLUETOOTH_SCAN_CHANNEL: StaticCell<Channel<SyncSendRawMutex, u16, 2>> = StaticCell::new();
static BOND_STORE: StaticCell<BondStoreMutex> = StaticCell::new();
/// Accepted provisioning-window requests, carrying the duration in milliseconds; zero
/// means close. One channel for both, so a close cannot overtake the open it cancels.
static WIFI_PROVISIONING_CHANNEL: StaticCell<Channel<SyncSendRawMutex, u32, 2>> = StaticCell::new();
/// UI commands from a Bluetooth input device, filled by the transceiver and drained by
/// `RotaryController`. Both are on this board's single executor, so nothing here needs a
/// cross-core mutex on its own account -- but this is one of the transceiver's `SM` arms, so
/// it shares the mutex `COMMAND_CHANNEL` explains.
///
/// A `StaticCell` rather than a plain `static`, unlike the GS3's channel of the same name.
/// That was forced while this was a `NoopRawMutex`, which is not `Sync` and so cannot back a
/// `static` at all; it is now merely how this file does it.
///
/// Depth 4 because the sampler on the far side already collapses a turn into one message,
/// so what arrives here is a few deliberate gestures rather than a report stream.
static INPUT_COMMAND_CHANNEL: StaticCell<Channel<SyncSendRawMutex, InputCommand, 4>> =
    StaticCell::new();
/// The credentials the controller last loaded or stored, for the transceiver to put on the
/// link. A `Watch` because only the latest value matters.
static WIFI_CREDENTIALS_WATCH: StaticCell<Watch<SyncSendRawMutex, StoredWifiCredentials, 2>> = StaticCell::new();
static SHOT_UPLOAD_CONFIG_WATCH: StaticCell<Watch<SyncSendRawMutex, ShotUploadConfig, 2>> = StaticCell::new();
/// When the controller last handled an Improv `IdentifyMachine`, for the display to flash on.
///
/// A `Watch` because only the latest request matters: a second Identify arriving mid-flash
/// should extend it, not queue behind it.
///
/// A `StaticCell` rather than the plain `static` the dual boiler uses, kept from when this
/// was a `NoopRawMutex` that could not back a `static` at all. It shares the controller's
/// raw mutex -- see the note on `COMMAND_CHANNEL` -- so it could now be a plain `static`;
/// leaving the deferred initialisation alone keeps this line out of a diff about scales.
/// Sized `2` to match the dual boiler, though only one receiver is ever taken.
static IDENTIFY_WATCH: StaticCell<Watch<SyncSendRawMutex, embassy_time::Instant, 2>> = StaticCell::new();
/// The running service operation, published by the controller for the rotary task's service
/// screen.
static SERVICE_ACTION_WATCH: StaticCell<
    Watch<
        SyncSendRawMutex,
        Option<variegated_controller_types::ServiceAction>,
        { variegated_controller_lib::command::service::SERVICE_ACTION_WATCH_RECEIVERS },
    >,
> = StaticCell::new();
/// Raised by `AppDebugOp::ClearWifiCredentials`, drained by the controller.
///
/// A plain `static` rather than a `StaticCell`, unlike its neighbours: `Signal::new` is
/// `const` and `CriticalSectionRawMutex` is `Sync`, which `NoopRawMutex` is not. The debug
/// task cannot do this work itself -- the credentials are the controller's, and clearing them
/// has to publish the cleared value down the link as well as write it to flash.
static CLEAR_WIFI_CREDENTIALS_REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// Completed shots on their way to the card, and the query path back.
///
/// `StaticCell`s on `NoopRawMutex` -- not by preference but because the controller takes
/// all its channels on one mutex type and `esp_transceiver_main` takes the shot-log pair
/// on its `SM`, both already fixed by `COMMAND_CHANNEL` above. That is sound here in a way
/// it is not on the dual-boiler board: everything on this machine is on one executor, so
/// there is no cross-core send to make `NoopRawMutex` wrong. And `NoopRawMutex` is not
/// `Sync`, so these cannot be plain `static`s at all.
///
/// Depth 1 on the query and reply pair: the protocol carries no correlation id, so a
/// second outstanding request would be answerable only by guessing. Depth 2 on the events,
/// which is one `Stored` and one `Deleted`.
#[cfg(feature = "sd-card-pio-spi")]
static SHOT_LOG_CHANNEL: StaticCell<Channel<SyncSendRawMutex, variegated_controller_types::ShotLog, 2>> =
    StaticCell::new();
#[cfg(feature = "sd-card-pio-spi")]
static SHOT_LOG_QUERY_CHANNEL: StaticCell<Channel<SyncSendRawMutex, ShotLogQuery, 1>> =
    StaticCell::new();
#[cfg(feature = "sd-card-pio-spi")]
static SHOT_LOG_REPLY_CHANNEL: StaticCell<Channel<SyncSendRawMutex, ShotLogReply, 1>> =
    StaticCell::new();
#[cfg(feature = "sd-card-pio-spi")]
static SHOT_LOG_EVENT_CHANNEL: StaticCell<
    Channel<SyncSendRawMutex, variegated_controller_types::ShotLogEvent, 2>,
> = StaticCell::new();
/// Whether a card is currently seated, for `Status::sd_card_present`.
///
/// A plain `static` because `AtomicBool::new` is `const` and the controller holds a
/// `&'static` to it. Written only by the storage task.
#[cfg(feature = "sd-card-pio-spi")]
static SD_CARD_PRESENT: core::sync::atomic::AtomicBool =
    core::sync::atomic::AtomicBool::new(false);

/// A maintenance operation someone asked for over the debug channel.
#[cfg(feature = "sd-card-pio-spi")]
#[derive(Clone, Copy, PartialEq, Eq, defmt::Format)]
enum SdMaintenance {
    /// Exercise the whole card path and report what worked.
    SelfTest,
    /// Erase the card and write a fresh exFAT volume.
    Format,
}

/// The pending maintenance request, if any.
///
/// A `Signal` rather than a channel, because these coalesce: two self-tests queued behind
/// each other is not a thing anyone wants, and the second arriving mid-first should replace
/// it rather than run again afterwards.
///
/// A plain `static` on `CriticalSectionRawMutex`, unlike the channels above, because
/// `debug_command_task` has to reach it and `Signal::new` is `const` where `NoopRawMutex`
/// is not even `Sync`. The query sender next to it cannot be a `static` for exactly that
/// reason and is passed as a parameter instead.
#[cfg(feature = "sd-card-pio-spi")]
static SD_MAINTENANCE_REQUEST: Signal<CriticalSectionRawMutex, SdMaintenance> = Signal::new();

/// How many shots `AppDebugOp::SdListShots` asks for.
///
/// Enough to be a real exercise of the listing -- it walks day directories and
/// prefix-decodes every file it returns -- while staying inside what is readable in a probe
/// log. The listing reports `truncated` if the card holds more.
#[cfg(feature = "sd-card-pio-spi")]
const SD_LIST_SHOTS_LIMIT: u16 = 16;
static STATUS_CHANNEL: StaticCell<StatusChannel> = StaticCell::new();
static CONFIGURATION_CHANNEL: StaticCell<ConfigurationChannel> = StaticCell::new();
static UI_STATUS_CHANNEL: StaticCell<Channel<NoopRawMutex, UIStatus, 10>> = StaticCell::new();
#[cfg(feature = "gravity")]
static GRAVITY_COMMAND_CHANNEL: StaticCell<Channel<CriticalSectionRawMutex, gravity::GravityCommand, 3>> = StaticCell::new();
/// Where comms-fed readings are routed. Unconditional, so the transceiver task has one
/// signature in every build: a `gravity` build constructs it with both arms `None`, which
/// drops everything the comms processor forwards -- exactly what this board did before, when
/// it named `NoopDispatcher` for the same purpose.
static EXTERNAL_DEVICE_DISPATCHER: StaticCell<CommsDeviceDispatcher> = StaticCell::new();
// Debug commands injected over the inter-processor link *and* over USB CDC.
// `CriticalSectionRawMutex` rather than this example's usual `NoopRawMutex`, because
// the type is fixed by `variegated_debug::usb_cdc::CommandSink`, which is shared by
// both firmwares.
//
// Both transports feed this one channel on purpose: a command injected over USB and
// the same command injected over TCP have to converge on the same handler, or the two
// paths would apply different subsets of the same command set. `debug_command_task`
// drains it.
static DEBUG_COMMANDS: StaticCell<Channel<CriticalSectionRawMutex, DebugCommand, 4>> = StaticCell::new();
static DEBUG_USB: StaticCell<DebugUsbResources> = StaticCell::new();
static SETTINGS_FLASH_MUTEX: StaticCell<SettingsFlashMutex> = StaticCell::new();

#[embassy_executor::task]
async fn main_task(spawner: Spawner) -> ! {
    let p = embassy_rp::init(Default::default());

    // Install the `log` -> debug bus bridge before anything else logs. The `log_*!`
    // macros in the shared libraries emit to both `defmt` (probe, unaffected) and the
    // `log` facade; without a logger the `log` half goes nowhere, which is why this
    // example's Events pane would otherwise carry only the handful of typed
    // `emit_event` sites. `Err` means a logger was already installed -- nothing else
    // installs one, so it cannot happen here, and it is not worth panicking over.
    let _ = variegated_log::bus_sink::init();

    // Without this, `TimeKeeper::set_time` returns `Err(Uninitialized)` forever: the
    // transceiver's clock-sync path fires on every SNTP sync, fails, and reports
    // `TimeSyncFailed` -- so this board has never had a wall clock, and every shot it logs
    // is undated. There is no external RTC on a single-boiler board, so unlike the
    // dual-boiler this is seeded only from SNTP, but that is the difference between a clock
    // that arrives late and no clock at all.
    //
    // UTC to start with, matching the dual-boiler; the stored zone is applied by
    // `set_timezone` once the settings stores exist, further down.
    //
    // `chrono::Utc` rather than `FixedOffset::east_opt(0)`: `impl From<Utc> for
    // TimeZoneWrapper` exists, so the starting value is the same `TimeZoneWrapper::Utc` that
    // `from_iana_name("")` returns rather than a fixed offset that merely behaves like it.
    variegated_timekeeping::TimeKeeper::init(chrono::Utc);

    defmt::info!("Starting!");

    // Where the heap goes is `variegated_hal::heap`; the allocator itself stays here,
    // because `HEAP` is what `#[global_allocator]` names.
    //
    // The copy this replaced carried an unused 1 KiB `HEAP_MEM` and an unused `ptr` inside
    // the PSRAM branch -- dead code that came along when the block was copied from the
    // dual-boiler and then edited on one side only.
    let region = variegated_hal::heap::probe(p.QMI_CS1, p.PIN_0);
    let psram_heap = region.psram;

    // SAFETY: once, at boot, before any task runs and before the first allocation.
    unsafe { HEAP.init(region.address, region.size) }

    #[cfg(feature = "gravity")]
    let i2c_p = qwiic_i2c_bus_peripherals!(p);
    #[cfg(feature = "gravity")]
    let i2c_bus = embassy_rp::i2c::I2c::new_async(i2c_p.i2c, i2c_p.scl_pin, i2c_p.sda_pin, QwiicIrqs, i2c::Config::default());
    #[cfg(feature = "gravity")]
    let i2c_bus = QWIIC_I2C_BUS.init(Mutex::new(i2c_bus));

    // Ungated, both of them: these are the *group's* watches, not any one scale's. Whichever
    // scale this build has publishes into them, and the controller reads them either way.
    let output_weight_sig: &'static Watch<_, _, 3> = OUTPUT_WEIGHT_SIGNAL.init(Watch::new());
    let output_flow_sig: &'static Watch<_, _, 3> = OUTPUT_FLOW_SIGNAL.init(Watch::new());

    #[cfg(feature = "gravity")]
    let gravity_connected_sig: &'static Signal<NoopRawMutex, bool> = GRAVITY_CONNECTED_SIGNAL.init(Signal::new());
    #[cfg(feature = "gravity")]
    let gravity_command_channel: &'static Channel<_, _, 3> = GRAVITY_COMMAND_CHANNEL.init(Channel::new());

    // Always create the gravity device - it will handle connection retries internally
    #[cfg(feature = "gravity")]
    let i2c_dev = I2cDevice::new(i2c_bus);
    #[cfg(feature = "gravity")]
    let gravity = Gravity::new(i2c_dev, None);
    #[cfg(feature = "gravity")]
    let gravity_mutex = GRAVITY.init(Mutex::new(gravity));

    #[cfg(feature = "gravity")]
    let mut gravity_device = Some(GravityDevice::new(
        gravity_mutex,
        GravityChannel::Ch1,
        Some(output_weight_sig.sender()),
        Some(output_flow_sig.sender()),
        ConversionParameters::linear_conversion(0.001, 0.0),
        ConversionParameters::linear_conversion(0.001, 0.0),
        gravity_command_channel.receiver(),
        Duration::from_millis(100),
    )
    .with_connected_signal(gravity_connected_sig)
    .with_checkin(MONITOR.claim(CheckinId::GravityDevice)));

    #[cfg(feature = "gravity")]
    info!("Gravity sensor initialized - will attempt connection with retry");

    // The Bluetooth group scale. It owns nothing and polls nothing: readings arrive on the
    // update channel from `CommsDeviceDispatcher`, and connection state is told to it.
    #[cfg(feature = "bluetooth-group-1-scale")]
    let bluetooth_group_1_scale_update_channel: &'static Channel<CriticalSectionRawMutex, BluetoothScaleUpdate, 10> =
        BLUETOOTH_GROUP_1_SCALE_UPDATE_CHANNEL.init(Channel::new());
    #[cfg(feature = "bluetooth-group-1-scale")]
    let bluetooth_group_1_scale_connected_sig: &'static Signal<NoopRawMutex, bool> =
        BLUETOOTH_GROUP_1_SCALE_CONNECTED_SIGNAL.init(Signal::new());
    #[cfg(feature = "bluetooth-group-1-scale")]
    let bluetooth_scale_command_channel: &'static Channel<_, _, 4> =
        BLUETOOTH_SCALE_COMMAND_CHANNEL.init(Channel::new());

    #[cfg(feature = "bluetooth-group-1-scale")]
    let mut bluetooth_group_1_scale = Some(
        BluetoothScale::new(
            BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID,
            bluetooth_group_1_scale_update_channel.receiver(),
            Some(output_weight_sig.sender()),
            Some(output_flow_sig.sender()),
        )
        .with_connected_signal(bluetooth_group_1_scale_connected_sig),
    );

    #[cfg(feature = "bluetooth-group-1-scale")]
    info!("Bluetooth group scale initialized - waiting for comms processor");

    // Which scale drives the group. The `compile_error!` at the top of this file rules out
    // the both-features case, so these three arms are exhaustive.
    #[cfg(feature = "bluetooth-group-1-scale")]
    let scale_controller: Option<Box<dyn ScaleController>> = Some(Box::new(BluetoothScaleController::new(
        BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID,
        bluetooth_scale_command_channel.sender(),
    )));

    #[cfg(all(feature = "gravity", not(feature = "bluetooth-group-1-scale")))]
    let scale_controller: Option<Box<dyn ScaleController>> = Some(Box::new(GravityController::new(
        gravity_command_channel.sender()
    )));

    #[cfg(not(any(feature = "gravity", feature = "bluetooth-group-1-scale")))]
    let scale_controller: Option<Box<dyn ScaleController>> = None;

    /*let mut mcp9600 = MCP9600::new(i2c_dev, DeviceAddr::AD0);

        let id = mcp9600.read_device_id_register().await;

        let external_temp_sensor = if let Ok(_) = id {
            info!("MCP9600 present");

            let res = mcp9600.set_sensor_configuration(ThermocoupleType::TypeK, FilterCoefficient::Filter3).await;

            if let Err(e) = res {
                warn!("Failed to set MCP9600 sensor configuration: {:?}", e);
                return None;
            }

            Some(Mcp9600Sensor::new())
        } else {
            warn!("Failed to read MCP9600 Device, assumed not present");

            None
        };*/

    // Shared SPI bus
    let mut spi_config = spi::Config::default();
    spi_config.frequency = 281_000;
    spi_config.phase = Phase::CaptureOnSecondTransition;
    spi_config.polarity = Polarity::IdleLow;

    let spi_p = internal_spi_bus_peripherals!(p);
    let ads_p = ads124s08_peripherals!(p);

    let spi = Spi::new(spi_p.spi, spi_p.sclk_pin, spi_p.mosi_pin, spi_p.miso_pin, spi_p.dma_tx, spi_p.dma_rx, Irqs, spi_config);
    let spi_bus = SPI_BUS.init(Mutex::new(spi));
    let ads_spi_dev = SpiDevice::new(spi_bus, Output::new(ads_p.pin_cs, High));
    
    let mut ads = ADS124S08::new(ads_spi_dev, WaitStrategy::UseDrdyPin(Input::new(ads_p.pin_drdy, Pull::Down)), Delay);
    info!("Resetting ADS124S08");
    let res = ads.reset().await;
    if let Err(e) = res {
        info!("Error resetting ADS124S08: {:?}", e);
    }
    info!("Done");
    
    let ads = ADS.init(Mutex::new(ads));

    let flash_p = settings_flash_peripherals!(p);
    let flash_spi_dev = SpiDevice::new(spi_bus, Output::new(flash_p.pin_cs, High));

    let hold = NoopOutputPin {};
    let wp = NoopOutputPin {};

    let flash = W25q32jv::new(flash_spi_dev, hold, wp).unwrap();
    let flash = SETTINGS_FLASH_MUTEX.init(Mutex::new(flash));

    // All six stores, over one flash range keyed by `settings::key`. The range and the
    // reasoning about why these are keys rather than ranges of their own are
    // `variegated_controller_lib::settings::machine_stores`.
    let (mut settings_storage, bluetooth_store, wifi_store, shot_upload_store, mut timezone_store, bond_store) =
        variegated_controller_lib::settings::machine_stores::<
            _,
            _,
            SingleBoilerSingleGroupPersistentConfiguration,
        >(flash);
    let _configuration = settings_storage.load_settings().await.unwrap_or_default();

    // Told to the `TimeKeeper` here, before anything is spawned and before the store is moved
    // into the controller. `TimeKeeper::init` above took UTC because it panics if called twice
    // and so cannot be the thing a configuration change goes through; `set_timezone` is the
    // mutable one, and it needs `init` to have run first.
    //
    // Logs are unaffected: every timestamp written to a shot log goes through `now_utc`, which
    // does not consult this.
    let stored_timezone = timezone_store.load_settings().await.unwrap_or_default();
    match variegated_timekeeping::TimeZoneWrapper::from_iana_name(stored_timezone.as_str()) {
        Some(zone) => {
            let _ = variegated_timekeeping::TimeKeeper::set_timezone(zone);
            info!(
                "Timezone: {}",
                if stored_timezone.is_utc() { "UTC" } else { stored_timezone.as_str() }
            );
        }
        // A zone this build's trimmed database does not carry. UTC and a warning rather than a
        // panic: the machine still makes coffee, with a log line saying why its clock is off.
        None => warn!(
            "Stored timezone {} is not in this firmware's database; falling back to UTC",
            stored_timezone.as_str()
        ),
    }

    let bluetooth_scan_channel = BLUETOOTH_SCAN_CHANNEL.init(Channel::new());
    let input_command_channel = INPUT_COMMAND_CHANNEL.init(Channel::new());
    let bond_store_ref = BOND_STORE.init(Mutex::new(bond_store));
    let wifi_provisioning_channel = WIFI_PROVISIONING_CHANNEL.init(Channel::new());
    let wifi_credentials_watch = WIFI_CREDENTIALS_WATCH.init(Watch::new());
    let shot_upload_config_watch = SHOT_UPLOAD_CONFIG_WATCH.init(Watch::new());
    let identify_watch = IDENTIFY_WATCH.init(Watch::new());
    let service_action_watch = SERVICE_ACTION_WATCH.init(Watch::new());

    info!("Configuration loaded");
    
    let temp_sig: &'static Watch<_, _, 3>  = TEMP_SIGNAL.init(Watch::new());
    let mut temp_sensor = Ads124S08Sensor::new(
        ads,
        temp_sig.sender(),
        RatiometricLowSide(Mux::AIN1, Mux::AIN2, IDACMux::AIN0, IDACMux::AIN3, ReferenceInput::Refp0Refn0, IDACMagnitude::Mag1000uA, PGAGain::Gain4, 1620.0),
        ConversionParameters::pt100().with_kalman_filter(0.001, 0.05, 1.0),
        -2.95,
        Some(COUNTERS.handle(CounterId::BoilerTemperatureReading)),
        Some(INDICATORS.handle(IndicatorId::BoilerTemperatureReadingTimeMs)),
    )
    .with_checkin(MONITOR.claim(CheckinId::TempSensor));

    let prs_sig: &'static Watch<_, _, 3> = PRESSURE_SIGNAL.init(Watch::new());
    let mut pressure_sensor = Ads124S08Sensor::new(
        ads,
        prs_sig.sender(),
        SingleEnded(
            Mux::AIN4,
            ReferenceInput::Refp1Refn1,
            5.0
        ),
        ConversionParameters::linear_range_mapping(0.5, 4.5, 0.0, 15.0)
            .with_median_filter(5)
            .with_kalman_filter(0.05, 0.1, 0.5),
        0.0,
        Some(COUNTERS.handle(CounterId::BoilerPressureReading)),
        Some(INDICATORS.handle(IndicatorId::BoilerPressureReadingTimeMs)),
    )
    .with_checkin(MONITOR.claim(CheckinId::PressureSensor));

    let mechanism_p = mechanism_peripherals!(p);

    let sig: &'static Signal<_, _> = HE_SIGNAL.init(Signal::new());

    let mut he = GpioBinaryHeatingElement::new(Output::new(mechanism_p.pin_he, Low), sig)
        .with_checkin(MONITOR.claim(CheckinId::HeatingElement));
    let he_control = GpioBinaryHeatingElementControl::new(sig);

    let boiler = Boiler::new(
        Box::new(he_control),
        None,
        Some(temp_sig.receiver().unwrap()),
        Some(prs_sig.receiver().unwrap()),
        None
    );

    let pump_p = pump_peripherals!(p);

    let _pump_dir = Output::new(pump_p.pin_dir, Low);

    info!("System clock: {:?}", embassy_rp::clocks::clk_sys_freq());

    let mut pwm_config = pwm::Config::default();
    // 10 KHz, assuming a system clock of 150 MHz, which is the default on the RP2350B
    pwm_config.divider = 1.into();
    pwm_config.top = 14999;
    let (pump_pwm, _) = pwm::Pwm::new_output_a(pump_p.pwm_speed, pump_p.pin_speed, pwm_config).split();
    let pump_pwm = pump_pwm.unwrap();

    let mut pwm_input_config = pwm::Config::default();
    pwm_input_config.divider = 1.into();
    let input = pwm::Pwm::new_input(pump_p.pwm_tacho_out, pump_p.pin_tacho_out, Pull::Up, InputMode::FallingEdge, pwm_input_config);

    let pump_rpm_sig: &'static Watch<_, _, 3> = PUMP_RPM_SIGNAL.init(Watch::new());
    let mut pump_frequency_counter = GpioTransformingFrequencyCounter::new(
        input,
        pump_rpm_sig.sender(),
        None,
        |v| (v * 60.0/32.0) as RPMType,
        |v| v,
        // 200 ms and no output averaging, matching the GS3's PIO counter on the same
        // measurement. Resolution is ±1 pulse over the window whatever the speed, so this is
        // ±9 rpm, and at 32 pulses per revolution even a slow pump puts plenty of edges in a
        // fifth of a second. `Group::new` below now takes a receiver on this, so these
        // settings are what the recorded number is made of rather than a shape kept to match
        // the other machine.
        Duration::from_millis(200),
        false,
    );

    let pump = Box::new(variegated_hal::gpio::gpio_pwm_pump::GpioPwmPump::new(pump_pwm));

    let solenoid_output = Output::new(mechanism_p.pin_solenoid, Low);
    let solenoid = Box::new(GpioBinarySolenoidValve::new(solenoid_output));

    let mechanism = SingleBoilerMechanism::new(pump, solenoid);
    let mechanism_mutex: &Mutex<_, _> = MECHANISM_MUTEX.init(Mutex::new(mechanism));
    let brew_mechanism = SingleBoilerBrewMechanism::new(mechanism_mutex);
    let service_mechanism = SingleBoilerServiceMechanism::new(mechanism_mutex);

    let flow_meter_p = flow_meter_peripherals!(p);

    let mut pwm_input_config = pwm::Config::default();
    pwm_input_config.divider = 1.into();
    let flow_meter_input = pwm::Pwm::new_input(flow_meter_p.pwm_flow_meter, flow_meter_p.pin_flow_meter, Pull::Up, InputMode::FallingEdge, pwm_input_config);

    let flow_meter_sig: &'static Watch<_, _, 3> = FLOW_SIGNAL.init(Watch::new());
    let input_volume_sig: &'static Watch<_, _, 3> = INPUT_VOLUME_SIGNAL.init(Watch::new());
    // The counter hands the rate transformer a frequency in Hz and the total transformer a
    // pulse count, so `ML_PER_PULSE` is the correct factor for both: Hz * ml/pulse = ml/s,
    // pulses * ml/pulse = ml. Sharing the one constant is what stops the rate and the total
    // from drifting apart when the meter is recalibrated.
    let mut flow_meter = GpioTransformingFrequencyCounter::new(
        flow_meter_input,
        flow_meter_sig.sender(),
        Some(input_volume_sig.sender()),
        |hz| (hz * ML_PER_PULSE) as FlowRateType,
        |pulses| (pulses as f32 * ML_PER_PULSE) as InputVolumeType,
        // 300 ms, averaging off. This meter resolves ~0.0255 ml/pulse -- about 39 pulses per
        // millilitre, against the GS3's 2.79 -- so at the ~1.6 ml/s this machine runs it still
        // counts nearly nineteen pulses per window. The quantisation floor goes from 0.028 to
        // 0.085 ml/s, which is 5% of working flow and still three times finer in absolute terms
        // than the GS3 manages at 900 ms.
        //
        // What it buys is the delay: 900 ms plus a five-sample output average is ~700 ms of
        // group delay, and this is ~150. The old comment argued the window should stay because
        // the signal is the pump PID's process variable -- but that is the argument for
        // shortening it, not against. A process variable is the one place the lag is paid for
        // in phase margin rather than in looks.
        //
        // Expect a livelier reading and, if the flow-controlled modes hunt, look at the gains
        // in `single_boiler_config.rs` rather than putting the filtering back.
        Duration::from_millis(300),
        false,
    );

    let group = Group::new(
        Some(Box::new(brew_mechanism)),
        None,
        scale_controller,
        None,
        Some(prs_sig.receiver().unwrap()),
        Some(flow_meter_sig.receiver().unwrap()),
        Some(input_volume_sig.receiver().unwrap()),
        // Output flow, from whichever scale this build has. Was an unconditional `None` on
        // the strength of a comment claiming this watch carried a different raw type than
        // `flow_meter_sig` -- it never did; both are `SensorReading<FlowRateType>`, and the
        // line dates from 2623db5, when this file was still `examples/single-boiler`.
        //
        // Ungated, unlike the GS3's: `output_flow_sig` is declared unconditionally here and
        // has a sender in both builds -- the Bluetooth scale's, or the Gravity's.
        //
        // Two things were broken by its absence, not just the shot log's column.
        // `GroupBrewControlMode::OutputFlowRate` reads this through
        // `get_output_flow_rate().unwrap_or(0.0)`, so its PID has been running against a
        // permanently-zero process variable and commanding full output; and the machine
        // advertises `SensorCapability::OutputFlowRate` below, which was a claim it could
        // not honour.
        Some(output_flow_sig.receiver().unwrap()),
        Some(output_weight_sig.receiver().unwrap()),
        None, // output_temperature_sensor
        None, // output_ec_sensor
        // The gear pump's tacho, on PWM input capture -- see `pump_frequency_counter` above.
        // 32 pulses per revolution converted as `Hz * 60/32`, which is the GS3's conversion
        // on the same measurement; only the counting mechanism differs (PWM capture here,
        // PIO there).
        //
        // Left `None` in the format-v5 work as untested on this hardware. Enabled now, with
        // the number to be checked on the machine rather than assumed: at 32 pulses/rev a
        // gear pump running 300-5000 rpm is 160-2667 Hz, so a reading outside that band
        // while the pump is running means the pulses-per-revolution assumption is wrong for
        // the pump actually fitted.
        Some(pump_rpm_sig.receiver().unwrap()),
        // brew_sensor_commands. This machine has no Belka Portal and no `belka` feature, so
        // the controller's graph calls drop here.
        None,
    );

    // Create peripheral registry and register peripherals
    #[allow(unused_mut)]
    let mut peripheral_registry = PeripheralRegistry::new();
    #[cfg(feature = "gravity")]
    {
        let gravity_status_provider = GRAVITY_STATUS_PROVIDER.init(GravityStatusProvider::new(GRAVITY_PERIPHERAL_ID, gravity_connected_sig));
        peripheral_registry.register(gravity_status_provider);
    }
    #[cfg(feature = "bluetooth-group-1-scale")]
    {
        let bluetooth_group_1_scale_status_provider = BLUETOOTH_GROUP_1_SCALE_STATUS_PROVIDER.init(
            BluetoothScaleStatusProvider::new(
                BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID,
                bluetooth_group_1_scale_connected_sig,
            ),
        );
        peripheral_registry.register(bluetooth_group_1_scale_status_provider);
    }

    let command_channel: &'static Channel<_, _, 10> = COMMAND_CHANNEL.init(Channel::new());
    let status_channel: &'static StatusChannel = STATUS_CHANNEL.init(PubSubChannel::new());
    let configuration_channel: &'static ConfigurationChannel = CONFIGURATION_CHANNEL.init(PubSubChannel::new());
    let storage_command_channel = STORAGE_COMMAND_CHANNEL.init(Channel::new());

    // Backed by the same flash chip the settings are on, over `ROUTINES_RANGE`. The
    // repository this replaced was in-memory, and eleven routines -- three distinct ones,
    // repeated -- were seeded into it here on every boot, which is the only reason a
    // machine that could not remember a routine appeared to have any.
    //
    // Nothing is seeded now. A machine's routines are what its user put there, and a seed
    // that runs at boot cannot tell a first boot from a user who has deleted everything.
    //
    // Straight into the cell rather than through a local: the repository carries a
    // `[u8; 2048]` deserialization buffer, and a local would put a copy of it in
    // `main_task`'s future for the rest of the program's life.
    let routine_repository_ref = ROUTINE_REPOSITORY.init(Mutex::new(
        SequentialStorageRoutineRepository::new(
            flash,
            variegated_controller_lib::settings::ROUTINES_RANGE,
        ),
    ));

    // The hydraulic calibrations are internal routines, which are never written to flash, so
    // the objection above to seeding does not reach them: they are part of the firmware, and
    // there is nothing for a user to have deleted. `Internal(1)` and `(2)` match the GS3's,
    // which keeps its backflush at `Internal(0)`.
    {
        let mut repository = routine_repository_ref.lock().await;
        repository
            .add_internal_routine(
                variegated_controller_types::RoutineIndex::Internal(1),
                create_open_group_hydraulic_calibration_routine(SingleGroup.as_index()),
            )
            .await
            .unwrap();
        repository
            .add_internal_routine(
                variegated_controller_types::RoutineIndex::Internal(2),
                create_blind_basket_hydraulic_calibration_routine(SingleGroup.as_index()),
            )
            .await
            .unwrap();
    }

    // The fourth thing on the flash chip, over `SCHEDULES_RANGE` -- the same range the
    // dual-boiler has been using, named in `settings` so the map lives in one place.
    //
    // Into the cell first and loaded through the reference, for the same reason as the
    // repository above: this store carries a deserialization buffer of its own, and a local
    // would leave a copy of it in `main_task`'s future forever.
    //
    // Loaded rather than seeded. A machine's schedules are what its user put there.
    let schedule_store_ref = SCHEDULE_STORE.init(Mutex::new(ScheduleStoreType::new(
        flash,
        variegated_controller_lib::settings::SCHEDULES_RANGE,
    )));
    // Logged rather than `unwrap()`ed, matching the dual-boiler: a machine that cannot read
    // its schedules can still make coffee, so a boot panic is the wrong failure. The store
    // comes up empty and says so.
    if let Err(e) = schedule_store_ref.lock().await.load_from_flash().await {
        warn!("Failed to load schedules from flash, starting empty: {}", e);
    }

    // Create the MachineDefinition for a single boiler single group machine
    let mut machine_definition = MachineDefinition {
        name: heapless::String::try_from("Silvia").unwrap(),
        boilers: FnvIndexMap::new(),
        groups: FnvIndexMap::new(),
        water_taps: FnvIndexMap::new(),
        tanks: FnvIndexMap::new(),
        steam_wands: FnvIndexMap::new(),
        environmental_sensors: FnvIndexMap::new(),
        peripherals: FnvIndexMap::new(),
        function_routines: FnvIndexMap::new(),
    };

    // Define the brew boiler (main boiler for single boiler machines)
    let mut brew_boiler_sensors = heapless::Vec::new();
    let _ = brew_boiler_sensors.push(SensorCapability::Temperature);
    let _ = brew_boiler_sensors.push(SensorCapability::Pressure);

    let mut brew_boiler_actuators = heapless::Vec::new();
    let _ = brew_boiler_actuators.push(ActuatorCapability::HeatingElement);

    let mut brew_boiler_control_modes = heapless::Vec::new();
    let _ = brew_boiler_control_modes.push(ControlModeCapability::TemperaturePid);
    let _ = brew_boiler_control_modes.push(ControlModeCapability::PressurePid);
    let _ = brew_boiler_control_modes.push(ControlModeCapability::Off);

    let brew_boiler_def = BoilerDefinition {
        name: heapless::String::try_from("Main Boiler").unwrap(),
        boiler_type: BoilerType::BrewBoiler,
        sensors: brew_boiler_sensors,
        actuators: brew_boiler_actuators,
        control_modes: brew_boiler_control_modes,
        has_fill_mechanism: false,  // Single boiler typically doesn't have auto-fill
    };
    let _ = machine_definition.add_boiler(0, brew_boiler_def);

    // Define the virtual steam boiler (for single boiler machines in steam mode)
    let mut virtual_steam_sensors = heapless::Vec::new();
    let _ = virtual_steam_sensors.push(SensorCapability::Temperature);
    let _ = virtual_steam_sensors.push(SensorCapability::Pressure);

    let mut virtual_steam_actuators = heapless::Vec::new();
    let _ = virtual_steam_actuators.push(ActuatorCapability::HeatingElement);

    let mut virtual_steam_control_modes = heapless::Vec::new();
    let _ = virtual_steam_control_modes.push(ControlModeCapability::TemperaturePid);
    let _ = virtual_steam_control_modes.push(ControlModeCapability::PressurePid);
    let _ = virtual_steam_control_modes.push(ControlModeCapability::Off);

    let virtual_steam_boiler_def = BoilerDefinition {
        name: heapless::String::try_from("Virtual Steam").unwrap(),
        boiler_type: BoilerType::VirtualSteamBoiler,
        sensors: virtual_steam_sensors,
        actuators: virtual_steam_actuators,
        control_modes: virtual_steam_control_modes,
        has_fill_mechanism: false,
    };
    let _ = machine_definition.add_boiler(1, virtual_steam_boiler_def);

    // Define the single group
    let mut group_sensors = heapless::Vec::new();
    let _ = group_sensors.push(SensorCapability::Pressure);
    let _ = group_sensors.push(SensorCapability::InputFlowRate);
    let _ = group_sensors.push(SensorCapability::OutputFlowRate);
    let _ = group_sensors.push(SensorCapability::Weight);

    let mut group_actuators = heapless::Vec::new();
    let _ = group_actuators.push(ActuatorCapability::Pump);
    let _ = group_actuators.push(ActuatorCapability::ThreeWayValve);

    let mut group_control_modes = heapless::Vec::new();
    let _ = group_control_modes.push(ControlModeCapability::FlowRatePid);
    let _ = group_control_modes.push(ControlModeCapability::OutputFlowRatePid);
    let _ = group_control_modes.push(ControlModeCapability::PressurePid);
    let _ = group_control_modes.push(ControlModeCapability::FixedDutyCycle);
    let _ = group_control_modes.push(ControlModeCapability::FullOn);
    let _ = group_control_modes.push(ControlModeCapability::Off);

    let group_def = GroupDefinition {
        name: heapless::String::try_from("Group").unwrap(),
        sensors: group_sensors,
        actuators: group_actuators,
        control_modes: group_control_modes,
    };
    let _ = machine_definition.add_group(0, group_def);

    // Add Gravity scale peripheral if present
    #[cfg(feature = "gravity")]
    if group.scale_controller.is_some() {
        let mut scale_capabilities = heapless::Vec::new();
        let _ = scale_capabilities.push(SensorCapability::Weight);

        let scale_def = PeripheralDefinition {
            peripheral_type: PeripheralType::Scale,
            location: heapless::String::try_from("Drip Tray").unwrap(),
            capabilities: scale_capabilities,
            support_calibration: true,
            via_comms_mcu: false,
            // The opposite way round from a Bluetooth scale on both counts: a load cell wired
            // to the machine calibrates but has no display, so there is no timer to run.
            // `GravityController::get_capabilities` reports `timer: false` and
            // `control_timer` returns `TimerNotSupported`; this has to agree.
            support_timer: false,
        };
        let _ = machine_definition.add_peripheral(GRAVITY_PERIPHERAL_ID, scale_def);
    }

    // The Bluetooth scale under the group.
    //
    // Declared whenever the feature is on, rather than on `scale_controller.is_some()` as the
    // Gravity above is: that test asks whether a *device* exists, and this one never does
    // until a user associates a scale to it. Declaring the role is what puts it in the
    // association UI's picker, which is the only place an association can be made -- the
    // picker is `MachineDefinition.peripherals` filtered on `via_comms_mcu`, and a role that
    // is not there cannot be chosen. Same reasoning as the input device below.
    #[cfg(feature = "bluetooth-group-1-scale")]
    {
        let mut scale_capabilities = heapless::Vec::new();
        let _ = scale_capabilities.push(SensorCapability::Weight);

        let scale_def = PeripheralDefinition {
            peripheral_type: PeripheralType::Scale,
            // "Group", not the GS3's "Group 1": this machine has one.
            location: heapless::String::try_from("Group").unwrap(),
            capabilities: scale_capabilities,
            // No calibration: neither Bluetooth protocol has a zero or reference-weight
            // command, so `BluetoothScaleController::get_capabilities` reports false for
            // both and this has to agree.
            support_calibration: false,
            // The scale's radio, GATT client and vendor protocol all live on the comms
            // processor; this side only ever sees decoded readings. **This field is what
            // makes the role appear in the association picker.**
            via_comms_mcu: true,
            // Unlike calibration, both Bluetooth protocols do drive a timer, and
            // `BluetoothScaleController::get_capabilities` reports `timer: true`. This has
            // to agree with it for the same reason `support_calibration` does.
            support_timer: true,
        };
        let _ = machine_definition.add_peripheral(BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID, scale_def);
    }

    // The Bluetooth input device -- a dial that drives the menus.
    //
    // Unconditional, unlike the scale above: see the note on
    // `BLUETOOTH_INPUT_DEVICE_PERIPHERAL_ID`.
    {
        let input_def = PeripheralDefinition {
            peripheral_type: PeripheralType::InputDevice,
            location: heapless::String::try_from("Bench").unwrap(),
            // Empty because every `SensorCapability` names something measured, and this
            // device measures nothing -- it sends UI commands, on a path of their own.
            capabilities: heapless::Vec::new(),
            support_calibration: false,
            via_comms_mcu: true,
            support_timer: false,
        };
        let _ = machine_definition.add_peripheral(BLUETOOTH_INPUT_DEVICE_PERIPHERAL_ID, input_def);
    }

    info!("Machine definition created: {:?}", machine_definition);

    // Promoted to `'static` so the controller can borrow it while the transceiver task takes
    // its own copy. The controller needs it to answer a routine's prerequisites: the
    // peripheral registry says what is *connected*, and only this says what each peripheral
    // is *for*.
    static MACHINE_DEFINITION: StaticCell<MachineDefinition> = StaticCell::new();
    let machine_definition: &'static MachineDefinition =
        MACHINE_DEFINITION.init(machine_definition);
    *MACHINE_DEFINITION_REF.lock().await = Some(machine_definition);

    // Started here rather than next to `embassy_rp::init`, deliberately: everything
    // between the two -- the settings flash load, the ADC bring-up, the display reset --
    // runs before the controller's task exists to feed this, and a window that has to
    // cover all of it would have to be longer than the one that guards steady state.
    // Starting it last means the timeout is sized for the loop it actually protects.
    // The card's channels and its block device, built before the controller so the three
    // `Option`s below can be handed to it.
    //
    // Construction performs no I/O and cannot fail -- see `new_pio_sd_card_device_with_dma`
    // -- so this is not a bring-up. The pins are consumed exactly once here and every
    // actual identification happens later, on demand, which is what lets a card seated a
    // second late still come up.
    #[cfg(feature = "sd-card-pio-spi")]
    let (shot_log_channel, shot_log_query_channel, shot_log_reply_channel, shot_log_event_channel) = (
        SHOT_LOG_CHANNEL.init(Channel::new()),
        SHOT_LOG_QUERY_CHANNEL.init(Channel::new()),
        SHOT_LOG_REPLY_CHANNEL.init(Channel::new()),
        SHOT_LOG_EVENT_CHANNEL.init(Channel::new()),
    );

    #[cfg(feature = "sd-card-pio-spi")]
    let (sd_device, sd_det) = {
        let sd_card_p = sd_card_peripherals!(p);
        // One state machine. The whole SPI master is two PIO instructions -- `out pins, 1`
        // with SCK low, `in pins, 1` with SCK high -- against the 4-bit transport's six
        // programs across two machines and 31 of the block's 32 instruction slots.
        let Pio {
            mut common, sm0, ..
        } = Pio::new(sd_card_p.pio, Irqs);
        (
            new_pio_spi_sd_card_device_with_pins(
                &mut common,
                sm0,
                sd_card_p.pin_sck,
                sd_card_p.pin_mosi,
                sd_card_p.pin_miso,
                sd_card_p.dma_tx,
                sd_card_p.dma_rx,
                Irqs,
                // High: deselected. Held low by `SpiMmcBus` for the duration of each
                // command, and this is also DAT3 -- which in SPI mode is what the pin is.
                Output::new(sd_card_p.pin_cs, High),
            ),
            // Active low: the switch closes to ground when a card is seated.
            Input::new(sd_card_p.pin_det, Pull::Up),
        )
    };

    #[cfg(feature = "sd-card-pio-spi")]
    let (shot_log_sender, sd_card_present, shot_log_query_sender) = (
        Some(shot_log_channel.sender()),
        Some(&SD_CARD_PRESENT),
        Some(shot_log_query_channel.sender()),
    );
    #[cfg(not(feature = "sd-card-pio-spi"))]
    let (shot_log_sender, sd_card_present, shot_log_query_sender): (
        Option<embassy_sync::channel::Sender<'static, SyncSendRawMutex, variegated_controller_types::ShotLog, 2>>,
        Option<&'static core::sync::atomic::AtomicBool>,
        Option<embassy_sync::channel::Sender<'static, SyncSendRawMutex, ShotLogQuery, 1>>,
    ) = (None, None, None);

    // Started here rather than next to `embassy_rp::init`, deliberately: everything
    // between the two -- the settings flash load, the ADC bring-up, the display reset --
    // runs before the controller's task exists to feed this, and a window that has to
    // cover all of it would have to be longer than the one that guards steady state.
    // Starting it last means the timeout is sized for the loop it actually protects.
    let watchdog_p = watchdog_peripherals!(p);
    let mut watchdog = watchdog::Watchdog::new(watchdog_p.watchdog);
    watchdog.start(variegated_controller_lib::WATCHDOG_TIMEOUT);
    info!(
        "Watchdog initialized with {} ms timeout",
        variegated_controller_lib::WATCHDOG_TIMEOUT.as_millis()
    );

    let mut controller = SingleBoilerSingleGroupController::new(
        command_channel.receiver(),
        status_channel.publisher().expect("Failed to get status channel publisher"),
        configuration_channel.publisher().expect("Failed to get configuration channel publisher"),
        boiler,
        group,
        None, // tank - not used in this example
        settings_storage,
        routine_repository_ref,
        schedule_store_ref,
        storage_command_channel.sender(),
        &peripheral_registry,
        machine_definition,
        // Same FG304 as the GS3, and still not its constants: this one leaks about 1.45x as
        // much at the same pressure. Like `ML_PER_PULSE`, not transferable between the two.
        variegated_controller_types::PumpFlowModel::SILVIA,
        bluetooth_store,
        Some(bluetooth_scan_channel.sender()),
        // No refusal sink: this machine's display has no notice vocabulary to draw one with, so
        // a refused water operation is logged and not announced -- which is what it did before.
        // It has no tank either, so the interlock that would raise one cannot fire here.
        None,
        wifi_store,
        Some(wifi_provisioning_channel.sender()),
        Some(wifi_credentials_watch.sender()),
        shot_upload_store,
        timezone_store,
        Some(shot_upload_config_watch.sender()),
        Some(watchdog),
        // Where a completed shot goes, whether a card is seated, and where
        // `SetShotAnnotations` is sent. All three are `None` in a build without
        // `sd-card-pio-spi`, and that `None` is load-bearing on the second one: it makes
        // `Status::sd_card_present` report "this build has no SD storage" rather than "no
        // card inserted", and the second would tell a user to go find a card for a slot
        // this machine does not have.
        shot_log_sender,
        sd_card_present,
        shot_log_query_sender,
        Some(identify_watch.sender()),
        Some(Box::new(service_mechanism)),
        Some(service_action_watch.sender()),
        &CLEAR_WIFI_CREDENTIALS_REQUEST,
    )
    .with_checkin(MONITOR.claim(CheckinId::Controller));

    // Controller will publish configuration automatically in its task loop

    let button_p = button_peripherals!(p);
    let rotary_p = rotary_encoder_peripherals!(p);

    let mut brew_action = GpioStatusLambdaCommandSender::new(
        Input::new(button_p.pin_brew, Pull::Up),
        command_channel.sender(),
        status_channel.subscriber().unwrap(),
        None,
        Some(Box::new(|status: &Status| {
            let group = SingleGroup.as_index();

            if status.get_group_status(group).map_or(false, |s| s.is_brewing){
                Some(MachineCommand::StopBrewing(group))
            } else {
                Some(MachineCommand::StartBrewing(group))
            }
        })),
    );

    // Steam is a **toggle switch**, unlike the brew and water buttons, so it holds its
    // position: one edge when it is turned on, one when it is turned off. `Pull::Up` with a
    // switch to ground makes "on" the low level, so the falling edge is the switch being
    // turned on.
    //
    // Boiler **index 1 is the virtual steam boiler**, not a second physical one. This
    // machine has one heating element; `SteamModeIdle` drives it from
    // `steam_boiler_control_state` and presents it to the rest of the system as a separate
    // boiler. `EnableBoiler(1)` on a single-boiler machine reads like a mistake and is not.
    //
    // Not `RunRoutine(RoutineIndex::Internal(2))`, which never worked: no routine can enter
    // steam mode, because `RoutineCommand` has no `EnableBoiler`. When this was written nothing
    // was registered there either, and flipping the switch logged "Routine not found:
    // Internal(2)" and did nothing. `Internal(2)` is now the blind-basket hydraulic
    // calibration, which the steam switch must certainly not start.
    //
    // `.with_initial_state()` because a switch has a position at power-on and edges alone
    // would miss it; see its documentation.
    let mut steam_action = GpioCommandSender::new(
        Input::new(button_p.pin_steam, Pull::Up),
        command_channel.sender(),
        Some(MachineCommand::DisableBoiler(1)),
        Some(MachineCommand::EnableBoiler(1)),
    )
    .with_initial_state();

    let ui_status_channel: &'static Channel<_, _, 10> = UI_STATUS_CHANNEL.init(Channel::new());

    let Pio {
        mut common, sm0, sm1: _, ..
    } = Pio::new(rotary_p.pio, Irqs);

    info!("Creating PIO encoder program");

    let prg = PioEncoderProgram::new(&mut common);
    let rotary = PioEncoder::new(&mut common, sm0, rotary_p.pin_clk, rotary_p.pin_dt, &prg);

    let mut rotary_action = rotary::RotaryController::new(
        rotary,
        Input::new(rotary_p.pin_sw, Pull::Up),
        command_channel.sender(),
        ui_status_channel.sender(),
        routine_repository_ref,
        status_channel.subscriber().unwrap(),
        configuration_channel.subscriber().unwrap(),
        input_command_channel.receiver(),
        schedule_store_ref,
        service_action_watch
            .receiver()
            .expect("the service action watch has a receiver slot for the rotary task"),
    );

    info!("Creating display task");
    let disp_p = display_peripherals!(p);

    spawner.spawn(display::display_task(
        disp_p,
        status_channel.subscriber().unwrap(),
        ui_status_channel.receiver(),
        routine_repository_ref,
        identify_watch.receiver().expect("the identify watch has a receiver slot for the display"),
        MONITOR.claim(CheckinId::Display),
    ).unwrap());

    info!("Creating storage task");
    spawner.spawn(storage_task(
        storage_command_channel.receiver(),
        routine_repository_ref,
        schedule_store_ref,
    ).unwrap());

    info!("Creating esp transceiver task");
    let esp_p = esp32_peripherals!(p);

    // The debug command channel is created here rather than beside the other debug
    // wiring below, because the ESP transceiver needs its sender too: commands
    // injected over TCP arrive on the inter-processor link and have to converge on
    // the same handler as the ones injected over USB, or the two transports would
    // apply different subsets of the same command set.
    let debug_commands_channel: &'static Channel<CriticalSectionRawMutex, DebugCommand, 4> =
        DEBUG_COMMANDS.init(Channel::new());
    let debug_command_sender = debug_commands_channel.sender();
    let debug_command_receiver = debug_commands_channel.receiver();

    // The transceiver's three shot-log arms. `None` on a build with no card, where each
    // arm parks forever and a request from the comms processor is answered with
    // `ShotLogError(CardNotPresent)` rather than being silently dropped -- a request that
    // gets no answer at all is indistinguishable from a dead link.
    #[cfg(feature = "sd-card-pio-spi")]
    let (sd_query_sender, sd_reply_receiver, sd_event_receiver) = (
        Some(shot_log_query_channel.sender()),
        Some(shot_log_reply_channel.receiver()),
        Some(shot_log_event_channel.receiver()),
    );
    #[cfg(not(feature = "sd-card-pio-spi"))]
    let (sd_query_sender, sd_reply_receiver, sd_event_receiver) = (None, None, None);

    // Both arms of the dispatcher are decided here rather than by a `#[cfg]` on the task's
    // signature, so the transceiver is spawned the same way in every configuration. A
    // `gravity` build gets a dispatcher with nothing in it, which drops what the comms
    // processor forwards -- correct, because that build's scale is on I2C.
    let external_device_dispatcher: &'static CommsDeviceDispatcher = EXTERNAL_DEVICE_DISPATCHER.init(CommsDeviceDispatcher {
        #[cfg(feature = "bluetooth-group-1-scale")]
        scale: Some((
            BLUETOOTH_GROUP_1_SCALE_PERIPHERAL_ID,
            bluetooth_group_1_scale_update_channel.sender(),
        )),
        #[cfg(not(feature = "bluetooth-group-1-scale"))]
        scale: None,
        // The Belka Portal is the GS3's; this machine has no brew sensor on the link.
        brew_sensor: None,
    });

    #[cfg(feature = "bluetooth-group-1-scale")]
    let scale_command_receiver = Some(bluetooth_scale_command_channel.receiver());
    #[cfg(not(feature = "bluetooth-group-1-scale"))]
    let scale_command_receiver = None;

    let comms_peripherals = CommsPeripheralLink {
        dispatcher: external_device_dispatcher,
        scale_command_receiver,
    };
    let shot_log = ShotLogLink {
        query_sender: sd_query_sender,
        reply_receiver: sd_reply_receiver,
        event_receiver: sd_event_receiver,
    };

    spawner.spawn(esp_transceiver_task(esp_p, status_channel.subscriber().unwrap(), configuration_channel.subscriber().unwrap(), routine_repository_ref, command_channel.sender(), machine_definition.clone(), debug_command_sender, comms_peripherals, bluetooth_scan_channel.receiver(), wifi_credentials_watch.receiver().expect("the credentials watch is sized for this receiver"), wifi_provisioning_channel.receiver(), shot_upload_config_watch.receiver().expect("the upload config watch is sized for this receiver"), shot_log, input_command_channel.sender(), bond_store_ref).unwrap());

    #[cfg(feature = "sd-card-pio-spi")]
    spawner.spawn(
        shot_log_storage_task(
            shot_log_channel.receiver(),
            shot_log_query_channel.receiver(),
            shot_log_reply_channel.sender(),
            shot_log_reply_channel.receiver(),
            shot_log_event_channel.sender(),
            sd_device,
            sd_det,
            MONITOR.claim(CheckinId::ShotLogStorage),
        )
        .unwrap(),
    );

    // Wire up the structured debug bus: USB CDC transport, periodic sampler,
    // periodic state snapshot, and injected-command handling. The channel itself is
    // created just above, next to the ESP transceiver that also feeds it.
    let usb_debug_p = usb_debug_peripherals!(p);
    spawner.spawn(debug_usb_task(usb_debug_p, debug_command_sender).unwrap());
    spawner.spawn(debug_sampler_task().unwrap());
    spawner.spawn(debug_checkin_task().unwrap());
    // Fifth status subscriber -- see STATUS_RECEIVERS.
    let debug_status_receiver = status_channel.subscriber().unwrap();
    spawner.spawn(debug_snapshot_task(psram_heap, debug_status_receiver).unwrap());
    spawner.spawn(debug_command_task(debug_command_receiver, command_channel.sender(), psram_heap, shot_log_query_sender).unwrap());

    info!("Creating huge future join task");

    // Every arm gets its own check-in slot. This is the whole point of `watch`: these nine
    // futures share one task's poll frame, so one of them ceasing to be woken is invisible
    // to the executor -- and the watchdog is fed from inside `controller.task()`, which is
    // itself one of these arms, so a hang in any of the others does not even stop the feed.
    //
    // `watch` reports poll-liveness only. When one of these grows a handle of its own and
    // starts saying *why*, its wrapper here comes off -- the two are alternatives for a
    // slot, not layers.
    //
    // The scheduler dispatches onto the same command channel the transceiver and the panel
    // use, so a schedule fires exactly as if someone had pressed the button.
    let scheduler = run_schedule(
        schedule_store_ref,
        command_channel.sender(),
        MONITOR.claim(CheckinId::Scheduler),
    );

    let mut futures: Vec<Pin<Box<dyn Future<Output = ()>>>> =
        vec![
            // The two ADS sensors report for themselves -- `with_checkin` above -- so they
            // are not wrapped: a `watch` would stamp `Good` on every poll and erase the
            // `PeripheralUnresponsive` a failed conversion had just published.
            Box::pin(temp_sensor.task()),
            Box::pin(watch(MONITOR.claim(CheckinId::BrewAction), brew_action.task())),
            Box::pin(watch(MONITOR.claim(CheckinId::SteamAction), steam_action.task())),
            Box::pin(watch(MONITOR.claim(CheckinId::FlowMeter), flow_meter.task())),
            Box::pin(watch(MONITOR.claim(CheckinId::RotaryAction), rotary_action.task())),
            Box::pin(pressure_sensor.task()),
            // Not wrapped: reports every second inside a phase rather than once per cycle.
            Box::pin(he.task()),
            Box::pin(watch(
                MONITOR.claim(CheckinId::PumpFrequencyCounter),
                pump_frequency_counter.task(),
            )),
            // Not wrapped: the controller reports for itself now -- see `with_checkin` --
            // and one writer per slot means a `watch` here would stamp `Good` on every
            // poll and erase the `Degraded` it had just published.
            Box::pin(controller.task()),
            // Likewise not wrapped: `run_schedule` reports for itself, and a `watch` here
            // would stamp `Good` over the `PreconditionUnmet` it publishes while the clock
            // is unset.
            Box::pin(scheduler),
        ];

    #[cfg(feature = "gravity")]
    if let Some(ref mut g) = gravity_device {
        // Not wrapped: the device reports for itself, and here that matters more than
        // elsewhere -- a disconnected scale backs off to a 30 s reconnect, so poll-liveness
        // alone would read as a row that has gone quiet, which is exactly what a wedged one
        // looks like.
        futures.push(Box::pin(g.task()));
    }

    #[cfg(feature = "bluetooth-group-1-scale")]
    if let Some(ref mut s) = bluetooth_group_1_scale {
        // Wrapped, unlike the Gravity above: this device polls nothing and reports nothing of
        // its own, so the only liveness there is to observe is that its channel is being
        // drained.
        futures.push(Box::pin(watch(
            MONITOR.claim(CheckinId::BluetoothScale),
            s.task(),
        )));
    }

    join_all(futures).await;

    // Every arm's slot now reads `Error(TaskExited)`, which is the first time this line has
    // been visible anywhere but a probe.
    info!("For some reason we got here");

    loop {
        Timer::after_millis(3000).await;
    }
}


#[embassy_executor::task]
async fn debug_usb_task(
    usb_p: UsbDebugPeripherals,
    sink: usb_cdc::CommandSink,
) {
    let driver = embassy_rp::usb::Driver::new(usb_p.usb, Irqs);
    let resources = DEBUG_USB.init(DebugUsbResources::new());
    watch(MONITOR.claim(CheckinId::DebugUsb), usb_cdc::run(driver, resources, sink)).await;
}

// A thin wrapper, because `#[embassy_executor::task]` cannot be generic and `Sampler` is
// generic over its metric counts. Same split as `esp_transceiver_task` above.
#[embassy_executor::task]
async fn debug_sampler_task() {
    watch(
        MONITOR.claim(CheckinId::DebugSampler),
        variegated_debug::sampler::run(
            Sampler::new(
                &COUNTERS,
                &INDICATORS,
                CounterId::NAMES,
                IndicatorId::NAMES,
                "variegated-silvia-firmware",
            )
            .with_checkins(CheckinId::COUNT as u8),
        ),
    )
    .await
}

// The reader half. Deliberately has no slot of its own: a row that is fresh by construction
// -- this loop is what publishes the table -- reports nothing, and if it does die the
// absence of frames says so far more clearly than a stale row could.
#[embassy_executor::task]
async fn debug_checkin_task() {
    variegated_debug::checkin::run(CheckinReporter::new(
        &MONITOR,
        CheckinId::NAMES,
        CheckinId::PERIODS,
    ))
    .await
}

// `psram_heap` is a parameter rather than a static because it is decided at boot, by
// whether the external chip answered; everything else this snapshot needs is read live.
#[embassy_executor::task]
async fn debug_snapshot_task(psram_heap: bool, status_receiver: StatusSubscriber) {
    // The loop lives in `variegated_debug::snapshot`. `PSRAM_HEAP` exists because
    // `snapshot::run` takes a plain `fn` pointer rather than a closure -- an
    // `#[embassy_executor::task]` future has to be nameable, and a closure capturing
    // `psram_heap` is not.
    //
    // This board gains a core-0 stack high-water log line it never had: the dual-boiler's
    // copy of this loop tracked one and this copy did not, which is the kind of thing two
    // copies of the same forty lines drift into.
    PSRAM_HEAP.store(psram_heap, core::sync::atomic::Ordering::Relaxed);
    watch(
        MONITOR.claim(CheckinId::DebugSnapshot),
        variegated_debug::snapshot::run(sample_snapshot, status_receiver),
    )
    .await
}

/// Whether the heap ended up in PSRAM, for [`sample_snapshot`] to read.
static PSRAM_HEAP: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The three things only this binary knows, read fresh every tick.
fn sample_snapshot() -> variegated_debug::snapshot::ApplicationSnapshot {
    let relay = variegated_comms::debug_relay::relay_stats();

    variegated_debug::snapshot::ApplicationSnapshot {
        heap_used: HEAP.used() as u32,
        heap_free: HEAP.free() as u32,
        psram_heap: PSRAM_HEAP.load(core::sync::atomic::Ordering::Relaxed),
        link_frames_relayed: relay.relayed,
        link_frames_dropped: relay.dropped,
        // This board never calls `spawn_core1`, so there is no second stack to report.
        // `None` says that, where a zero would claim a core 1 that exists and uses nothing.
        core1_stack: None,
    }
}

fn publish_snapshot(_psram_heap: bool) {
    variegated_debug::snapshot::publish_application(&sample_snapshot());
}

#[embassy_executor::task]
async fn debug_command_task(
    receiver: embassy_sync::channel::Receiver<'static, CriticalSectionRawMutex, DebugCommand, 4>,
    command_sender: embassy_sync::channel::Sender<'static, SyncSendRawMutex, MachineCommand, 10>,
    psram_heap: bool,
    // Passed rather than reached for as a `static`, unlike `SD_MAINTENANCE_REQUEST` beside
    // it: the shot-log channels are on `NoopRawMutex`, which is not `Sync`, so they cannot
    // be `static`s at all. `None` in a build with no card.
    #[cfg_attr(not(feature = "sd-card-pio-spi"), allow(unused_variables))]
    shot_log_query_sender: Option<
        embassy_sync::channel::Sender<'static, SyncSendRawMutex, ShotLogQuery, 1>,
    >,
) {
    // A handle rather than a `watch` wrapper: the loop body is right here, so it can report
    // that it *ran* rather than merely that it was polled. Nothing here fails in a way worth
    // a `CheckinDetail` yet -- an unrecognised command is answered, not dropped.
    let checkin = MONITOR.claim(CheckinId::DebugCommand);

    loop {
        checkin.good();

        let Ok(command) =
            embassy_time::with_timeout(variegated_checkin::HEARTBEAT, receiver.receive()).await
        else {
            continue;
        };
        bus::emit_event(DebugEvent::CommandReceived {
            label: variegated_controller_types::debug::name(command.label()),
        });
        match command {
            DebugCommand::Machine(machine) => {
                let _ = command_sender.try_send(machine);
            }
            DebugCommand::App(AppDebugOp::ForceSnapshot) => publish_snapshot(psram_heap),
            DebugCommand::App(AppDebugOp::SetSampleIntervalMs(ms)) => set_sample_interval_ms(ms),
            DebugCommand::App(AppDebugOp::ResetCounters) => {
                // PerformanceCounters is deliberately increment-only, so "reset"
                // is host-side: emit the event and let the TUI rebase its
                // baseline against the next sample.
                bus::emit_event(DebugEvent::CountersReset);
            }
            DebugCommand::App(AppDebugOp::Ping) => {}
            #[cfg(feature = "sd-card-pio-spi")]
            DebugCommand::App(AppDebugOp::SdCardSelfTest) => {
                SD_MAINTENANCE_REQUEST.signal(SdMaintenance::SelfTest);
            }
            #[cfg(feature = "sd-card-pio-spi")]
            DebugCommand::App(AppDebugOp::SdListShots) => {
                // Goes down the same query channel the comms processor uses, rather than a
                // signal of its own. That is the point of the command: it exercises the real
                // request path end to end, so a bug in the channel or in the storage task's
                // query arm shows up here.
                //
                // `try_send`: a full depth-1 channel means a request is already in flight,
                // and the honest response to a debug command in that case is to say so
                // rather than to queue behind it.
                let query = ShotLogQuery::List(variegated_controller_types::ShotLogListRequest {
                    limit: SD_LIST_SHOTS_LIMIT,
                    before: None,
                    day: variegated_controller_types::ShotLogDayFilter::All,
                });
                match shot_log_query_sender {
                    Some(sender) if sender.try_send(query).is_ok() => {}
                    Some(_) => {
                        warn!("SD list requested, but a shot-log request is already in flight")
                    }
                    None => warn!("SD list requested, but this build has no SD storage"),
                }
            }
            #[cfg(feature = "sd-card-pio-spi")]
            DebugCommand::App(AppDebugOp::SdFormatCard { confirm }) => {
                // Guarded here rather than in the storage task, so a refused command never
                // reaches the code that can erase anything. See
                // `variegated_debug::commands::confirmed` for why this variant needs one.
                if variegated_debug::commands::confirmed(
                    confirm,
                    variegated_controller_types::debug_command::SD_FORMAT_CONFIRM,
                    "SD format",
                ) {
                    warn!("SD format requested; the card's contents will be lost");
                    SD_MAINTENANCE_REQUEST.signal(SdMaintenance::Format);
                }
            }
            // Answered rather than ignored, so an operator who runs one of these against
            // the wrong machine gets told why nothing happened.
            #[cfg(not(feature = "sd-card-pio-spi"))]
            DebugCommand::App(AppDebugOp::SdCardSelfTest) => {
                warn!("SD self-test requested, but this build has no SD storage");
            }
            #[cfg(not(feature = "sd-card-pio-spi"))]
            DebugCommand::App(AppDebugOp::SdListShots) => {
                warn!("SD listing requested, but this build has no SD storage");
            }
            #[cfg(not(feature = "sd-card-pio-spi"))]
            DebugCommand::App(AppDebugOp::SdFormatCard { .. }) => {
                warn!("SD format requested, but this build has no SD storage");
            }
            // Not gated, unlike the three above: this op reports the state of the *shared
            // SPI bus lease*, and this board's card is not on a shared bus at all. It owns
            // its PIO block and its six GPIOs outright, so there is no lease to describe --
            // in either build.
            DebugCommand::App(AppDebugOp::SdBusState) => {
                warn!("SD bus state requested, but this board's card is on PIO, not a shared SPI bus");
            }
            DebugCommand::App(AppDebugOp::ClearWifiCredentials { confirm }) => {
                // Guarded here, so a refused command never reaches the code that can forget
                // anything. See `variegated_debug::commands::confirmed`.
                if variegated_debug::commands::confirmed(
                    confirm,
                    variegated_controller_types::debug_command::WIFI_CLEAR_CONFIRM,
                    "Wi-Fi credentials clear",
                ) {
                    warn!("Wi-Fi credentials clear requested; the stored network will be forgotten");
                    CLEAR_WIFI_CREDENTIALS_REQUEST.signal(());
                }
            }
            // Comms ops arrive only via the ESP32-C6, which handles them itself.
            DebugCommand::Comms(_) => {}
        }
    }
}

/// Runs the long flash maintenance the control loop must not.
///
/// `optimize_storage` on a flash-backed repository erases the routine range and rewrites
/// every routine in it, a millisecond apart so it does not trip the watchdog. That is
/// hundreds of milliseconds at least, and the controller's loop is the one holding the
/// boiler -- so the controller queues the request here and goes back to its interlocks.
///
/// `OptimizeRoutines` and `OptimizeSchedules` both arrive here, because both erase a whole
/// flash range and rewrite it -- hundreds of milliseconds to seconds, which is far too long
/// to spend in the loop that runs the PID and the interlocks.
///
/// `OptimizeConfiguration` does not: the controller runs that one inline, because it owns the
/// configuration store by value and that optimization rewrites a single key rather than a
/// whole range. Its arm here is still answered rather than ignored -- if it ever does arrive,
/// silence would be the worst way to find out.
#[embassy_executor::task]
async fn storage_task(
    storage_command_receiver: embassy_sync::channel::Receiver<'static, SyncSendRawMutex, StorageCommand, 4>,
    routine_repository: &'static RoutineRepository,
    schedule_store: &'static ScheduleStoreMutex,
) {
    info!("Storage task started");

    let checkin = MONITOR.claim(CheckinId::Storage);

    loop {
        checkin.good();

        // Timed out rather than parked, so the row above turns over on a machine nobody is
        // configuring. Without it this task reports only when a command arrives, and an
        // idle machine would be indistinguishable from one stuck on the flash mutex partway
        // through an erase -- the one failure that would actually wedge this loop.
        let Ok(cmd) = embassy_time::with_timeout(
            variegated_checkin::HEARTBEAT,
            storage_command_receiver.receive(),
        )
        .await
        else {
            continue;
        };

        match cmd {
            StorageCommand::OptimizeRoutines => {
                info!("Starting routine storage optimization");
                match routine_repository.lock().await.optimize_storage().await {
                    Ok(_) => info!("Routine storage optimization complete"),
                    Err(e) => warn!("Routine storage optimization failed: {}", e),
                }
            }
            StorageCommand::OptimizeSchedules => {
                info!("Starting schedule storage optimization");
                match schedule_store.lock().await.optimize_storage().await {
                    Ok(_) => info!("Schedule storage optimization complete"),
                    Err(e) => warn!("Schedule storage optimization failed: {}", e),
                }
            }
            StorageCommand::OptimizeConfiguration => {
                warn!("Configuration storage optimization requested, but the controller runs that itself");
            }
        }
    }
}

/// The clock to run the card at once it has been identified.
///
/// **10 MHz, which is the rate the GS3 carrier has always driven its card at, and not the
/// 25 MHz `sdio` reports as its SPI ceiling.**
///
/// The number is deliberately conservative and was chosen the hard way. The PIO SPI
/// transport was first proven on the GS3, where the same card and the same `sdio` work every
/// day over the hardware SPI peripheral -- and the first run there failed every read of
/// block 0 with a data CRC mismatch, because the harness asked for 25 MHz on wiring that had
/// only ever seen 10. The transport was correct; the clock was not. At 10 MHz it passed
/// outright.
///
/// This board's slot is unproven in a way the GS3's is not, so it starts at the rate that is
/// known to work rather than at a ceiling. Raising it is a measurement, not a default: the
/// first thing to try if reads fail *only* at a higher rate is bypassing the PIO input
/// synchroniser on MISO, which costs two `clk_sys` cycles of sampling skew and is a third of
/// the eye at 25 MHz.
///
/// `sdio` drives CMD0/CMD8/ACMD41 at its own 400 kHz `INIT_FREQ` regardless and only moves
/// up to this afterwards.
#[cfg(feature = "sd-card-pio-spi")]
const SD_OPERATING_HZ: u32 = 10_000_000;

/// How long one identification attempt may take before it is abandoned.
///
/// A failsafe, not an operational bound: a healthy card completes CMD0 through the CSD read
/// in a few milliseconds, and an empty slot reads all-ones forever. Two seconds is far
/// beyond anything a working card needs and short enough that a request against an empty
/// slot is answered rather than hung.
#[cfg(feature = "sd-card-pio-spi")]
const SD_INIT_TIMEOUT: Duration = Duration::from_secs(2);

/// Settling time after a card-detect edge.
///
/// Mechanical switch: one swap produces a burst of edges, and without this each would be
/// classified separately -- so a single insertion could report "inserted, removed,
/// inserted" and tear down a mount that was about to be built.
#[cfg(feature = "sd-card-pio-spi")]
const SD_DEBOUNCE: Duration = Duration::from_millis(250);

/// The card, and the card with a filesystem on it.
///
/// `0` is the state machine index, matching the `sm0` handed to the constructor in
/// `main_task`. One index rather than the 4-bit transport's two, because an SPI master is
/// one program.
#[cfg(feature = "sd-card-pio-spi")]
type SdDevice = SdCardPioSpiBlockDevice<'static, SdCardPeripheralsPio, 0>;
#[cfg(feature = "sd-card-pio-spi")]
type SdStorage = SdCardPioSpiShotLogStorage<'static, SdCardPeripheralsPio, 0>;

/// Take the mount apart and get the bare card back.
///
/// Two layers come off: the filesystem, whose cached boot sector and allocation bitmap
/// cannot outlive a card swap, and the partition offset, which was read from *this* card's
/// MBR and would address a different one at the wrong LBA.
#[cfg(feature = "sd-card-pio-spi")]
fn storage_take(storage: &mut Option<SdStorage>) -> Option<SdDevice> {
    storage.take().map(|s| s.into_device().into_inner())
}

/// Bring the card up if it is not already, and say whether there is a mount to use.
///
/// Demand-driven rather than at startup: identification is retried on every request, so a
/// card seated late, or one that was not ready when the machine powered on, comes up on the
/// next thing that needs it. There is exactly one retry path rather than two.
#[cfg(feature = "sd-card-pio-spi")]
async fn ensure_card_ready(
    storage: &mut Option<SdStorage>,
    parked: &mut Option<SdDevice>,
    det: &mut Input<'static>,
) -> bool {
    if storage.is_some() {
        return true;
    }

    let Some(mut device) = parked.take() else {
        warn!("SD: no card device to bring up");
        return false;
    };

    // DET informs rather than gates -- but a request against a slot that is demonstrably
    // empty is worth refusing immediately, since identification there reads all-ones until
    // the timeout.
    if det.is_high() {
        warn!("SD: card-detect reads high, not attempting identification");
        *parked = Some(device);
        return false;
    }

    if let Err(e) = reacquire_pio_spi_sd_card(&mut device, SD_OPERATING_HZ, SD_INIT_TIMEOUT).await {
        warn!("SD: could not identify the card: {:?}", e);
        *parked = Some(device);
        return false;
    }

    // Set true on success only, never false on failure: identification also fails for a
    // card that is present but unhappy, and reporting that as "no card" would send a user
    // looking for a slot that already has one in it.
    SD_CARD_PRESENT.store(true, core::sync::atomic::Ordering::Relaxed);

    // Re-probed on every bring-up rather than cached. A swapped card need not be
    // partitioned like the one before it, and a stale offset reads a good card at the
    // wrong place instead of failing.
    let first_lba = match probe_volume_start(&mut device).await {
        Ok(lba) => lba,
        Err(e) => {
            warn!("SD: could not read the partition table: {:?}", e);
            *parked = Some(device);
            return false;
        }
    };

    *storage = Some(mount_pio_spi_sd_card(device, first_lba));
    true
}

/// The card's task: store completed shots, answer queries, follow the slot.
///
/// On this board's single executor rather than a second core, unlike the GS3's. There is no
/// `SharedSpiBus` and no lease anywhere in here: a PIO card owns its block, its two state
/// machines and its six GPIOs outright, so there is nothing to arbitrate against the
/// display. That is the whole difference between this task and the other board's.
#[cfg(feature = "sd-card-pio-spi")]
#[allow(clippy::too_many_arguments)]
#[embassy_executor::task]
async fn shot_log_storage_task(
    shot_log_receiver: embassy_sync::channel::Receiver<
        'static,
        SyncSendRawMutex,
        variegated_controller_types::ShotLog,
        2,
    >,
    query_receiver: embassy_sync::channel::Receiver<'static, SyncSendRawMutex, ShotLogQuery, 1>,
    reply_sender: embassy_sync::channel::Sender<'static, SyncSendRawMutex, ShotLogReply, 1>,
    reply_receiver: embassy_sync::channel::Receiver<'static, SyncSendRawMutex, ShotLogReply, 1>,
    event_sender: embassy_sync::channel::Sender<
        'static,
        SyncSendRawMutex,
        variegated_controller_types::ShotLogEvent,
        2,
    >,
    device: SdDevice,
    mut det: Input<'static>,
    checkin: variegated_checkin::CheckinHandle,
) {
    use embassy_futures::select::{select, select4, Either, Either4};
    use variegated_controller_types::{ShotLogEvent, ShotLogListEntry};

    info!("Shot log storage task started");

    info!(
        "SD: card-detect reads {} at startup",
        if det.is_low() {
            "low (card present)"
        } else {
            "high (no card)"
        }
    );
    // Published before waiting on anything. Without this, `Status` would report "no card"
    // until the first DET edge -- which on a machine switched on with a card already in it
    // never comes.
    SD_CARD_PRESENT.store(det.is_low(), core::sync::atomic::Ordering::Relaxed);

    // The pins were consumed once, at construction, and that construction performed no I/O
    // -- so every bring-up below is a retry rather than a one-shot.
    let mut storage: Option<SdStorage> = None;
    let mut parked: Option<SdDevice> = Some(device);

    loop {
        checkin.good();

        // Store first, deliberately. `select4` polls in declaration order, so a completed
        // shot beats a query whenever both are ready -- which is what keeps a bulk download
        // from delaying the one operation that cannot be retried.
        //
        // The `HEARTBEAT` arm exists so this task's check-in row turns over on a machine
        // nobody has pulled a shot on. Without it the row could not tell an idle task from
        // a wedged one.
        match select(
            select4(
                shot_log_receiver.receive(),
                query_receiver.receive(),
                SD_MAINTENANCE_REQUEST.wait(),
                det.wait_for_any_edge(),
            ),
            Timer::after(variegated_checkin::HEARTBEAT),
        )
        .await
        {
            Either::Second(_) => continue,
            Either::First(event) => match event {
                Either4::First(shot_log) => {
                    if !ensure_card_ready(&mut storage, &mut parked, &mut det).await {
                        warn!("SD: card unavailable, dropping a completed shot log");
                        continue;
                    }
                    let card = storage.as_mut().expect("ensured above");
                    match card.store_shot(&shot_log).await {
                        Ok(stored) => {
                            info!(
                                "SD: stored shot {}/{} ({} bytes)",
                                stored.id.dir_name().as_str(),
                                stored.id.file_name().as_str(),
                                stored.size_bytes
                            );
                            // Announced from what the store already returned rather than by
                            // re-listing: the id and size come back from it, and the
                            // annotations are the ones that went onto the card a moment ago.
                            let entry = ShotLogListEntry {
                                id: stored.id,
                                size_bytes: stored.size_bytes,
                                annotations: shot_log.metadata.annotations.clone(),
                            };
                            // `try_send`, never `await`: this is the one operation that
                            // cannot be retried, and it must not park behind a comms
                            // processor that has stopped draining. A dropped notice costs a
                            // stale browser until its next refresh; a parked store loses the
                            // shot.
                            if event_sender.try_send(ShotLogEvent::Stored(entry)).is_err() {
                                warn!("SD: dropped a stored-shot notice; the event channel was full");
                            }
                        }
                        Err(e) => {
                            warn!("SD: failed to store shot: {:?}", e);
                            // A failed store means the mount is suspect -- most likely the
                            // card was pulled. Park the device so the next request
                            // re-identifies rather than retrying through stale geometry.
                            parked = storage_take(&mut storage);
                        }
                    }
                }
                Either4::Second(query) => {
                    // Captured before `query` is moved into the handler below. A delete is
                    // the one query with no waiter, so it is also the one that must not
                    // leave an answer on a channel a list request could collect.
                    let is_delete = matches!(query, ShotLogQuery::Delete { .. });

                    // Drop any answer nobody collected before producing a new one. This
                    // protocol has no correlation id: a request that timed out on the far
                    // side leaves its reply in the depth-1 channel, and the next requester
                    // would read it as its own answer.
                    let _ = reply_receiver.try_receive();

                    let reply = if ensure_card_ready(&mut storage, &mut parked, &mut det).await {
                        let card = storage.as_mut().expect("ensured above");
                        let reply =
                            handle_shot_log_query(card, query, Some(event_sender)).await;
                        // Any failure makes the mount suspect, exactly as a failed store
                        // does. `NotFound` is excluded: it means the filesystem answered
                        // correctly about a shot that is not there, which is a fact about
                        // the request rather than about the card.
                        if matches!(reply, Some(ShotLogReply::Error(e)) if e != ShotLogStorageError::NotFound)
                        {
                            parked = storage_take(&mut storage);
                        }
                        reply
                    } else if is_delete {
                        // Nothing to answer, and nothing to delete either.
                        None
                    } else {
                        // Answered immediately rather than after a timeout: the card is
                        // known to be absent, and making the caller wait to learn that turns
                        // "no card" into "the machine is not responding".
                        Some(ShotLogReply::Error(ShotLogStorageError::CardNotPresent))
                    };

                    if let Some(reply) = reply
                        && reply_sender.try_send(reply).is_err()
                    {
                        warn!("SD: dropped a shot-log reply; the reply channel was full");
                    }
                }
                Either4::Third(request) => {
                    if !ensure_card_ready(&mut storage, &mut parked, &mut det).await {
                        warn!("SD maintenance: card could not be brought up");
                        continue;
                    }

                    match request {
                        SdMaintenance::SelfTest => {
                            let card = storage.as_mut().expect("ensured above");
                            if !run_self_test(card).await {
                                // A failed self-test makes the mount suspect, exactly as a
                                // failed store does.
                                parked = storage_take(&mut storage);
                            }
                        }
                        SdMaintenance::Format => {
                            // The filesystem has to go before the card can be reformatted:
                            // it caches the boot sector, the up-case table and the
                            // allocation bitmap, all of which are about to stop being true.
                            // Taking the storage apart yields the *bare* card --
                            // `storage_take` unwraps the partition offset too, which is
                            // what lets the format write at absolute LBA 0.
                            let Some(mut device) = storage_take(&mut storage) else {
                                warn!("SD format: no card to format");
                                continue;
                            };

                            // No lease to take, unlike the dual-boiler board: nothing else
                            // is on this bus. The format still writes the FAT a sector at a
                            // time, which is several megabytes on a large card and a few
                            // seconds of bus time -- but it only holds up this task, not
                            // the panel.
                            let _ = format_card(&mut device).await;

                            // Parked rather than remounted, either way. The next request
                            // re-probes the volume start, which after a successful format
                            // finds the boot record at LBA 0 instead of wherever the old
                            // partition table pointed -- and after a failed one finds
                            // nothing and reports it, which is the correct outcome for a
                            // card that is now genuinely unformatted.
                            parked = Some(device);
                        }
                    }
                }
                Either4::Fourth(()) => {
                    // Settle before reading, so one swap is classified once rather than once
                    // per contact bounce.
                    Timer::after(SD_DEBOUNCE).await;
                    let present = det.is_low();
                    SD_CARD_PRESENT.store(present, core::sync::atomic::Ordering::Relaxed);

                    if present {
                        // Nothing is brought up here. The next request does it, which keeps
                        // one retry path rather than two and avoids identifying a card that
                        // may be about to be pulled straight back out.
                        info!("SD: card inserted");
                    } else {
                        info!("SD: card removed");
                        // Acted on at once, because this is the one event that says the
                        // mount is stale *before* an operation fails against it.
                        if let Some(device) = storage_take(&mut storage) {
                            parked = Some(device);
                        }
                    }
                }
            },
        }
    }
}

// `heap_stats_task` was here, logging heap and stack every five seconds over defmt.
//
// Deleted rather than ported, because it was a *second* measurement of things the 1 Hz
// debug snapshot already reports through the link and the TUI already renders -- and it
// measured the stack with its own `check_stack_usage`, reading `_stack_end` where the
// snapshot's copy read `__sheap`. Two numbers for one stack, from different symbols, both
// live in the same binary, is how they came to disagree in the first place.