//! Emit postcard encodings of `MachineDefinition` and its parts, for decoding against the
//! generated TypeScript schema.
//!
//! `MachineDefinition` is the one `UplinkMessage` variant with no entry in
//! `canonical_uplink_messages()`, so nothing has ever round-tripped it. This builds a
//! GS3-shaped one in pieces, so a decode failure names which part is wrong rather than
//! only that the whole is.
//!
//!   cargo run --target aarch64-apple-darwin --example dump-definition -- <out.json>

use std::collections::BTreeMap;

use variegated_comms_api_types::uplink_types::UplinkMessage;
use variegated_controller_types::*;

fn s(text: &str) -> heapless::String<32> {
    heapless::String::try_from(text).expect("fixture names fit in 32 bytes")
}

fn vec_of<T, const N: usize>(items: &[T]) -> heapless::Vec<T, N>
where
    T: Clone,
{
    heapless::Vec::from_slice(items).expect("fixture vectors fit")
}

fn boiler(name: &str, boiler_type: BoilerType) -> BoilerDefinition {
    BoilerDefinition {
        name: s(name),
        boiler_type,
        sensors: vec_of(&[SensorCapability::Temperature, SensorCapability::Pressure]),
        actuators: vec_of(&[ActuatorCapability::HeatingElement]),
        control_modes: vec_of(&[
            ControlModeCapability::TemperaturePid,
            ControlModeCapability::Off,
        ]),
        has_fill_mechanism: true,
    }
}

fn group(name: &str) -> GroupDefinition {
    GroupDefinition {
        name: s(name),
        sensors: vec_of(&[SensorCapability::Pressure, SensorCapability::OutputFlowRate]),
        actuators: vec_of(&[ActuatorCapability::Pump, ActuatorCapability::ThreeWayValve]),
        control_modes: vec_of(&[
            ControlModeCapability::PressurePid,
            ControlModeCapability::FlowRatePid,
        ]),
    }
}

fn peripheral(peripheral_type: PeripheralType, location: &str) -> PeripheralDefinition {
    PeripheralDefinition {
        peripheral_type,
        location: s(location),
        capabilities: vec_of(&[SensorCapability::Weight]),
        support_calibration: true,
        via_comms_mcu: true,
        support_timer: true,
    }
}

fn main() {
    let out = std::env::args().nth(1).expect("usage: dump-definition <out.json>");

    let empty = MachineDefinition::default();

    let mut named = MachineDefinition::default();
    named.name = s("La Marzocco GS3");

    let mut with_boilers = named.clone();
    with_boilers.add_boiler(0, boiler("Brew", BoilerType::BrewBoiler)).unwrap();
    with_boilers.add_boiler(1, boiler("Steam", BoilerType::SteamBoiler)).unwrap();

    let mut with_groups = with_boilers.clone();
    with_groups.add_group(0, group("Group")).unwrap();

    let mut with_peripherals = with_groups.clone();
    with_peripherals
        .add_peripheral(1, peripheral(PeripheralType::Scale, "group"))
        .unwrap();
    with_peripherals
        .add_peripheral(2, peripheral(PeripheralType::BrewSensor, "portafilter"))
        .unwrap();

    let mut full = with_peripherals.clone();
    full.add_steam_wand(
        0,
        SteamWandDefinition {
            name: s("Wand"),
            sensors: vec_of(&[SensorCapability::Temperature]),
            actuators: vec_of(&[ActuatorCapability::SolenoidValve]),
            control_modes: vec_of(&[ControlModeCapability::FullOn]),
        },
    )
    .unwrap();
    full.add_environmental_sensor(
        0,
        EnvironmentalSensorDefinition {
            name: s("Ambient"),
            sensor_type: EnvironmentalSensorType::AmbientTemperature,
            measurement_range: Some((-10.0, 60.0)),
        },
    )
    .unwrap();

    let mut cases: BTreeMap<String, serde_json::Value> = BTreeMap::new();

    let mut add = |name: &str, schema: &str, bytes: Vec<u8>| {
        cases.insert(
            name.to_string(),
            serde_json::json!({ "schema": schema, "hex": hex(&bytes) }),
        );
    };

    for (name, value) in [
        ("definition-empty", &empty),
        ("definition-named", &named),
        ("definition-boilers", &with_boilers),
        ("definition-groups", &with_groups),
        ("definition-peripherals", &with_peripherals),
        ("definition-full", &full),
    ] {
        add(
            name,
            "MachineDefinitionSchema",
            postcard::to_allocvec(value).expect("a definition must serialize"),
        );
    }

    // The realistic case: what the firmware's `encode_machine_definition` actually puts on
    // the wire, envelope and all.
    add(
        "uplink-definition-full",
        "UplinkMessageSchema",
        postcard::to_allocvec(&UplinkMessage::MachineDefinition(full))
            .expect("the envelope must serialize"),
    );

    std::fs::write(&out, serde_json::to_string_pretty(&cases).expect("serializable"))
        .expect("writing the manifest");
    eprintln!("wrote {} cases to {out}", cases.len());
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}
