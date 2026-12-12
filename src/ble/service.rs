use std::{
    collections::BTreeSet,
    sync::{Arc, Mutex as StdMutex},
    time::Instant,
};

use esp32_nimble::{
    cpfd::{ChrFormat, ChrUnit, Cpfd},
    utilities::{mutex::Mutex, BleUuid},
    uuid128, BLECharacteristic, BLEServer, DescriptorProperties, NimbleProperties, NimbleSub,
    OnWriteArgs,
};

use super::SharedConnectionState;
use crate::state::{
    valid_band, valid_mode, valid_step, Cmd, CmdSender, Mode, RadioState, RxConfig, SharedState,
    SharedStateEvents, VOLUME_MAX,
};

pub const SERVICE_UUID: BleUuid = uuid128!("7a4f0001-2ef3-4f35-9c2d-67f0eb13ab01");
pub const FREQ_UUID: BleUuid = uuid128!("7a4f0002-2ef3-4f35-9c2d-67f0eb13ab01");
pub const VOLUME_UUID: BleUuid = uuid128!("7a4f0003-2ef3-4f35-9c2d-67f0eb13ab01");
pub const BAND_UUID: BleUuid = uuid128!("7a4f0004-2ef3-4f35-9c2d-67f0eb13ab01");
pub const POWER_UUID: BleUuid = uuid128!("7a4f0005-2ef3-4f35-9c2d-67f0eb13ab01");
pub const STATUS_UUID: BleUuid = uuid128!("7a4f0006-2ef3-4f35-9c2d-67f0eb13ab01");
pub const RDS_UUID: BleUuid = uuid128!("7a4f0007-2ef3-4f35-9c2d-67f0eb13ab01");
pub const MODE_UUID: BleUuid = uuid128!("7a4f0008-2ef3-4f35-9c2d-67f0eb13ab01");
pub const STEP_UUID: BleUuid = uuid128!("7a4f0009-2ef3-4f35-9c2d-67f0eb13ab01");
pub const MUTE_UUID: BleUuid = uuid128!("7a4f000a-2ef3-4f35-9c2d-67f0eb13ab01");
pub const SEEK_UUID: BleUuid = uuid128!("7a4f000b-2ef3-4f35-9c2d-67f0eb13ab01");
pub const RX_CONFIG_UUID: BleUuid = uuid128!("7a4f000c-2ef3-4f35-9c2d-67f0eb13ab01");
pub const CAPS_UUID: BleUuid = uuid128!("7a4f000d-2ef3-4f35-9c2d-67f0eb13ab01");
pub const BFO_UUID: BleUuid = uuid128!("7a4f000e-2ef3-4f35-9c2d-67f0eb13ab01");
pub const CHARGING_UUID: BleUuid = uuid128!("7a4f000f-2ef3-4f35-9c2d-67f0eb13ab01");
pub const BATTERY_UUID: BleUuid = uuid128!("7a4f0010-2ef3-4f35-9c2d-67f0eb13ab01");

const INVALID_LENGTH: u8 = esp_idf_svc::sys::BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN as u8;
const INVALID_VALUE: u8 = esp_idf_svc::sys::BLE_ATT_ERR_VALUE_NOT_ALLOWED as u8;
const COMMAND_FAILED: u8 = esp_idf_svc::sys::BLE_ATT_ERR_UNLIKELY as u8;
const RDS_MAX_BYTES: usize = 64;

type Characteristic = Arc<Mutex<BLECharacteristic>>;
pub type SharedStatusSubscriptions = Arc<StatusSubscriptions>;

#[derive(Default)]
pub struct StatusSubscriptions {
    connections: StdMutex<BTreeSet<u16>>,
}

impl StatusSubscriptions {
    pub fn update(&self, connection: u16, subscribed: bool, commands: &CmdSender) {
        let active = {
            let mut connections = self.connections.lock().unwrap();
            if subscribed {
                connections.insert(connection);
            } else {
                connections.remove(&connection);
            }
            !connections.is_empty()
        };
        let _ = commands.send(Cmd::SetStatusSubscribed(active));
    }
}

#[derive(Clone)]
pub struct RadioGatt {
    freq: Characteristic,
    volume: Characteristic,
    band: Characteristic,
    power: Characteristic,
    status: Characteristic,
    rds: Characteristic,
    mode: Characteristic,
    step: Characteristic,
    mute: Characteristic,
    seek: Characteristic,
    rx_config: Characteristic,
    caps: Characteristic,
    bfo: Characteristic,
    battery: Characteristic,
    charging: Characteristic,
}

impl RadioGatt {
    pub fn create(
        server: &mut BLEServer,
        initial: &RadioState,
        commands: CmdSender,
        state: SharedState,
        events: SharedStateEvents,
        connections: SharedConnectionState,
        status_subscriptions: SharedStatusSubscriptions,
    ) -> Self {
        let service = server.create_service(SERVICE_UUID);
        let mut service = service.lock();
        let read_write_notify =
            NimbleProperties::READ | NimbleProperties::WRITE | NimbleProperties::NOTIFY;
        let read_notify = NimbleProperties::READ | NimbleProperties::NOTIFY;

        let fast_read_write_notify = read_write_notify | NimbleProperties::WRITE_NO_RSP;
        let freq = service.create_characteristic(FREQ_UUID, fast_read_write_notify);
        let volume = service.create_characteristic(VOLUME_UUID, fast_read_write_notify);
        let band = service.create_characteristic(BAND_UUID, read_write_notify);
        let power = service.create_characteristic(POWER_UUID, read_write_notify);
        let status = service.create_characteristic(STATUS_UUID, read_notify);
        let rds = service.create_characteristic(RDS_UUID, read_notify);
        let mode = service.create_characteristic(MODE_UUID, read_write_notify);
        let step = service.create_characteristic(STEP_UUID, read_write_notify);
        let mute = service.create_characteristic(MUTE_UUID, read_write_notify);
        let seek = service.create_characteristic(SEEK_UUID, read_write_notify);
        let rx_config = service.create_characteristic(RX_CONFIG_UUID, read_write_notify);
        let caps = service.create_characteristic(CAPS_UUID, NimbleProperties::READ);
        let bfo = service.create_characteristic(BFO_UUID, read_write_notify);
        let charging = service.create_characteristic(CHARGING_UUID, read_notify);
        let battery = service.create_characteristic(BATTERY_UUID, read_notify);

        add_descriptors(&freq, b"Frequency", Some(ChrFormat::Uint32));
        add_descriptors(&volume, b"Volume", Some(ChrFormat::Uint8));
        add_descriptors(&band, b"Band", Some(ChrFormat::Uint8));
        add_descriptors(&power, b"Power", Some(ChrFormat::Uint8));
        add_descriptors(&status, b"Status", None);
        add_descriptors(&rds, b"RDS", Some(ChrFormat::Utf8s));
        add_descriptors(&mode, b"Mode", Some(ChrFormat::Uint8));
        add_descriptors(&step, b"Step", Some(ChrFormat::Uint16));
        add_descriptors(&mute, b"Mute", Some(ChrFormat::Uint8));
        add_descriptors(&seek, b"Seek", None);
        add_descriptors(&rx_config, b"RX Config", None);
        add_descriptors(&caps, b"Capabilities", Some(ChrFormat::Uint8));
        add_descriptors(&bfo, b"BFO", None);
        add_descriptors(&charging, b"Charging", Some(ChrFormat::Uint8));
        add_descriptors(&battery, b"Battery", Some(ChrFormat::Uint8));

        let status_commands = commands.clone();
        status.lock().on_subscribe(move |_, desc, subscription| {
            status_subscriptions.update(
                desc.conn_handle(),
                subscription.contains(NimbleSub::NOTIFY),
                &status_commands,
            );
        });

        let freq_commands = commands.clone();
        let freq_events = events.clone();
        let freq_connections = connections.clone();
        freq.lock().on_write(move |args| {
            let Some(value) = exact_u32(args) else {
                return;
            };
            send_command(
                args,
                &freq_commands,
                &freq_events,
                &freq_connections,
                Cmd::SetFreq(value),
            );
        });

        let volume_commands = commands.clone();
        let volume_events = events.clone();
        let volume_connections = connections.clone();
        volume.lock().on_write(move |args| {
            let Some(value) = exact_u8(args) else {
                return;
            };
            send_command(
                args,
                &volume_commands,
                &volume_events,
                &volume_connections,
                Cmd::SetVolume(value.min(VOLUME_MAX)),
            );
        });

        let band_commands = commands.clone();
        let band_events = events.clone();
        let band_connections = connections.clone();
        band.lock().on_write(move |args| {
            let Some(value) = exact_u8(args) else {
                return;
            };
            if !valid_band(value) {
                log::warn!("rejecting band {value}");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            send_command(
                args,
                &band_commands,
                &band_events,
                &band_connections,
                Cmd::SetBand(value),
            );
        });

        let power_commands = commands.clone();
        let power_events = events.clone();
        let power_connections = connections.clone();
        power.lock().on_write(move |args| {
            let Some(value) = exact_u8(args) else {
                return;
            };
            let enabled = match value {
                0 => false,
                1 => true,
                _ => {
                    log::warn!("rejecting power value {value}");
                    args.reject_with_error_code(INVALID_VALUE);
                    return;
                }
            };
            send_command(
                args,
                &power_commands,
                &power_events,
                &power_connections,
                Cmd::SetPower(enabled),
            );
        });

        let mode_commands = commands.clone();
        let mode_events = events.clone();
        let mode_connections = connections.clone();
        let mode_state = state.clone();
        mode.lock().on_write(move |args| {
            let Some(value) = exact_u8(args) else {
                return;
            };
            let Ok(mode) = Mode::try_from(value) else {
                log::warn!("rejecting mode {value}");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            };
            let band = mode_state.lock().unwrap().band;
            if !valid_mode(band, mode) {
                log::warn!("rejecting mode {mode:?} for band {band}");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            send_command(
                args,
                &mode_commands,
                &mode_events,
                &mode_connections,
                Cmd::SetMode(mode),
            );
        });

        let step_commands = commands.clone();
        let step_events = events.clone();
        let step_connections = connections.clone();
        let step_state = state.clone();
        step.lock().on_write(move |args| {
            let Some(value) = exact_u16(args) else {
                return;
            };
            let mode = step_state.lock().unwrap().mode;
            if !valid_step(mode, value) {
                log::warn!("rejecting step {value} for mode {mode:?}");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            send_command(
                args,
                &step_commands,
                &step_events,
                &step_connections,
                Cmd::SetStep(value),
            );
        });

        let mute_commands = commands.clone();
        let mute_events = events.clone();
        let mute_connections = connections.clone();
        mute.lock().on_write(move |args| {
            let Some(value) = exact_u8(args) else {
                return;
            };
            let muted = match value {
                0 => false,
                1 => true,
                _ => {
                    log::warn!("rejecting mute value {value}");
                    args.reject_with_error_code(INVALID_VALUE);
                    return;
                }
            };
            send_command(
                args,
                &mute_commands,
                &mute_events,
                &mute_connections,
                Cmd::SetMute(muted),
            );
        });

        let seek_commands = commands.clone();
        let seek_events = events.clone();
        let seek_connections = connections.clone();
        let seek_state = state.clone();
        seek.lock().on_write(move |args| {
            let Some(direction) = exact_i8(args) else {
                return;
            };
            if !matches!(direction, -1..=1) {
                log::warn!("rejecting seek direction {direction}");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            if direction != 0 && seek_state.lock().unwrap().mode.is_ssb() {
                log::warn!("rejecting seek in SSB mode");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            send_command(
                args,
                &seek_commands,
                &seek_events,
                &seek_connections,
                Cmd::SetSeek(direction),
            );
        });

        let rx_config_commands = commands.clone();
        let rx_config_events = events.clone();
        let rx_config_connections = connections.clone();
        rx_config.lock().on_write(move |args| {
            let Some(config) = exact_rx_config(args) else {
                return;
            };
            send_command(
                args,
                &rx_config_commands,
                &rx_config_events,
                &rx_config_connections,
                Cmd::SetRxConfig(config),
            );
        });

        let bfo_commands = commands.clone();
        let bfo_events = events.clone();
        let bfo_connections = connections.clone();
        let bfo_state = state.clone();
        bfo.lock().on_write(move |args| {
            let Some(value) = exact_i16(args) else {
                return;
            };
            if !bfo_state.lock().unwrap().mode.is_ssb() {
                log::warn!("rejecting BFO write outside SSB mode");
                args.reject_with_error_code(INVALID_VALUE);
                return;
            }
            send_command(
                args,
                &bfo_commands,
                &bfo_events,
                &bfo_connections,
                Cmd::SetBfo(
                    value.clamp(crate::state::SSB_BFO_MIN_HZ, crate::state::SSB_BFO_MAX_HZ),
                ),
            );
        });

        let gatt = Self {
            freq,
            volume,
            band,
            power,
            status,
            rds,
            mode,
            step,
            mute,
            seek,
            rx_config,
            caps,
            bfo,
            battery,
            charging,
        };
        gatt.set_initial(initial);
        gatt
    }

    pub fn sync_changed(&self, previous: &RadioState, current: &RadioState) {
        if previous.freq_khz != current.freq_khz {
            update(&self.freq, &current.freq_khz.to_le_bytes());
        }
        if previous.volume != current.volume {
            update(&self.volume, &[current.volume]);
        }
        if previous.band != current.band {
            update(&self.band, &[current.band]);
        }
        if previous.power != current.power {
            update(&self.power, &[current.power as u8]);
        }
        if previous.status_generation != current.status_generation
            || (previous.rssi, previous.snr, previous.stereo)
                != (current.rssi, current.snr, current.stereo)
        {
            update(&self.status, &status_bytes(current));
        }
        if previous.rds != current.rds {
            update(&self.rds, rds_bytes(&current.rds));
        }
        if previous.mode != current.mode {
            update(&self.mode, &[current.mode as u8]);
        }
        if previous.step_khz != current.step_khz {
            update(&self.step, &current.step_khz.to_le_bytes());
        }
        if previous.muted != current.muted {
            update(&self.mute, &[current.muted as u8]);
        }
        if previous.seek != current.seek {
            update(&self.seek, &current.seek.to_le_bytes());
        }
        if previous.rx_config != current.rx_config {
            update(&self.rx_config, &rx_config_bytes(current.rx_config));
        }
        if previous.ssb_available != current.ssb_available {
            self.caps.lock().set_value(&[current.ssb_available as u8]);
        }
        if previous.bfo_hz != current.bfo_hz {
            update(&self.bfo, &current.bfo_hz.to_le_bytes());
        }
        if previous.battery_percent != current.battery_percent {
            update(&self.battery, &[current.battery_percent]);
        }
        if previous.battery_charging != current.battery_charging {
            update(&self.charging, &[current.battery_charging as u8]);
        }
    }

    fn set_initial(&self, state: &RadioState) {
        self.freq.lock().set_value(&state.freq_khz.to_le_bytes());
        self.volume.lock().set_value(&[state.volume]);
        self.band.lock().set_value(&[state.band]);
        self.power.lock().set_value(&[state.power as u8]);
        self.status.lock().set_value(&status_bytes(state));
        self.rds.lock().set_value(rds_bytes(&state.rds));
        self.mode.lock().set_value(&[state.mode as u8]);
        self.step.lock().set_value(&state.step_khz.to_le_bytes());
        self.mute.lock().set_value(&[state.muted as u8]);
        self.seek.lock().set_value(&state.seek.to_le_bytes());
        self.rx_config
            .lock()
            .set_value(&rx_config_bytes(state.rx_config));
        self.caps.lock().set_value(&[state.ssb_available as u8]);
        self.bfo.lock().set_value(&state.bfo_hz.to_le_bytes());
        self.battery.lock().set_value(&[state.battery_percent]);
        self.charging
            .lock()
            .set_value(&[state.battery_charging as u8]);
    }
}

fn add_descriptors(characteristic: &Characteristic, name: &[u8], format: Option<ChrFormat>) {
    let mut characteristic = characteristic.lock();
    characteristic
        .create_descriptor(BleUuid::Uuid16(0x2901), DescriptorProperties::READ)
        .lock()
        .set_value(name);

    if let Some(format) = format {
        characteristic.cpfd(Cpfd {
            format,
            exponent: 0,
            unit: ChrUnit::Unitless,
            name_space: 1,
            description: 0,
        });
    }
}

fn exact_u8(args: &mut OnWriteArgs) -> Option<u8> {
    match args.recv_data() {
        [value] => Some(*value),
        data => {
            log::warn!("rejecting {}-byte write, expected 1 byte", data.len());
            args.reject_with_error_code(INVALID_LENGTH);
            None
        }
    }
}

fn exact_i8(args: &mut OnWriteArgs) -> Option<i8> {
    exact_u8(args).map(|value| value as i8)
}

fn exact_u16(args: &mut OnWriteArgs) -> Option<u16> {
    match args.recv_data() {
        [low, high] => Some(u16::from_le_bytes([*low, *high])),
        data => {
            log::warn!("rejecting {}-byte write, expected 2 bytes", data.len());
            args.reject_with_error_code(INVALID_LENGTH);
            None
        }
    }
}

fn exact_i16(args: &mut OnWriteArgs) -> Option<i16> {
    match args.recv_data() {
        [low, high] => Some(i16::from_le_bytes([*low, *high])),
        data => {
            log::warn!("rejecting {}-byte write, expected 2 bytes", data.len());
            args.reject_with_error_code(INVALID_LENGTH);
            None
        }
    }
}

fn exact_u32(args: &mut OnWriteArgs) -> Option<u32> {
    match args.recv_data() {
        [b0, b1, b2, b3] => Some(u32::from_le_bytes([*b0, *b1, *b2, *b3])),
        data => {
            log::warn!("rejecting {}-byte write, expected 4 bytes", data.len());
            args.reject_with_error_code(INVALID_LENGTH);
            None
        }
    }
}

fn exact_rx_config(args: &mut OnWriteArgs) -> Option<RxConfig> {
    match args.recv_data() {
        [bandwidth, agc, attenuation, softmute] => Some(RxConfig {
            bandwidth: *bandwidth,
            agc: *agc,
            attenuation: *attenuation,
            softmute: *softmute,
        }),
        data => {
            log::warn!("rejecting {}-byte write, expected 4 bytes", data.len());
            args.reject_with_error_code(INVALID_LENGTH);
            None
        }
    }
}

fn send_command(
    args: &mut OnWriteArgs,
    commands: &CmdSender,
    events: &SharedStateEvents,
    connections: &SharedConnectionState,
    command: Cmd,
) {
    if commands.send(command).is_err() {
        log::error!("radio command queue is disconnected");
        args.reject_with_error_code(COMMAND_FAILED);
        return;
    }
    connections
        .lock()
        .unwrap()
        .write(args.desc().conn_handle(), Instant::now());
    events.notify();
}

fn status_bytes(state: &RadioState) -> [u8; 3] {
    let bytes = [state.rssi, state.snr, state.stereo as u8];
    log::debug!("ble status bytes {:02x?}", bytes);
    bytes
}

fn rx_config_bytes(config: RxConfig) -> [u8; 4] {
    [
        config.bandwidth,
        config.agc,
        config.attenuation,
        config.softmute,
    ]
}

fn rds_bytes(rds: &str) -> &[u8] {
    let mut len = rds.len().min(RDS_MAX_BYTES);
    while !rds.is_char_boundary(len) {
        len -= 1;
    }
    &rds.as_bytes()[..len]
}

fn update(characteristic: &Characteristic, value: &[u8]) {
    characteristic.lock().set_value(value).notify();
}
