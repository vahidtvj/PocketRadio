use std::{
    fmt::Debug,
    thread,
    time::{Duration, Instant},
};

use super::{volume_to_chip, Radio};
use crate::state::{
    band_definition, snap_frequency_with_step, valid_band, valid_mode, valid_step, BandMemory, Cmd,
    Mode, RadioState, SharedState, SharedStateEvents, BAND_FM, VOLUME_MAX,
};

const RESET_LOW_TIME: Duration = Duration::from_millis(1);
const RESET_RELEASE_TIME: Duration = Duration::from_millis(1);
const CRYSTAL_START_TIME: Duration = Duration::from_millis(500);
const CTS_TIMEOUT: Duration = Duration::from_millis(250);
const STC_TIMEOUT: Duration = Duration::from_millis(500);
const STATUS_POLL_INTERVAL: Duration = Duration::from_millis(1);
const I2C_TRACE: bool = true;
const RADIO_INT_ENABLED: bool = true;
const FM_DEEMPHASIS: u16 = 1; // 50 us (AN332 property 0x1100)

const STATUS_CTS: u8 = 0x80;
const STATUS_ERR: u8 = 0x40;
const STATUS_STCINT: u8 = 0x01;

const CMD_POWER_UP: u8 = 0x01;
const CMD_GET_REV: u8 = 0x10;
const CMD_POWER_DOWN: u8 = 0x11;
const CMD_SET_PROPERTY: u8 = 0x12;
const CMD_GET_INT_STATUS: u8 = 0x14;
const CMD_FM_TUNE_FREQ: u8 = 0x20;
const CMD_FM_TUNE_STATUS: u8 = 0x22;
const CMD_FM_RSQ_STATUS: u8 = 0x23;

const PROP_GPO_IEN: u16 = 0x0001;
const PROP_FM_DEEMPHASIS: u16 = 0x1100;
const PROP_FM_SEEK_BAND_BOTTOM: u16 = 0x1400;
const PROP_FM_SEEK_BAND_TOP: u16 = 0x1401;
const PROP_RX_VOLUME: u16 = 0x4000;
const PROP_RX_HARD_MUTE: u16 = 0x4001;

pub trait I2cBus {
    type Error: Debug;

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;
    fn read(&mut self, buffer: &mut [u8]) -> Result<(), Self::Error>;
    fn begin_command(&mut self, _command: u8) {}
    fn begin_cts_wait(&mut self) {}
    fn end_cts_wait(&mut self, _iterations: u32, _elapsed: Duration, _outcome: &str) {}
}

pub struct TraceBus<B> {
    bus: B,
    started: Instant,
    command: u8,
    cts_polling: bool,
}

impl<B> TraceBus<B> {
    pub fn new(bus: B) -> Self {
        Self {
            bus,
            started: Instant::now(),
            command: 0,
            cts_polling: false,
        }
    }

    fn timestamp(&self) -> u128 {
        self.started.elapsed().as_millis()
    }
}

impl<B: I2cBus> I2cBus for TraceBus<B> {
    type Error = B::Error;

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
        let result = self.bus.write(bytes);
        if I2C_TRACE {
            match &result {
                Ok(()) => log::debug!(
                    "i2c {}ms {} write {:02x?}",
                    self.timestamp(),
                    command_name(self.command),
                    bytes
                ),
                Err(err) => log::debug!(
                    "i2c {}ms {} write {:02x?} error={err:?}",
                    self.timestamp(),
                    command_name(self.command),
                    bytes
                ),
            }
        }
        result
    }

    fn read(&mut self, buffer: &mut [u8]) -> Result<(), Self::Error> {
        let result = self.bus.read(buffer);
        if I2C_TRACE && (!self.cts_polling || buffer.len() != 1 || result.is_err()) {
            match &result {
                Ok(()) => log::debug!(
                    "i2c {}ms {} read {:02x?}",
                    self.timestamp(),
                    command_name(self.command),
                    buffer
                ),
                Err(err) => log::debug!(
                    "i2c {}ms {} read error={err:?}",
                    self.timestamp(),
                    command_name(self.command)
                ),
            }
        }
        result
    }

    fn begin_command(&mut self, command: u8) {
        self.command = command;
    }

    fn begin_cts_wait(&mut self) {
        self.cts_polling = true;
    }

    fn end_cts_wait(&mut self, iterations: u32, elapsed: Duration, outcome: &str) {
        self.cts_polling = false;
        if I2C_TRACE {
            log::debug!(
                "i2c {}ms {} CTS wait {} iterations {}ms {outcome}",
                self.timestamp(),
                command_name(self.command),
                iterations,
                elapsed.as_millis()
            );
        }
    }
}

pub trait InterruptPin {
    fn arm(&mut self);
    fn disarm(&mut self);
    fn after_wake(&mut self);
}

pub trait ResetPin {
    type Error: Debug;

    fn set_low(&mut self) -> Result<(), Self::Error>;
    fn set_high(&mut self) -> Result<(), Self::Error>;
}

#[derive(Debug)]
pub enum Error<BusError, ResetError> {
    Bus(BusError),
    Reset(ResetError),
    CtsTimeout,
    StcTimeout,
    Chip,
    StatePoisoned,
}

struct Response {
    status: u8,
    bytes: [u8; 15],
}

#[derive(Debug, PartialEq, Eq)]
struct SignalQuality {
    rssi: u8,
    snr: u8,
    stereo: bool,
}

pub struct Si4732<B, R, I> {
    bus: B,
    reset: R,
    interrupt: I,
    state: SharedState,
    events: SharedStateEvents,
    initialized: bool,
    ever_initialized: bool,
    tune_pending: bool,
}

impl<B: I2cBus, R: ResetPin, I: InterruptPin> Si4732<B, R, I> {
    pub fn new(
        bus: B,
        reset: R,
        interrupt: I,
        state: SharedState,
        events: SharedStateEvents,
    ) -> Self {
        let mut radio = Self {
            bus,
            reset,
            interrupt,
            state,
            events,
            initialized: false,
            ever_initialized: false,
            tune_pending: false,
        };
        if let Some(snapshot) = state_snapshot(&radio.state) {
            if snapshot.power {
                let result = radio.initialize(&snapshot);
                radio.finish(result);
            }
        }
        radio
    }

    fn initialize(&mut self, state: &RadioState) -> Result<(), Error<B::Error, R::Error>> {
        log::info!("Si4732 RST low: reinitialize chip");
        self.reset.set_low().map_err(Error::Reset)?;
        thread::sleep(RESET_LOW_TIME);
        log::info!("Si4732 RST high: release reset and hold output");
        self.reset.set_high().map_err(Error::Reset)?;
        // AN332 section 7: allow the internal 1 MOhm bus-mode resistors to settle.
        thread::sleep(RESET_RELEASE_TIME);

        self.bus.begin_command(CMD_POWER_UP);
        self.write_retry(&power_up_command())?;
        self.wait_cts()?;
        // AN332 POWER_UP: crystal RCLK needs 500 ms before the first tune.
        thread::sleep(CRYSTAL_START_TIME);
        // TODO(patch)

        let response = self.command(&[CMD_GET_REV], 8).inspect_err(|_| {
            if self.ever_initialized {
                log::error!("Si4732 chip lost state: GET_REV failed during re-init");
            }
        })?;
        log::info!(
            "Si4732 part=0x{:02x} firmware={}.{} component={}.{} chiprev=0x{:02x}",
            response.bytes[0],
            response.bytes[1] as char,
            response.bytes[2] as char,
            response.bytes[5] as char,
            response.bytes[6] as char,
            response.bytes[7]
        );

        self.set_property(PROP_GPO_IEN, u16::from(RADIO_INT_ENABLED))?;
        self.set_property(PROP_FM_SEEK_BAND_BOTTOM, fm_units(64_000))?;
        self.set_property(PROP_FM_SEEK_BAND_TOP, fm_units(108_000))?;
        self.set_property(PROP_FM_DEEMPHASIS, FM_DEEMPHASIS)?;
        self.set_property(PROP_RX_VOLUME, u16::from(volume_to_chip(state.volume)))?;
        self.set_property(PROP_RX_HARD_MUTE, u16::from(state.muted) * 3)?;
        if state.band == BAND_FM && state.mode == Mode::Fm {
            self.tune(state.freq_khz)?;
        }
        self.initialized = true;
        self.ever_initialized = true;
        Ok(())
    }

    fn finish(&mut self, result: Result<(), Error<B::Error, R::Error>>) {
        if let Err(err) = result {
            self.initialized = false;
            self.tune_pending = false;
            self.interrupt.disarm();
            log::error!("Si4732 command failed: {err:?}");
        }
    }

    fn command(
        &mut self,
        command: &[u8],
        response_len: usize,
    ) -> Result<Response, Error<B::Error, R::Error>> {
        self.bus
            .begin_command(command.first().copied().unwrap_or(0));
        self.wait_cts()?;
        self.write_retry(command)?;
        self.wait_response(response_len)
    }

    fn wait_cts(&mut self) -> Result<u8, Error<B::Error, R::Error>> {
        self.wait_response(0).map(|response| response.status)
    }

    fn wait_response(
        &mut self,
        response_len: usize,
    ) -> Result<Response, Error<B::Error, R::Error>> {
        let started = Instant::now();
        let mut iterations = 0;
        self.bus.begin_cts_wait();
        let result = (|| loop {
            iterations += 1;
            let mut response = [0; 16];
            self.read_retry(&mut response[..1])?;
            if response[0] & STATUS_CTS != 0 {
                if response_len != 0 {
                    self.read_retry(&mut response[..response_len + 1])?;
                }
                if response[0] & STATUS_ERR != 0 {
                    return Err(Error::Chip);
                }
                let mut bytes = [0; 15];
                bytes.copy_from_slice(&response[1..]);
                return Ok(Response {
                    status: response[0],
                    bytes,
                });
            }
            if started.elapsed() >= CTS_TIMEOUT {
                return Err(Error::CtsTimeout);
            }
            thread::sleep(STATUS_POLL_INTERVAL);
        })();
        let outcome = match &result {
            Ok(_) => "ok",
            Err(Error::CtsTimeout) => "timeout",
            Err(_) => "error",
        };
        if result.is_err() && self.ever_initialized {
            log::error!("Si4732 chip lost state: CTS wait failed ({outcome})");
        }
        self.bus
            .end_cts_wait(iterations, started.elapsed(), outcome);
        result
    }

    fn write_retry(&mut self, bytes: &[u8]) -> Result<(), Error<B::Error, R::Error>> {
        if let Err(err) = self.bus.write(bytes) {
            log::error!("Si4732 I2C write failed, retrying once: {err:?}");
            self.bus.write(bytes).map_err(Error::Bus)?;
        }
        Ok(())
    }

    fn read_retry(&mut self, buffer: &mut [u8]) -> Result<(), Error<B::Error, R::Error>> {
        if let Err(err) = self.bus.read(buffer) {
            log::error!("Si4732 I2C read failed, retrying once: {err:?}");
            self.bus.read(buffer).map_err(Error::Bus)?;
        }
        Ok(())
    }

    fn set_property(&mut self, property: u16, value: u16) -> Result<(), Error<B::Error, R::Error>> {
        self.command(&set_property_command(property, value), 0)?;
        Ok(())
    }

    fn tune(&mut self, freq_khz: u32) -> Result<(), Error<B::Error, R::Error>> {
        self.command(&fm_tune_command(freq_khz), 0)?;
        if RADIO_INT_ENABLED {
            self.tune_pending = true;
            self.interrupt.arm();
            return Ok(());
        }

        let started = Instant::now();
        loop {
            let response = self.command(&[CMD_GET_INT_STATUS], 0)?;
            if response.status & STATUS_STCINT != 0 {
                return self.complete_tune();
            }
            if started.elapsed() >= STC_TIMEOUT {
                return Err(Error::StcTimeout);
            }
            thread::sleep(STATUS_POLL_INTERVAL);
        }
    }

    fn complete_tune(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = self.command(&[CMD_FM_TUNE_STATUS, 1], 7)?;
        let actual_freq = parse_fm_frequency(&response.bytes);
        let mut state = self.state.lock().map_err(|_| Error::StatePoisoned)?;
        state.freq_khz = actual_freq;
        remember_band(&mut state);
        drop(state);
        self.read_rsq()
    }

    fn check_tune_interrupt(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        if !self.tune_pending {
            return Ok(());
        }
        let response = self.command(&[CMD_GET_INT_STATUS], 0)?;
        if response.status & STATUS_STCINT == 0 {
            return Ok(());
        }
        let result = self.complete_tune();
        self.tune_pending = false;
        self.interrupt.disarm();
        result
    }

    fn read_rsq(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = self.command(&[CMD_FM_RSQ_STATUS, 1], 7)?;
        let quality = parse_fm_rsq(&response.bytes);
        log::debug!(
            "rsq rssi={} snr={} stereo={}",
            quality.rssi,
            quality.snr,
            quality.stereo
        );
        let mut state = self.state.lock().map_err(|_| Error::StatePoisoned)?;
        state.rssi = quality.rssi;
        state.snr = quality.snr;
        state.stereo = quality.stereo;
        state.status_generation = state.status_generation.wrapping_add(1);
        Ok(())
    }

    fn power_down(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        self.tune_pending = false;
        self.interrupt.disarm();
        let result = if self.initialized {
            self.command(&[CMD_POWER_DOWN], 0).map(|_| ())
        } else {
            Ok(())
        };
        self.initialized = false;
        log::info!("Si4732 RST low: power off and hold output");
        self.reset.set_low().map_err(Error::Reset)?;
        result
    }

    fn ensure_initialized(&mut self, state: &RadioState) -> Result<(), Error<B::Error, R::Error>> {
        if self.initialized {
            Ok(())
        } else {
            self.initialize(state)
        }
    }
}

impl<B: I2cBus, R: ResetPin, I: InterruptPin> Radio for Si4732<B, R, I> {
    fn apply(&mut self, cmd: Cmd) {
        let shared = self.state.clone();
        let Ok(mut state) = shared.lock() else {
            log::error!("Si4732 state lock poisoned");
            return;
        };
        match cmd {
            Cmd::SetFreq(freq_khz) => {
                state.seek = 0;
                state.freq_khz = snap_frequency_with_step(state.band, freq_khz, state.step_khz);
                remember_band(&mut state);
            }
            Cmd::SetVolume(volume) => state.volume = volume.min(VOLUME_MAX),
            Cmd::SetBand(band) => {
                if !valid_band(band) {
                    return;
                }
                state.seek = 0;
                state.band = band;
                let memory = state.band_memory[usize::from(band)]
                    .map(|memory| memory.sanitized_for(band))
                    .unwrap_or_else(|| BandMemory::default_for(band));
                state.freq_khz = memory.freq_khz;
                state.step_khz = memory.step_khz;
                state.mode = memory.mode;
                state.band_memory[usize::from(band)] = Some(memory);
                log::debug!(
                    "Si4732: set band to {} ({})",
                    band,
                    band_definition(band).name
                );
            }
            Cmd::SetPower(power) => {
                if state.power == power {
                    return;
                }
                state.power = power;
                state.seek = 0;
                if !power {
                    state.status_generation = state.status_generation.wrapping_add(1);
                    clear_status(&mut state);
                }
            }
            Cmd::SetMode(mode) => {
                if !valid_mode(state.band, mode) {
                    return;
                }
                state.seek = 0;
                state.mode = mode;
                remember_band(&mut state);
            }
            Cmd::SetStep(step_khz) => {
                if !valid_step(state.mode, step_khz) {
                    return;
                }
                state.seek = 0;
                state.step_khz = step_khz;
                state.freq_khz = snap_frequency_with_step(state.band, state.freq_khz, step_khz);
                remember_band(&mut state);
            }
            Cmd::SetMute(muted) => state.muted = muted,
            Cmd::SetSeek(direction) => {
                if !matches!(direction, -1..=1)
                    || (direction != 0 && (state.mode.is_ssb() || !state.power))
                {
                    return;
                }
                state.seek = direction;
            }
            Cmd::SetRxConfig(config) => state.rx_config = config.clamped(),
            Cmd::AdjustVolume(_)
            | Cmd::SetHeadphonesDetected(_)
            | Cmd::SetBle(_)
            | Cmd::SetStatusSubscribed(_)
            | Cmd::RadioInt => {}
        }
        let snapshot = state.clone();
        drop(state);

        let result = if !snapshot.power {
            self.power_down()
        } else {
            self.ensure_initialized(&snapshot).and_then(|()| match cmd {
                Cmd::SetVolume(volume) => {
                    self.set_property(PROP_RX_VOLUME, u16::from(volume_to_chip(volume)))
                }
                Cmd::SetMute(muted) => self.set_property(PROP_RX_HARD_MUTE, u16::from(muted) * 3),
                Cmd::SetFreq(_) | Cmd::SetBand(_) | Cmd::SetMode(_)
                    if snapshot.band == BAND_FM && snapshot.mode == Mode::Fm =>
                {
                    self.tune(snapshot.freq_khz)
                }
                _ => Ok(()),
            })
        };
        self.finish(result);
        self.events.notify();
    }

    fn seek_step(&mut self) {
        let Some((freq_khz, powered)) = ({
            let Ok(mut state) = self.state.lock() else {
                log::error!("Si4732 state lock poisoned");
                return;
            };
            let direction = state.seek;
            if direction == 0 || !state.power {
                return;
            }
            let band = band_definition(state.band);
            let step = u32::from(state.step_khz);
            let last = snap_frequency_with_step(state.band, band.max_khz, state.step_khz);
            state.freq_khz = if direction > 0 {
                if state.freq_khz >= last {
                    band.min_khz
                } else {
                    (state.freq_khz + step).min(last)
                }
            } else if state.freq_khz <= band.min_khz {
                last
            } else {
                state.freq_khz.saturating_sub(step).max(band.min_khz)
            };
            remember_band(&mut state);
            Some((state.freq_khz, state.power))
        }) else {
            return;
        };
        let result = if powered && freq_khz >= 64_000 {
            if let Some(snapshot) = state_snapshot(&self.state) {
                self.ensure_initialized(&snapshot)
                    .and_then(|()| self.tune(freq_khz))
            } else {
                Err(Error::StatePoisoned)
            }
        } else {
            Ok(())
        };
        self.finish(result);
        self.events.notify();
    }

    fn radio_int(&mut self) {
        self.interrupt.after_wake();
        if !self.tune_pending {
            return;
        }
        let result = self.check_tune_interrupt();
        if self.tune_pending {
            self.interrupt.arm();
        }
        self.finish(result);
        self.events.notify();
    }

    fn event_pending(&self) -> bool {
        self.tune_pending
    }

    fn poll_status(&mut self) {
        let Some(snapshot) = state_snapshot(&self.state) else {
            return;
        };
        if !snapshot.power || snapshot.band != BAND_FM || snapshot.mode != Mode::Fm {
            return;
        }
        let result = self
            .ensure_initialized(&snapshot)
            .and_then(|()| self.read_rsq());
        self.finish(result);
        self.events.notify();
    }
}

fn command_name(command: u8) -> &'static str {
    match command {
        CMD_POWER_UP => "POWER_UP",
        CMD_GET_REV => "GET_REV",
        CMD_POWER_DOWN => "POWER_DOWN",
        CMD_SET_PROPERTY => "SET_PROPERTY",
        CMD_GET_INT_STATUS => "GET_INT_STATUS",
        CMD_FM_TUNE_FREQ => "FM_TUNE_FREQ",
        CMD_FM_TUNE_STATUS => "FM_TUNE_STATUS",
        CMD_FM_RSQ_STATUS => "FM_RSQ_STATUS",
        _ => "UNKNOWN",
    }
}

const fn power_up_command() -> [u8; 3] {
    [
        CMD_POWER_UP,
        if RADIO_INT_ENABLED { 0x50 } else { 0x10 },
        0x05,
    ]
}

const fn fm_units(freq_khz: u32) -> u16 {
    (freq_khz / 10) as u16
}

fn fm_tune_command(freq_khz: u32) -> [u8; 5] {
    let freq = fm_units(freq_khz).to_be_bytes();
    [CMD_FM_TUNE_FREQ, 0, freq[0], freq[1], 0]
}

fn set_property_command(property: u16, value: u16) -> [u8; 6] {
    let property = property.to_be_bytes();
    let value = value.to_be_bytes();
    [
        CMD_SET_PROPERTY,
        0,
        property[0],
        property[1],
        value[0],
        value[1],
    ]
}

fn parse_fm_frequency(response: &[u8]) -> u32 {
    u32::from(u16::from_be_bytes([response[1], response[2]])) * 10
}

fn parse_fm_rsq(response: &[u8]) -> SignalQuality {
    SignalQuality {
        rssi: response[3],
        snr: response[4],
        stereo: response[2] & 0x80 != 0,
    }
}

fn state_snapshot(state: &SharedState) -> Option<RadioState> {
    match state.lock() {
        Ok(state) => Some(state.clone()),
        Err(_) => {
            log::error!("Si4732 state lock poisoned");
            None
        }
    }
}

fn remember_band(state: &mut RadioState) {
    state.band_memory[usize::from(state.band)] = Some(BandMemory {
        freq_khz: state.freq_khz,
        step_khz: state.step_khz,
        mode: state.mode,
    });
}

fn clear_status(state: &mut RadioState) {
    state.rssi = 0;
    state.snr = 0;
    state.stereo = false;
    state.rds.clear();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_up_uses_crystal_fm_and_analog_audio() {
        assert_eq!(power_up_command(), [0x01, 0x50, 0x05]);
    }

    #[test]
    fn fm_frequency_uses_ten_khz_units() {
        assert_eq!(fm_units(98_800), 9_880);
        assert_eq!(fm_tune_command(98_800), [0x20, 0, 0x26, 0xac, 0]);
        assert_eq!(parse_fm_frequency(&[0, 0x26, 0xac]), 98_800);
    }

    #[test]
    fn rsq_uses_chip_units_and_pilot_bit() {
        assert_eq!(
            parse_fm_rsq(&[0x00, 0x01, 0x80, 0x1e, 0x0e, 0x0e, 0x02]),
            SignalQuality {
                rssi: 30,
                snr: 14,
                stereo: true,
            }
        );
        assert!(!parse_fm_rsq(&[0, 1, 0, 30, 14]).stereo);
    }

    #[test]
    fn properties_are_big_endian() {
        assert_eq!(
            set_property_command(PROP_FM_DEEMPHASIS, 1),
            [0x12, 0, 0x11, 0x00, 0, 1]
        );
        assert_eq!(
            set_property_command(PROP_RX_HARD_MUTE, 3),
            [0x12, 0, 0x40, 0x01, 0, 3]
        );
    }

    #[derive(Default)]
    struct FailingBus {
        writes: usize,
    }

    impl I2cBus for FailingBus {
        type Error = &'static str;

        fn write(&mut self, _bytes: &[u8]) -> Result<(), Self::Error> {
            self.writes += 1;
            Err("no chip")
        }

        fn read(&mut self, _buffer: &mut [u8]) -> Result<(), Self::Error> {
            Err("no chip")
        }
    }

    struct MockReset;
    struct MockInterrupt;

    impl InterruptPin for MockInterrupt {
        fn arm(&mut self) {}
        fn disarm(&mut self) {}
        fn after_wake(&mut self) {}
    }

    impl ResetPin for MockReset {
        type Error = &'static str;

        fn set_low(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }

        fn set_high(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    #[test]
    fn bus_errors_are_retried_and_reinitialize_on_the_next_command() {
        let state = std::sync::Arc::new(std::sync::Mutex::new(RadioState::default()));
        let events = std::sync::Arc::new(Default::default());
        let mut radio = Si4732::new(
            FailingBus::default(),
            MockReset,
            MockInterrupt,
            state,
            events,
        );
        assert_eq!(radio.bus.writes, 2);
        assert!(!radio.initialized);

        radio.apply(Cmd::SetVolume(20));
        assert_eq!(radio.bus.writes, 4);
        assert!(!radio.initialized);
    }
}
