use std::{
    fmt::Debug,
    thread,
    time::{Duration, Instant},
};

use super::{volume_to_chip, Radio};
use crate::state::{
    band_definition, snap_frequency_with_step, valid_band, valid_mode, valid_step, BandMemory, Cmd,
    Mode, RadioState, RxConfig, SharedState, SharedStateEvents, VOLUME_MAX,
};

const RESET_LOW_TIME: Duration = Duration::from_millis(1);
const RESET_RELEASE_TIME: Duration = Duration::from_millis(1);
const CRYSTAL_START_TIME: Duration = Duration::from_millis(500);
const CTS_TIMEOUT: Duration = Duration::from_millis(250);
const STC_TIMEOUT: Duration = Duration::from_millis(500);
const SEEK_TIMEOUT: Duration = Duration::from_secs(30);
const STATUS_POLL_INTERVAL: Duration = Duration::from_millis(1);
const I2C_TRACE: bool = true;
const RADIO_INT_ENABLED: bool = true;
const FM_DEEMPHASIS: u16 = 1; // 50 us (AN332 property 0x1100)

#[cfg(feature = "ssb-patch")]
#[used]
static SSB_PATCH: &[u8] = include_bytes!("../../vendor/patches/ssb-full.bin");

const STATUS_CTS: u8 = 0x80;
const STATUS_ERR: u8 = 0x40;
const STATUS_STCINT: u8 = 0x01;
const STATUS_RDSINT: u8 = 0x04;
const MAX_RDS_FIFO: usize = 25;
const PS_DEBOUNCE: u8 = 2;
const AM_MIN_KHZ: u32 = 149;
const AM_MAX_KHZ: u32 = 23_000;
const AM_SW_MIN_KHZ: u32 = 2_300;
const FM_SEEK_RSSI: u16 = 20;
const FM_SEEK_SNR: u16 = 3;
const AM_SEEK_RSSI: u16 = 25;
const AM_SEEK_SNR: u16 = 5;

const CMD_POWER_UP: u8 = 0x01;
const CMD_GET_REV: u8 = 0x10;
const CMD_POWER_DOWN: u8 = 0x11;
const CMD_SET_PROPERTY: u8 = 0x12;
const CMD_GET_INT_STATUS: u8 = 0x14;
const CMD_FM_TUNE_FREQ: u8 = 0x20;
const CMD_FM_SEEK_START: u8 = 0x21;
const CMD_FM_TUNE_STATUS: u8 = 0x22;
const CMD_FM_RSQ_STATUS: u8 = 0x23;
const CMD_FM_RDS_STATUS: u8 = 0x24;
const CMD_AM_TUNE_FREQ: u8 = 0x40;
const CMD_AM_SEEK_START: u8 = 0x41;
const CMD_AM_TUNE_STATUS: u8 = 0x42;
const CMD_AM_RSQ_STATUS: u8 = 0x43;
const CMD_AM_AGC_OVERRIDE: u8 = 0x48;
const CMD_SSB_TUNE_FREQ: u8 = 0x40;
const CMD_SSB_TUNE_STATUS: u8 = 0x42;
const CMD_SSB_RSQ_STATUS: u8 = 0x43;
const CMD_SSB_AGC_OVERRIDE: u8 = 0x48;

const PROP_GPO_IEN: u16 = 0x0001;
const PROP_FM_DEEMPHASIS: u16 = 0x1100;
const PROP_FM_SEEK_FREQ_SPACING: u16 = 0x1402;
const PROP_FM_SEEK_TUNE_SNR_THRESHOLD: u16 = 0x1403;
const PROP_FM_SEEK_TUNE_RSSI_THRESHOLD: u16 = 0x1404;
const PROP_FM_SEEK_BAND_BOTTOM: u16 = 0x1400;
const PROP_FM_SEEK_BAND_TOP: u16 = 0x1401;
const PROP_FM_RDS_INT_SOURCE: u16 = 0x1500;
const PROP_FM_RDS_INT_FIFO_COUNT: u16 = 0x1501;
const PROP_FM_RDS_CONFIG: u16 = 0x1502;
const PROP_RX_VOLUME: u16 = 0x4000;
const PROP_AM_CHANNEL_FILTER: u16 = 0x3102;
const PROP_AM_SOFT_MUTE_MAX_ATTENUATION: u16 = 0x3302;
const PROP_AM_SEEK_BAND_BOTTOM: u16 = 0x3400;
const PROP_AM_SEEK_BAND_TOP: u16 = 0x3401;
const PROP_AM_SEEK_FREQ_SPACING: u16 = 0x3402;
const PROP_AM_SEEK_TUNE_SNR_THRESHOLD: u16 = 0x3403;
const PROP_AM_SEEK_TUNE_RSSI_THRESHOLD: u16 = 0x3404;
const PROP_RX_HARD_MUTE: u16 = 0x4001;
const PROP_SSB_BFO: u16 = 0x0100;
const PROP_SSB_MODE: u16 = 0x0101;
const PROP_SSB_SOFT_MUTE_MAX_ATTENUATION: u16 = 0x3302;
const PROP_SSB_SOFT_MUTE_SNR_THRESHOLD: u16 = 0x3303;
const SSB_MIN_KHZ: u32 = 520;
const SSB_MAX_KHZ: u32 = 30_000;

pub trait I2cBus {
    type Error: Debug;

    fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error>;
    fn read(&mut self, buffer: &mut [u8]) -> Result<(), Self::Error>;
    fn begin_command(&mut self, _command: u8) {}
    fn begin_cts_wait(&mut self) {}
    fn end_cts_wait(&mut self, _iterations: u32, _elapsed: Duration, _outcome: &str) {}
    #[cfg(feature = "ssb-patch")]
    fn set_patch_speed(&mut self, _fast: bool) -> Result<(), Self::Error> {
        Ok(())
    }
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
        if I2C_TRACE && !is_patch_command(self.command) {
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

    #[cfg(feature = "ssb-patch")]
    fn set_patch_speed(&mut self, fast: bool) -> Result<(), Self::Error> {
        self.bus.set_patch_speed(fast)
    }

    fn begin_cts_wait(&mut self) {
        self.cts_polling = true;
    }

    fn end_cts_wait(&mut self, iterations: u32, elapsed: Duration, outcome: &str) {
        self.cts_polling = false;
        if I2C_TRACE && !is_patch_command(self.command) {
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
    #[cfg(feature = "ssb-patch")]
    PatchRevision,
    #[cfg(feature = "ssb-patch")]
    PatchId,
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

#[derive(Default)]
struct PsDecoder {
    chars: [u8; 8],
    received: u8,
    candidate: [u8; 8],
    candidate_count: u8,
    published: [u8; 8],
}

impl PsDecoder {
    fn reset(&mut self) {
        *self = Self::default();
    }

    fn push(&mut self, response: &[u8]) -> Option<String> {
        let block_errors = response[11];
        if (block_errors >> 4) & 3 == 3 || block_errors & 3 == 3 {
            return None;
        }
        let block_b = u16::from_be_bytes([response[5], response[6]]);
        if block_b & 0xf000 != 0 {
            return None;
        }
        let segment = usize::from(block_b & 3);
        self.chars[segment * 2] = ascii(response[9]);
        self.chars[segment * 2 + 1] = ascii(response[10]);
        self.received |= 1 << segment;
        if self.received != 0x0f {
            return None;
        }
        self.received = 0;

        if self.chars == self.candidate {
            self.candidate_count = self.candidate_count.saturating_add(1);
        } else {
            self.candidate = self.chars;
            self.candidate_count = 1;
        }
        if self.candidate_count < PS_DEBOUNCE || self.published == self.candidate {
            return None;
        }
        self.published = self.candidate;
        let len = self
            .published
            .iter()
            .rposition(|byte| *byte != 0 && *byte != b' ')
            .map_or(0, |index| index + 1);
        Some(String::from_utf8_lossy(&self.published[..len]).into_owned())
    }
}

const fn ascii(byte: u8) -> u8 {
    match byte {
        0x20..=0x7e => byte,
        _ => b'?',
    }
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
    seeking_hardware: bool,
    active_mode: Mode,
    ps: PsDecoder,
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
            seeking_hardware: false,
            active_mode: Mode::Fm,
            ps: PsDecoder::default(),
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
        #[cfg(feature = "ssb-patch")]
        if state.mode.is_ssb() {
            if let Err(err) = self.initialize_inner(state) {
                log::error!("SSB unavailable: {err:?}; reset and fall back to AM");
                let mut shared = self.state.lock().map_err(|_| Error::StatePoisoned)?;
                shared.ssb_available = false;
                shared.ssb_failed = true;
                shared.mode = Mode::Am;
                remember_band(&mut shared);
                let fallback = shared.clone();
                drop(shared);
                return self.initialize_inner(&fallback);
            }
            return Ok(());
        }
        self.initialize_inner(state)
    }

    fn initialize_inner(&mut self, state: &RadioState) -> Result<(), Error<B::Error, R::Error>> {
        self.tune_pending = false;
        self.seeking_hardware = false;
        self.interrupt.disarm();
        self.active_mode = state.mode;
        self.ps.reset();
        self.state
            .lock()
            .map_err(|_| Error::StatePoisoned)?
            .rds
            .clear();
        log::info!("Si4732 RST low: reinitialize chip");
        self.reset.set_low().map_err(Error::Reset)?;
        thread::sleep(RESET_LOW_TIME);
        log::info!("Si4732 RST high: release reset and hold output");
        self.reset.set_high().map_err(Error::Reset)?;
        // AN332 section 7: allow the internal 1 MOhm bus-mode resistors to settle.
        thread::sleep(RESET_RELEASE_TIME);

        #[cfg(feature = "ssb-patch")]
        let power_up = if state.mode.is_ssb() {
            self.query_library()?;
            patch_power_up_command()
        } else {
            power_up_command(state.mode)
        };
        #[cfg(not(feature = "ssb-patch"))]
        let power_up = power_up_command(state.mode);
        self.bus.begin_command(CMD_POWER_UP);
        self.write_retry(&power_up)?;
        self.wait_cts()?;
        // AN332 POWER_UP: crystal RCLK needs 500 ms before the first tune.
        thread::sleep(CRYSTAL_START_TIME);
        #[cfg(feature = "ssb-patch")]
        if state.mode.is_ssb() {
            self.load_patch()?;
        }

        let response = self.command(&[CMD_GET_REV], 8).inspect_err(|_| {
            if self.ever_initialized {
                log::error!("Si4732 chip lost state: GET_REV failed during re-init");
            }
        })?;
        log::info!("Si4732 GET_REV {:02x?}", &response.bytes[..8]);
        #[cfg(feature = "ssb-patch")]
        if state.mode.is_ssb() {
            if !compatible_patch_id(&response.bytes) {
                return Err(Error::PatchId);
            }
            log::info!("SSB patch ID 0x9d29 verified");
            let mut shared = self.state.lock().map_err(|_| Error::StatePoisoned)?;
            if !shared.ssb_failed {
                shared.ssb_available = true;
            }
        }

        self.set_property(
            PROP_GPO_IEN,
            match (RADIO_INT_ENABLED, state.mode) {
                (true, Mode::Fm) => 0x0005,
                (true, _) => 0x0001,
                (false, _) => 0,
            },
        )?;
        self.configure_band(state)?;
        if state.mode.is_ssb() {
            self.set_property(PROP_SSB_BFO, u16::from_le_bytes(state.bfo_hz.to_le_bytes()))?;
        }
        self.set_property(PROP_RX_VOLUME, u16::from(volume_to_chip(state.volume)))?;
        self.set_property(PROP_RX_HARD_MUTE, u16::from(state.muted) * 3)?;
        self.apply_rx_config(state.rx_config)?;
        if RADIO_INT_ENABLED && state.mode == Mode::Fm {
            self.set_property(PROP_FM_RDS_INT_SOURCE, 1)?;
            self.set_property(PROP_FM_RDS_INT_FIFO_COUNT, 1)?;
            // AN332's 3,2,3,3 thresholds; uncorrectable B/D blocks are rejected below.
            self.set_property(PROP_FM_RDS_CONFIG, 0xef01)?;
        }
        self.tune(state.mode, state.freq_khz)?;
        self.initialized = true;
        self.ever_initialized = true;
        Ok(())
    }

    #[cfg(feature = "ssb-patch")]
    fn query_library(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = self.command(&query_library_command(), 7)?;
        log::info!("Si4732 library revision {:02x?}", &response.bytes[..7]);
        if !compatible_library(&response.bytes) {
            return Err(Error::PatchRevision);
        }
        Ok(())
    }

    #[cfg(feature = "ssb-patch")]
    fn stream_patch(&mut self, patch: &[u8]) -> Result<(), Error<B::Error, R::Error>> {
        for chunk in patch.chunks_exact(8) {
            self.command(chunk, 0)?;
        }
        Ok(())
    }

    #[cfg(feature = "ssb-patch")]
    fn load_patch(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let started = Instant::now();
        let result = match self.bus.set_patch_speed(true) {
            Ok(()) => self.stream_patch(SSB_PATCH),
            Err(err) => Err(Error::Bus(err)),
        };
        let restore = self.bus.set_patch_speed(false).map_err(Error::Bus);
        if let Err(err) = result {
            log::error!(
                "SSB patch load failed after {}ms",
                started.elapsed().as_millis()
            );
            restore?;
            return Err(err);
        }
        restore?;
        log::info!("SSB patch loaded in {}ms", started.elapsed().as_millis());
        Ok(())
    }

    fn configure_band(&mut self, state: &RadioState) -> Result<(), Error<B::Error, R::Error>> {
        match state.mode {
            Mode::Fm => {
                self.set_property(PROP_FM_SEEK_BAND_BOTTOM, fm_units(64_000))?;
                self.set_property(PROP_FM_SEEK_BAND_TOP, fm_units(108_000))?;
                self.set_property(PROP_FM_SEEK_FREQ_SPACING, state.step_khz / 10)?;
                self.set_property(PROP_FM_SEEK_TUNE_SNR_THRESHOLD, FM_SEEK_SNR)?;
                self.set_property(PROP_FM_SEEK_TUNE_RSSI_THRESHOLD, FM_SEEK_RSSI)?;
                self.set_property(PROP_FM_DEEMPHASIS, FM_DEEMPHASIS)
            }
            Mode::Am => {
                let band = band_definition(state.band);
                self.set_property(
                    PROP_AM_SEEK_BAND_BOTTOM,
                    band.min_khz.clamp(AM_MIN_KHZ, AM_MAX_KHZ) as u16,
                )?;
                self.set_property(
                    PROP_AM_SEEK_BAND_TOP,
                    band.max_khz.clamp(AM_MIN_KHZ, AM_MAX_KHZ) as u16,
                )?;
                self.set_property(PROP_AM_SEEK_FREQ_SPACING, state.step_khz)?;
                self.set_property(PROP_AM_SEEK_TUNE_SNR_THRESHOLD, AM_SEEK_SNR)?;
                self.set_property(PROP_AM_SEEK_TUNE_RSSI_THRESHOLD, AM_SEEK_RSSI)
            }
            Mode::Lsb | Mode::Usb => Ok(()),
        }
    }

    fn apply_rx_config(&mut self, config: RxConfig) -> Result<(), Error<B::Error, R::Error>> {
        match self.active_mode {
            Mode::Fm => return Ok(()),
            Mode::Am => self.set_property(PROP_AM_CHANNEL_FILTER, u16::from(config.bandwidth))?,
            Mode::Lsb | Mode::Usb => {
                self.set_property(PROP_SSB_MODE, ssb_mode_value(config))?;
                self.set_property(
                    PROP_SSB_SOFT_MUTE_MAX_ATTENUATION,
                    u16::from(config.softmute),
                )?;
                self.set_property(PROP_SSB_SOFT_MUTE_SNR_THRESHOLD, 8)?;
                self.command(&ssb_agc_override_command(config), 0)?;
                return Ok(());
            }
        }
        self.command(&am_agc_override_command(config), 0)?;
        // The BLE range is deliberately limited to 0-32 dB; the chip's upper limit is unverified.
        self.set_property(
            PROP_AM_SOFT_MUTE_MAX_ATTENUATION,
            u16::from(config.softmute),
        )
    }

    fn switch_function(&mut self, state: &RadioState) -> Result<(), Error<B::Error, R::Error>> {
        self.tune_pending = false;
        self.seeking_hardware = false;
        self.interrupt.disarm();
        if self.initialized {
            self.command(&[CMD_POWER_DOWN], 0)?;
        }
        self.initialized = false;
        self.initialize(state)
    }

    fn finish(&mut self, result: Result<(), Error<B::Error, R::Error>>) {
        if let Err(err) = result {
            self.initialized = false;
            self.tune_pending = false;
            self.seeking_hardware = false;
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

    fn tune(&mut self, mode: Mode, freq_khz: u32) -> Result<(), Error<B::Error, R::Error>> {
        if mode == Mode::Am && !(AM_MIN_KHZ..=AM_MAX_KHZ).contains(&freq_khz) {
            log::warn!("Si4732 AM frequency {freq_khz} kHz is outside 149-23000 kHz");
            return Ok(());
        }
        match mode {
            Mode::Fm => self.command(&fm_tune_command(freq_khz), 0)?,
            Mode::Am => self.command(&am_tune_command(freq_khz), 0)?,
            Mode::Lsb | Mode::Usb => {
                if !(SSB_MIN_KHZ..=SSB_MAX_KHZ).contains(&freq_khz) {
                    log::warn!("Si4732 SSB frequency {freq_khz} kHz is outside 520-30000 kHz");
                    return Ok(());
                }
                self.command(&ssb_tune_command(mode, freq_khz), 0)?
            }
        };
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

    fn start_seek(
        &mut self,
        direction: i8,
        state: &RadioState,
    ) -> Result<(), Error<B::Error, R::Error>> {
        match state.mode {
            Mode::Fm => self.command(&fm_seek_command(direction), 0)?,
            Mode::Am => self.command(&am_seek_command(direction, state.freq_khz), 0)?,
            Mode::Lsb | Mode::Usb => return Ok(()),
        };
        self.tune_pending = true;
        self.seeking_hardware = true;
        self.interrupt.arm();
        if RADIO_INT_ENABLED {
            return Ok(());
        }
        self.wait_for_seek_completion(SEEK_TIMEOUT, true)
    }

    fn cancel_seek(&mut self, update_state: bool) -> Result<(), Error<B::Error, R::Error>> {
        if !self.seeking_hardware {
            return Ok(());
        }
        match self.active_mode {
            Mode::Fm => self.command(&[CMD_FM_TUNE_STATUS, 2], 7)?,
            Mode::Am => self.command(&[CMD_AM_TUNE_STATUS, 2], 7)?,
            Mode::Lsb | Mode::Usb => return Ok(()),
        };
        self.wait_for_seek_completion(STC_TIMEOUT, update_state)
    }

    fn wait_for_seek_completion(
        &mut self,
        timeout: Duration,
        update_state: bool,
    ) -> Result<(), Error<B::Error, R::Error>> {
        let started = Instant::now();
        loop {
            let response = self.command(&[CMD_GET_INT_STATUS], 0)?;
            if response.status & STATUS_STCINT != 0 {
                if update_state {
                    self.complete_tune()?;
                } else {
                    self.tune_status(1)?;
                }
                self.tune_pending = false;
                self.seeking_hardware = false;
                return Ok(());
            }
            if started.elapsed() >= timeout {
                return Err(Error::StcTimeout);
            }
            thread::sleep(STATUS_POLL_INTERVAL);
        }
    }

    fn tune_status(&mut self, argument: u8) -> Result<Response, Error<B::Error, R::Error>> {
        match self.active_mode {
            Mode::Fm => self.command(&[CMD_FM_TUNE_STATUS, argument], 7),
            Mode::Am => self.command(&[CMD_AM_TUNE_STATUS, argument], 7),
            Mode::Lsb | Mode::Usb => self.command(&[CMD_SSB_TUNE_STATUS, argument], 7),
        }
    }

    fn read_seek_progress(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = self.tune_status(0)?;
        let actual_freq = match self.active_mode {
            Mode::Fm => parse_fm_frequency(&response.bytes),
            Mode::Am => parse_am_frequency(&response.bytes),
            Mode::Lsb | Mode::Usb => parse_ssb_frequency(&response.bytes),
        };
        let mut state = self.state.lock().map_err(|_| Error::StatePoisoned)?;
        state.freq_khz = actual_freq;
        remember_band(&mut state);
        Ok(())
    }

    fn complete_tune(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let was_seek = self.seeking_hardware;
        let response = self.tune_status(1)?;
        let actual_freq = match self.active_mode {
            Mode::Fm => parse_fm_frequency(&response.bytes),
            Mode::Am => parse_am_frequency(&response.bytes),
            Mode::Lsb | Mode::Usb => parse_ssb_frequency(&response.bytes),
        };
        let mut state = self.state.lock().map_err(|_| Error::StatePoisoned)?;
        state.freq_khz = actual_freq;
        if was_seek {
            state.seek = 0;
            state.rds.clear();
            self.ps.reset();
        }
        remember_band(&mut state);
        drop(state);
        self.read_rsq()?;
        if was_seek && self.active_mode == Mode::Fm && RADIO_INT_ENABLED {
            self.set_property(PROP_FM_RDS_CONFIG, 0xef01)?;
        }
        Ok(())
    }

    fn check_interrupts(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = self.command(&[CMD_GET_INT_STATUS], 0)?;
        if response.status & STATUS_STCINT != 0 {
            self.complete_tune()?;
            self.tune_pending = false;
            self.seeking_hardware = false;
        }
        if self.active_mode == Mode::Fm && response.status & STATUS_RDSINT != 0 {
            self.read_rds()?;
        }
        Ok(())
    }

    fn read_rds(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        for _ in 0..MAX_RDS_FIFO {
            let response = self.command(&[CMD_FM_RDS_STATUS, 1], 12)?;
            let synchronized = response.bytes[1] & 1 != 0;
            let group_lost = response.bytes[1] & 4 != 0;
            let ps = (synchronized && !group_lost).then(|| self.ps.push(&response.bytes));
            if let Some(Some(ps)) = ps {
                self.state.lock().map_err(|_| Error::StatePoisoned)?.rds = ps;
            }
            if response.bytes[2] == 0 {
                break;
            }
        }
        Ok(())
    }

    fn read_rsq(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        let response = match self.active_mode {
            Mode::Fm => self.command(&[CMD_FM_RSQ_STATUS, 1], 7)?,
            Mode::Am => self.command(&[CMD_AM_RSQ_STATUS, 1], 5)?,
            Mode::Lsb | Mode::Usb => {
                let response = self.command(&[CMD_SSB_RSQ_STATUS, 1], 7)?;
                let quality = parse_ssb_rsq(&response.bytes);
                let mut state = self.state.lock().map_err(|_| Error::StatePoisoned)?;
                state.rssi = quality.rssi;
                state.snr = quality.snr;
                state.stereo = false;
                state.rds.clear();
                state.status_generation = state.status_generation.wrapping_add(1);
                return Ok(());
            }
        };
        let quality = match self.active_mode {
            Mode::Fm => parse_fm_rsq(&response.bytes),
            Mode::Am => parse_am_rsq(&response.bytes),
            Mode::Lsb | Mode::Usb => return Ok(()),
        };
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
        if self.active_mode != Mode::Fm {
            state.rds.clear();
        }
        state.status_generation = state.status_generation.wrapping_add(1);
        Ok(())
    }

    fn power_down(&mut self) -> Result<(), Error<B::Error, R::Error>> {
        self.interrupt.disarm();
        let result = if self.initialized {
            (|| {
                self.set_property(PROP_RX_HARD_MUTE, 3)?;
                self.cancel_seek(false)?;
                self.command(&[CMD_POWER_DOWN], 0).map(|_| ())
            })()
        } else {
            Ok(())
        };
        self.tune_pending = false;
        self.seeking_hardware = false;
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
                self.ps.reset();
                state.rds.clear();
                state.seek = 0;
                state.freq_khz = snap_frequency_with_step(state.band, freq_khz, state.step_khz);
                remember_band(&mut state);
            }
            Cmd::SetVolume(volume) => state.volume = volume.min(VOLUME_MAX),
            Cmd::SetBand(band) => {
                if !valid_band(band) {
                    return;
                }
                self.ps.reset();
                state.rds.clear();
                state.seek = 0;
                state.band = band;
                let memory = state.band_memory[usize::from(band)]
                    .map(|memory| memory.sanitized_for(band))
                    .unwrap_or_else(|| BandMemory::default_for(band));
                state.freq_khz = memory.freq_khz;
                state.step_khz = memory.step_khz;
                state.mode = memory.mode;
                state.bfo_hz = memory.bfo_hz;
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
                if power {
                    state.ssb_failed = false;
                    state.ssb_available = crate::state::SSB_ENABLED;
                }
                if !power {
                    state.status_generation = state.status_generation.wrapping_add(1);
                    clear_status(&mut state);
                }
            }
            Cmd::SetMode(mode) => {
                if !valid_mode(state.band, mode) {
                    return;
                }
                self.ps.reset();
                state.rds.clear();
                state.seek = 0;
                state.mode = mode;
                state.bfo_hz = state.band_memory[usize::from(state.band)]
                    .map(|memory| memory.bfo_hz)
                    .unwrap_or(state.bfo_hz)
                    .clamp(crate::state::SSB_BFO_MIN_HZ, crate::state::SSB_BFO_MAX_HZ);
                remember_band(&mut state);
            }
            Cmd::SetStep(step_khz) => {
                if !valid_step(state.mode, step_khz) {
                    return;
                }
                self.ps.reset();
                state.rds.clear();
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
                if direction != 0 {
                    self.ps.reset();
                    state.rds.clear();
                }
                state.seek = direction;
            }
            Cmd::SetRxConfig(config) => state.rx_config = config.clamped(),
            Cmd::SetBfo(bfo_hz) => {
                if state.mode.is_ssb() {
                    state.bfo_hz =
                        bfo_hz.clamp(crate::state::SSB_BFO_MIN_HZ, crate::state::SSB_BFO_MAX_HZ);
                    remember_band(&mut state);
                }
            }
            Cmd::AdjustVolume(_)
            | Cmd::SetHeadphonesDetected(_)
            | Cmd::SetBle(_)
            | Cmd::SetStatusSubscribed(_)
            | Cmd::RadioInt => {}
        }
        let snapshot = state.clone();
        drop(state);

        if self.active_mode.is_ssb() && snapshot.mode.is_ssb() {
            self.active_mode = snapshot.mode;
        }
        let was_initialized = self.initialized;
        let function_changed = was_initialized
            && self.active_mode != snapshot.mode
            && !(self.active_mode.is_ssb() && snapshot.mode.is_ssb());
        let result = if !snapshot.power {
            self.power_down()
        } else {
            self.ensure_initialized(&snapshot).and_then(|()| {
                if !was_initialized {
                    return Ok(());
                }
                if function_changed {
                    return self.switch_function(&snapshot);
                }
                if matches!(
                    cmd,
                    Cmd::SetFreq(_)
                        | Cmd::SetBand(_)
                        | Cmd::SetMode(_)
                        | Cmd::SetStep(_)
                        | Cmd::SetSeek(_)
                ) {
                    self.cancel_seek(!matches!(cmd, Cmd::SetSeek(0)))?;
                }
                match cmd {
                    Cmd::SetVolume(volume) => {
                        self.set_property(PROP_RX_VOLUME, u16::from(volume_to_chip(volume)))
                    }
                    Cmd::SetMute(muted) => {
                        self.set_property(PROP_RX_HARD_MUTE, u16::from(muted) * 3)
                    }
                    Cmd::SetRxConfig(config) => self.apply_rx_config(config),
                    Cmd::SetBfo(bfo_hz) => {
                        self.set_property(PROP_SSB_BFO, u16::from_le_bytes(bfo_hz.to_le_bytes()))?;
                        self.tune(snapshot.mode, snapshot.freq_khz)
                    }
                    Cmd::SetSeek(0) => Ok(()),
                    Cmd::SetSeek(direction) => self.start_seek(direction, &snapshot),
                    Cmd::SetStep(_) => {
                        self.configure_band(&snapshot)?;
                        self.tune(snapshot.mode, snapshot.freq_khz)
                    }
                    Cmd::SetFreq(_) | Cmd::SetBand(_) | Cmd::SetMode(_) => {
                        if matches!(cmd, Cmd::SetBand(_)) {
                            self.configure_band(&snapshot)?;
                        }
                        self.tune(snapshot.mode, snapshot.freq_khz)
                    }
                    _ => Ok(()),
                }
            })
        };
        self.finish(result);
        self.events.notify();
    }

    fn seek_step(&mut self) {
        if !self.seeking_hardware {
            return;
        }
        let result = self.read_seek_progress();
        self.finish(result);
        self.events.notify();
    }

    fn radio_int(&mut self) {
        self.interrupt.after_wake();
        let Some(snapshot) = state_snapshot(&self.state) else {
            return;
        };
        let active = RADIO_INT_ENABLED && self.initialized && snapshot.power;
        if !active {
            self.interrupt.disarm();
            return;
        }
        let result = self.check_interrupts();
        if self.initialized {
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
        if !snapshot.power {
            return;
        }
        let result = self
            .ensure_initialized(&snapshot)
            .and_then(|()| self.read_rsq());
        self.finish(result);
        self.events.notify();
    }
}

fn is_patch_command(command: u8) -> bool {
    matches!(command, 0x15 | 0x16)
}

fn command_name(command: u8) -> &'static str {
    match command {
        CMD_POWER_UP => "POWER_UP",
        CMD_GET_REV => "GET_REV",
        CMD_POWER_DOWN => "POWER_DOWN",
        CMD_SET_PROPERTY => "SET_PROPERTY",
        CMD_GET_INT_STATUS => "GET_INT_STATUS",
        CMD_FM_TUNE_FREQ => "FM_TUNE_FREQ",
        CMD_FM_SEEK_START => "FM_SEEK_START",
        CMD_FM_TUNE_STATUS => "FM_TUNE_STATUS",
        CMD_FM_RSQ_STATUS => "FM_RSQ_STATUS",
        CMD_FM_RDS_STATUS => "FM_RDS_STATUS",
        CMD_AM_TUNE_FREQ => "AM_TUNE_FREQ",
        CMD_AM_SEEK_START => "AM_SEEK_START",
        CMD_AM_TUNE_STATUS => "AM_TUNE_STATUS",
        CMD_AM_RSQ_STATUS => "AM_RSQ_STATUS",
        CMD_AM_AGC_OVERRIDE => "AM_AGC_OVERRIDE",
        _ => "UNKNOWN",
    }
}

#[cfg(feature = "ssb-patch")]
fn compatible_library(response: &[u8]) -> bool {
    response.len() >= 7
        && response[0] == 0x20
        && response[1..3] == *b"10"
        && response[5] == b'A'
        && response[6] == 0x0b
}

#[cfg(feature = "ssb-patch")]
fn compatible_patch_id(response: &[u8]) -> bool {
    response.len() >= 5 && response[3..5] == [0x9d, 0x29]
}

#[cfg(feature = "ssb-patch")]
const fn query_library_command() -> [u8; 3] {
    [CMD_POWER_UP, 0x1f, 0x05]
}

#[cfg(feature = "ssb-patch")]
const fn patch_power_up_command() -> [u8; 3] {
    [CMD_POWER_UP, 0x71, 0x05]
}

const fn power_up_command(mode: Mode) -> [u8; 3] {
    let function = match mode {
        Mode::Fm => 0,
        _ => 1,
    };
    [
        CMD_POWER_UP,
        (if RADIO_INT_ENABLED { 0x50 } else { 0x10 }) | function,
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

fn fm_seek_command(direction: i8) -> [u8; 2] {
    [CMD_FM_SEEK_START, seek_arguments(direction)]
}

fn am_seek_command(direction: i8, freq_khz: u32) -> [u8; 6] {
    let antenna_capacitor = if freq_khz >= AM_SW_MIN_KHZ { 1 } else { 0 };
    [
        CMD_AM_SEEK_START,
        seek_arguments(direction),
        0,
        0,
        0,
        antenna_capacitor,
    ]
}

const fn seek_arguments(direction: i8) -> u8 {
    if direction > 0 {
        0x0c
    } else {
        0x04
    }
}

fn ssb_tune_command(mode: Mode, freq_khz: u32) -> [u8; 6] {
    let freq = (freq_khz as u16).to_be_bytes();
    let sideband = if mode == Mode::Usb { 0x80 } else { 0x40 };
    let antcap = if freq_khz >= AM_SW_MIN_KHZ { 1 } else { 0 };
    [CMD_SSB_TUNE_FREQ, sideband, freq[0], freq[1], 0, antcap]
}

fn ssb_mode_value(config: RxConfig) -> u16 {
    let bandwidth = config.bandwidth.min(5);
    let cutoff = if bandwidth == 0 { 0 } else { 1 };
    let avc = u16::from(config.agc != 0) << 12;
    let soft_mute = 1 << 13;
    let dsp_afc_disabled = 1 << 15;
    dsp_afc_disabled | soft_mute | avc | ((cutoff as u16) << 4) | u16::from(bandwidth)
}

fn ssb_agc_override_command(config: RxConfig) -> [u8; 3] {
    let enabled = config.agc != 0;
    [
        CMD_SSB_AGC_OVERRIDE,
        u8::from(!enabled),
        if enabled { 0 } else { config.attenuation },
    ]
}

fn parse_ssb_frequency(response: &[u8]) -> u32 {
    u32::from(u16::from_be_bytes([response[1], response[2]]))
}

fn parse_ssb_rsq(response: &[u8]) -> SignalQuality {
    SignalQuality {
        rssi: response[3],
        snr: response[4],
        stereo: false,
    }
}

fn am_agc_override_command(config: RxConfig) -> [u8; 3] {
    let enabled = config.agc != 0;
    [
        CMD_AM_AGC_OVERRIDE,
        u8::from(!enabled),
        if enabled { 0 } else { config.attenuation },
    ]
}

fn am_tune_command(freq_khz: u32) -> [u8; 6] {
    let freq = (freq_khz as u16).to_be_bytes();
    let antenna_capacitor = if freq_khz >= AM_SW_MIN_KHZ { 1 } else { 0 };
    [CMD_AM_TUNE_FREQ, 0, freq[0], freq[1], 0, antenna_capacitor]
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

fn parse_am_frequency(response: &[u8]) -> u32 {
    u32::from(u16::from_be_bytes([response[1], response[2]]))
}

fn parse_fm_rsq(response: &[u8]) -> SignalQuality {
    SignalQuality {
        rssi: response[3],
        snr: response[4],
        stereo: response[2] & 0x80 != 0,
    }
}

fn parse_am_rsq(response: &[u8]) -> SignalQuality {
    SignalQuality {
        rssi: response[3],
        snr: response[4],
        stereo: false,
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
    let bfo_hz = if state.mode.is_ssb() {
        state.bfo_hz
    } else {
        state.band_memory[usize::from(state.band)]
            .map(|memory| memory.bfo_hz)
            .unwrap_or(state.bfo_hz)
    };
    state.band_memory[usize::from(state.band)] = Some(BandMemory {
        freq_khz: state.freq_khz,
        step_khz: state.step_khz,
        mode: state.mode,
        bfo_hz,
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
        assert_eq!(power_up_command(Mode::Fm), [0x01, 0x50, 0x05]);
        assert_eq!(power_up_command(Mode::Am), [0x01, 0x51, 0x05]);
    }

    #[test]
    fn fm_frequency_uses_ten_khz_units() {
        assert_eq!(fm_units(98_800), 9_880);
        assert_eq!(fm_tune_command(98_800), [0x20, 0, 0x26, 0xac, 0]);
        assert_eq!(parse_fm_frequency(&[0, 0x26, 0xac]), 98_800);
    }

    #[test]
    fn am_frequency_uses_khz_and_sw_antenna_capacitor() {
        assert_eq!(am_tune_command(1_000), [0x40, 0, 0x03, 0xe8, 0, 0]);
        assert_eq!(am_tune_command(10_000), [0x40, 0, 0x27, 0x10, 0, 1]);
        assert_eq!(parse_am_frequency(&[0, 0x03, 0xe8]), 1_000);
    }

    #[test]
    fn seek_wraps_in_the_requested_direction() {
        assert_eq!(fm_seek_command(1), [0x21, 0x0c]);
        assert_eq!(fm_seek_command(-1), [0x21, 0x04]);
        assert_eq!(am_seek_command(1, 10_000), [0x41, 0x0c, 0, 0, 0, 1]);
        assert_eq!(am_seek_command(-1, 1_000), [0x41, 0x04, 0, 0, 0, 0]);
    }

    #[test]
    fn ssb_tune_uses_sideband_and_khz_frequency() {
        assert_eq!(
            ssb_tune_command(Mode::Lsb, 1_000),
            [0x40, 0x40, 0x03, 0xe8, 0, 0]
        );
        assert_eq!(
            ssb_tune_command(Mode::Usb, 10_000),
            [0x40, 0x80, 0x27, 0x10, 0, 1]
        );
        assert_eq!(parse_ssb_frequency(&[0, 0x03, 0xe8]), 1_000);
    }

    #[test]
    fn ssb_mode_encodes_bandwidth_avc_and_cutoff() {
        let config = RxConfig {
            bandwidth: 2,
            agc: 1,
            attenuation: 0,
            softmute: 0,
        };
        assert_eq!(ssb_mode_value(config), 0xa012);
        assert_eq!(
            ssb_mode_value(RxConfig {
                bandwidth: 0,
                ..config
            }),
            0xa000
        );
        assert_eq!(
            ssb_agc_override_command(RxConfig {
                agc: 0,
                attenuation: 12,
                ..config
            }),
            [0x48, 1, 12]
        );
    }

    #[test]
    fn ssb_rsq_uses_rssi_and_snr_without_stereo() {
        assert_eq!(
            parse_ssb_rsq(&[0, 1, 0, 42, 26, 0, 0]),
            SignalQuality {
                rssi: 42,
                snr: 26,
                stereo: false,
            }
        );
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
        assert_eq!(
            parse_am_rsq(&[0, 1, 0, 42, 26]),
            SignalQuality {
                rssi: 42,
                snr: 26,
                stereo: false,
            }
        );
    }

    #[test]
    fn rx_config_encoding_matches_am_layout() {
        let config = RxConfig {
            bandwidth: 6,
            agc: 0,
            attenuation: 37,
            softmute: 32,
        };
        assert_eq!(
            set_property_command(PROP_AM_CHANNEL_FILTER, u16::from(config.bandwidth)),
            [0x12, 0, 0x31, 0x02, 0, 6]
        );
        assert_eq!(am_agc_override_command(config), [0x48, 1, 37]);
        assert_eq!(
            am_agc_override_command(RxConfig { agc: 1, ..config }),
            [0x48, 0, 0]
        );
        assert_eq!(
            set_property_command(
                PROP_AM_SOFT_MUTE_MAX_ATTENUATION,
                u16::from(config.softmute)
            ),
            [0x12, 0, 0x33, 0x02, 0, 32]
        );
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

    #[cfg(feature = "ssb-patch")]
    #[test]
    fn patch_revision_guards_accept_real_si4732_a10_response() {
        let library = [0x80, 0x20, 0x31, 0x30, 0x02, 0x00, 0x41, 0x0b];
        let normal_get_rev = [0x80, 0x20, 0x31, 0x30, 0, 0, 0x36, 0x30, 0x41];
        assert!(compatible_library(&library[1..]));
        assert!(!compatible_patch_id(&normal_get_rev[1..]));

        let mut patched_get_rev = normal_get_rev;
        patched_get_rev[4] = 0x9d;
        patched_get_rev[5] = 0x29;
        assert!(compatible_patch_id(&patched_get_rev[1..]));
        assert!(!compatible_library(&[0x20, b'1', b'0', 0, 0, b'A', 0x11]));
    }

    #[cfg(feature = "ssb-patch")]
    #[derive(Default)]
    struct PatchBus {
        writes: Vec<Vec<u8>>,
        speeds: Vec<bool>,
        fail_after: Option<usize>,
        error_next: bool,
        library_ok: bool,
    }

    #[cfg(feature = "ssb-patch")]
    impl I2cBus for PatchBus {
        type Error = &'static str;

        fn write(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
            self.writes.push(bytes.to_vec());
            if self.fail_after == Some(self.writes.len()) {
                self.error_next = true;
            }
            Ok(())
        }

        fn read(&mut self, buffer: &mut [u8]) -> Result<(), Self::Error> {
            buffer.fill(0);
            if self.library_ok && buffer.len() > 1 {
                buffer[1..].copy_from_slice(&[0x20, 0x31, 0x30, 0x02, 0x00, 0x41, 0x0b]);
            }
            buffer[0] = if self.error_next {
                self.error_next = false;
                0xc0
            } else {
                0x80
            };
            Ok(())
        }

        fn set_patch_speed(&mut self, fast: bool) -> Result<(), Self::Error> {
            self.speeds.push(fast);
            Ok(())
        }
    }

    #[cfg(feature = "ssb-patch")]
    fn patch_radio(bus: PatchBus) -> Si4732<PatchBus, MockReset, MockInterrupt> {
        let state = std::sync::Arc::new(std::sync::Mutex::new(RadioState {
            power: false,
            ..RadioState::default()
        }));
        Si4732::new(
            bus,
            MockReset,
            MockInterrupt,
            state,
            std::sync::Arc::new(Default::default()),
        )
    }

    #[cfg(feature = "ssb-patch")]
    #[test]
    fn caps_start_optimistic_and_clear_after_failed_patch_load() {
        let mut radio = patch_radio(PatchBus {
            library_ok: true,
            fail_after: Some(3),
            ..PatchBus::default()
        });
        assert!(radio.state.lock().unwrap().ssb_available);

        let mut snapshot = radio.state.lock().unwrap().clone();
        snapshot.band = 18;
        snapshot.mode = Mode::Lsb;
        snapshot.freq_khz = 1_800;

        let _ = radio.initialize(&snapshot);
        assert!(!radio.state.lock().unwrap().ssb_available);
        assert_eq!(radio.state.lock().unwrap().mode, Mode::Am);
    }

    #[cfg(feature = "ssb-patch")]
    #[test]
    fn patch_streams_exact_eight_byte_chunks() {
        let patch = [0x15, 1, 2, 3, 4, 5, 6, 7, 0x16, 8, 9, 10, 11, 12, 13, 14];
        let mut radio = patch_radio(PatchBus::default());
        radio.stream_patch(&patch).unwrap();
        assert_eq!(radio.bus.writes, [patch[..8].to_vec(), patch[8..].to_vec()]);
    }

    #[cfg(feature = "ssb-patch")]
    #[test]
    fn patch_err_is_checked_and_normal_speed_is_restored() {
        let mut radio = patch_radio(PatchBus {
            fail_after: Some(1),
            ..PatchBus::default()
        });
        assert!(matches!(radio.load_patch(), Err(Error::Chip)));
        assert_eq!(radio.bus.writes.len(), 1);
        assert_eq!(radio.bus.speeds, [true, false]);
    }

    fn ps_group(segment: u8, version_b: bool, text: [u8; 2], errors: u8) -> [u8; 15] {
        let mut response = [0; 15];
        response[1] = 1;
        response[5] = if version_b { 0x08 } else { 0 };
        response[6] = segment;
        response[9..11].copy_from_slice(&text);
        response[11] = errors;
        response
    }

    #[test]
    fn ps_decoder_tolerates_corrected_errors_and_debounces() {
        let mut decoder = PsDecoder::default();
        for (segment, text) in [(0, *b"SI"), (1, *b"LA"), (2, *b"BS"), (3, *b"  ")] {
            assert_eq!(
                decoder.push(&ps_group(segment, segment == 1, text, 0x11)),
                None
            );
        }

        assert_eq!(decoder.push(&ps_group(2, false, *b"XX", 3)), None);
        for (segment, text) in [(0, *b"SI"), (1, *b"LA"), (2, *b"BS"), (3, *b"  ")] {
            let result = decoder.push(&ps_group(segment, false, text, 0));
            if segment < 3 {
                assert_eq!(result, None);
            } else {
                assert_eq!(result.as_deref(), Some("SILABS"));
            }
        }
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
