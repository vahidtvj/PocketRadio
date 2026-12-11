use super::{volume_to_chip, Radio};
use crate::state::{
    band_definition, snap_frequency_with_step, valid_band, valid_mode, valid_step, BandMemory, Cmd,
    Mode, RadioState, SharedState, SharedStateEvents, VOLUME_MAX,
};

const SEEK_MIN_STEPS: u8 = 3;
const STATION_RSSI_THRESHOLD: u8 = 30;

pub struct StubRadio {
    state: SharedState,
    events: SharedStateEvents,
    tick: u64,
    seek_steps: u8,
    chip_volume: u8,
}

impl StubRadio {
    pub fn new(state: SharedState, events: SharedStateEvents) -> Self {
        let chip_volume = {
            let state = state.lock().unwrap();
            if state.muted {
                0
            } else {
                volume_to_chip(state.volume)
            }
        };
        Self {
            state,
            events,
            tick: 0,
            seek_steps: 0,
            chip_volume,
        }
    }
}

impl Radio for StubRadio {
    fn apply(&mut self, cmd: Cmd) {
        let shared = self.state.clone();
        let mut state = shared.lock().unwrap();
        match cmd {
            Cmd::SetFreq(freq_khz) => {
                state.seek = 0;
                self.seek_steps = 0;
                state.freq_khz = snap_frequency_with_step(state.band, freq_khz, state.step_khz);
                log::debug!("stub radio: set frequency to {} kHz", state.freq_khz);
                remember_band(&mut state);
                self.update_signal(&mut state);
            }
            Cmd::SetVolume(volume) => {
                state.volume = volume.min(VOLUME_MAX);
                self.update_chip_volume(&state);
                log::debug!(
                    "stub radio: set volume to {} (chip {})",
                    state.volume,
                    self.chip_volume
                );
            }
            Cmd::SetBand(band) => {
                if !valid_band(band) {
                    return;
                }
                state.seek = 0;
                self.seek_steps = 0;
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
                    "stub radio: set band to {} ({})",
                    band,
                    band_definition(band).name
                );
                self.update_signal(&mut state);
            }
            Cmd::SetPower(power) => {
                if state.power == power {
                    return;
                }
                log::debug!("stub radio: power {}", if power { "on" } else { "off" });
                state.power = power;
                state.seek = 0;
                self.seek_steps = 0;
                self.update_chip_volume(&state);
                if power {
                    self.update_signal(&mut state);
                } else {
                    state.status_generation = state.status_generation.wrapping_add(1);
                    clear_status(&mut state);
                }
            }
            Cmd::SetMode(mode) => {
                if !valid_mode(state.band, mode) {
                    return;
                }
                state.seek = 0;
                self.seek_steps = 0;
                state.mode = mode;
                log::debug!("stub radio: set mode to {mode:?}");
                remember_band(&mut state);
                self.update_signal(&mut state);
            }
            Cmd::SetStep(step_khz) => {
                if !valid_step(state.mode, step_khz) {
                    return;
                }
                state.seek = 0;
                self.seek_steps = 0;
                state.step_khz = step_khz;
                state.freq_khz = snap_frequency_with_step(state.band, state.freq_khz, step_khz);
                log::debug!("stub radio: set tuning step to {step_khz} kHz");
                remember_band(&mut state);
                self.update_signal(&mut state);
            }
            Cmd::SetMute(muted) => {
                state.muted = muted;
                self.update_chip_volume(&state);
                log::debug!("stub radio: set mute to {muted}");
            }
            Cmd::SetSeek(direction) => {
                if !matches!(direction, -1..=1)
                    || (direction != 0 && (state.mode.is_ssb() || !state.power))
                {
                    return;
                }
                state.seek = direction;
                self.seek_steps = 0;
                log::debug!("stub radio: set seek direction to {direction}");
            }
            Cmd::SetRxConfig(config) => {
                state.rx_config = config.clamped();
                log::debug!(
                    "stub radio: rx config bw={} agc={} att={} softmute={}",
                    state.rx_config.bandwidth,
                    state.rx_config.agc,
                    state.rx_config.attenuation,
                    state.rx_config.softmute
                );
                if state.mode == Mode::Fm {
                    log::debug!("stub radio: AM bandwidth stored but not applied in FM");
                }
            }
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
        drop(state);
        self.events.notify();
    }

    fn poll_status(&mut self) {
        if !self.state.lock().unwrap().power {
            return;
        }
        self.tick = self.tick.wrapping_add(1);
        let shared = self.state.clone();
        let mut state = shared.lock().unwrap();
        self.update_signal(&mut state);
        drop(state);
        self.events.notify();
    }

    fn seek_step(&mut self) {
        let shared = self.state.clone();
        let mut state = shared.lock().unwrap();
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
        self.seek_steps = self.seek_steps.saturating_add(1);
        self.update_signal(&mut state);
        remember_band(&mut state);
        log::debug!("stub radio: seek at {} kHz", state.freq_khz);

        if self.seek_steps >= SEEK_MIN_STEPS && state.rssi >= STATION_RSSI_THRESHOLD {
            state.seek = 0;
            self.seek_steps = 0;
            log::debug!("stub radio: seek found station at {} kHz", state.freq_khz);
        }
        drop(state);
        self.events.notify();
    }
}

impl StubRadio {
    fn update_chip_volume(&mut self, state: &RadioState) {
        self.chip_volume = if state.muted || !state.power {
            0
        } else {
            volume_to_chip(state.volume)
        };
    }

    fn update_signal(&mut self, state: &mut RadioState) {
        state.status_generation = state.status_generation.wrapping_add(1);
        if !state.power {
            clear_status(state);
            return;
        }

        let hash = signal_hash(state.freq_khz);
        let present = station_present(state.freq_khz);
        let jitter = (self.tick % 3) as i16 - 1;
        if present {
            state.rssi = (35 + ((hash >> 8) % 36) as i16 + jitter).clamp(35, 70) as u8;
            state.snr = (15 + ((hash >> 16) % 21) as i16 + jitter).clamp(15, 35) as u8;
        } else {
            state.rssi = (2 + ((hash >> 8) % 11) as i16 + jitter).clamp(2, 12) as u8;
            state.snr = (((hash >> 16) % 6) as i16 + jitter).clamp(0, 5) as u8;
        }
        state.stereo = state.mode == Mode::Fm && present;
        state.rds = if state.stereo {
            format!("PR{}", state.freq_khz)
        } else {
            String::new()
        };

        log::debug!(
            "stub radio: rssi={} snr={} stereo={} rds={:?}",
            state.rssi,
            state.snr,
            state.stereo,
            state.rds
        );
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

fn signal_hash(freq_khz: u32) -> u32 {
    let mut hash = freq_khz.wrapping_mul(2_654_435_761);
    hash ^= hash >> 15;
    hash = hash.wrapping_mul(2_246_822_519);
    hash ^= hash >> 13;
    hash
}

fn station_present(freq_khz: u32) -> bool {
    signal_hash(freq_khz) % 100 < 7
}

fn clear_status(state: &mut RadioState) {
    state.rssi = 0;
    state.snr = 0;
    state.stereo = false;
    state.rds.clear();
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    fn radio() -> (StubRadio, SharedState) {
        let state = Arc::new(Mutex::new(RadioState::default()));
        (
            StubRadio::new(state.clone(), Arc::new(Default::default())),
            state,
        )
    }

    #[test]
    fn volume_maps_to_the_chip_range() {
        assert_eq!(volume_to_chip(0), 0);
        assert_eq!(volume_to_chip(100), 63);
        assert_eq!(volume_to_chip(255), 63);
        for volume in 0..100 {
            assert!(volume_to_chip(volume) <= volume_to_chip(volume + 1));
        }

        let (mut radio, state) = radio();
        radio.apply(Cmd::SetVolume(100));
        assert_eq!(radio.chip_volume, 63);
        radio.apply(Cmd::SetMute(true));
        assert_eq!(radio.chip_volume, 0);
        assert_eq!(state.lock().unwrap().volume, 100);
        radio.apply(Cmd::SetMute(false));
        assert_eq!(radio.chip_volume, 63);
    }

    #[test]
    fn band_switch_restores_memory() {
        let (mut radio, state) = radio();
        radio.apply(Cmd::SetFreq(99_000));
        radio.apply(Cmd::SetStep(200));
        radio.apply(Cmd::SetBand(1));
        radio.apply(Cmd::SetStep(9));
        radio.apply(Cmd::SetFreq(1_005));
        radio.apply(Cmd::SetMode(Mode::Am));

        radio.apply(Cmd::SetBand(0));
        {
            let state = state.lock().unwrap();
            assert_eq!(state.freq_khz, 99_000);
            assert_eq!(state.step_khz, 200);
            assert_eq!(state.mode, Mode::Fm);
        }

        radio.apply(Cmd::SetBand(1));
        let state = state.lock().unwrap();
        assert_eq!(state.freq_khz, 1_005);
        assert_eq!(state.step_khz, 9);
        assert_eq!(state.mode, Mode::Am);
    }

    #[test]
    fn step_change_resnaps_frequency() {
        let (mut radio, state) = radio();
        radio.apply(Cmd::SetFreq(98_849));
        assert_eq!(state.lock().unwrap().freq_khz, 98_800);
        radio.apply(Cmd::SetStep(50));
        assert_eq!(state.lock().unwrap().freq_khz, 98_800);
        radio.apply(Cmd::SetFreq(98_849));
        assert_eq!(state.lock().unwrap().freq_khz, 98_800);
        radio.apply(Cmd::SetFreq(98_875));
        assert_eq!(state.lock().unwrap().freq_khz, 98_850);
    }

    #[test]
    fn power_off_preserves_and_restores_radio_state() {
        let (mut radio, state) = radio();
        radio.apply(Cmd::SetBand(1));
        radio.apply(Cmd::SetStep(9));
        radio.apply(Cmd::SetFreq(1_005));
        radio.apply(Cmd::SetVolume(73));
        radio.apply(Cmd::SetRxConfig(crate::state::RxConfig {
            bandwidth: 2,
            agc: 0,
            attenuation: 12,
            softmute: 4,
        }));
        radio.apply(Cmd::SetSeek(1));

        radio.apply(Cmd::SetPower(false));
        let off_generation = state.lock().unwrap().status_generation;
        radio.poll_status();
        {
            let state = state.lock().unwrap();
            assert!(!state.power);
            assert_eq!(state.seek, 0);
            assert_eq!((state.rssi, state.snr, state.stereo), (0, 0, false));
            assert!(state.rds.is_empty());
            assert_eq!(state.status_generation, off_generation);
            assert_eq!(radio.chip_volume, 0);
        }

        radio.apply(Cmd::SetPower(true));
        let state = state.lock().unwrap();
        assert!(state.power);
        assert_eq!((state.band, state.freq_khz, state.step_khz), (1, 1_005, 9));
        assert_eq!(state.mode, Mode::Am);
        assert_eq!(state.volume, 73);
        assert!(!state.muted);
        assert_eq!(state.rx_config.bandwidth, 2);
        assert_eq!(state.rx_config.attenuation, 12);
        assert_eq!(radio.chip_volume, 46);
    }

    #[test]
    fn seek_wraps_stops_and_is_cancellable() {
        let (mut radio, state) = radio();
        radio.apply(Cmd::SetBand(4));
        let last = snap_frequency_with_step(4, u32::MAX, 5);
        radio.apply(Cmd::SetFreq(last));
        radio.apply(Cmd::SetSeek(1));
        radio.seek_step();
        assert_eq!(state.lock().unwrap().freq_khz, 1_700);

        radio.apply(Cmd::SetSeek(0));
        assert_eq!(state.lock().unwrap().seek, 0);
        radio.apply(Cmd::SetSeek(-1));
        radio.apply(Cmd::SetFreq(2_000));
        assert_eq!(state.lock().unwrap().seek, 0);
        radio.apply(Cmd::SetSeek(1));
        radio.apply(Cmd::SetMode(Mode::Am));
        assert_eq!(state.lock().unwrap().seek, 0);
        radio.apply(Cmd::SetSeek(1));
        radio.apply(Cmd::SetBand(5));
        assert_eq!(state.lock().unwrap().seek, 0);

        radio.apply(Cmd::SetSeek(1));
        for _ in 0..1_000 {
            if state.lock().unwrap().seek == 0 {
                break;
            }
            radio.seek_step();
        }
        let state = state.lock().unwrap();
        assert_eq!(state.seek, 0);
        assert!(state.rssi >= STATION_RSSI_THRESHOLD);
        assert!(station_present(state.freq_khz));
    }
}
