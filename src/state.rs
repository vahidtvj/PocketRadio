use std::{
    sync::{
        mpsc::{Receiver, Sender},
        Arc, Condvar, Mutex,
    },
    time::Duration,
};

pub const BAND_FM: u8 = 0;
pub const VOLUME_MAX: u8 = 100;
pub const SSB_ENABLED: bool = cfg!(feature = "ssb-patch");
pub const SSB_BFO_MIN_HZ: i16 = -16_383;
pub const SSB_BFO_MAX_HZ: i16 = 16_383;
pub const BAND_COUNT: usize = 28;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    Fm = 0,
    Am = 1,
    Lsb = 2,
    Usb = 3,
}

impl TryFrom<u8> for Mode {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0 => Ok(Self::Fm),
            1 => Ok(Self::Am),
            2 => Ok(Self::Lsb),
            3 => Ok(Self::Usb),
            _ => Err(()),
        }
    }
}

impl Mode {
    pub const fn is_ssb(self) -> bool {
        matches!(self, Self::Lsb | Self::Usb)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Band {
    pub name: &'static str,
    pub min_khz: u32,
    pub max_khz: u32,
    pub default_mode: Mode,
    pub default_step_khz: u16,
}

pub const BANDS: [Band; BAND_COUNT] = [
    Band {
        name: "VHF",
        min_khz: 64_000,
        max_khz: 108_000,
        default_mode: Mode::Fm,
        default_step_khz: 100,
    },
    Band {
        name: "ALL",
        min_khz: 150,
        max_khz: 30_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "MW1",
        min_khz: 150,
        max_khz: 1_800,
        default_mode: Mode::Am,
        default_step_khz: 9,
    },
    Band {
        name: "MW2",
        min_khz: 495,
        max_khz: 1_701,
        default_mode: Mode::Am,
        default_step_khz: 9,
    },
    Band {
        name: "MW3",
        min_khz: 1_700,
        max_khz: 3_500,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "90M",
        min_khz: 3_000,
        max_khz: 3_500,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "75M",
        min_khz: 3_500,
        max_khz: 4_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "60M",
        min_khz: 4_000,
        max_khz: 5_100,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "49M",
        min_khz: 5_000,
        max_khz: 7_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "41M",
        min_khz: 7_000,
        max_khz: 9_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "31M",
        min_khz: 9_000,
        max_khz: 11_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "25M",
        min_khz: 11_000,
        max_khz: 13_000,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "22M",
        min_khz: 13_500,
        max_khz: 13_900,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "19M",
        min_khz: 15_100,
        max_khz: 15_900,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "16M",
        min_khz: 17_400,
        max_khz: 18_100,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "15M",
        min_khz: 18_900,
        max_khz: 19_100,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "13M",
        min_khz: 21_500,
        max_khz: 21_900,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "11M",
        min_khz: 25_600,
        max_khz: 26_100,
        default_mode: Mode::Am,
        default_step_khz: 5,
    },
    Band {
        name: "160M",
        min_khz: 1_800,
        max_khz: 2_000,
        default_mode: Mode::Lsb,
        default_step_khz: 1,
    },
    Band {
        name: "80M",
        min_khz: 3_500,
        max_khz: 4_000,
        default_mode: Mode::Lsb,
        default_step_khz: 1,
    },
    Band {
        name: "40M",
        min_khz: 7_000,
        max_khz: 7_300,
        default_mode: Mode::Lsb,
        default_step_khz: 1,
    },
    Band {
        name: "30M",
        min_khz: 10_000,
        max_khz: 10_200,
        default_mode: Mode::Lsb,
        default_step_khz: 1,
    },
    Band {
        name: "20M",
        min_khz: 14_000,
        max_khz: 14_400,
        default_mode: Mode::Usb,
        default_step_khz: 1,
    },
    Band {
        name: "17M",
        min_khz: 18_000,
        max_khz: 18_200,
        default_mode: Mode::Usb,
        default_step_khz: 1,
    },
    Band {
        name: "15M",
        min_khz: 21_000,
        max_khz: 21_500,
        default_mode: Mode::Usb,
        default_step_khz: 1,
    },
    Band {
        name: "12M",
        min_khz: 24_800,
        max_khz: 25_000,
        default_mode: Mode::Usb,
        default_step_khz: 1,
    },
    Band {
        name: "10M",
        min_khz: 28_000,
        max_khz: 29_700,
        default_mode: Mode::Usb,
        default_step_khz: 1,
    },
    Band {
        name: "CB",
        min_khz: 25_000,
        max_khz: 28_000,
        default_mode: Mode::Am,
        default_step_khz: 10,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RxConfig {
    pub bandwidth: u8,
    pub agc: u8,
    pub attenuation: u8,
    pub softmute: u8,
}

impl RxConfig {
    pub const fn clamped(self) -> Self {
        Self {
            bandwidth: if self.bandwidth > 6 {
                6
            } else {
                self.bandwidth
            },
            agc: if self.agc > 1 { 1 } else { self.agc },
            attenuation: if self.attenuation > 37 {
                37
            } else {
                self.attenuation
            },
            softmute: if self.softmute > 32 {
                32
            } else {
                self.softmute
            },
        }
    }
}

impl Default for RxConfig {
    fn default() -> Self {
        Self {
            bandwidth: 0,
            agc: 1,
            attenuation: 0,
            softmute: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BandMemory {
    pub freq_khz: u32,
    pub step_khz: u16,
    pub mode: Mode,
    pub bfo_hz: i16,
}

impl BandMemory {
    pub fn default_for(band: u8) -> Self {
        Self {
            freq_khz: default_frequency(band),
            step_khz: band_definition(band).default_step_khz,
            mode: effective_default_mode(band),
            bfo_hz: 0,
        }
    }

    pub fn sanitized_for(self, band: u8) -> Self {
        let mode = if valid_mode(band, self.mode) {
            self.mode
        } else {
            effective_default_mode(band)
        };
        let step_khz = if valid_step(mode, self.step_khz) {
            self.step_khz
        } else {
            band_definition(band).default_step_khz
        };
        Self {
            freq_khz: snap_frequency(band, self.freq_khz),
            step_khz,
            mode,
            bfo_hz: self.bfo_hz.clamp(SSB_BFO_MIN_HZ, SSB_BFO_MAX_HZ),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RadioState {
    pub freq_khz: u32,
    pub volume: u8,
    pub band: u8,
    pub power: bool,
    pub battery_percent: u8,
    pub battery_charging: bool,
    pub rssi: u8,
    pub snr: u8,
    pub stereo: bool,
    pub rds: String,
    pub status_generation: u64,
    pub mode: Mode,
    pub step_khz: u16,
    pub muted: bool,
    pub seek: i8,
    pub rx_config: RxConfig,
    pub bfo_hz: i16,
    pub ssb_available: bool,
    pub ssb_failed: bool,
    pub band_memory: [Option<BandMemory>; BAND_COUNT],
}

impl Default for RadioState {
    fn default() -> Self {
        let memory = BandMemory::default_for(BAND_FM);
        Self {
            freq_khz: memory.freq_khz,
            volume: 10,
            band: BAND_FM,
            power: true,
            battery_percent: 0,
            battery_charging: false,
            rssi: 0,
            snr: 0,
            stereo: false,
            rds: String::new(),
            status_generation: 0,
            mode: memory.mode,
            step_khz: memory.step_khz,
            muted: false,
            seek: 0,
            rx_config: RxConfig::default(),
            bfo_hz: 0,
            ssb_available: SSB_ENABLED,
            ssb_failed: false,
            band_memory: [None; BAND_COUNT],
        }
    }
}

impl RadioState {
    pub fn restore(&mut self, band: u8, memory: [Option<BandMemory>; BAND_COUNT]) {
        self.band = if valid_band(band) { band } else { BAND_FM };
        self.band_memory = memory;
        let saved = self.band_memory[usize::from(self.band)]
            .map(|memory| memory.sanitized_for(self.band))
            .unwrap_or_else(|| BandMemory::default_for(self.band));
        self.freq_khz = saved.freq_khz;
        self.step_khz = saved.step_khz;
        self.mode = saved.mode;
        self.bfo_hz = saved.bfo_hz;
        self.band_memory[usize::from(self.band)] = Some(saved);
    }
}

#[derive(Clone, Copy, Debug)]
pub enum Cmd {
    SetFreq(u32),
    SetVolume(u8),
    AdjustVolume(i32),
    SetHeadphonesDetected(bool),
    SetBand(u8),
    SetPower(bool),
    SetBle(bool),
    SetStatusSubscribed(bool),
    SetMode(Mode),
    SetStep(u16),
    SetMute(bool),
    SetSeek(i8),
    SetRxConfig(RxConfig),
    SetBfo(i16),
    #[cfg_attr(feature = "stub-radio", allow(dead_code))]
    RadioInt,
}

pub type CmdSender = Sender<Cmd>;
pub type SharedState = Arc<Mutex<RadioState>>;
pub type SharedStateEvents = Arc<StateEvents>;

#[derive(Default)]
pub struct StateEvents {
    generation: Mutex<u64>,
    changed: Condvar,
}

impl StateEvents {
    pub fn notify(&self) {
        let mut generation = self.generation.lock().unwrap();
        *generation = generation.wrapping_add(1);
        drop(generation);
        self.changed.notify_all();
    }

    pub fn generation(&self) -> u64 {
        *self.generation.lock().unwrap()
    }

    pub fn wait(&self, observed: &mut u64, timeout: Option<Duration>) {
        let mut generation = self.generation.lock().unwrap();
        if *observed == *generation {
            generation = if let Some(timeout) = timeout {
                self.changed.wait_timeout(generation, timeout).unwrap().0
            } else {
                self.changed.wait(generation).unwrap()
            };
        }
        *observed = *generation;
    }
}

pub const fn should_poll_status(power: bool, status_subscribed: bool) -> bool {
    power && status_subscribed
}

pub fn coalesce_commands(first: Cmd, receiver: &Receiver<Cmd>) -> Vec<Cmd> {
    let mut commands = vec![first];
    commands.extend(receiver.try_iter());
    let mut seen_freq = false;
    let mut seen_volume = false;
    commands.reverse();
    commands.retain(|cmd| match cmd {
        Cmd::SetFreq(_) if seen_freq => false,
        Cmd::SetFreq(_) => {
            seen_freq = true;
            true
        }
        Cmd::SetVolume(_) if seen_volume => false,
        Cmd::SetVolume(_) => {
            seen_volume = true;
            true
        }
        _ => true,
    });
    commands.reverse();
    commands
}

pub fn band_definition(band: u8) -> &'static Band {
    BANDS.get(usize::from(band)).unwrap_or(&BANDS[0])
}

pub fn valid_band(band: u8) -> bool {
    usize::from(band) < BAND_COUNT
}

pub fn snap_frequency(band: u8, freq_khz: u32) -> u32 {
    let definition = band_definition(band);
    let clamped = freq_khz.clamp(definition.min_khz, definition.max_khz);
    let step = u32::from(definition.default_step_khz);
    definition.min_khz + (clamped - definition.min_khz) / step * step
}

pub fn snap_frequency_with_step(band: u8, freq_khz: u32, step_khz: u16) -> u32 {
    let definition = band_definition(band);
    let clamped = freq_khz.clamp(definition.min_khz, definition.max_khz);
    let step = u32::from(step_khz);
    definition.min_khz + (clamped - definition.min_khz) / step * step
}

pub fn default_frequency(band: u8) -> u32 {
    let definition = band_definition(band);
    if band == BAND_FM {
        98_800
    } else {
        let midpoint = definition.min_khz + (definition.max_khz - definition.min_khz) / 2;
        snap_frequency(band, midpoint)
    }
}

pub const fn effective_default_mode(band: u8) -> Mode {
    let intended = BANDS[band as usize].default_mode;
    if !SSB_ENABLED && intended.is_ssb() {
        Mode::Am
    } else {
        intended
    }
}

pub fn valid_mode(band: u8, mode: Mode) -> bool {
    match mode {
        Mode::Fm => band == BAND_FM,
        Mode::Am => band != BAND_FM,
        Mode::Lsb | Mode::Usb => band != BAND_FM && SSB_ENABLED,
    }
}

pub fn valid_step(mode: Mode, step_khz: u16) -> bool {
    match mode {
        Mode::Fm => matches!(step_khz, 50 | 100 | 200),
        Mode::Am | Mode::Lsb | Mode::Usb => matches!(step_khz, 1 | 5 | 9 | 10),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_table_is_consistent() {
        for (index, band) in BANDS.iter().enumerate() {
            assert!(band.min_khz < band.max_khz, "band {index}");
            assert!(
                valid_step(band.default_mode, band.default_step_khz),
                "band {index}"
            );
            let frequency = default_frequency(index as u8);
            assert!(
                (band.min_khz..=band.max_khz).contains(&frequency),
                "band {index}"
            );
            assert_eq!(
                (frequency - band.min_khz) % u32::from(band.default_step_khz),
                0
            );
        }
        assert_eq!(default_frequency(BAND_FM), 98_800);
        assert_eq!(
            effective_default_mode(18),
            if SSB_ENABLED { Mode::Lsb } else { Mode::Am }
        );
        assert_eq!(
            effective_default_mode(22),
            if SSB_ENABLED { Mode::Usb } else { Mode::Am }
        );
    }

    #[test]
    fn frequency_is_clamped_and_snapped() {
        assert_eq!(snap_frequency_with_step(BAND_FM, 0, 100), 64_000);
        assert_eq!(snap_frequency_with_step(BAND_FM, 200_000, 100), 108_000);
        assert_eq!(snap_frequency_with_step(BAND_FM, 98_849, 100), 98_800);
        assert_eq!(snap_frequency_with_step(2, 1_799, 9), 1_797);
    }

    #[test]
    fn mode_and_step_rules_match_the_band() {
        assert!(valid_mode(0, Mode::Fm));
        assert!(!valid_mode(0, Mode::Am));
        assert!(valid_mode(1, Mode::Am));
        assert!(!valid_mode(1, Mode::Fm));
        assert_eq!(valid_mode(18, Mode::Lsb), SSB_ENABLED);
        assert!(valid_step(Mode::Fm, 200));
        assert!(!valid_step(Mode::Fm, 10));
        assert!(valid_step(Mode::Am, 9));
        assert!(!valid_step(Mode::Am, 100));
    }

    #[test]
    #[cfg(not(feature = "ssb-patch"))]
    fn saved_ssb_memory_falls_back_without_losing_tuning() {
        let saved = BandMemory {
            freq_khz: 14_200,
            step_khz: 1,
            mode: Mode::Usb,
            bfo_hz: 0,
        }
        .sanitized_for(22);
        assert_eq!(
            saved,
            BandMemory {
                freq_khz: 14_200,
                step_khz: 1,
                mode: Mode::Am,
                bfo_hz: 0,
            }
        );
    }

    #[test]
    fn queued_tuning_commands_keep_only_the_newest_values() {
        let (sender, receiver) = std::sync::mpsc::channel();
        sender.send(Cmd::SetFreq(98_800)).unwrap();
        sender.send(Cmd::SetVolume(10)).unwrap();
        sender.send(Cmd::SetBand(1)).unwrap();
        sender.send(Cmd::SetFreq(1_000)).unwrap();
        sender.send(Cmd::SetVolume(20)).unwrap();
        sender.send(Cmd::SetFreq(1_005)).unwrap();
        sender.send(Cmd::AdjustVolume(1)).unwrap();
        sender.send(Cmd::SetVolume(30)).unwrap();

        let commands = coalesce_commands(Cmd::SetFreq(98_700), &receiver);
        assert!(matches!(
            commands.as_slice(),
            [
                Cmd::SetBand(1),
                Cmd::SetFreq(1_005),
                Cmd::AdjustVolume(1),
                Cmd::SetVolume(30),
            ]
        ));
        assert!(receiver.try_recv().is_err());
    }

    #[test]
    fn status_polling_requires_power_and_a_subscription() {
        assert!(!should_poll_status(false, false));
        assert!(!should_poll_status(false, true));
        assert!(!should_poll_status(true, false));
        assert!(should_poll_status(true, true));
    }

    #[test]
    fn rx_config_fields_are_clamped() {
        let config = RxConfig {
            bandwidth: 255,
            agc: 2,
            attenuation: 100,
            softmute: 33,
        }
        .clamped();
        assert_eq!(
            config,
            RxConfig {
                bandwidth: 6,
                agc: 1,
                attenuation: 37,
                softmute: 32
            }
        );
    }
}
