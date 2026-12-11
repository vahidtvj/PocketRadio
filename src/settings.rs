use esp_idf_svc::{
    nvs::{EspDefaultNvs, EspDefaultNvsPartition, EspNvs},
    sys::EspError,
};

use crate::state::{BandMemory, Mode, RxConfig, BAND_COUNT};

const NAMESPACE: &str = "radio";
const BLE_ENABLED_KEY: &str = "ble_enabled";
const HEADPHONE_VOLUME_KEY: &str = "headphone_vol";
const SPEAKER_VOLUME_KEY: &str = "speaker_vol";
const BAND_STATE_KEY: &str = "band_state";
const RX_CONFIG_KEY: &str = "rx_config";
const BAND_MEMORY_BYTES: usize = 10;
const BAND_STATE_VERSION: u8 = 2;
const BAND_STATE_BYTES: usize = 2 + BAND_COUNT * BAND_MEMORY_BYTES;
const LEGACY_BAND_MEMORY_BYTES: usize = 8;
const LEGACY_BAND_STATE_BYTES: usize = 1 + BAND_COUNT * LEGACY_BAND_MEMORY_BYTES;

pub struct Settings {
    nvs: EspDefaultNvs,
    pub ble_enabled: bool,
    pub headphone_volume: u8,
    pub speaker_volume: u8,
    pub last_band: u8,
    pub band_memory: [Option<BandMemory>; BAND_COUNT],
    pub rx_config: RxConfig,
}

impl Settings {
    pub fn load() -> Result<Self, EspError> {
        let partition = EspDefaultNvsPartition::take()?;
        let nvs = EspNvs::new(partition, NAMESPACE, true)?;
        let ble_enabled = nvs.get_u8(BLE_ENABLED_KEY)?.unwrap_or(1) != 0;
        let headphone_volume = nvs.get_u8(HEADPHONE_VOLUME_KEY)?.unwrap_or(10).min(100);
        let speaker_volume = nvs.get_u8(SPEAKER_VOLUME_KEY)?.unwrap_or(10).min(100);
        let (last_band, band_memory) = {
            let mut bytes = [0; BAND_STATE_BYTES];
            nvs.get_blob(BAND_STATE_KEY, &mut bytes)?
                .and_then(decode_band_state)
                .unwrap_or((0, [None; BAND_COUNT]))
        };
        let rx_config = {
            let mut bytes = [0; 4];
            nvs.get_blob(RX_CONFIG_KEY, &mut bytes)
                .ok()
                .flatten()
                .and_then(decode_rx_config)
                .unwrap_or_default()
        };

        log::info!(
            "NVS read: BLE={ble_enabled}, headphone volume={headphone_volume}, speaker volume={speaker_volume}, band={last_band}"
        );

        Ok(Self {
            nvs,
            ble_enabled,
            headphone_volume,
            speaker_volume,
            last_band,
            band_memory,
            rx_config,
        })
    }

    pub fn set_ble_enabled(&mut self, enabled: bool) -> Result<(), EspError> {
        self.nvs.set_u8(BLE_ENABLED_KEY, enabled as u8)?;
        log::info!("NVS write: BLE={enabled}");
        self.ble_enabled = enabled;
        Ok(())
    }

    pub fn volume(&self, headphones: bool) -> u8 {
        if headphones {
            self.headphone_volume
        } else {
            self.speaker_volume
        }
    }

    pub fn set_volume(&mut self, headphones: bool, volume: u8) {
        if headphones {
            self.headphone_volume = volume;
        } else {
            self.speaker_volume = volume;
        }
    }

    pub fn persist_volumes(&mut self) -> Result<(), EspError> {
        self.nvs
            .set_u8(HEADPHONE_VOLUME_KEY, self.headphone_volume)?;
        self.nvs.set_u8(SPEAKER_VOLUME_KEY, self.speaker_volume)?;
        log::info!(
            "NVS write: volumes headphone={} speaker={}",
            self.headphone_volume,
            self.speaker_volume
        );
        Ok(())
    }

    pub fn set_rx_config(&mut self, config: RxConfig) -> Result<(), EspError> {
        let config = config.clamped();
        self.nvs
            .set_blob(RX_CONFIG_KEY, &encode_rx_config(config))?;
        self.rx_config = config;
        log::info!("NVS write: rx_config");
        Ok(())
    }

    pub fn set_band_state(
        &mut self,
        band: u8,
        memory: &[Option<BandMemory>; BAND_COUNT],
    ) -> Result<(), EspError> {
        let bytes = encode_band_state(band, memory);
        self.nvs.set_blob(BAND_STATE_KEY, &bytes)?;
        self.last_band = band;
        self.band_memory = *memory;
        log::info!("NVS write: band state");
        Ok(())
    }
}

fn encode_band_state(
    band: u8,
    memory: &[Option<BandMemory>; BAND_COUNT],
) -> [u8; BAND_STATE_BYTES] {
    let mut bytes = [0; BAND_STATE_BYTES];
    bytes[0] = BAND_STATE_VERSION;
    bytes[1] = band;
    for (index, memory) in memory.iter().enumerate() {
        let Some(memory) = memory else {
            continue;
        };
        let offset = 2 + index * BAND_MEMORY_BYTES;
        bytes[offset] = 1;
        bytes[offset + 1..offset + 5].copy_from_slice(&memory.freq_khz.to_le_bytes());
        bytes[offset + 5..offset + 7].copy_from_slice(&memory.step_khz.to_le_bytes());
        bytes[offset + 7] = memory.mode as u8;
        bytes[offset + 8..offset + 10].copy_from_slice(&memory.bfo_hz.to_le_bytes());
    }
    bytes
}

fn decode_band_state(bytes: &[u8]) -> Option<(u8, [Option<BandMemory>; BAND_COUNT])> {
    if bytes.len() != BAND_STATE_BYTES {
        return decode_legacy_band_state(bytes);
    }
    if bytes[0] != BAND_STATE_VERSION {
        return None;
    }
    let band = bytes[1];

    let mut memory = [None; BAND_COUNT];
    for (index, slot) in memory.iter_mut().enumerate() {
        let offset = 2 + index * BAND_MEMORY_BYTES;
        if bytes[offset] == 0 {
            continue;
        }
        let freq_khz = u32::from_le_bytes(bytes[offset + 1..offset + 5].try_into().ok()?);
        let step_khz = u16::from_le_bytes(bytes[offset + 5..offset + 7].try_into().ok()?);
        let mode = Mode::try_from(bytes[offset + 7]).ok()?;
        let bfo_hz = i16::from_le_bytes(bytes[offset + 8..offset + 10].try_into().ok()?);
        *slot = Some(BandMemory {
            freq_khz,
            step_khz,
            mode,
            bfo_hz,
        });
    }
    Some((band, memory))
}

fn decode_legacy_band_state(bytes: &[u8]) -> Option<(u8, [Option<BandMemory>; BAND_COUNT])> {
    if bytes.len() != LEGACY_BAND_STATE_BYTES {
        return None;
    }
    let band = bytes[0];
    let mut memory = [None; BAND_COUNT];
    for (index, slot) in memory.iter_mut().enumerate() {
        let offset = 1 + index * LEGACY_BAND_MEMORY_BYTES;
        if bytes[offset] == 0 {
            continue;
        }
        *slot = Some(BandMemory {
            freq_khz: u32::from_le_bytes(bytes[offset + 1..offset + 5].try_into().ok()?),
            step_khz: u16::from_le_bytes(bytes[offset + 5..offset + 7].try_into().ok()?),
            mode: Mode::try_from(bytes[offset + 7]).ok()?,
            bfo_hz: 0,
        });
    }
    Some((band, memory))
}

fn encode_rx_config(config: RxConfig) -> [u8; 4] {
    [
        config.bandwidth,
        config.agc,
        config.attenuation,
        config.softmute,
    ]
}

fn decode_rx_config(bytes: &[u8]) -> Option<RxConfig> {
    let [bandwidth, agc, attenuation, softmute] = bytes.try_into().ok()?;
    Some(
        RxConfig {
            bandwidth,
            agc,
            attenuation,
            softmute,
        }
        .clamped(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_state_round_trips() {
        let mut memory = [None; BAND_COUNT];
        memory[3] = Some(BandMemory {
            freq_khz: 1_000,
            step_khz: 9,
            mode: Mode::Am,
            bfo_hz: 250,
        });
        let bytes = encode_band_state(3, &memory);
        assert_eq!(decode_band_state(&bytes), Some((3, memory)));
        assert!(decode_band_state(&bytes[..10]).is_none());
    }

    #[test]
    fn legacy_band_state_decodes_with_zero_bfo() {
        let mut bytes = [0; LEGACY_BAND_STATE_BYTES];
        bytes[0] = 3;
        let offset = 1 + 3 * LEGACY_BAND_MEMORY_BYTES;
        bytes[offset] = 1;
        bytes[offset + 1..offset + 5].copy_from_slice(&1_000_u32.to_le_bytes());
        bytes[offset + 5..offset + 7].copy_from_slice(&9_u16.to_le_bytes());
        bytes[offset + 7] = Mode::Am as u8;

        let (band, memory) = decode_band_state(&bytes).expect("legacy state should decode");
        assert_eq!(band, 3);
        assert_eq!(memory[3].unwrap().bfo_hz, 0);
        assert_eq!(memory[3].unwrap().freq_khz, 1_000);
        assert_eq!(memory[3].unwrap().step_khz, 9);
    }

    #[test]
    fn rx_config_round_trips() {
        let config = RxConfig {
            bandwidth: 5,
            agc: 0,
            attenuation: 12,
            softmute: 4,
        };
        assert_eq!(decode_rx_config(&encode_rx_config(config)), Some(config));
    }

    #[test]
    fn rx_config_rejects_bad_lengths() {
        assert_eq!(decode_rx_config(&[]), None);
        assert_eq!(decode_rx_config(&[0; 3]), None);
        assert_eq!(decode_rx_config(&[0; 5]), None);
    }
}
