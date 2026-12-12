#![allow(dead_code)]

/// GPIO pin assignments for the Pocket Radio hardware.
pub const HEADPHONE_DETECT: u8 = 0; // IO0
pub const HEADPHONE_DETECT_ACTIVE_LEVEL: u8 = 0;

pub const BATTERY_ADC: u8 = 3; // IO3
pub const BATTERY_ADC_RATIO: f32 = 1.976284585;
pub const BATTERY_CHARGE_TRIGGER_MV: u32 = 4500;
pub const MW_SW: u8 = 4; // IO4
pub const MW_SW_ACTIVE_LEVEL: u8 = 0;
pub const SCL: u8 = 6; // IO6
pub const SDA: u8 = 7; // IO7
pub const AUDIO_SEL: u8 = 8; // IO8
pub const AUDIO_SEL_HEADPHONE_ACTIVE_LEVEL: u8 = 1;
pub const ENCODER_PINA: u8 = 20; // IO20/RXD0
pub const ENCODER_PINB: u8 = 21; // IO21/TXD0
pub const ENCODER_SW: u8 = 5; // IO5
pub const SW2: u8 = 9; // IO9
pub const SW3: u8 = 2; // IO2
pub const RADIO_INT: u8 = 1; // IO1, reserved for a future input-table entry
pub const RADIO_RST: u8 = 10; // IO10
pub const RADIO_RST_ACTIVE_LEVEL: u8 = 0;
pub const RADIO_I2C_ADDRESS: u8 = 0x63;
pub const RADIO_I2C_BAUDRATE_HZ: u32 = 100_000;

#[derive(Clone, Copy)]
pub enum InputPull {
    Up,
    Floating,
}

pub struct InputConfig {
    pub pin: u8,
    pub pull: InputPull,
}

// Prefer high-value external pull-ups and Floating for inputs held low long-term to avoid pull-up leakage.
pub const INPUT_PINS: [InputConfig; 7] = [
    InputConfig {
        pin: HEADPHONE_DETECT,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: MW_SW,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: ENCODER_SW,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: SW2,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: SW3,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: ENCODER_PINA,
        pull: InputPull::Floating,
    },
    InputConfig {
        pin: ENCODER_PINB,
        pull: InputPull::Floating,
    },
];
