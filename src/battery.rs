use std::{thread, time::Duration};

use esp_idf_svc::hal::{
    adc::{
        attenuation::DB_12,
        oneshot::{
            config::{AdcChannelConfig, Calibration},
            AdcChannelDriver, AdcDriver,
        },
        ADC1,
    },
    gpio::Gpio3,
};

use crate::{
    pinout::{BATTERY_ADC_RATIO, BATTERY_CHARGE_TRIGGER_MV},
    state::{SharedState, SharedStateEvents},
};

const SAMPLE_COUNT: u32 = 8;
const SAMPLE_INTERVAL: Duration = Duration::from_secs(5);
const DISCHARGE_CURVE: [(u32, u8); 9] = [
    (3000, 0),
    (3300, 5),
    (3500, 10),
    (3600, 20),
    (3700, 40),
    (3800, 60),
    (3900, 75),
    (4000, 85),
    (4200, 100),
];

pub fn spawn(
    adc1: ADC1<'static>,
    pin: Gpio3<'static>,
    state: SharedState,
    events: SharedStateEvents,
) -> Result<(), Box<dyn std::error::Error>> {
    thread::Builder::new()
        .name("battery".into())
        .stack_size(3072)
        .spawn(move || {
            let adc = match AdcDriver::new(adc1) {
                Ok(adc) => adc,
                Err(err) => {
                    log::error!("battery ADC init failed: {err}");
                    return;
                }
            };
            let config = AdcChannelConfig {
                attenuation: DB_12,
                calibration: Calibration::Curve,
                ..Default::default()
            };
            let mut channel = match AdcChannelDriver::new(&adc, pin, &config) {
                Ok(channel) => channel,
                Err(err) => {
                    log::error!("battery ADC channel init failed: {err}");
                    return;
                }
            };

            loop {
                match read_voltage_mv(&adc, &mut channel) {
                    Ok(voltage_mv) => {
                        let charging = voltage_mv > BATTERY_CHARGE_TRIGGER_MV;
                        let percent = if charging {
                            100
                        } else {
                            percentage(voltage_mv)
                        };
                        let mut state = state.lock().unwrap();
                        if (state.battery_percent, state.battery_charging) != (percent, charging) {
                            state.battery_percent = percent;
                            state.battery_charging = charging;
                            drop(state);
                            events.notify();
                        }
                    }
                    Err(err) => log::warn!("battery ADC read failed: {err}"),
                }
                thread::sleep(SAMPLE_INTERVAL);
            }
        })?;
    Ok(())
}

fn read_voltage_mv<C>(
    adc: &AdcDriver<'static, C::AdcUnit>,
    channel: &mut AdcChannelDriver<'static, C, &AdcDriver<'static, C::AdcUnit>>,
) -> Result<u32, esp_idf_svc::sys::EspError>
where
    C: esp_idf_svc::hal::adc::AdcChannel,
{
    let mut pin_mv = 0;
    for _ in 0..SAMPLE_COUNT {
        pin_mv += u32::from(adc.read(channel)?);
    }
    Ok(((pin_mv / SAMPLE_COUNT) as f32 * BATTERY_ADC_RATIO).round() as u32)
}

fn percentage(voltage_mv: u32) -> u8 {
    if voltage_mv <= DISCHARGE_CURVE[0].0 {
        return 0;
    }
    for window in DISCHARGE_CURVE.windows(2) {
        let (low_mv, low_percent) = window[0];
        let (high_mv, high_percent) = window[1];
        if voltage_mv <= high_mv {
            let fraction = (voltage_mv - low_mv) * u32::from(high_percent - low_percent);
            return low_percent + (fraction / (high_mv - low_mv)) as u8;
        }
    }
    100
}
