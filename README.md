# PocketRadio firmware

ESP32-C3 BLE radio firmware using a Si4732 with analog audio output.

## Radio hardware

- I2C uses SDA=GPIO7, SCL=GPIO6, address `0x63` (SEN high), and 100 kHz clocking.
  Patch loading temporarily uses 400 kHz and restores 100 kHz afterward, including errors.
- RST is GPIO10, active low with an external pull-down. The driver holds the pad high
  while powered and low while off/reset. While RST is driven high, that pull-down draws
  `Vdd/R` continuously; the resistance and therefore the current are board-dependent and
  are not specified here.
- INT is GPIO1. With GPO2 output enabled it is push-pull, high while idle, with falling
  low pulses of at least 1 us for STC/RDS events. GPIO interrupts use the falling edge.
  The pulse cannot reliably wake the ESP32-C3 from light sleep, so INT is not configured
  as a wake source. A 3 KiB forwarder task converts ISR notifications into radio-thread
  messages; status checks after commands and thread wakes plus a 100 ms STC watchdog
  cover lost edges.
- The Si4732 uses its 32.768 kHz crystal (`XOSCEN=1`) and analog output (`OPMODE=0x05`).
  Its AM/SW/LW command range is 149-23000 kHz; commands outside that range are not sent.

The default build uses the hardware driver. Build with `--features stub-radio` for the
mock radio; that build does not access the Si4732 or drive RST/INT.

### SSB patch packaging

The optional full SSBRX patch is Silicon Labs/Skyworks firmware distributed by Vadim
Afonkin and adapted by PU2CLR. It is not MIT-licensed, is not covered by this project's
license, and PU2CLR requests that it not be used commercially. The patch is never
committed; `vendor/patches/` is ignored.

Run `scripts/fetch-ssb-patch` to download the pinned PU2CLR header and convert it to
`vendor/patches/ssb-full.bin` (requires `curl`, `python3`, and `sha256sum`; the binary
hash is pinned and verified). Then build with
`cargo build --release --features ssb-patch`. Enabling the feature without first fetching
the binary fails with a build-script error. Default and CI builds omit the patch and keep
SSB capability disabled.

## BLE control

The device advertises with the name prefix `POCKETRADIO` and service UUID
`7a4f0001-2ef3-4f35-9c2d-67f0eb13ab01`. Characteristic UUIDs use the same base,
with the identifier in the fourth hex digit of the first group (for example,
frequency is `7a4f0002-2ef3-4f35-9c2d-67f0eb13ab01`).

All multi-byte values are little-endian. **All frequencies are kHz**, including FM
(98.8 MHz is `98800`). **BLE volume is 0-100** and is mapped to the Si4732's 0-63
range by the radio implementation.

| id  | Name        | Length  | Access                                   | Meaning                                                                                                                                                                                                                                                                                                                   |
| --- | ----------- | ------- | ---------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 2   | `freq`      | u32     | read/write/write-without-response/notify | Current frequency in kHz. Writes are clamped to the active band and snapped to its step grid.                                                                                                                                                                                                                             |
| 3   | `volume`    | u8      | read/write/write-without-response/notify | Volume 0-100.                                                                                                                                                                                                                                                                                                             |
| 4   | `band`      | u8      | read/write/notify                        | Band-table index. Switching restores that band's remembered frequency, step, and mode.                                                                                                                                                                                                                                    |
| 5   | `power`     | u8      | read/write/notify                        | 0 = radio chip off, 1 = radio chip on. The ESP32 and BLE stay running in both states; power-on restores the retained radio state.                                                                                                                                                                                         |
| 6   | `status`    | 3 bytes | read/notify                              | RSSI u8, SNR u8, stereo u8. Notified about once per second while powered and subscribed, and after tuning or band changes.                                                                                                                                                                                                |
| 7   | `rds`       | UTF-8   | read/notify                              | Debounced RDS PS name from FM group 0A/0B reception; cleared on retune and band changes. ASCII-safe and at most 64 bytes.                                                                                                                                                                                                 |
| 8   | `mode`      | u8      | read/write/notify                        | 0 = FM, 1 = AM, 2 = LSB, 3 = USB. FM is valid only on band 0; other modes require another band. LSB/USB require the `ssb-patch` feature and a verified patch.                                                                                                                                                             |
| 9   | `step`      | u16     | read/write/notify                        | Tuning step in kHz. FM: 50, 100, 200. AM/SSB: 1, 5, 9, 10. Changing step re-snaps frequency.                                                                                                                                                                                                                              |
| 10  | `mute`      | u8      | read/write/notify                        | 0 = unmuted, 1 = muted. Does not change the stored volume.                                                                                                                                                                                                                                                                |
| 11  | `seek`      | i8      | read/write/notify                        | Write 1 = up, -1 = down, 0 = stop. Value reports the current direction. Seek wraps within the band and is unavailable in LSB/USB.                                                                                                                                                                                         |
| 12  | `rx_config` | 4 bytes | read/write/notify                        | Bandwidth index u8, AGC u8 (0-1), attenuation u8 (0-37), soft mute u8 (0-32). AM indices 0-6 select 6, 4, 3, 2, 1, 1.8, 2.5 kHz; SSB indices 0-5 select 1.2, 2.2, 3.0, 4.0 kHz LP, 500 Hz CW, 1 kHz CW. SSB clamps bandwidth to 0-5. Attenuation applies only with AGC off; AM bandwidth is stored but not applied in FM. |
| 13  | `caps`      | u8      | read                                     | Bit 0 reports SSB support. In an `ssb-patch` build it is optimistically set from boot and cleared only after a failed revision check or patch load; it resets at the next power cycle. Default builds keep it clear. Reserved bits are zero.                                                                              |
| 14  | `bfo`       | i16 LE  | read/write/notify                        | SSB oscillator offset in Hz, valid -16383 to 16383. Values are clamped to that range. Writes outside LSB/USB are rejected. Persisted per band.                                                                                                                                                                            |

Every writable characteristic also supports read and notify. Notifications contain
actual state after clamping, snapping, band restoration, and seek updates. Invalid
lengths and values are rejected without panicking; values with a defined clamp are
clamped instead.

Frequency and volume accept both acknowledged writes and writes without response.
On connection, the firmware requests a 15-30 ms interval, zero peripheral latency,
and a 4-second supervision timeout. After 5 seconds without a characteristic write,
it requests a 100-150 ms interval with the same zero latency and supervision timeout.
The first write after idle queues an immediate request for the fast parameters again.
The central selects the final values and may reject either request or choose different
ones; every connection-parameter update and its negotiated values are logged. Radio
commands are queued without blocking the BLE write callback, and queued frequency
or volume commands collapse to their newest values. Frequency and volume
notifications are limited to at most 20 per second and contain only actual state
changes, with the final value retained for the next notification window.

Advertising remains unchanged at a requested 1000-2000 ms interval (0.625 ms units).
This limits advertising radio activity to roughly one event every 1-2 seconds, plus
scan responses, reducing disconnected current at the cost of slower discovery.

### Bands

| Index | Name | Min kHz | Max kHz | Intended default mode | Default step kHz |
| ----- | ---- | ------- | ------- | --------------------- | ---------------- |
| 0     | VHF  | 64000   | 108000  | FM                    | 100              |
| 1     | ALL  | 150     | 30000   | AM                    | 5                |
| 2     | MW1  | 150     | 1800    | AM                    | 9                |
| 3     | MW2  | 495     | 1701    | AM                    | 9                |
| 4     | MW3  | 1700    | 3500    | AM                    | 5                |
| 5     | 90M  | 3000    | 3500    | AM                    | 5                |
| 6     | 75M  | 3500    | 4000    | AM                    | 5                |
| 7     | 60M  | 4000    | 5100    | AM                    | 5                |
| 8     | 49M  | 5000    | 7000    | AM                    | 5                |
| 9     | 41M  | 7000    | 9000    | AM                    | 5                |
| 10    | 31M  | 9000    | 11000   | AM                    | 5                |
| 11    | 25M  | 11000   | 13000   | AM                    | 5                |
| 12    | 22M  | 13500   | 13900   | AM                    | 5                |
| 13    | 19M  | 15100   | 15900   | AM                    | 5                |
| 14    | 16M  | 17400   | 18100   | AM                    | 5                |
| 15    | 15M  | 18900   | 19100   | AM                    | 5                |
| 16    | 13M  | 21500   | 21900   | AM                    | 5                |
| 17    | 11M  | 25600   | 26100   | AM                    | 5                |
| 18    | 160M | 1800    | 2000    | LSB                   | 1                |
| 19    | 80M  | 3500    | 4000    | LSB                   | 1                |
| 20    | 40M  | 7000    | 7300    | LSB                   | 1                |
| 21    | 30M  | 10000   | 10200   | LSB                   | 1                |
| 22    | 20M  | 14000   | 14400   | USB                   | 1                |
| 23    | 17M  | 18000   | 18200   | USB                   | 1                |
| 24    | 15M  | 21000   | 21500   | USB                   | 1                |
| 25    | 12M  | 24800   | 25000   | USB                   | 1                |
| 26    | 10M  | 28000   | 29700   | USB                   | 1                |
| 27    | CB   | 25000   | 28000   | AM                    | 10               |

Band 0 defaults to 98800 kHz. Other bands default to their midpoint snapped to the
step grid. Without the `ssb-patch` feature, bands 18-26 effectively default to AM.
With the feature, entering LSB/USB loads the patch; switching LSB to USB or back
retunes without reloading it. Hardware seek is unavailable in SSB.

Each band remembers frequency, step, mode, and BFO offset. Band memory, last band,
volume, and `rx_config` are persisted through NVS with a 10-second debounce. The
versioned band-state layout migrates the previous layout with BFO = 0. Without the
`ssb-patch` feature, saved LSB/USB modes sanitise to AM while preserving frequency,
step, BFO, and all other band fields.

## Inputs

The main task owns all input handling. Headphone detection produces `Headphones(bool)`;
MW_SW produces `Switch { id: MwSw, active }`; the encoder produces summed
`Encoder(i32)` steps; SW2, SW3, and ENCODER_SW produce `Press`, `Release`, `Short`,
and `Long` button events. Startup levels are adopted without events. Dispatch is
centralized in `src/main.rs`: headphones select the audio output and notify the radio,
encoder steps adjust volume, and SW2 Short currently toggles BLE. Other events are
debug-logged for the future menu/display consumer.

Buttons require 20 consecutive identical 1 ms samples, MW_SW 40, and headphone
detection 60. A 700 ms hold emits one `Long`; release then emits `Release` without
`Short`. The encoder retains half-step decoding, its 3 ms detent debounce, and the
existing acceleration table. Sampling stops after 10 ms without an encoder edge.

Idle inputs have no timer or polling. Debounced inputs are armed for the level
opposite their stable state; encoder pins use their current reading. If the raw
level already differs while arming, the level interrupt fires immediately. One
shared ISR only disables that pin and notifies the main task. The task samples at
1 ms only until debouncers and the encoder settle, then rearms. A held button
sleeps with release wake armed and a notification timeout for its long-press
deadline. GPIO light-sleep wake is enabled once during initialization; no
additional threads or PM locks are used.

GPIO2 and GPIO9 use their external pull-ups and floating input mode; the other
inputs use internal pull-ups. High-value external pull-ups with floating input mode
are preferred for contacts held low long-term, since a closed contact otherwise
causes continuous pull-up leakage.

## Low-power operation

The firmware uses BLE modem sleep and FreeRTOS tickless idle for automatic light
sleep, not deep sleep. `src/power.rs` configures dynamic frequency scaling from
40 to 160 MHz and enables light sleep. BLE and timer wake-up remain enabled, the
connection stays up and peripheral latency remains zero. The connection interval
adapts between 15-30 ms while active and 100-150 ms after 5 seconds idle, subject to
the central accepting each request.

The BLE notifier waits for state-change events rather than polling. The radio
thread blocks when idle and runs its 1 Hz RSQ update only while the radio is
powered and a client is subscribed to `status`. STC and RDS use INT; there is no RDS
polling timer. Seek progress is read every 100 ms, with the same interval serving as
the STC lost-edge watchdog. Powering off mutes the chip, cancels seek, issues
POWER_DOWN, drives RST low, disarms INT, clears status/RDS, and stops status updates
without changing the saved band, frequency, step, mode, volume, mute, or receiver
configuration. Powering on repeats reset/POWER_UP and restores all retained state.
`AUDIO_SEL` and RST are GPIO-held across sleep and unheld only to change level.
Release builds reduce application logging to warnings and errors after initialization.

The default `sdkconfig.defaults` enables `CONFIG_PM_ENABLE`,
`CONFIG_FREERTOS_USE_TICKLESS_IDLE`, `CONFIG_BT_CTRL_MODEM_SLEEP`,
`CONFIG_BT_CTRL_MODEM_SLEEP_MODE_1`, `CONFIG_ESP_PHY_MAC_BB_PD`, and
`CONFIG_BT_CTRL_MAIN_XTAL_PU_DURING_LIGHT_SLEEP`. The default BLE sleep clock is
the main crystal (`CONFIG_BT_CTRL_LPCLK_SEL_MAIN_XTAL`); the RTC uses
`CONFIG_RTC_CLK_SRC_INT_RC`.

`CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION` keeps automatic light sleep disabled while the
USB Serial/JTAG port has a host connection. ESP-IDF monitors the connection and holds
a no-light-sleep PM lock only while the host is attached, keeping USB logs and
flashing usable. A battery or power-only USB supply has no USB host connection, so
automatic light sleep remains available. This option does not prevent manually
requested light sleep.

For A/B testing, build with `--features no-light-sleep` to set
`light_sleep_enable=false`; the feature is off by default.

For a fitted external 32.768 kHz crystal, change the generated sdkconfig (or the
defaults before regenerating it) to:

```ini
CONFIG_BT_CTRL_LPCLK_SEL_MAIN_XTAL=n
CONFIG_BT_CTRL_LPCLK_SEL_EXT_32K_XTAL=y
CONFIG_RTC_CLK_SRC_INT_RC=n
CONFIG_RTC_CLK_SRC_EXT_CRYS=y
```

The crystal connects to `XTAL_32K_P`/GPIO0 and `XTAL_32K_N`/GPIO1. The current
pinout uses GPIO0 for headphone detection and GPIO1 for radio INT, so those functions
must be moved before selecting this option. This ESP32 crystal is separate from the
Si4732 crystal; radio INT cannot wake light sleep and is never armed as a wake source.
At BLE init the
firmware logs the actual source as `BLE sleep clock: ...`. If the external crystal
is selected but not detected, it logs a warning because ESP-IDF falls back to the
main XTAL.

GPIO light-sleep wake-up is available on any ESP32-C3 GPIO (GPIO0-21), subject to
each pin's other hardware restrictions. `power` provides shared arm/disarm helpers
for the input table. GPIO0-5 are the RTC-capable pins, but RTC-only deep-sleep
wake-up is intentionally not used. No application PM locks are held while idle;
ESP-IDF peripheral drivers manage transaction locks.

To measure current, use a battery or power-only USB supply, not PC USB: an attached
USB host deliberately prevents light sleep. First disconnect or switch off the
external radio-chip load. Check the init log for
`power: DFS 40-160 MHz, auto light sleep enabled` and the actual BLE clock source.
Espressif's BLE power-save example gives typical ESP32-C3 light-sleep figures of
about **2.3 mA with the main XTAL** and **140 uA with an external 32 kHz crystal**,
with no radio-chip load. Advertising, an active central, notifications, seek, GPIO
activity, and NVS writes increase the average. Compare main XTAL versus 32 kHz, BLE
disconnected versus connected, and radio on versus off; the radio chip's own supply
current must be measured separately. The current-measurement checklist is:

- Connected-idle current before the 5-second transition and after the central
  applies relaxed parameters, plus connected-active current while tuning.
- Idle current with all inputs armed.
- Current while each button and MW_SW is held low, including pull-up leakage.
- Wake-to-event latency for buttons, switches, headphone detection, and encoder.
- Latency of the first BLE command after idle. Parameter requests are advisory, so
  verify the logged interval in each case.

If USB becomes unavailable during development, hold GPIO9/BOOT, reset the board,
and flash while BOOT is held. Release BOOT and reset again to run the new firmware.

## Hardware test checklist

- Tune 98.8 MHz over BLE; check audio, volume/mute, RSQ, and RDS PS reception.
- Tune AM/SW, exercise hardware seek/cancel and live frequency updates, then change
  bandwidth, AGC/attenuation, and soft mute. Reboot after 10 seconds and verify that
  band memory, volume, and `rx_config` are restored.
- Enter LSB and USB bands and verify the patch loads, GET_REV reports patch ID
  `0x9D29`, and capability bit 0 becomes 1. Verify FM/AM to SSB loads the patch,
  LSB to USB and USB to LSB do not reload it, and FM to AM timing is unchanged.
- Verify SSB frequency/status, RSSI/SNR, absence of stereo/RDS, all bandwidth
  indices 0-5, AVC on/off, attenuation, soft mute, and the audible sideband.
- Verify BFO at positive and negative values, out-of-range clamping, and per-band
  persistence across reboot. Verify seek is rejected in SSB.
- Leave audio idle for at least two minutes in light sleep; audio and RST-high must
  persist. Issue a tuning/volume command after idle to verify I2C operation after sleep.
- Power off during seek: verify mute, RST low, cleared status/RDS, and stopped polling.
  Power on and verify all retained state and audio return.
- Measure current with a battery or power-only USB supply, including the RST pull-down
  current `Vdd/R` while powered; no application PM locks should be held while idle.
- Calibrate `BATTERY_ADC_RATIO` in `src/pinout.rs` against a measured battery voltage;
  the ADC divider ratio varies with resistor tolerances.

## Checks

```sh
cargo fmt --all -- --check
cargo clippy --all-targets --all-features --workspace -- -D warnings
cargo build --release
```
