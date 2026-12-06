use esp_idf_svc::sys::{
    esp, esp_pm_config_t, esp_pm_configure, esp_sleep_enable_gpio_wakeup,
    gpio_int_type_t_GPIO_INTR_HIGH_LEVEL, gpio_int_type_t_GPIO_INTR_LOW_LEVEL, gpio_wakeup_disable,
    gpio_wakeup_enable, EspError,
};

const CPU_MIN_MHZ: i32 = 40;
const CPU_MAX_MHZ: i32 = 160;

pub fn configure() -> Result<(), EspError> {
    let light_sleep_enable = !cfg!(feature = "no-light-sleep");
    let config = esp_pm_config_t {
        max_freq_mhz: CPU_MAX_MHZ,
        min_freq_mhz: CPU_MIN_MHZ,
        light_sleep_enable,
    };
    esp!(unsafe { esp_pm_configure(&config as *const _ as *mut _) })?;
    log::info!(
        "power: DFS {CPU_MIN_MHZ}-{CPU_MAX_MHZ} MHz, auto light sleep {}",
        if light_sleep_enable {
            "enabled"
        } else {
            "disabled"
        }
    );
    Ok(())
}

pub fn configure_gpio_wakeup() -> Result<(), EspError> {
    esp!(unsafe { esp_sleep_enable_gpio_wakeup() })
}

pub fn arm_gpio_wakeup(pin: u8, high: bool) -> Result<(), EspError> {
    // ESP-IDF v5.5.3's gpio_wakeup_enable also overwrites the pin's int_type.
    esp!(unsafe {
        gpio_wakeup_enable(
            pin as _,
            if high {
                gpio_int_type_t_GPIO_INTR_HIGH_LEVEL
            } else {
                gpio_int_type_t_GPIO_INTR_LOW_LEVEL
            },
        )
    })
}

pub fn disarm_gpio_wakeup(pin: u8) -> Result<(), EspError> {
    esp!(unsafe { gpio_wakeup_disable(pin as _) })
}
