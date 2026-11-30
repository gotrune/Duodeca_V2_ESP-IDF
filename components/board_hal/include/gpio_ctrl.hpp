#pragma once

#include <cstdint>
#include "esp_err.h"
#include "sdkconfig.h"

namespace dsproamp::hal {

/**
 * @brief Contrôleur des GPIO de sécurité (T0), signaux STM32/ASRC/SPKR et rétroéclairage PWM.
 */
class GpioCtrl {
public:
    /**
     * @brief Applique la séquence de sécurité T0 sans transitoire ("plop") :
     *        ASRC_RST=0, SPKR_SD=0, STM32_RST=0, STM32_SPDIFF_ON=0, STM32_BOOT0=0,
     *        configure les entrées de fréquence STM32 et initialise le PWM backlight (TFT).
     */
    static esp_err_t init_safe_t0();

    static esp_err_t set_asrc_reset(bool high);
    static esp_err_t set_spkr_sd(bool high);
    static esp_err_t pulse_spkr_sd_reset(uint32_t low_ms = 20);
    static esp_err_t set_stm32_reset(bool high);
    static esp_err_t set_stm32_boot0(bool high);
    static bool get_stm32_boot0();
    static esp_err_t toggle_stm32_boot0();
    static esp_err_t set_spdif_switch(bool high);
    static bool get_spdif_switch();

    /**
     * @brief Lit le code de cadence USB transmis par le STM32F446 :
     *        code = 2 * HSB + LSB (0=44.1k, 1=48k, 2=88.2k, 3=96k).
     */
    static uint8_t read_stm32_rate_code();

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    /** @brief Règle la luminosité PWM du rétroéclairage ST7796 (0..255). */
    static esp_err_t set_backlight(uint8_t brightness);
#endif
};

}  // namespace dsproamp::hal
