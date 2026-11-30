#include "gpio_ctrl.hpp"

#include "board_pins.hpp"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace dsproamp::hal {

namespace {
constexpr const char *kTag = "gpio_ctrl_lcd2x16";
bool s_spdif_state = false;
bool s_boot0_state = false;

esp_err_t configure_output_low(gpio_num_t pin) {
    // Pré-positionner le niveau BAS avant d'activer le driver de sortie
    // pour éviter tout front parasite sur SPKR_SD / ASRC_RST / STM32_RST.
    gpio_set_level(pin, 0);

    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(pin));
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&cfg);
}

esp_err_t configure_input_pin(gpio_num_t pin) {
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(pin));
    cfg.mode = GPIO_MODE_INPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&cfg);
}
}  // namespace

esp_err_t GpioCtrl::init_safe_t0() {
    esp_err_t err = ESP_OK;

    // Sorties matérielles spécifiques à la carte LCD 16x2 (aucun PWM LEDC :
    // GPIO 16 est utilisé par ENC_A et le rétroéclairage est piloté par PCF8574 I2C1)
    const gpio_num_t outputs[] = {
        pins::kAsrcRst,        // GPIO 2
        pins::kSpkrSd,         // GPIO 19
        pins::kStm32Rst,       // GPIO 13
        pins::kStm32Boot0,     // GPIO 15
        pins::kStm32SpdifOn,   // GPIO 27
    };

    for (gpio_num_t pin : outputs) {
        err = configure_output_low(pin);
        if (err != ESP_OK) {
            ESP_LOGE(kTag, "Echec config sortie LCD16x2 GPIO %d: %s",
                     static_cast<int>(pin), esp_err_to_name(err));
            return err;
        }
    }
    s_spdif_state = false;
    s_boot0_state = false;

    err = configure_input_pin(pins::kStm32FrHsb);  // GPIO 4
    if (err != ESP_OK) {
        return err;
    }
    err = configure_input_pin(pins::kStm32FrLsb);  // GPIO 33
    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(kTag, "Sequence T0 LCD 16x2 appliquee (ASRC=%d, SPKR=%d, STM32_RST=%d, SPDIF=%d, BL=PCF8574 I2C1)",
             static_cast<int>(pins::kAsrcRst), static_cast<int>(pins::kSpkrSd),
             static_cast<int>(pins::kStm32Rst), static_cast<int>(pins::kStm32SpdifOn));
    return ESP_OK;
}

esp_err_t GpioCtrl::set_asrc_reset(bool high) {
    return gpio_set_level(pins::kAsrcRst, high ? 1 : 0);
}

esp_err_t GpioCtrl::set_spkr_sd(bool high) {
    return gpio_set_level(pins::kSpkrSd, high ? 1 : 0);
}

esp_err_t GpioCtrl::pulse_spkr_sd_reset(uint32_t low_ms) {
    esp_err_t err = gpio_set_level(pins::kSpkrSd, 0);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(low_ms));
    return gpio_set_level(pins::kSpkrSd, 1);
}

esp_err_t GpioCtrl::set_stm32_reset(bool high) {
    return gpio_set_level(pins::kStm32Rst, high ? 1 : 0);
}

esp_err_t GpioCtrl::set_stm32_boot0(bool high) {
    s_boot0_state = high;
    return gpio_set_level(pins::kStm32Boot0, high ? 1 : 0);
}

bool GpioCtrl::get_stm32_boot0() {
    return s_boot0_state;
}

esp_err_t GpioCtrl::toggle_stm32_boot0() {
    const bool next_state = !s_boot0_state;
    esp_err_t err = set_stm32_reset(false);
    if (err != ESP_OK) {
        return err;
    }
    err = set_stm32_boot0(next_state);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    return set_stm32_reset(true);
}

esp_err_t GpioCtrl::set_spdif_switch(bool high) {
    s_spdif_state = high;
    return gpio_set_level(pins::kStm32SpdifOn, high ? 1 : 0);
}

bool GpioCtrl::get_spdif_switch() {
    return s_spdif_state;
}

uint8_t GpioCtrl::read_stm32_rate_code() {
    const int hsb = gpio_get_level(pins::kStm32FrHsb) ? 1 : 0;
    const int lsb = gpio_get_level(pins::kStm32FrLsb) ? 1 : 0;
    return static_cast<uint8_t>((hsb << 1) | lsb);
}

}  // namespace dsproamp::hal
