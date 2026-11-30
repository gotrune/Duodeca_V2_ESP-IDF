#include "input_manager.hpp"

#include "esp_log.h"
#include "esp_timer.h"

namespace dsproamp::input {

namespace {
constexpr const char *kTag = "button_handler";
}  // namespace

esp_err_t ButtonHandler::init(gpio_num_t pin, bool active_high,
                                uint32_t debounce_ms, uint32_t long_press_ms) {
    if (pin == GPIO_NUM_NC) {
        return ESP_ERR_INVALID_ARG;
    }

    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << static_cast<uint32_t>(pin));
    cfg.mode = GPIO_MODE_INPUT;
    // Conforme au matériel d'origine : pas de pull interne (résistance externe sur carte)
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;

    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec config GPIO bouton %d: %s",
                 static_cast<int>(pin), esp_err_to_name(err));
        return err;
    }

    pin_ = pin;
    active_high_ = active_high;
    debounce_ms_ = debounce_ms;
    long_press_ms_ = long_press_ms;

    const int level = gpio_get_level(pin_);
    const bool raw_pressed = active_high_ ? (level != 0) : (level == 0);
    last_raw_pressed_ = raw_pressed;
    stable_pressed_ = raw_pressed;
    ignore_until_release_ = raw_pressed;
    const int64_t now_ms = esp_timer_get_time() / 1000;
    last_raw_change_ms_ = now_ms;
    press_start_ms_ = now_ms;
    initialized_ = true;

    ESP_LOGI(kTag, "Bouton initialise sur GPIO %d (active_%s, debounce=%lu ms, long=%lu ms)",
             static_cast<int>(pin_), active_high_ ? "HIGH" : "LOW",
             static_cast<unsigned long>(debounce_ms_),
             static_cast<unsigned long>(long_press_ms_));
    return ESP_OK;
}

ButtonEvent ButtonHandler::poll(uint32_t *held_ms_out) {
    if (held_ms_out != nullptr) {
        *held_ms_out = 0;
    }
    if (!initialized_) {
        return ButtonEvent::None;
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
    const int level = gpio_get_level(pin_);
    const bool raw_pressed = active_high_ ? (level != 0) : (level == 0);

    if (raw_pressed != last_raw_pressed_) {
        last_raw_pressed_ = raw_pressed;
        last_raw_change_ms_ = now_ms;
    }

    if ((now_ms - last_raw_change_ms_) < static_cast<int64_t>(debounce_ms_)) {
        return ButtonEvent::None;
    }

    if (raw_pressed != stable_pressed_) {
        stable_pressed_ = raw_pressed;
        if (stable_pressed_) {
            press_start_ms_ = now_ms;
            return ButtonEvent::None;
        }
        if (ignore_until_release_) {
            ignore_until_release_ = false;
            return ButtonEvent::None;
        }
        const int64_t held_delta = now_ms - press_start_ms_;
        const uint32_t held_ms = (held_delta > 0) ? static_cast<uint32_t>(held_delta) : 0U;
        if (held_ms_out != nullptr) {
            *held_ms_out = held_ms;
        }
        return (held_ms >= long_press_ms_)
                   ? ButtonEvent::LongPress
                   : ButtonEvent::ShortPress;
    }

    return ButtonEvent::None;
}

}  // namespace dsproamp::input
