#include "input_manager.hpp"

#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"

namespace dsproamp::input {

namespace {
constexpr const char *kTag = "rotary_encoder";
constexpr uint32_t kEsp32MaxPcntGlitchNs = 12000;
}  // namespace

RotaryEncoder::~RotaryEncoder() {
    deinit();
}

esp_err_t RotaryEncoder::init(gpio_num_t pin_a, gpio_num_t pin_b,
                                uint32_t glitch_ns, uint32_t blanking_ms) {
    if (unit_ != nullptr) {
        return ESP_OK;
    }

    pcnt_unit_config_t unit_cfg = {};
    unit_cfg.low_limit = -10000;
    unit_cfg.high_limit = 10000;
    unit_cfg.flags.accum_count = 1;

    esp_err_t err = pcnt_new_unit(&unit_cfg, &unit_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec creation unite PCNT: %s", esp_err_to_name(err));
        return err;
    }

    // Plafond matériel ESP32 APB 80 MHz : max_glitch_ns <= ~12787 ns (1023 cycles)
    pcnt_glitch_filter_config_t filter_cfg = {};
    filter_cfg.max_glitch_ns = std::min(glitch_ns, kEsp32MaxPcntGlitchNs);
    err = pcnt_unit_set_glitch_filter(unit_, &filter_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec filtre glitch PCNT: %s", esp_err_to_name(err));
        pcnt_del_unit(unit_);
        unit_ = nullptr;
        return err;
    }

    pcnt_chan_config_t chan_cfg = {};
    chan_cfg.edge_gpio_num = pin_a;
    chan_cfg.level_gpio_num = pin_b;
    // Le pilote PCNT active toujours le pull-up des deux broches ; sur les broches 34..39 (entrée
    // seule, pull-up externe sur la carte TFT) gpio_pullup_en() journalise alors une erreur sans
    // effet. Tag « gpio » masqué le temps de la création du canal.
    const bool input_only = (pin_a >= GPIO_NUM_34) || (pin_b >= GPIO_NUM_34);
    const esp_log_level_t gpio_log = esp_log_level_get("gpio");
    if (input_only) {
        esp_log_level_set("gpio", ESP_LOG_NONE);
    }
    err = pcnt_new_channel(unit_, &chan_cfg, &chan_);
    if (input_only) {
        esp_log_level_set("gpio", gpio_log);
    }
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec creation canal PCNT (A=%d, B=%d): %s",
                 static_cast<int>(pin_a), static_cast<int>(pin_b), esp_err_to_name(err));
        pcnt_del_unit(unit_);
        unit_ = nullptr;
        return err;
    }

    // Mode simple-front aligné sur ESP32Encoder::attachSingleEdge (front descendant A, sens selon B)
    err = pcnt_channel_set_edge_action(chan_,
                                       PCNT_CHANNEL_EDGE_ACTION_HOLD,
                                       PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    err = pcnt_channel_set_level_action(chan_,
                                        PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                        PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    err = pcnt_unit_enable(unit_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    err = pcnt_unit_clear_count(unit_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    err = pcnt_unit_start(unit_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    blanking_ms_ = blanking_ms;
    last_count_ = 0;
    last_step_ms_ = 0;
    last_dir_ = 0;
    fast_streak_ = 0;
    ESP_LOGI(kTag, "Encodeur PCNT initialise (A=%d, B=%d, glitch=%lu ns, blanking=%lu ms)",
             static_cast<int>(pin_a), static_cast<int>(pin_b),
             static_cast<unsigned long>(filter_cfg.max_glitch_ns),
             static_cast<unsigned long>(blanking_ms_));
    return ESP_OK;
}

esp_err_t RotaryEncoder::deinit() {
    if (unit_ != nullptr) {
        pcnt_unit_stop(unit_);
        pcnt_unit_disable(unit_);
    }
    if (chan_ != nullptr) {
        pcnt_del_channel(chan_);
        chan_ = nullptr;
    }
    if (unit_ != nullptr) {
        pcnt_del_unit(unit_);
        unit_ = nullptr;
    }
    return ESP_OK;
}

int32_t RotaryEncoder::get_raw_count() const {
    if (unit_ == nullptr) {
        return 0;
    }
    int count = 0;
    if (pcnt_unit_get_count(unit_, &count) != ESP_OK) {
        return last_count_;
    }
    return static_cast<int32_t>(count);
}

bool RotaryEncoder::poll_step(int32_t &raw_delta, int32_t &accel_delta, uint32_t *interval_ms) {
    if (unit_ == nullptr) {
        return false;
    }
    const int32_t count = get_raw_count();
    if (count == last_count_) {
        return false;
    }

    const int32_t diff = count - last_count_;
    last_count_ = count;

    const int64_t now_ms = esp_timer_get_time() / 1000;
    if (last_step_ms_ != 0 &&
        (now_ms - last_step_ms_) < static_cast<int64_t>(blanking_ms_)) {
        return false;
    }

    const int64_t dt_ms = (last_step_ms_ == 0) ? 0 : (now_ms - last_step_ms_);
    const int32_t dir = (diff > 0) ? 1 : -1;

    if (dir == last_dir_ && dt_ms > 0 && dt_ms < 140) {
        if (fast_streak_ < 10) {
            ++fast_streak_;
        }
    } else {
        fast_streak_ = 0;
    }

    int32_t mult = 1;
    if (dt_ms > 0 && dt_ms < 75 && fast_streak_ >= 3) {
        mult = 4;
    } else if (dt_ms > 0 && dt_ms < 140 && fast_streak_ >= 2) {
        mult = 2;
    }

    last_step_ms_ = now_ms;
    last_dir_ = dir;

    raw_delta = dir;
    accel_delta = dir * mult;
    if (interval_ms != nullptr) {
        *interval_ms = (dt_ms > 0) ? static_cast<uint32_t>(dt_ms) : 0U;
    }
    return true;
}

int32_t RotaryEncoder::poll_delta() {
    int32_t raw_delta = 0;
    int32_t accel_delta = 0;
    return poll_step(raw_delta, accel_delta) ? raw_delta : 0;
}

}  // namespace dsproamp::input
