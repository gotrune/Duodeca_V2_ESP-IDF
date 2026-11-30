#include "ui_internal.hpp"
#include "ui_map_view.hpp"
#include "dspmap_service.hpp"
#include "ui_debug.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "gpio_ctrl.hpp"
#include "input_manager.hpp"

namespace dsproamp::ui {

namespace {
constexpr const char *kTag = "display_ui";
constexpr uint32_t kUiFramePeriodMs = 33;  // ~30 FPS
constexpr uint32_t kUiStackBytes = 8192;
constexpr int64_t kTouchDebounceMs = 120;

UiState s_default_ui_state;

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
void reset_focus_for_page(PageId page, UiState &s, int64_t now_ms) {
    switch (page) {
        case PageId::Main:
            s.selected_param = param_id::kMainVolume;
            s.input_block_until_ms = now_ms + 500;
            break;
        case PageId::Eq:
            s.selected_param = param_id::kEqBand;
            s.selected_eq_param = 0;
            break;
        case PageId::Delay:
            s.selected_param = param_id::kDelay1;
            s.selected_delay_index = 0;
            break;
        case PageId::AnalogVolume:
            s.selected_param = param_id::kAnaVol1;
            s.selected_avol_index = 0;
            break;
        case PageId::Modules:
            s.selected_param = param_id::kNone;
            break;
        case PageId::NumericKeypad:
            s.selected_keypad_key = 15;
            s.input_block_until_ms = now_ms + 500;
            break;
        default:
            s.selected_param = param_id::kNone;
            break;
    }
}

void cycle_parameter(int dir, PageId page, UiState &s) {
    if (page == PageId::Main) {
        static constexpr int kParams[3] = {
            param_id::kMainVolume, param_id::kMainBalance, param_id::kMainSource};
        int idx = 0;
        for (int i = 0; i < 3; ++i) {
            if (s.selected_param == kParams[i]) {
                idx = i;
                break;
            }
        }
        idx = ((idx + dir) % 3 + 3) % 3;
        s.selected_param = kParams[idx];
    } else if (page == PageId::Eq) {
        s.selected_eq_param = ((s.selected_eq_param + dir) % 6 + 6) % 6;
        static constexpr int kEqMap[6] = {
            param_id::kEqBand, param_id::kEqBand, param_id::kEqFreq,
            param_id::kEqGain, param_id::kEqQ,    param_id::kEqType};
        s.selected_param = kEqMap[s.selected_eq_param];
    } else if (page == PageId::Delay) {
        const int n = std::max<int>(1, map_view().delay_count);
        s.selected_delay_index = ((s.selected_delay_index + dir) % n + n) % n;
        s.selected_param = param_id::kDelay1 + s.selected_delay_index;
    } else if (page == PageId::AnalogVolume) {
        const int n = std::max<int>(1, map_view().vol_count);
        s.selected_avol_index = ((s.selected_avol_index + dir) % n + n) % n;
        s.selected_param = param_id::kAnaVol1 + s.selected_avol_index;
    }
}

void adjust_amp_field(int field, int delta, const UiServices &svc) {
    if (svc.amps == nullptr) {
        return;
    }
    uint8_t regs[2][amp::kRegCount] = {};
    svc.amps->get_cached_registers(regs);
    bool amp_changed = false;

    switch (field % 6) {
        case 0: {
            const int cur = (regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2;
            const int nxt = ((cur + delta) % 3 + 3) % 3;
            svc.amps->set_gain(static_cast<uint8_t>(nxt), false, amp::AmpIndex::kAmp0);
            amp_changed = true;
            break;
        }
        case 1: {
            const int cur = (regs[0][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4;
            const int nxt = ((cur + delta) % 4 + 4) % 4;
            svc.amps->set_gain(static_cast<uint8_t>(nxt), true, amp::AmpIndex::kAmp0);
            amp_changed = true;
            break;
        }
        case 2: {
            const int cur = (regs[1][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2;
            const int nxt = ((cur + delta) % 3 + 3) % 3;
            svc.amps->set_gain(static_cast<uint8_t>(nxt), false, amp::AmpIndex::kAmp1);
            amp_changed = true;
            break;
        }
        case 3: {
            const int cur = (regs[1][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4;
            const int nxt = ((cur + delta) % 4 + 4) % 4;
            svc.amps->set_gain(static_cast<uint8_t>(nxt), true, amp::AmpIndex::kAmp1);
            amp_changed = true;
            break;
        }
        case 4:
            if (svc.audio != nullptr) {
                const int cur = static_cast<int>(svc.audio->current_sample_rate());
                const int nxt = ((cur + delta) % 4 + 4) % 4;
                svc.audio->select_sample_rate(static_cast<audio::SampleRate>(nxt), false);
            }
            break;
        case 5: {
            const int cur = (regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x70) >> 4;
            const int nxt = ((cur + delta) % 8 + 8) % 8;
            svc.amps->set_pwm_mode(static_cast<uint8_t>(nxt));
            amp_changed = true;
            break;
        }
        default:
            break;
    }

    if (amp_changed && svc.config != nullptr) {
        svc.amps->get_cached_registers(regs);
        SemaphoreHandle_t mtx = svc.config->mutex();
        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            std::memcpy(svc.config->config().amp_regs, regs, sizeof(regs));
            svc.config->mark_dirty(cfg::SaveMask::AmpRegs);
            if (mtx != nullptr) {
                xSemaphoreGive(mtx);
            }
        }
    }
}

void adjust_lcd_field(int field, int delta, UiState &s, const UiServices &svc) {
    if (svc.config == nullptr || delta == 0) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if ((field % 2) == 0) {
        const uint8_t br = static_cast<uint8_t>(std::clamp<int>(cfg.lcd.brightness + delta * 5, 5, 255));
        SemaphoreHandle_t mtx = svc.config->mutex();
        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            svc.config->config().lcd.brightness = br;
            svc.config->mark_dirty(cfg::SaveMask::LcdCfg);
            if (mtx != nullptr) {
                xSemaphoreGive(mtx);
            }
        }
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
        hal::GpioCtrl::set_backlight(br);
#endif
    } else {
        int sec = static_cast<int>(cfg.lcd.timeout_ms / 1000) + delta;
        if (sec < 1) sec = 61;
        if (sec > 61) sec = 1;
        const uint16_t ms = static_cast<uint16_t>(sec * 1000);
        SemaphoreHandle_t mtx = svc.config->mutex();
        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            svc.config->config().lcd.timeout_ms = ms;
            svc.config->mark_dirty(cfg::SaveMask::LcdCfg);
            if (mtx != nullptr) {
                xSemaphoreGive(mtx);
            }
        }
    }
}

void handle_encoder_tft(int32_t raw_delta, int32_t accel_delta, PageId page,
                        UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if (page == PageId::NumericKeypad) {
        keypad_adjust_encoder(raw_delta, s);
        return;
    }

    if (page == PageId::Main && svc.audio != nullptr) {
        if (s.selected_param == param_id::kMainVolume) {
            const float v = std::clamp(cfg.volume_general_db + 0.5f * static_cast<float>(accel_delta),
                                       -100.0f, 24.0f);
            svc.audio->set_volume_balance(v, cfg.balance_db);
        } else if (s.selected_param == param_id::kMainBalance) {
            const float b = std::clamp(cfg.balance_db + 0.5f * static_cast<float>(accel_delta),
                                       -24.0f, 24.0f);
            svc.audio->set_volume_balance(cfg.volume_general_db, b);
        } else if (s.selected_param == param_id::kMainSource) {
            const uint8_t next_src = mv_step_source(cfg.src, raw_delta);
            if (next_src != cfg.src) {
                svc.audio->select_source(static_cast<audio::AudioSource>(next_src));
            }
        }
        return;
    }

    if (page == PageId::Eq) {
        const uint8_t idx = s.current_eq_index;
        if (idx == 0 || idx >= dsp::kNumEqBands || !mv_has_band(idx)) {
            return;
        }
        dsp::EqBandConfig band = cfg.eq_bands[idx];
        switch (s.selected_eq_param) {
            case 0:
                // Seules les bandes présentes dans la map active
                s.current_eq_index = mv_step_band(idx, raw_delta);
                break;
            case 1:
                band.state = (raw_delta > 0) ? dsp::EqState::On : dsp::EqState::Off;
                if (svc.audio != nullptr) svc.audio->apply_eq_band(idx, band);
                break;
            case 2:
                band.freq = std::clamp(band.freq * ((raw_delta > 0) ? 1.1f : 0.9f), 20.0f, 20000.0f);
                if (svc.audio != nullptr) svc.audio->apply_eq_band(idx, band);
                break;
            case 3:
                band.boost = std::clamp(band.boost + ((raw_delta > 0) ? 0.5f : -0.5f), -15.0f, 15.0f);
                if (svc.audio != nullptr) svc.audio->apply_eq_band(idx, band);
                break;
            case 4:
                band.Q = std::clamp(band.Q + ((raw_delta > 0) ? 0.01f : -0.01f), 0.1f, 10.0f);
                if (svc.audio != nullptr) svc.audio->apply_eq_band(idx, band);
                break;
            case 5: {
                const int next_t = ((static_cast<int>(band.filter_type) + ((raw_delta > 0) ? 1 : -1)) % 12 + 12) % 12;
                band.filter_type = static_cast<dsp::FilterType>(next_t);
                if (svc.audio != nullptr) svc.audio->apply_eq_band(idx, band);
                break;
            }
            default:
                break;
        }
        return;
    }

    if (page == PageId::AnalogVolume) {
        avol_adjust(s, svc, s.selected_avol_index, 0.5f * static_cast<float>(accel_delta));
        return;
    }

    if (page == PageId::Modules) {
        modules_adjust(s, svc, s.mod_sel, static_cast<int>(accel_delta));
        return;
    }

    if (page == PageId::Delay && svc.audio != nullptr) {
        const uint8_t cell = mv_delay_cell(s.selected_delay_index);
        if (cell == 0) {
            return;
        }
        const float max_ms = mv_delay_max_ms(s.selected_delay_index, cfg.framerate);
        const float new_ms = std::clamp(cfg.delays_ms[cell - 1] + 0.5f * static_cast<float>(accel_delta),
                                        0.0f, max_ms);
        svc.audio->set_delay_ms(cell, new_ms);
    }
}

void handle_ir_tft(const input::IrEvent &ir, PageId page, UiState &s,
                   const UiServices &svc, int64_t now_ms) {
    using input::IrButton;

    if (ir.button == IrButton::Menu) {
        if (page == PageId::Calib || page == PageId::Amp || page == PageId::LcdConfig ||
            page == PageId::Modules ||
            page == PageId::BluetoothInfo || page == PageId::AzertyKeyboard ||
            page == PageId::Registers || page == PageId::General) {
            request_page(s, PageId::Config);
        } else if (page != PageId::Main && page != PageId::Initialization) {
            request_page(s, PageId::Main);
        }
        return;
    }

    if (ir.button == IrButton::PlayPause) {
        if (svc.bt != nullptr && svc.bt->is_a2dp_connected()) {
            svc.bt->avrcp_play_pause();
        }
        return;
    }

    if (page == PageId::Config) {
        s.ir_config_active = true;
        switch (ir.button) {
            case IrButton::Left:
                if (s.ir_config_index < 6 && (s.ir_config_index % 2) == 1) --s.ir_config_index;
                else if (s.ir_config_index == 7) s.ir_config_index = 6;
                break;
            case IrButton::Right:
                if (s.ir_config_index < 6 && (s.ir_config_index % 2) == 0) ++s.ir_config_index;
                else if (s.ir_config_index == 6 && s.cfg_has_modules) s.ir_config_index = 7;
                break;
            case IrButton::Down:
                if (s.ir_config_index < 4) s.ir_config_index += 2;
                else if (s.ir_config_index == 5 && s.cfg_has_modules) s.ir_config_index = 7;
                else if (s.ir_config_index < 6) s.ir_config_index = 6;
                break;
            case IrButton::Up:
                if (s.ir_config_index == 6) s.ir_config_index = 4;
                else if (s.ir_config_index == 7) s.ir_config_index = 5;
                else if (s.ir_config_index >= 2) s.ir_config_index -= 2;
                break;
            case IrButton::Ok:
                if (now_ms >= s.input_block_until_ms) {
                    if (s.ir_config_index == 6) request_page(s, PageId::Main);
                    else open_config_submenu_by_index(s.ir_config_index, s, svc);
                }
                break;
            default:
                break;
        }
        return;
    }

    if (page == PageId::NumericKeypad) {
        int row = s.selected_keypad_key / 4;
        int col = s.selected_keypad_key % 4;
        switch (ir.button) {
            case IrButton::Left: col = (col + 3) % 4; break;
            case IrButton::Right: col = (col + 1) % 4; break;
            case IrButton::Up: row = (row + 3) % 4; break;
            case IrButton::Down: row = (row + 1) % 4; break;
            case IrButton::Ok:
                if (now_ms >= s.input_block_until_ms) {
                    keypad_handle_btn(s.selected_keypad_key, s, svc);
                }
                return;
            default:
                return;
        }
        s.selected_keypad_key = row * 4 + col;
        return;
    }

    if (page == PageId::LcdConfig) {
        switch (ir.button) {
            case IrButton::Left:
            case IrButton::Right:
                s.selected_lcd_field = (s.selected_lcd_field + 1) % 2;
                break;
            case IrButton::Up:
                adjust_lcd_field(s.selected_lcd_field, +1, s, svc);
                break;
            case IrButton::Down:
                adjust_lcd_field(s.selected_lcd_field, -1, s, svc);
                break;
            default:
                break;
        }
        return;
    }

    if (page == PageId::Amp) {
        switch (ir.button) {
            case IrButton::Left: s.selected_amp_field = (s.selected_amp_field + 5) % 6; break;
            case IrButton::Right: s.selected_amp_field = (s.selected_amp_field + 1) % 6; break;
            case IrButton::Up: adjust_amp_field(s.selected_amp_field, +1, svc); break;
            case IrButton::Down: adjust_amp_field(s.selected_amp_field, -1, svc); break;
            default: break;
        }
        return;
    }

    if (page == PageId::Eq && ir.button == IrButton::Ok) {
        snapshot_config(svc, s.scratch_cfg);
        const uint8_t idx = s.current_eq_index;
        if (idx >= 1 && idx < dsp::kNumEqBands && svc.audio != nullptr) {
            dsp::EqBandConfig b = s.scratch_cfg.eq_bands[idx];
            b.state = (b.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
            svc.audio->apply_eq_band(idx, b);
        }
        return;
    }

    if (page == PageId::Delay) {
        switch (ir.button) {
            case IrButton::Down: cycle_parameter(+1, PageId::Delay, s); break;
            case IrButton::Up: cycle_parameter(-1, PageId::Delay, s); break;
            case IrButton::Right: handle_encoder_tft(+1, +2, PageId::Delay, s, svc); break;
            case IrButton::Left: handle_encoder_tft(-1, -2, PageId::Delay, s, svc); break;
            case IrButton::Ok:  // OK : volumes analogiques de la map
                if (map_view().vol_count > 0 && now_ms >= s.input_block_until_ms) {
                    request_page(s, PageId::AnalogVolume);
                }
                break;
            default: break;
        }
        return;
    }

    if (page == PageId::Modules) {
        switch (ir.button) {
            case IrButton::Down: modules_select(s, svc, +1); break;
            case IrButton::Up: modules_select(s, svc, -1); break;
            case IrButton::Right: modules_adjust(s, svc, s.mod_sel, +1); break;
            case IrButton::Left: modules_adjust(s, svc, s.mod_sel, -1); break;
            default: break;
        }
        return;
    }

    if (page == PageId::AnalogVolume) {
        switch (ir.button) {
            case IrButton::Down: cycle_parameter(+1, PageId::AnalogVolume, s); break;
            case IrButton::Up: cycle_parameter(-1, PageId::AnalogVolume, s); break;
            case IrButton::Right: handle_encoder_tft(+1, +1, PageId::AnalogVolume, s, svc); break;
            case IrButton::Left: handle_encoder_tft(-1, -1, PageId::AnalogVolume, s, svc); break;
            case IrButton::Ok:  // OK : bascule G+D liés / indépendants
                s.avol_linked = !s.avol_linked;
                break;
            default: break;
        }
        return;
    }

    if (page == PageId::Main) {
        static constexpr int kOrder[6] = {
            param_id::kMainVolume, param_id::kMainSource, param_id::kMainBalance,
            param_id::kMainConfig, param_id::kMainEq,     param_id::kMainDelay};
        auto find_pos = [&]() {
            for (int i = 0; i < 6; ++i) {
                if (s.selected_param == kOrder[i]) return i;
            }
            return 0;
        };
        if (ir.button == IrButton::Down) {
            s.selected_param = kOrder[(find_pos() + 1) % 6];
            return;
        }
        if (ir.button == IrButton::Up) {
            s.selected_param = kOrder[(find_pos() + 5) % 6];
            return;
        }
        if (ir.button == IrButton::Right || ir.button == IrButton::Left) {
            if (s.selected_param == param_id::kMainVolume ||
                s.selected_param == param_id::kMainBalance ||
                s.selected_param == param_id::kMainSource) {
                const int d = (ir.button == IrButton::Right) ? 1 : -1;
                handle_encoder_tft(d, d, PageId::Main, s, svc);
            }
            return;
        }
        if (ir.button == IrButton::Ok && now_ms >= s.input_block_until_ms) {
            snapshot_config(svc, s.scratch_cfg);
            const cfg::AppConfig &cfg = s.scratch_cfg;
            if (s.selected_param == param_id::kMainConfig) {
                request_page(s, PageId::Config);
            } else if (s.selected_param == param_id::kMainEq) {
                if (map_view().band_count > 0) request_page(s, PageId::Eq);
            } else if (s.selected_param == param_id::kMainDelay) {
                const PageId next = delay_or_volume_page();  // délais, sinon volumes analogiques
                if (next != PageId::Main) request_page(s, next);
            } else if (s.selected_param == param_id::kMainVolume) {
                char buf[12];
                std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.volume_general_db));
                open_numeric_keypad(s, "Volume", KeypadTarget::Volume, 0, buf, 6, true, true, PageId::Main);
            } else if (s.selected_param == param_id::kMainBalance) {
                char buf[12];
                std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.balance_db));
                open_numeric_keypad(s, "Balance", KeypadTarget::Balance, 0, buf, 5, true, true, PageId::Main);
            } else if (s.selected_param == param_id::kMainSource && svc.audio != nullptr) {
                const uint8_t next_s = mv_step_source(cfg.src, +1);
                svc.audio->select_source(static_cast<audio::AudioSource>(next_s));
            }
        }
        return;
    }

    // Fallthrough générique (Eq etc.)
    switch (ir.button) {
        case IrButton::Up: handle_encoder_tft(+1, +1, page, s, svc); break;
        case IrButton::Down: handle_encoder_tft(-1, -1, page, s, svc); break;
        case IrButton::Right: cycle_parameter(+1, page, s); break;
        case IrButton::Left: cycle_parameter(-1, page, s); break;
        default: break;
    }
}
#endif  // CONFIG_DSPROAMP_HW_TFT_TOUCH
}  // namespace

DisplayUi::~DisplayUi() {
    deinit();
}

esp_err_t DisplayUi::init() {
    if (initialized_) {
        return ESP_OK;
    }
    state_ = &s_default_ui_state;
    *state_ = UiState{};
    state_->current_page_ptr = &current_page_;
    state_->last_activity_ms = esp_timer_get_time() / 1000;
    state_->theme_id = theme_id_;
    last_rendered_page_ = static_cast<PageId>(0xFF);
    taskENTER_CRITICAL(&ui_lock_);
    force_redraw_ = false;
    ext_wake_pending_ = false;
    ext_page_pending_ = false;
    ext_theme_pending_ = false;
    taskEXIT_CRITICAL(&ui_lock_);

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    esp_err_t err = tft_.init();
    if (err != ESP_OK) {
        return err;
    }
    err = touch_.init();
    if (err != ESP_OK) {
        tft_.deinit();
        return err;
    }
#else
    esp_err_t err = lcd16x2_.init();
    if (err != ESP_OK) {
        return err;
    }
#endif

    initialized_ = true;
    return ESP_OK;
}

esp_err_t DisplayUi::deinit() {
    stop_ui_task();
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    touch_.deinit();
    tft_.deinit();
#else
    lcd16x2_.deinit();
#endif
    taskENTER_CRITICAL(&ui_lock_);
    initialized_ = false;
    state_ = nullptr;
    taskEXIT_CRITICAL(&ui_lock_);
    return ESP_OK;
}

void DisplayUi::attach_services(const UiServices &services) {
    services_ = services;
}

esp_err_t DisplayUi::start_ui_task(BaseType_t core_id, UBaseType_t priority) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ui_task_handle_ != nullptr) {
        return ESP_OK;
    }
    stop_requested_ = false;
    const BaseType_t ok = xTaskCreatePinnedToCore(
        ui_task_entry, "ui_render", kUiStackBytes, this, priority, &ui_task_handle_, core_id);
    if (ok != pdPASS) {
        ui_task_handle_ = nullptr;
        ESP_LOGE(kTag, "Echec creation tache ui_render");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(kTag, "Tache ui_render demarree (Core %d, prio %u, periode %lu ms)",
             static_cast<int>(core_id), static_cast<unsigned>(priority),
             static_cast<unsigned long>(kUiFramePeriodMs));
    return ESP_OK;
}

esp_err_t DisplayUi::stop_ui_task() {
    if (ui_task_handle_ == nullptr) {
        return ESP_OK;
    }
    stop_requested_ = true;
    for (int i = 0; i < 20 && ui_task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (ui_task_handle_ != nullptr) {
        vTaskDelete(ui_task_handle_);
        ui_task_handle_ = nullptr;
    }
    return ESP_OK;
}

esp_err_t DisplayUi::show_boot_progress(const char *title, uint8_t percent, const char *message) {
    ESP_LOGI(kTag, "[BOOT %3u%%] %s — %s", static_cast<unsigned>(percent),
             title ? title : "", message ? message : "");
    if (state_ == nullptr) {
        return ESP_OK;
    }
    std::snprintf(state_->init_title, sizeof(state_->init_title), "%s",
                  title ? title : "Demarrage");
    std::snprintf(state_->init_status, sizeof(state_->init_status), "%s",
                  message ? message : "");
    state_->init_progress = std::min<uint8_t>(percent, 100);

    if (initialized_ && current_page_ == PageId::Initialization) {
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
        if (last_rendered_page_ != PageId::Initialization) {
            page_init_begin(tft_, get_theme(theme_id_), *state_);
            last_rendered_page_ = PageId::Initialization;
        } else {
            page_init_update(tft_, get_theme(theme_id_), *state_);
        }
#else
        if (lcd16x2_.is_initialized()) {
            lcd16x2_.print_line(0, state_->init_title);
            lcd16x2_.print_line(1, state_->init_status);
        }
#endif
    }
    return ESP_OK;
}

void DisplayUi::set_page(PageId page) {
    taskENTER_CRITICAL(&ui_lock_);
    if (ui_task_handle_ != nullptr && xTaskGetCurrentTaskHandle() != ui_task_handle_) {
        ext_requested_page_ = page;
        ext_page_pending_ = true;
        force_redraw_ = true;
        taskEXIT_CRITICAL(&ui_lock_);
        return;
    }
    if (state_ != nullptr && ui_task_handle_ != nullptr) {
        request_page(*state_, page);
        taskEXIT_CRITICAL(&ui_lock_);
        return;
    }
    const PageId old = current_page_;
    current_page_ = page;
    force_redraw_ = true;
    if (state_ != nullptr) {
        state_->force_redraw = true;
    }
    taskEXIT_CRITICAL(&ui_lock_);
    if (old != page) {
        dbg::log_page_transition(static_cast<uint8_t>(old),
                                 static_cast<uint8_t>(page), "set_page");
    }
}

void DisplayUi::force_redraw() {
    taskENTER_CRITICAL(&ui_lock_);
    force_redraw_ = true;
    if (state_ != nullptr &&
        (ui_task_handle_ == nullptr || xTaskGetCurrentTaskHandle() == ui_task_handle_)) {
        state_->force_redraw = true;
    }
    taskEXIT_CRITICAL(&ui_lock_);
}

void DisplayUi::wake_screen() {
    taskENTER_CRITICAL(&ui_lock_);
    if (ui_task_handle_ != nullptr && xTaskGetCurrentTaskHandle() != ui_task_handle_) {
        ext_wake_pending_ = true;
        taskEXIT_CRITICAL(&ui_lock_);
        return;
    }
    taskEXIT_CRITICAL(&ui_lock_);
    wake_screen_from_ui_task();
}

void DisplayUi::wake_screen_from_ui_task() {
    if (state_ == nullptr) {
        return;
    }
    const int64_t now_ms = esp_timer_get_time() / 1000;
    state_->last_activity_ms = now_ms;
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    if (state_->screen_off) {
        state_->screen_off = false;
        snapshot_config(services_, state_->scratch_cfg);
        tft_.refresh_guard_registers();
        hal::GpioCtrl::set_backlight(state_->scratch_cfg.lcd.brightness);
        state_->force_redraw = true;
        if (ui_task_handle_ == nullptr) {
            taskENTER_CRITICAL(&ui_lock_);
            force_redraw_ = true;
            taskEXIT_CRITICAL(&ui_lock_);
        }
        dbg::log_screen_power(false, static_cast<uint8_t>(current_page_));
    }
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    state_->lcd_bl_activity_ms = now_ms;
    state_->lcd_menu_activity_ms = now_ms;
    if (!state_->lcd_bl_is_on || !lcd16x2_.is_backlight_on()) {
        state_->lcd_bl_is_on = true;
        lcd16x2_.set_backlight(true);
    }
    state_->lcd_need_redraw = true;
#endif
}

void DisplayUi::set_theme(ThemeId id) {
    taskENTER_CRITICAL(&ui_lock_);
    if (ui_task_handle_ != nullptr && xTaskGetCurrentTaskHandle() != ui_task_handle_) {
        ext_requested_theme_ = id;
        ext_theme_pending_ = true;
        force_redraw_ = true;
        taskEXIT_CRITICAL(&ui_lock_);
        return;
    }
    theme_id_ = id;
    force_redraw_ = true;
    if (state_ != nullptr) {
        state_->theme_id = id;
        state_->force_redraw = true;
    }
    taskEXIT_CRITICAL(&ui_lock_);
}

UiStats DisplayUi::get_stats() const {
    taskENTER_CRITICAL(&ui_lock_);
    UiStats st = stats_;
    st.screen_off = (state_ != nullptr) ? state_->screen_off : false;
    st.active_page = current_page_;
    taskEXIT_CRITICAL(&ui_lock_);
    return st;
}

void DisplayUi::ui_task_entry(void *arg) {
    auto *self = static_cast<DisplayUi *>(arg);
    if (self != nullptr) {
        self->ui_task_loop();
    }
    vTaskDelete(nullptr);
}

void DisplayUi::ui_task_loop() {
    while (!stop_requested_) {
        render_tick();
        vTaskDelay(pdMS_TO_TICKS(kUiFramePeriodMs));
    }
    ui_task_handle_ = nullptr;
}

void DisplayUi::render_tick() {
    if (!initialized_ || state_ == nullptr) {
        return;
    }

    const int64_t frame_start_us = esp_timer_get_time();
    UiState &s = *state_;
    const int64_t now_ms = frame_start_us / 1000;
    if (s.last_activity_ms == 0) {
        s.last_activity_ms = now_ms;
    }

    bool ext_wake = false;
    bool ext_page = false;
    PageId ext_req_page = PageId::Main;
    bool ext_theme = false;
    ThemeId ext_req_theme = theme_id_;
    bool ext_force = false;

    taskENTER_CRITICAL(&ui_lock_);
    ext_wake = ext_wake_pending_;
    ext_wake_pending_ = false;
    ext_page = ext_page_pending_;
    ext_page_pending_ = false;
    ext_req_page = ext_requested_page_;
    ext_theme = ext_theme_pending_;
    ext_theme_pending_ = false;
    ext_req_theme = ext_requested_theme_;
    ext_force = force_redraw_;
    force_redraw_ = false;
    taskEXIT_CRITICAL(&ui_lock_);

    if (ext_theme) {
        theme_id_ = ext_req_theme;
        s.theme_id = ext_req_theme;
        s.force_redraw = true;
    }
    if (ext_force) {
        s.force_redraw = true;
    }

    // Nouvelle map DSP (ou libellés modifiés par l'appli) : pages et listes recalculées
    if (map_view_refresh(services_)) {
        const UiMapView &mv = map_view();
        if (!mv_has_band(s.current_eq_index)) {
            s.current_eq_index = (mv.band_count > 0) ? mv.bands[0] : 1;
        }
        if (!mv_has_band(s.lcd_eq_pos)) {
            s.lcd_eq_pos = (mv.band_count > 0) ? mv.bands[0] : 1;
        }
        if (s.selected_delay_index >= mv.delay_count) {
            s.selected_delay_index = 0;
        }
        if (s.selected_avol_index >= mv.vol_count) {
            s.selected_avol_index = 0;
        }
        if ((current_page_ == PageId::Eq && mv.band_count == 0) ||
            (current_page_ == PageId::Delay && mv.delay_count == 0) ||
            (current_page_ == PageId::AnalogVolume && mv.vol_count == 0) ||
            (current_page_ == PageId::Modules &&
             (services_.dsp_map == nullptr || services_.dsp_map->ctrl_count() == 0))) {
            request_page(s, PageId::Main);
        }
        s.force_redraw = true;
        s.lcd_need_redraw = true;
    }
    if (ext_page) {
        request_page(s, ext_req_page);
    }
    if (ext_wake) {
        wake_screen_from_ui_task();
    }

    uint32_t in_ev_count = 0;
    uint32_t touch_ev_count = 0;

    auto finish_tick = [&](bool is_off) {
        taskENTER_CRITICAL(&ui_lock_);
        stats_.input_events += in_ev_count;
        stats_.touch_events += touch_ev_count;
        ++stats_.frames;
        taskEXIT_CRITICAL(&ui_lock_);
        dbg::record_frame_and_maybe_report(frame_start_us, esp_timer_get_time(), now_ms,
                                           static_cast<uint8_t>(current_page_), is_off);
    };

    // 1. Dépiler les événements physiques envoyés par InputManager (Core 1)
    input::InputEvent in_ev{};
    while (services_.input_queue != nullptr &&
           xQueueReceive(services_.input_queue, &in_ev, 0) == pdTRUE) {
        ++in_ev_count;
        wake_screen_from_ui_task();

#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
        if (in_ev.type == input::InputEventType::Encoder) {
            lcd2x16_handle_encoder(lcd16x2_, in_ev.encoder_raw_delta, s, services_, now_ms);
        } else if (in_ev.type == input::InputEventType::Button) {
            if (in_ev.button_id == input::ButtonId::Front) {
                lcd2x16_handle_button(lcd16x2_, in_ev.button_event == input::ButtonEvent::LongPress,
                                      s, services_, now_ms);
            }
        }
#else
        if (in_ev.type == input::InputEventType::Encoder) {
            handle_encoder_tft(in_ev.encoder_raw_delta, in_ev.encoder_accel_delta,
                               current_page_, s, services_);
        } else if (in_ev.type == input::InputEventType::Button) {
            if (in_ev.button_event == input::ButtonEvent::LongPress) {
                reset_focus_for_page(current_page_, s, now_ms);
            } else if (in_ev.button_event == input::ButtonEvent::ShortPress) {
                if (current_page_ == PageId::Modules) {
                    modules_select(s, services_, +1);  // contrôle suivant
                } else {
                    cycle_parameter(+1, current_page_, s);
                }
            }
        } else if (in_ev.type == input::InputEventType::Ir) {
            handle_ir_tft(in_ev.ir, current_page_, s, services_, now_ms);
        }
#endif
    }

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    // 2. Échantillonner le tactile XPT2046 (hors phase d'acquisition des coins de Calib)
    const bool calib_capturing = (current_page_ == PageId::Calib &&
                                  (s.calib_state == CalibState::WaitCorner ||
                                   s.calib_state == CalibState::WaitRelease));
    if (!calib_capturing && (now_ms - s.last_touch_ms) >= kTouchDebounceMs) {
        uint16_t tx = 0;
        uint16_t ty = 0;
        if (touch_.get_touch(&tx, &ty, 350)) {
            s.last_touch_ms = now_ms;
            ++touch_ev_count;
            if (s.screen_off) {
                // Le premier toucher ne fait que réveiller l'écran proprement
                wake_screen_from_ui_task();
            } else {
                s.last_activity_ms = now_ms;
                const UiTheme &cur_theme = get_theme(theme_id_);
                bool theme_changed = false;
                switch (current_page_) {
                    case PageId::Main:
                        page_main_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Eq:
                        page_eq_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Delay:
                        page_delay_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty),
                                         tft_, cur_theme, s, services_);
                        break;
                    case PageId::AnalogVolume:
                        page_avol_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Modules:
                        page_modules_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Config:
                        page_config_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty),
                                          s, services_, now_ms);
                        break;
                    case PageId::Amp:
                        page_amp_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Registers:
                        page_registers_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s);
                        break;
                    case PageId::LcdConfig:
                        page_lcdcfg_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty),
                                          s, services_, theme_changed);
                        if (theme_changed) {
                            theme_id_ = s.theme_id;
                            s.force_redraw = true;
                        }
                        break;
                    case PageId::BluetoothInfo:
                        page_btinfo_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s);
                        break;
                    case PageId::General:
                        page_general_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty),
                                           tft_, cur_theme, s);
                        break;
                    case PageId::Calib:
                        page_calib_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty),
                                         tft_, cur_theme, s, now_ms);
                        break;
                    case PageId::NumericKeypad:
                        page_keypad_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::AzertyKeyboard:
                        page_azerty_touch(static_cast<int16_t>(tx), static_cast<int16_t>(ty), s, services_);
                        break;
                    case PageId::Initialization:
                    default:
                        break;
                }
            }
        }
    }

    // 3. Mise en veille automatique du rétroéclairage LCD
    snapshot_config(services_, s.scratch_cfg);
    const uint16_t lcd_timeout_ms = s.scratch_cfg.lcd.timeout_ms;
    if (!s.screen_off && lcd_timeout_ms < 61000U &&
        current_page_ != PageId::Initialization && current_page_ != PageId::Calib &&
        (now_ms - s.last_activity_ms) >= static_cast<int64_t>(lcd_timeout_ms)) {
        hal::GpioCtrl::set_backlight(0);
        s.screen_off = true;
        dbg::log_screen_power(true, static_cast<uint8_t>(current_page_));
        if (current_page_ != PageId::Main) {
            request_page(s, PageId::Main);
        }
        s.selected_param = param_id::kMainVolume;
    }

    // 4. Transition de page & rendu partiel sur ST7796
    if (s.pending_page_change) {
        const PageId prev_page = current_page_;
        current_page_ = s.requested_page;
        s.pending_page_change = false;
        reset_focus_for_page(current_page_, s, now_ms);
        s.force_redraw = true;
        dbg::log_page_transition(static_cast<uint8_t>(prev_page),
                                 static_cast<uint8_t>(current_page_), "ui");
    }

    if (s.screen_off) {
        finish_tick(true);
        return;
    }

    const bool need_begin = (current_page_ != last_rendered_page_) || s.force_redraw;
    s.force_redraw = false;

    const UiTheme &theme = get_theme(theme_id_);
    const UiDrivers drivers{&tft_, &touch_, &lcd16x2_};

    if (need_begin) {
        tft_.refresh_guard_registers();
        last_rendered_page_ = current_page_;
        switch (current_page_) {
            case PageId::Main: page_main_begin(tft_, theme, s, services_); break;
            case PageId::Eq: page_eq_begin(tft_, theme, s, services_); break;
            case PageId::Delay: page_delay_begin(tft_, theme, s, services_); break;
            case PageId::AnalogVolume: page_avol_begin(tft_, theme, s, services_); break;
            case PageId::Modules: page_modules_begin(tft_, theme, s, services_); break;
            case PageId::Config: page_config_begin(tft_, theme, s, services_); break;
            case PageId::Amp: page_amp_begin(tft_, theme, s, services_); break;
            case PageId::Registers: page_registers_begin(tft_, theme, s); break;
            case PageId::LcdConfig: page_lcdcfg_begin(tft_, theme, s, services_, now_ms); break;
            case PageId::BluetoothInfo: page_btinfo_begin(tft_, theme, s, services_, now_ms); break;
            case PageId::General: page_general_begin(tft_, theme, s); break;
            case PageId::Calib: page_calib_begin(tft_, theme, s, drivers); break;
            case PageId::NumericKeypad: page_keypad_begin(tft_, theme, s); break;
            case PageId::AzertyKeyboard: page_azerty_begin(tft_, theme, s); break;
            case PageId::Initialization: page_init_begin(tft_, theme, s); break;
        }
    } else {
        switch (current_page_) {
            case PageId::Main: page_main_update(tft_, theme, s, services_); break;
            case PageId::Eq: page_eq_update(tft_, theme, s, services_); break;
            case PageId::Delay: page_delay_update(tft_, theme, s, services_); break;
            case PageId::AnalogVolume: page_avol_update(tft_, theme, s, services_); break;
            case PageId::Modules: page_modules_update(tft_, theme, s, services_); break;
            case PageId::Config: page_config_update(tft_, theme, s); break;
            case PageId::Amp: page_amp_update(tft_, theme, s, services_, now_ms); break;
            case PageId::Registers: page_registers_update(tft_, theme, s, services_, now_ms); break;
            case PageId::LcdConfig: page_lcdcfg_update(tft_, theme, s, services_); break;
            case PageId::BluetoothInfo: page_btinfo_update(tft_, theme, s, services_, now_ms); break;
            case PageId::General: page_general_update(tft_, theme, s); break;
            case PageId::Calib: page_calib_update(tft_, theme, s, drivers, services_, now_ms); break;
            case PageId::NumericKeypad: page_keypad_update(tft_, theme, s); break;
            case PageId::AzertyKeyboard: page_azerty_update(tft_, theme, s); break;
            case PageId::Initialization: page_init_update(tft_, theme, s); break;
        }
    }

    // Bandeau : source 88,2/96 kHz refusée car la map DSP active dépasse 512 instructions
    {
        static bool rate_banner_shown = false;
        const bool blocked = (services_.audio != nullptr) && services_.audio->rate_blocked();
        if (blocked && (!rate_banner_shown || need_begin)) {
            tft_.fill_rect(0, St7796Spi::kHeight - 26, St7796Spi::kWidth, 26, kColorAccentRed);
            tft_.draw_text("Source 96 kHz non supportee par la map DSP",
                           St7796Spi::kWidth / 2, St7796Spi::kHeight - 13, 2,
                           kColorWhite, kColorAccentRed, TextDatum::MiddleCenter);
            rate_banner_shown = true;
        } else if (!blocked && rate_banner_shown) {
            rate_banner_shown = false;
            s.force_redraw = true;
        }
    }
#else  // CONFIG_DSPROAMP_HW_LCD_2X16
    lcd2x16_render_tick(lcd16x2_, s, services_, now_ms);
#endif

    finish_tick(s.screen_off);
}

}  // namespace dsproamp::ui
