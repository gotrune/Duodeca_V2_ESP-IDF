#include "ui_internal.hpp"
#include "ui_map_view.hpp"
#include "ui_widgets.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "gpio_ctrl.hpp"
#include "input_manager.hpp"

/**
 * @file ui_input.cpp
 * @brief Molette, bouton et télécommande IR (TFT). Règle commune des pages de réglage :
 *        ▲▼ (ou appui bref sur la molette) choisissent l'élément, ◀▶ (ou la molette) le règlent,
 *        OK agit sur l'élément (interrupteur, sélecteur, thème) ; Menu bref = onglet suivant,
 *        Menu long = accueil.
 */

namespace dsproamp::ui {

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)

void reset_focus_for_page(PageId page, UiState &s, int64_t now_ms) {
    switch (page) {
        case PageId::Main:
            s.selected_param = param_id::kMainVolume;
            s.input_block_until_ms = now_ms + 500;
            break;
        case PageId::Eq:
            s.selected_param = param_id::kEqBand;
            s.selected_eq_param = 3;  // gain
            break;
        case PageId::Delay:
            s.selected_param = param_id::kDelay1;
            s.selected_delay_index = 0;
            s.out_seg_focus = false;
            break;
        case PageId::AnalogVolume:
            s.selected_param = param_id::kAnaVol1;
            s.selected_avol_index = 0;
            s.out_seg_focus = false;
            break;
        case PageId::Modules:
            s.selected_param = param_id::kNone;
            s.mod_seg_focus = false;
            break;
        case PageId::Comp:
            s.comp_field = std::max(0, std::min(s.comp_field, 1));
            break;
        case PageId::Filters:
            if (s.flt_field == 0) s.flt_field = 2;
            break;
        case PageId::General:
            s.gen_field = 0;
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

void cycle_parameter(int dir, PageId page, UiState &s, const UiServices &svc) {
    auto wrap = [](int v, int n) { return ((v % n) + n) % n; };
    switch (page) {
        case PageId::Main: {
            static constexpr int kParams[3] = {param_id::kMainVolume, param_id::kMainBalance, param_id::kMainSource};
            int idx = 0;
            for (int i = 0; i < 3; ++i) {
                if (s.selected_param == kParams[i]) idx = i;
            }
            s.selected_param = kParams[wrap(idx + dir, 3)];
            break;
        }
        case PageId::Eq: {
            s.selected_eq_param = wrap(s.selected_eq_param + dir, 6);
            static constexpr int kEqMap[6] = {param_id::kEqBand, param_id::kEqBand, param_id::kEqFreq,
                                              param_id::kEqGain, param_id::kEqQ,    param_id::kEqType};
            s.selected_param = kEqMap[s.selected_eq_param];
            break;
        }
        case PageId::Filters:
            filters_cycle(s, dir);
            break;
        case PageId::Comp:
            comp_cycle(s, svc, dir);
            break;
        case PageId::Modules:
            modules_select(s, svc, dir);
            break;
        case PageId::Delay: {  // sélecteur DELAIS / VOLUMES (-1), puis les délais
            const int n = std::max<int>(1, map_view().delay_count);
            const int pos = wrap((s.out_seg_focus ? -1 : s.selected_delay_index) + 1 + dir, n + 1) - 1;
            s.out_seg_focus = (pos < 0);
            s.selected_delay_index = std::max(pos, 0);
            s.selected_param = param_id::kDelay1 + s.selected_delay_index;
            break;
        }
        case PageId::AnalogVolume: {  // sélecteur, volumes, puis bouton G + D (si 2 voies)
            const int n = std::max<int>(1, map_view().vol_count);
            const int slots = n + ((n >= 2) ? 1 : 0);
            const int pos = wrap((s.out_seg_focus ? -1 : s.selected_avol_index) + 1 + dir, slots + 1) - 1;
            s.out_seg_focus = (pos < 0);
            s.selected_avol_index = std::max(pos, 0);
            if (s.selected_avol_index < n) s.selected_param = param_id::kAnaVol1 + s.selected_avol_index;
            break;
        }
        case PageId::Amp:
            s.selected_amp_field = wrap(s.selected_amp_field + dir, 6);
            break;
        case PageId::LcdConfig:
            s.selected_lcd_field = wrap(s.selected_lcd_field + dir, 3);
            break;
        case PageId::General:
            s.gen_field = wrap(s.gen_field + dir, 2);
            break;
        default:
            break;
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

    const int dir = (raw_delta > 0) ? 1 : (raw_delta < 0) ? -1 : 0;
    const int reps = std::clamp<int>(std::abs(accel_delta), 1, 5);  // valeurs continues : accélération

    if (page == PageId::Eq) {
        const bool cont = (s.selected_eq_param >= 2 && s.selected_eq_param <= 4);
        for (int i = 0; i < (cont ? reps : 1); ++i) eq_adjust(s, svc, dir);
        return;
    }

    if (page == PageId::Filters) {
        const bool cont = (s.flt_field >= 2 && s.flt_field <= 4);
        for (int i = 0; i < (cont ? reps : 1); ++i) filters_adjust(s, svc, dir);
        return;
    }

    if (page == PageId::Amp) {
        adjust_amp_field(s.selected_amp_field, dir, svc);
        return;
    }

    if (page == PageId::LcdConfig) {
        if (s.selected_lcd_field == 2) {
            lcd_toggle_theme(s, svc);
        } else {
            adjust_lcd_field(s.selected_lcd_field, static_cast<int>(accel_delta), s, svc);
        }
        return;
    }

    if (page == PageId::General) {
        general_toggle(s);
        return;
    }

    if (page == PageId::Comp) {
        comp_adjust(s, svc, accel_delta);
        return;
    }

    if (page == PageId::AnalogVolume) {
        if (s.out_seg_focus) {
            if (map_view().delay_count > 0) request_page(s, PageId::Delay);
        } else if (s.selected_avol_index >= map_view().vol_count) {
            s.avol_linked = !s.avol_linked;  // bouton G + D
        } else {
            avol_adjust(s, svc, s.selected_avol_index, 0.5f * static_cast<float>(accel_delta));
        }
        return;
    }

    if (page == PageId::Modules) {
        if (s.mod_seg_focus) {
            modules_ok(s, svc);
        } else {
            modules_adjust(s, svc, s.mod_sel, static_cast<int>(accel_delta));
        }
        return;
    }

    if (page == PageId::Delay && s.out_seg_focus) {
        if (map_view().vol_count > 0) request_page(s, PageId::AnalogVolume);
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

namespace {

/** @brief Pas d'un réglage IR maintenu : 1, puis 2 après ~1,3 s, puis 5 après ~2,6 s. */
int ir_steps(const input::IrEvent &ir) {
    if (!ir.is_repeat) {
        return 1;
    }
    return (ir.repeat_count >= 24) ? 5 : (ir.repeat_count >= 12) ? 2 : 1;
}

constexpr int kMainOrder[8] = {
    param_id::kMainVolume, param_id::kMainSource, param_id::kMainBalance, param_id::kMainEq,
    param_id::kMainFilters, param_id::kMainComp, param_id::kMainDelay, param_id::kMainConfig};

int main_focus_pos(const UiState &s) {
    for (int i = 0; i < 8; ++i) {
        if (s.selected_param == kMainOrder[i]) return i;
    }
    return 0;
}

/** @brief Menu bref : onglet suivant (ou annulation d'un clavier) ; Menu long : accueil. */
void ir_menu(bool long_press, PageId page, UiState &s, const UiServices &svc) {
    if (page == PageId::Initialization) {
        return;
    }
    if (long_press) {
        if (page != PageId::Main) request_page(s, PageId::Main);
        return;
    }
    switch (page) {
        case PageId::NumericKeypad: request_page(s, s.keypad_return_page); return;
        case PageId::AzertyKeyboard: request_page(s, PageId::BluetoothInfo); return;
        case PageId::Calib: request_page(s, PageId::Config); return;
        default: break;
    }
    const int count = static_cast<int>(Tab::Count);
    const int cur = static_cast<int>(tab_of_page(page));
    for (int k = 1; k <= count; ++k) {
        const Tab t = static_cast<Tab>((cur + k) % count);
        if (tab_available(t, svc)) {
            request_page(s, tab_target(t, svc));
            return;
        }
    }
}

/** @brief OK sur une page de réglage : action de l'élément choisi. */
void ir_ok(PageId page, UiState &s, const UiServices &svc) {
    switch (page) {
        case PageId::Eq: {
            snapshot_config(svc, s.scratch_cfg);
            const uint8_t idx = s.current_eq_index;
            if (idx >= 1 && idx < dsp::kNumEqBands && svc.audio != nullptr) {
                dsp::EqBandConfig b = s.scratch_cfg.eq_bands[idx];
                b.state = (b.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
                svc.audio->apply_eq_band(idx, b);
            }
            break;
        }
        case PageId::Filters:
            if (s.flt_field == 0) {
                filters_adjust(s, svc, +1);  // voie suivante
            } else {
                filters_toggle(s, svc);
            }
            break;
        case PageId::Comp:
            if (s.comp_field < 0) {
                comp_adjust(s, svc, +1);  // vers « Autres blocs »
            } else {
                comp_next_side(s, svc);
            }
            break;
        case PageId::Modules:
            modules_ok(s, svc);
            break;
        case PageId::Delay:
            if (map_view().vol_count > 0) request_page(s, PageId::AnalogVolume);
            break;
        case PageId::AnalogVolume:
            if (s.out_seg_focus) {
                if (map_view().delay_count > 0) request_page(s, PageId::Delay);
            } else {
                s.avol_linked = !s.avol_linked;
            }
            break;
        case PageId::Amp:
            request_page(s, PageId::Registers);
            break;
        case PageId::LcdConfig:
            if (s.selected_lcd_field == 2) lcd_toggle_theme(s, svc);
            break;
        case PageId::General:
            general_toggle(s);
            break;
        case PageId::BluetoothInfo:
            btinfo_edit_name(s, svc);
            break;
        default:
            break;
    }
}

}  // namespace

void handle_ir_tft(const input::IrEvent &ir, PageId page, UiState &s, const UiServices &svc, int64_t now_ms) {
    using input::IrButton;

    if (ir.button == IrButton::Menu) {
        ir_menu(ir.long_press, page, s, svc);
        return;
    }
    if (ir.button == IrButton::PlayPause) {
        if (svc.bt != nullptr && svc.bt->is_a2dp_connected()) {
            svc.bt->avrcp_play_pause();
        }
        return;
    }
    const int ud = (ir.button == IrButton::Down) ? 1 : (ir.button == IrButton::Up) ? -1 : 0;
    const int lr = (ir.button == IrButton::Right) ? 1 : (ir.button == IrButton::Left) ? -1 : 0;
    const bool ok = (ir.button == IrButton::Ok);
    const int steps = ir_steps(ir);

    switch (page) {
        case PageId::Initialization:
        case PageId::Calib:
        case PageId::Registers:
            return;

        case PageId::AzertyKeyboard:
            azerty_ir(s, svc, ud, lr, ok);
            return;

        case PageId::NumericKeypad: {
            int row = s.selected_keypad_key / 4;
            int col = s.selected_keypad_key % 4;
            if (ok) {
                if (now_ms >= s.input_block_until_ms) keypad_handle_btn(s.selected_keypad_key, s, svc);
                return;
            }
            col = (col + lr + 4) % 4;
            row = (row + ud + 4) % 4;
            s.selected_keypad_key = row * 4 + col;
            return;
        }

        case PageId::Config:  // grille 2 colonnes : les flèches déplacent, OK ouvre
            s.ir_config_active = true;
            if (lr != 0 && (s.ir_config_index ^ 1) < 5) s.ir_config_index ^= 1;
            if (ud > 0 && s.ir_config_index + 2 < 5) s.ir_config_index += 2;
            if (ud < 0 && s.ir_config_index >= 2) s.ir_config_index -= 2;
            if (ok && now_ms >= s.input_block_until_ms) open_config_submenu_by_index(s.ir_config_index, s, svc);
            return;

        case PageId::Main: {
            const int pos = main_focus_pos(s);
            if (ud != 0) {
                s.selected_param = kMainOrder[(pos + ud + 8) % 8];
                return;
            }
            if (lr != 0) {
                if (pos <= 2) {
                    handle_encoder_tft(lr, lr * steps, PageId::Main, s, svc);  // volume, source, balance
                } else if (!ir.is_repeat) {
                    s.selected_param = kMainOrder[3 + (pos - 3 + lr + 5) % 5];  // onglet voisin
                }
                return;
            }
            if (!ok || now_ms < s.input_block_until_ms) {
                return;
            }
            snapshot_config(svc, s.scratch_cfg);
            const cfg::AppConfig &cfg = s.scratch_cfg;
            static constexpr Tab kTabs[5] = {Tab::Eq, Tab::Filters, Tab::Comp, Tab::Outputs, Tab::System};
            if (pos >= 3) {
                const Tab tab = kTabs[pos - 3];
                if (tab_available(tab, svc)) request_page(s, tab_target(tab, svc));
            } else if (s.selected_param == param_id::kMainVolume) {
                char buf[12];
                std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.volume_general_db));
                open_numeric_keypad(s, "Volume", KeypadTarget::Volume, 0, buf, 6, true, true, PageId::Main);
            } else if (s.selected_param == param_id::kMainBalance) {
                char buf[12];
                std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.balance_db));
                open_numeric_keypad(s, "Balance", KeypadTarget::Balance, 0, buf, 5, true, true, PageId::Main);
            } else if (svc.audio != nullptr) {
                svc.audio->select_source(static_cast<audio::AudioSource>(mv_step_source(cfg.src, +1)));
            }
            return;
        }

        default:  // pages de réglage : ▲▼ choisissent, ◀▶ règlent, OK agit
            if (ud != 0) {
                cycle_parameter(ud, page, s, svc);
            } else if (lr != 0) {
                handle_encoder_tft(lr, lr * steps, page, s, svc);
            } else if (ok) {
                ir_ok(page, s, svc);
            }
            return;
    }
}

#endif  // CONFIG_DSPROAMP_HW_TFT_TOUCH

}  // namespace dsproamp::ui
