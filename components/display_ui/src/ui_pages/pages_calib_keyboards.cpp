#include "ui_internal.hpp"
#include "dspmap_service.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace dsproamp::ui {

namespace {
constexpr Rect kCalStartBtn{110, 255, 120, 50};
constexpr Rect kCalSkipBtn{250, 255, 120, 50};
constexpr uint8_t kCalSamplesPerCorner = 8;

constexpr const char *kKeypadLabels[16] = {
    "7", "8", "9", "Effacer",
    "4", "5", "6", "C",
    "1", "2", "3", "+/-",
    "0", ".", "Annul", "OK",
};
// 0=chiffre, 1='.', 2='+/-', 3='Annul', 4='OK', 5='Effacer'/'C'
constexpr uint8_t kKeypadTypes[16] = {
    0, 0, 0, 5,
    0, 0, 0, 5,
    0, 0, 0, 2,
    0, 1, 3, 4,
};

Rect keypad_btn_rect(int idx) {
    const int row = idx / 4;
    const int col = idx % 4;
    constexpr int16_t kMargin = 20;
    constexpr int16_t kGap = 10;
    constexpr int16_t kW = (St7796Spi::kWidth - 2 * kMargin - 3 * kGap) / 4;
    constexpr int16_t kH = (St7796Spi::kHeight - 130 - 3 * kGap) / 4;
    return Rect{static_cast<int16_t>(kMargin + col * (kW + kGap)),
                static_cast<int16_t>(100 + row * (kH + kGap)), kW, kH};
}

struct AzertyKey {
    Rect rect;
    const char *text;
    uint8_t type;  // 0=lettre, 1=chiffre, 2=espace, 3=del, 4=valider, 5=annuler
};

// 38 touches : 10 chiffres + 10 row2 + 10 row3 + 6 row4 + ESPACE + DEL + ANNULER + VALIDER = 40
constexpr int kAzertyNumKeys = 40;

void build_azerty_layout(AzertyKey keys[kAzertyNumKeys]) {
    constexpr int16_t kW = 40;
    constexpr int16_t kH = 35;
    constexpr int16_t kStartX = 20;
    constexpr int16_t kGap = 5;
    int16_t y = 60;
    int idx = 0;

    static constexpr const char *kRow1[10] = {"0", "1", "2", "3", "4", "5", "6", "7", "8", "9"};
    static constexpr const char *kRow2[10] = {"A", "Z", "E", "R", "T", "Y", "U", "I", "O", "P"};
    static constexpr const char *kRow3[10] = {"Q", "S", "D", "F", "G", "H", "J", "K", "L", "M"};
    static constexpr const char *kRow4[6] = {"W", "X", "C", "V", "B", "N"};

    for (int i = 0; i < 10; ++i) {
        keys[idx++] = {{static_cast<int16_t>(kStartX + i * (kW + kGap)), y, kW, kH}, kRow1[i], 1};
    }
    y = static_cast<int16_t>(y + kH + kGap);
    for (int i = 0; i < 10; ++i) {
        keys[idx++] = {{static_cast<int16_t>(kStartX + i * (kW + kGap)), y, kW, kH}, kRow2[i], 0};
    }
    y = static_cast<int16_t>(y + kH + kGap);
    for (int i = 0; i < 10; ++i) {
        keys[idx++] = {{static_cast<int16_t>(kStartX + i * (kW + kGap)), y, kW, kH}, kRow3[i], 0};
    }
    y = static_cast<int16_t>(y + kH + kGap);
    for (int i = 0; i < 6; ++i) {
        keys[idx++] = {{static_cast<int16_t>(kStartX + i * (kW + kGap)), y, kW, kH}, kRow4[i], 0};
    }
    keys[idx++] = {{static_cast<int16_t>(kStartX + 6 * (kW + kGap)), y,
                    static_cast<int16_t>(kW * 2 + kGap), kH},
                   "ESPACE", 2};
    keys[idx++] = {{static_cast<int16_t>(kStartX + 8 * (kW + kGap) + kGap), y, kW, kH}, "DEL", 3};

    y = static_cast<int16_t>(y + kH + kGap + 20);
    keys[idx++] = {{kStartX, y, static_cast<int16_t>(kW * 3), kH}, "ANNULER", 5};
    keys[idx++] = {{static_cast<int16_t>(kStartX + 4 * (kW + kGap)), y,
                    static_cast<int16_t>(kW * 3), kH},
                   "VALIDER", 4};
}

void draw_corner_arrow(St7796Spi &tft, uint8_t corner) {
    constexpr int16_t kS = 18;
    constexpr int16_t kW = St7796Spi::kWidth;
    constexpr int16_t kH = St7796Spi::kHeight;

    tft.fill_rect(0, 0, kS + 2, kS + 2, kColorBlack);
    tft.fill_rect(0, kH - kS - 2, kS + 2, kS + 2, kColorBlack);
    tft.fill_rect(kW - kS - 2, 0, kS + 2, kS + 2, kColorBlack);
    tft.fill_rect(kW - kS - 2, kH - kS - 2, kS + 2, kS + 2, kColorBlack);

    switch (corner) {
        case 0:
            tft.fill_rect(0, 0, kS + 2, kS + 2, kColorRed);
            tft.draw_line(0, 0, 0, kS, kColorWhite);
            tft.draw_line(0, 0, kS, 0, kColorWhite);
            tft.draw_line(0, 0, kS, kS, kColorWhite);
            break;
        case 1:
            tft.fill_rect(0, kH - kS - 2, kS + 2, kS + 2, kColorRed);
            tft.draw_line(0, kH - kS - 1, 0, kH - 1, kColorWhite);
            tft.draw_line(0, kH - 1, kS, kH - 1, kColorWhite);
            tft.draw_line(kS, kH - kS - 1, 0, kH - 1, kColorWhite);
            break;
        case 2:
            tft.fill_rect(kW - kS - 2, 0, kS + 2, kS + 2, kColorRed);
            tft.draw_line(kW - kS - 1, 0, kW - 1, 0, kColorWhite);
            tft.draw_line(kW - 1, 0, kW - 1, kS, kColorWhite);
            tft.draw_line(kW - kS - 1, kS, kW - 1, 0, kColorWhite);
            break;
        case 3:
            tft.fill_rect(kW - kS - 2, kH - kS - 2, kS + 2, kS + 2, kColorRed);
            tft.draw_line(kW - kS - 1, kH - kS - 1, kW - 1, kH - 1, kColorWhite);
            tft.draw_line(kW - 1, kH - 1 - kS, kW - 1, kH - 1, kColorWhite);
            tft.draw_line(kW - 1 - kS, kH - 1, kW - 1, kH - 1, kColorWhite);
            break;
        default:
            break;
    }

    tft.fill_rect(90, 125, 300, 70, kColorBlack);
    char prompt[32];
    std::snprintf(prompt, sizeof(prompt), "Touchez le coin %u/4", static_cast<unsigned>(corner + 1));
    tft.draw_text(prompt, St7796Spi::kWidth / 2, 160, 2, kColorWhite, kColorBlack,
                  TextDatum::MiddleCenter);
}

void draw_cal_values_summary(St7796Spi &tft, const UiTheme &theme, const uint16_t cal[5],
                             int16_t start_y) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "X0:%u", static_cast<unsigned>(cal[0]));
    tft.draw_text(buf, 20, start_y, 2, theme.text_secondary, theme.bg_deep, TextDatum::TopLeft);
    std::snprintf(buf, sizeof(buf), "X1:%u", static_cast<unsigned>(cal[1]));
    tft.draw_text(buf, 130, start_y, 2, theme.text_secondary, theme.bg_deep, TextDatum::TopLeft);
    std::snprintf(buf, sizeof(buf), "Y0:%u", static_cast<unsigned>(cal[2]));
    tft.draw_text(buf, 240, start_y, 2, theme.text_secondary, theme.bg_deep, TextDatum::TopLeft);
    std::snprintf(buf, sizeof(buf), "Y1:%u", static_cast<unsigned>(cal[3]));
    tft.draw_text(buf, 350, start_y, 2, theme.text_secondary, theme.bg_deep, TextDatum::TopLeft);
    std::snprintf(buf, sizeof(buf), "Flags: %u", static_cast<unsigned>(cal[4]));
    tft.draw_text(buf, 20, static_cast<int16_t>(start_y + 38), 2,
                  theme.text_secondary, theme.bg_deep, TextDatum::TopLeft);

    const bool valid = Xpt2046Touch::is_calibration_valid(cal);
    tft.draw_text(valid ? "Statut: Valide" : "Statut: Invalide",
                  20, static_cast<int16_t>(start_y + 76), 2,
                  valid ? theme.accent_success : theme.accent_error,
                  theme.bg_deep, TextDatum::TopLeft);
}

void keypad_draw_display(St7796Spi &tft, const UiTheme &theme, const UiState &s) {
    const Rect d{20, 20, St7796Spi::kWidth - 40, 60};
    tft.fill_round_rect(d.x, d.y, d.w, d.h, 12, theme.bg_surface);
    tft.draw_round_rect(d.x, d.y, d.w, d.h, 12, theme.border);
    tft.draw_text(s.keypad_title, d.x + 15, d.y + 12, 1,
                  theme.text_secondary, theme.bg_surface, TextDatum::TopLeft);
    const char *disp = (s.keypad_val[0] != '\0') ? s.keypad_val : "0";
    tft.draw_text(disp, static_cast<int16_t>(d.x + d.w - 15), d.center_y(), 2,
                  theme.text_primary, theme.bg_surface, TextDatum::MiddleRight);
}

void apply_keypad_result(UiState &s, const UiServices &svc) {
    const float val = (s.keypad_val[0] != '\0') ? std::strtof(s.keypad_val, nullptr) : 0.0f;
    if (s.keypad_target == KeypadTarget::Ctrl) {
        if (svc.dsp_map != nullptr) {
            svc.dsp_map->ctrl_set(s.keypad_ctrl_id, val);  // borné par le service
            if (s.keypad_ctrl_id2 != 0) {
                svc.dsp_map->ctrl_set(s.keypad_ctrl_id2, val);
            }
        }
        return;
    }
    if (svc.audio == nullptr) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    switch (s.keypad_target) {
        case KeypadTarget::Volume:
            svc.audio->set_volume_balance(val, cfg.balance_db);
            break;
        case KeypadTarget::Balance:
            svc.audio->set_volume_balance(cfg.volume_general_db, val);
            break;
        case KeypadTarget::EqFreq:
            if (s.keypad_eq_idx >= 1 && s.keypad_eq_idx < dsp::kNumEqBands &&
                val >= 20.0f && val <= 20000.0f) {
                dsp::EqBandConfig b = cfg.eq_bands[s.keypad_eq_idx];
                b.freq = val;
                svc.audio->apply_eq_band(s.keypad_eq_idx, b);
            }
            break;
        case KeypadTarget::EqGain:
            if (s.keypad_eq_idx >= 1 && s.keypad_eq_idx < dsp::kNumEqBands &&
                val >= -15.0f && val <= 15.0f) {
                dsp::EqBandConfig b = cfg.eq_bands[s.keypad_eq_idx];
                b.boost = val;
                svc.audio->apply_eq_band(s.keypad_eq_idx, b);
            }
            break;
        case KeypadTarget::EqQ:
            if (s.keypad_eq_idx >= 1 && s.keypad_eq_idx < dsp::kNumEqBands &&
                val >= 0.1f && val <= 10.0f) {
                dsp::EqBandConfig b = cfg.eq_bands[s.keypad_eq_idx];
                b.Q = val;
                svc.audio->apply_eq_band(s.keypad_eq_idx, b);
            }
            break;
        case KeypadTarget::None:
        case KeypadTarget::Ctrl:
        default:
            break;
    }
}

void azerty_draw_text_box(St7796Spi &tft, const UiTheme &theme, const UiState &s) {
    const Rect box{20, 15, St7796Spi::kWidth - 40, 35};
    tft.fill_round_rect(box.x, box.y, box.w, box.h, 8, theme.bg_surface);
    tft.draw_round_rect(box.x, box.y, box.w, box.h, 8, theme.border);
    const char *disp = s.azerty_text;
    const size_t len = std::strlen(disp);
    if (len > 25) {
        char trunc[40];
        std::snprintf(trunc, sizeof(trunc), "...%.22s", disp + (len - 22));
        tft.draw_text(trunc, box.x + 10, box.center_y(), 2,
                      theme.text_primary, theme.bg_surface, TextDatum::MiddleLeft);
    } else if (len > 0) {
        tft.draw_text(disp, box.x + 10, box.center_y(), 2,
                      theme.text_primary, theme.bg_surface, TextDatum::MiddleLeft);
    }
}
}  // namespace

// =============================================================================
// Page Calib (Machine à états non bloquante 4 coins)
// =============================================================================
void page_calib_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiDrivers &drv) {
    s.calib_state = CalibState::Idle;
    s.calib_corner = 0;
    s.calib_sample_count = 0;
    s.calib_accum_x = 0;
    s.calib_accum_y = 0;
    s.calib_done_ms = 0;

    tft.fill_screen(theme.bg_deep);
    tft.draw_text("CALIBRATION", St7796Spi::kWidth / 2, 24, 3,
                  theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    tft.draw_text("Toucher START pour etalonner", St7796Spi::kWidth / 2, 70, 2,
                  theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);

    uint16_t cal[5] = {};
    if (drv.touch != nullptr) {
        drv.touch->get_calibration(cal);
    }
    draw_cal_values_summary(tft, theme, cal, 120);

    draw_neon_button(tft, theme, kCalStartBtn, "START", theme.accent_success, false);
    draw_neon_button(tft, theme, kCalSkipBtn, "SKIP", theme.accent_error, false);
}

void page_calib_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiDrivers &drv, const UiServices &svc, int64_t now_ms) {
    if (s.calib_state == CalibState::Done) {
        if ((now_ms - s.calib_done_ms) >= 5000) {
            s.calib_state = CalibState::Idle;
            request_page(s, PageId::Main);
        }
        return;
    }

    if (drv.touch == nullptr || !drv.touch->is_initialized()) {
        return;
    }

    if (s.calib_state == CalibState::WaitRelease) {
        if (now_ms >= s.calib_wait_until_ms && drv.touch->read_raw_z() < 150U) {
            s.calib_state = CalibState::WaitCorner;
            draw_corner_arrow(tft, s.calib_corner);
        }
        return;
    }

    if (s.calib_state == CalibState::WaitCorner) {
        uint16_t rx = 0;
        uint16_t ry = 0;
        if (drv.touch->valid_touch(&rx, &ry, 175)) {
            s.calib_accum_x += rx;
            s.calib_accum_y += ry;
            ++s.calib_sample_count;
            if (s.calib_sample_count >= kCalSamplesPerCorner) {
                s.calib_corners[s.calib_corner * 2] = s.calib_accum_x / kCalSamplesPerCorner;
                s.calib_corners[s.calib_corner * 2 + 1] = s.calib_accum_y / kCalSamplesPerCorner;
                s.calib_accum_x = 0;
                s.calib_accum_y = 0;
                s.calib_sample_count = 0;
                ++s.calib_corner;

                if (s.calib_corner >= 4) {
                    uint16_t new_cal[5] = {};
                    Xpt2046Touch::compute_calibration_from_corners(s.calib_corners, new_cal);
                    drv.touch->set_calibration(new_cal);
                    if (svc.config != nullptr) {
                        SemaphoreHandle_t mtx = svc.config->mutex();
                        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
                            std::memcpy(svc.config->config().touch_cal.cal_data,
                                        new_cal, sizeof(new_cal));
                            svc.config->mark_dirty(cfg::SaveMask::TouchCal);
                            if (mtx != nullptr) {
                                xSemaphoreGive(mtx);
                            }
                        }
                    }

                    s.calib_state = CalibState::Done;
                    s.calib_done_ms = now_ms;
                    tft.fill_screen(theme.bg_deep);
                    tft.draw_text("CALIBRATION TERMINEE", St7796Spi::kWidth / 2, 40, 2,
                                  theme.accent_success, theme.bg_deep, TextDatum::MiddleCenter);
                    draw_cal_values_summary(tft, theme, new_cal, 100);
                    tft.draw_text("Retour automatique dans 5 secondes...",
                                  St7796Spi::kWidth / 2, 280, 1,
                                  theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);
                } else {
                    s.calib_state = CalibState::WaitRelease;
                    s.calib_wait_until_ms = now_ms + 700;
                    tft.fill_rect(90, 125, 300, 70, kColorBlack);
                    tft.draw_text("Relachez...", St7796Spi::kWidth / 2, 160, 2,
                                  theme.accent_warning, kColorBlack, TextDatum::MiddleCenter);
                }
            }
        }
    }
}

bool page_calib_touch(int16_t x, int16_t y, St7796Spi &tft, const UiTheme &theme,
                      UiState &s, int64_t now_ms) {
    (void)theme;
    if (s.calib_state != CalibState::Idle) {
        return true;
    }
    if (kCalStartBtn.contains(x, y)) {
        s.calib_state = CalibState::WaitRelease;
        s.calib_corner = 0;
        s.calib_sample_count = 0;
        s.calib_accum_x = 0;
        s.calib_accum_y = 0;
        s.calib_wait_until_ms = now_ms + 300;
        tft.fill_screen(kColorBlack);
        tft.draw_text("Preparez-vous...", St7796Spi::kWidth / 2, 160, 2,
                      kColorWhite, kColorBlack, TextDatum::MiddleCenter);
        return true;
    }
    if (kCalSkipBtn.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    return false;
}

// =============================================================================
// Page NumericKeypad
// =============================================================================
void page_keypad_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    tft.fill_screen(theme.bg_deep);
    keypad_draw_display(tft, theme, s);
    std::snprintf(s.keypad_last_val, sizeof(s.keypad_last_val), "%s", s.keypad_val);
    s.keypad_last_hl = s.selected_keypad_key;

    for (int i = 0; i < 16; ++i) {
        uint16_t col = theme.accent_primary;
        if (kKeypadTypes[i] == 3) col = theme.accent_error;
        else if (kKeypadTypes[i] == 4) col = theme.accent_success;
        else if (kKeypadTypes[i] == 5) col = theme.accent_warning;
        draw_neon_button(tft, theme, keypad_btn_rect(i), kKeypadLabels[i], col,
                         s.selected_keypad_key == i);
    }
}

void page_keypad_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (std::strcmp(s.keypad_val, s.keypad_last_val) != 0) {
        keypad_draw_display(tft, theme, s);
        std::snprintf(s.keypad_last_val, sizeof(s.keypad_last_val), "%s", s.keypad_val);
    }
    if (s.selected_keypad_key != s.keypad_last_hl) {
        for (int i = 0; i < 16; ++i) {
            if (i == s.keypad_last_hl || i == s.selected_keypad_key) {
                uint16_t col = theme.accent_primary;
                if (kKeypadTypes[i] == 3) col = theme.accent_error;
                else if (kKeypadTypes[i] == 4) col = theme.accent_success;
                else if (kKeypadTypes[i] == 5) col = theme.accent_warning;
                draw_neon_button(tft, theme, keypad_btn_rect(i), kKeypadLabels[i], col,
                                 s.selected_keypad_key == i);
            }
        }
        s.keypad_last_hl = s.selected_keypad_key;
    }
}

void keypad_handle_btn(int idx, UiState &s, const UiServices &svc) {
    if (idx < 0 || idx >= 16) {
        return;
    }
    const uint8_t t = kKeypadTypes[idx];
    const size_t len = std::strlen(s.keypad_val);

    switch (t) {
        case 0:  // chiffre
            if (len < s.keypad_max_len) {
                std::strncat(s.keypad_val, kKeypadLabels[idx], sizeof(s.keypad_val) - len - 1);
            }
            break;
        case 1:  // '.'
            if (s.keypad_dec && std::strchr(s.keypad_val, '.') == nullptr &&
                len < s.keypad_max_len) {
                std::strncat(s.keypad_val, ".", sizeof(s.keypad_val) - len - 1);
            }
            break;
        case 2:  // '+/-'
            if (s.keypad_neg) {
                if (s.keypad_val[0] == '-') {
                    std::memmove(s.keypad_val, s.keypad_val + 1, len);
                } else if (len + 1 < sizeof(s.keypad_val)) {
                    std::memmove(s.keypad_val + 1, s.keypad_val, len + 1);
                    s.keypad_val[0] = '-';
                }
            }
            break;
        case 3:  // Annul
            request_page(s, s.keypad_return_page);
            break;
        case 4:  // OK
            apply_keypad_result(s, svc);
            request_page(s, s.keypad_return_page);
            break;
        case 5:  // 'C' (backspace) ou 'Effacer' (tout effacer)
            if (std::strcmp(kKeypadLabels[idx], "C") == 0) {
                if (len > 0) {
                    s.keypad_val[len - 1] = '\0';
                }
            } else {
                s.keypad_val[0] = '\0';
            }
            break;
        default:
            break;
    }
}

void keypad_adjust_encoder(int32_t steps, UiState &s) {
    if (steps == 0) {
        return;
    }
    float cur = (s.keypad_val[0] != '\0') ? std::strtof(s.keypad_val, nullptr) : 0.0f;
    switch (s.keypad_target) {
        case KeypadTarget::EqGain:
            cur = std::clamp(cur + 0.1f * static_cast<float>(steps), -15.0f, 15.0f);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.1f", static_cast<double>(cur));
            break;
        case KeypadTarget::EqQ:
            cur = std::clamp(cur + 0.01f * static_cast<float>(steps), 0.1f, 10.0f);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.2f", static_cast<double>(cur));
            break;
        case KeypadTarget::EqFreq:
            if (cur <= 0.0f) {
                cur = 100.0f;
            }
            cur *= (steps > 0) ? std::pow(1.01f, static_cast<float>(steps))
                               : std::pow(0.99f, static_cast<float>(-steps));
            cur = std::clamp(cur, 20.0f, 20000.0f);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.0f", static_cast<double>(cur));
            break;
        case KeypadTarget::Balance:
            cur = std::clamp(cur + 0.5f * static_cast<float>(steps), -24.0f, 24.0f);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.1f", static_cast<double>(cur));
            break;
        case KeypadTarget::Ctrl:
            cur = std::clamp(cur + s.keypad_step * static_cast<float>(steps), s.keypad_min, s.keypad_max);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.1f", static_cast<double>(cur));
            break;
        case KeypadTarget::Volume:
        default:
            cur = std::clamp(cur + 0.5f * static_cast<float>(steps), -100.0f, 24.0f);
            std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%.1f", static_cast<double>(cur));
            break;
    }
}

bool page_keypad_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    for (int i = 0; i < 16; ++i) {
        if (keypad_btn_rect(i).contains(x, y)) {
            keypad_handle_btn(i, s, svc);
            return true;
        }
    }
    return false;
}

// =============================================================================
// Page AzertyKeyboard
// =============================================================================
namespace {

void draw_azerty_key(St7796Spi &tft, const UiTheme &theme, const AzertyKey &k, bool focus) {
    uint16_t key_col = theme.bg_surface;
    uint16_t txt_col = theme.text_primary;
    switch (k.type) {
        case 2: key_col = theme.accent_primary; txt_col = kColorBlack; break;
        case 3: key_col = theme.accent_warning; txt_col = kColorBlack; break;
        case 4: key_col = theme.accent_success; txt_col = kColorBlack; break;
        case 5: key_col = theme.accent_error; txt_col = kColorBlack; break;
        default: break;
    }
    tft.fill_round_rect(k.rect.x, k.rect.y, k.rect.w, k.rect.h, 8, key_col);
    tft.draw_round_rect(k.rect.x, k.rect.y, k.rect.w, k.rect.h, 8, focus ? kColorAccentOrange : theme.border);
    if (focus) {
        tft.draw_round_rect(k.rect.x + 1, k.rect.y + 1, k.rect.w - 2, k.rect.h - 2, 7, kColorAccentOrange);
    }
    tft.draw_text(k.text, k.rect.center_x(), k.rect.center_y(), 2, txt_col, key_col, TextDatum::MiddleCenter);
}

void azerty_press(const AzertyKey &key, UiState &s, const UiServices &svc) {
    const size_t len = std::strlen(s.azerty_text);
    switch (key.type) {
        case 0:
        case 1:
            if (len < s.azerty_max_len) {
                std::strncat(s.azerty_text, key.text, sizeof(s.azerty_text) - len - 1);
            }
            break;
        case 2:
            if (len < s.azerty_max_len) {
                std::strncat(s.azerty_text, " ", sizeof(s.azerty_text) - len - 1);
            }
            break;
        case 3:
            if (len > 0) {
                s.azerty_text[len - 1] = '\0';
            }
            break;
        case 4:  // VALIDER
            if (s.azerty_text[0] != '\0' && std::strcmp(s.azerty_text, s.azerty_orig_text) != 0) {
                if (svc.config != nullptr) {
                    SemaphoreHandle_t mtx = svc.config->mutex();
                    if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
                        std::snprintf(svc.config->config().bt_name, sizeof(svc.config->config().bt_name), "%s",
                                      s.azerty_text);
                        svc.config->mark_dirty(cfg::SaveMask::BtName);
                        if (mtx != nullptr) {
                            xSemaphoreGive(mtx);
                        }
                    }
                }
                if (svc.bt != nullptr) {
                    svc.bt->restart_with_name(s.azerty_text);
                }
            }
            request_page(s, PageId::BluetoothInfo);
            break;
        case 5:  // ANNULER
            request_page(s, PageId::BluetoothInfo);
            break;
        default:
            break;
    }
}

}  // namespace

void page_azerty_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    tft.fill_screen(theme.bg_deep);
    azerty_draw_text_box(tft, theme, s);
    std::snprintf(s.azerty_last_text, sizeof(s.azerty_last_text), "%s", s.azerty_text);
    s.azerty_sel = std::clamp(s.azerty_sel, 0, kAzertyNumKeys - 1);
    AzertyKey keys[kAzertyNumKeys];
    build_azerty_layout(keys);
    for (int i = 0; i < kAzertyNumKeys; ++i) {
        draw_azerty_key(tft, theme, keys[i], i == s.azerty_sel);
    }
    s.azerty_last_sel = s.azerty_sel;
}

void page_azerty_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (std::strcmp(s.azerty_text, s.azerty_last_text) != 0) {
        azerty_draw_text_box(tft, theme, s);
        std::snprintf(s.azerty_last_text, sizeof(s.azerty_last_text), "%s", s.azerty_text);
    }
    if (s.azerty_sel != s.azerty_last_sel) {
        AzertyKey keys[kAzertyNumKeys];
        build_azerty_layout(keys);
        if (s.azerty_last_sel >= 0 && s.azerty_last_sel < kAzertyNumKeys) {
            draw_azerty_key(tft, theme, keys[s.azerty_last_sel], false);
        }
        draw_azerty_key(tft, theme, keys[s.azerty_sel], true);
        s.azerty_last_sel = s.azerty_sel;
    }
}

void azerty_ir(UiState &s, const UiServices &svc, int ud, int lr, bool ok) {
    AzertyKey keys[kAzertyNumKeys];
    build_azerty_layout(keys);
    const int cur = std::clamp(s.azerty_sel, 0, kAzertyNumKeys - 1);
    if (ok) {
        azerty_press(keys[cur], s, svc);
        return;
    }
    const AzertyKey &k = keys[cur];
    if (lr != 0) {  // touche voisine de la même rangée (boucle)
        int first = cur;
        int last = cur;
        while (first > 0 && keys[first - 1].rect.y == k.rect.y) --first;
        while (last < kAzertyNumKeys - 1 && keys[last + 1].rect.y == k.rect.y) ++last;
        const int n = last - first + 1;
        s.azerty_sel = first + ((cur - first + lr) % n + n) % n;
        return;
    }
    if (ud != 0) {  // rangée voisine (boucle), touche la plus proche horizontalement
        int16_t rows[8];
        int nrows = 0;
        for (const AzertyKey &q : keys) {
            if (nrows == 0 || rows[nrows - 1] != q.rect.y) rows[nrows++] = q.rect.y;
        }
        int r = 0;
        while (rows[r] != k.rect.y) ++r;
        const int16_t target_y = rows[((r + ud) % nrows + nrows) % nrows];
        int best = cur;
        int best_d = 1 << 30;
        for (int i = 0; i < kAzertyNumKeys; ++i) {
            const int d = std::abs(keys[i].rect.center_x() - k.rect.center_x());
            if (keys[i].rect.y == target_y && d < best_d) {
                best = i;
                best_d = d;
            }
        }
        s.azerty_sel = best;
    }
}

bool page_azerty_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    AzertyKey keys[kAzertyNumKeys];
    build_azerty_layout(keys);
    for (int i = 0; i < kAzertyNumKeys; ++i) {
        if (keys[i].rect.contains(x, y)) {
            s.azerty_sel = i;
            azerty_press(keys[i], s, svc);
            return true;
        }
    }
    return false;
}

}  // namespace dsproamp::ui
