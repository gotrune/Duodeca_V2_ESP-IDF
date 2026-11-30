#include "ui_internal.hpp"
#include "ui_map_view.hpp"
#include "dspmap_service.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "board_pins.hpp"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "gpio_ctrl.hpp"

namespace dsproamp::ui {

namespace {
constexpr Rect kRectsConfig[7] = {
    {15, 40, 210, 50},   // 0: Calib Touch
    {245, 40, 210, 50},  // 1: Ampli
    {15, 110, 210, 50},  // 2: Config LCD
    {245, 110, 210, 50}, // 3: Nom BT
    {15, 180, 210, 50},  // 4: Info Bluetooth
    {245, 180, 210, 50}, // 5: Generale
    {20, 250, 100, 50},  // 6: RETOUR
};
constexpr Rect kRectConfigModules{350, 250, 110, 50};  // 7: MODULES (si la map en expose)

bool has_modules(const UiServices &svc) {
    return svc.dsp_map != nullptr && svc.dsp_map->ctrl_count() > 0;
}

constexpr const char *kConfigTitles[6] = {
    "Calib Touch", "Ampli", "Config LCD", "Nom BT", "Info Bluetooth", "Generale",
};

constexpr Rect kRectsAmp[8] = {
    {20, 20, 200, 60},  // 0: Gain Ana AMP0
    {260, 20, 200, 60}, // 1: Gain Num AMP0
    {20, 95, 200, 60},  // 2: Gain Ana AMP1
    {260, 95, 200, 60}, // 3: Gain Num AMP1
    {20, 170, 200, 60}, // 4: Frequence FS
    {260, 170, 200, 60},// 5: PWM Ampli
    {20, 250, 120, 50}, // 6: RETOUR
    {160, 250, 80, 50}, // 7: REG
};

constexpr Rect kErrZone{280, 245, 180, 65};

constexpr Rect kRectRegBack{20, 250, 120, 50};
constexpr uint8_t kDisplayRegs[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x10, 0x11};

constexpr Rect kLcdBack{20, 260, 120, 40};
constexpr Rect kLcdBrSlider{110, 87, 220, 30};
constexpr Rect kLcdBrMinus{50, 80, 45, 45};
constexpr Rect kLcdBrPlus{345, 80, 45, 45};
constexpr Rect kLcdBrVal{400, 87, 70, 30};
constexpr Rect kLcdToSlider{110, 177, 220, 30};
constexpr Rect kLcdToMinus{50, 170, 45, 45};
constexpr Rect kLcdToPlus{345, 170, 45, 45};
constexpr Rect kLcdToVal{400, 177, 70, 30};
constexpr Rect kLcdAlways{205, 139, 185, 22};
constexpr Rect kLcdThemePrev{150, 265, 45, 35};
constexpr Rect kLcdThemeName{205, 265, 200, 35};
constexpr Rect kLcdThemeNext{415, 265, 45, 35};

constexpr Rect kBtBack{20, 250, 100, 50};
constexpr Rect kGenBack{20, 250, 120, 50};
constexpr Rect kGenBoot0{40, 55, 400, 45};
constexpr Rect kGenSpdif{40, 105, 400, 45};
constexpr Rect kGenLeds[2] = {
    {40, 160, 150, 34},
    {210, 160, 150, 34},
};

Rect reg_cell_rect(int amp, int reg) {
    const int row = reg / 2;
    const int col = reg % 2;
    const int16_t base_x = (amp == 0) ? 40 : 260;
    return Rect{static_cast<int16_t>(base_x + col * 75),
                static_cast<int16_t>(45 + row * 50), 70, 40};
}

Rect bt_info_rect(int idx) {
    const int16_t col = static_cast<int16_t>(idx % 2);
    const int16_t row = static_cast<int16_t>(idx / 2);
    return Rect{static_cast<int16_t>(20 + col * 230),
                static_cast<int16_t>(20 + row * 74), 210, 62};
}

void sync_amp_regs_to_config(const UiServices &svc) {
    if (svc.amps == nullptr || svc.config == nullptr) {
        return;
    }
    uint8_t regs[2][amp::kRegCount] = {};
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

void draw_lcdcfg_btn(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                     const char *txt, uint16_t color) {
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 6, color);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 6, theme.border);
    tft.draw_text(txt, r.center_x(), r.center_y(), 2, kColorBlack, color,
                  TextDatum::MiddleCenter);
}

void draw_always_on_badge(St7796Spi &tft, const UiTheme &theme, bool on) {
    if (!on) {
        tft.fill_rect(kLcdAlways.x, kLcdAlways.y, kLcdAlways.w, kLcdAlways.h, theme.bg_deep);
        return;
    }
    tft.fill_round_rect(kLcdAlways.x, kLcdAlways.y, kLcdAlways.w, kLcdAlways.h, 8,
                        theme.accent_success);
    tft.draw_round_rect(kLcdAlways.x, kLcdAlways.y, kLcdAlways.w, kLcdAlways.h, 8, theme.border);
    tft.draw_text("TOUJOURS ALLUME", kLcdAlways.center_x(), kLcdAlways.center_y(), 1,
                  kColorBlack, theme.accent_success, TextDatum::MiddleCenter);
}

void draw_reg_cell(St7796Spi &tft, const UiTheme &theme, int amp, int reg_idx, uint8_t value) {
    const Rect r = reg_cell_rect(amp, reg_idx);
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 6, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 6, theme.border);

    char lbl[8];
    std::snprintf(lbl, sizeof(lbl), "R%u", static_cast<unsigned>(kDisplayRegs[reg_idx]));
    tft.draw_text(lbl, r.x + 4, r.y + 2, 1, theme.text_secondary, theme.bg_surface,
                  TextDatum::TopLeft);

    char hex[8];
    std::snprintf(hex, sizeof(hex), "0x%02X", static_cast<unsigned>(value));
    tft.draw_text(hex, r.center_x(), static_cast<int16_t>(r.center_y() + 4), 2,
                  theme.text_primary, theme.bg_surface, TextDatum::MiddleCenter);
}

void draw_checkbox(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                   const char *label, bool checked) {
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.border);

    constexpr int16_t kBox = 30;
    const int16_t bx = static_cast<int16_t>(r.x + 15);
    const int16_t by = static_cast<int16_t>(r.center_y() - kBox / 2);
    const uint16_t fill = checked ? theme.accent_success : theme.bg_deep;
    tft.fill_round_rect(bx, by, kBox, kBox, 5, fill);
    tft.draw_round_rect(bx, by, kBox, kBox, 5, theme.border);
    if (checked) {
        tft.draw_text("X", static_cast<int16_t>(bx + kBox / 2),
                      static_cast<int16_t>(by + kBox / 2), 2,
                      kColorWhite, fill, TextDatum::MiddleCenter);
    }
    tft.draw_text(label, static_cast<int16_t>(bx + kBox + 15), r.center_y(), 2,
                  theme.text_primary, theme.bg_surface, TextDatum::MiddleLeft);
}

void draw_led_indicator(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                        const char *label, bool state) {
    const uint16_t led_col = state ? theme.accent_success : theme.accent_error;
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 8, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 8, theme.border);

    const int16_t lx = static_cast<int16_t>(r.x + 22);
    const int16_t ly = r.center_y();
    tft.fill_circle(lx, ly, 11, led_col);
    tft.fill_circle(lx, ly, 9, state ? kColorGreen : kColorRed);
    tft.draw_circle(lx, ly, 9, theme.border);

    tft.draw_text(label, static_cast<int16_t>(lx + 16), ly, 2,
                  theme.text_primary, theme.bg_surface, TextDatum::MiddleLeft);
    tft.draw_text(state ? "HI" : "LO", static_cast<int16_t>(r.x + r.w - 8), ly, 1,
                  led_col, theme.bg_surface, TextDatum::MiddleRight);
}
}  // namespace

// =============================================================================
// Page Config
// =============================================================================
void open_config_submenu_by_index(int idx, UiState &s, const UiServices &svc) {
    switch (idx) {
        case 7:
            if (has_modules(svc)) {
                request_page(s, PageId::Modules);
            }
            break;
        case 0:
            request_page(s, PageId::Calib);
            break;
        case 1:
            request_page(s, PageId::Amp);
            break;
        case 2:
            request_page(s, PageId::LcdConfig);
            break;
        case 3: {
            snapshot_config(svc, s.scratch_cfg);
            open_azerty_keyboard(s, s.scratch_cfg.bt_name, 20);
            break;
        }
        case 4:
            request_page(s, PageId::BluetoothInfo);
            break;
        case 5:
            request_page(s, PageId::General);
            break;
        default:
            break;
    }
}

void page_config_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    s.cfg_has_modules = has_modules(svc);
    if (!s.ir_config_active) {
        s.ir_config_active = true;
        if (s.ir_config_index < 0 || s.ir_config_index > (s.cfg_has_modules ? 7 : 6)) {
            s.ir_config_index = 0;
        }
    }
    s.input_block_until_ms = (esp_timer_get_time() / 1000) + 400;

    tft.fill_screen(theme.bg_deep);
    tft.draw_text("CONFIGURATION", St7796Spi::kWidth / 2, 16, 3,
                  theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    // Map DSP active (son nom est celui donné dans l'appli)
    char map_line[40];
    // Avec le bouton « Modules » à droite, le nom est raccourci pour ne pas le chevaucher
    std::snprintf(map_line, sizeof(map_line), s.cfg_has_modules ? "Map: %.12s" : "Map: %.26s",
                  map_view().map_name);
    tft.draw_text(map_line, 140, 275, 2, theme.text_secondary, theme.bg_deep, TextDatum::MiddleLeft);
    s.cfg_last_ir_idx = -1;
    s.cfg_last_ir_active = !s.ir_config_active;
    page_config_update(tft, theme, s);
}

void page_config_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (s.cfg_last_ir_idx == s.ir_config_index && s.cfg_last_ir_active == s.ir_config_active) {
        return;
    }
    const uint16_t btn_colors[6] = {
        theme.accent_success, theme.accent_primary, theme.accent_primary,
        theme.accent_warning, theme.accent_error, theme.accent_warning,
    };
    for (int i = 0; i < 6; ++i) {
        const bool hl = s.ir_config_active && (s.ir_config_index == i);
        draw_icon_button(tft, theme, kRectsConfig[i], kConfigTitles[i], btn_colors[i], hl);
    }
    draw_icon_button(tft, theme, kRectsConfig[6], "RETOUR", theme.accent_error,
                     s.ir_config_active && (s.ir_config_index == 6));
    if (s.cfg_has_modules) {
        draw_icon_button(tft, theme, kRectConfigModules, "Modules", theme.accent_success,
                         s.ir_config_active && (s.ir_config_index == 7));
    }
    s.cfg_last_ir_idx = s.ir_config_index;
    s.cfg_last_ir_active = s.ir_config_active;
}

bool page_config_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, int64_t now_ms) {
    if (now_ms < s.input_block_until_ms) {
        return true;
    }
    for (int i = 0; i < 6; ++i) {
        if (kRectsConfig[i].contains(x, y)) {
            s.ir_config_index = i;
            open_config_submenu_by_index(i, s, svc);
            return true;
        }
    }
    if (kRectsConfig[6].contains(x, y)) {
        request_page(s, PageId::Main);
        return true;
    }
    if (has_modules(svc) && kRectConfigModules.contains(x, y)) {
        request_page(s, PageId::Modules);
        return true;
    }
    return false;
}

// =============================================================================
// Page Amp
// =============================================================================
void page_amp_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_neon_button(tft, theme, kRectsAmp[6], "RETOUR", theme.accent_primary, false);
    draw_neon_button(tft, theme, kRectsAmp[7], "REG", theme.accent_secondary, false);

    s.amp_last_field = -1;
    s.amp_last_a1 = s.amp_last_d1 = 255;
    s.amp_last_a2 = s.amp_last_d2 = 255;
    s.amp_last_pwm = s.amp_last_fs = 255;
    std::memset(s.amp_last_errors, 255, sizeof(s.amp_last_errors));
    s.amp_last_err_check_ms = 0;

    page_amp_update(tft, theme, s, svc, esp_timer_get_time() / 1000);
}

void page_amp_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                     const UiServices &svc, int64_t now_ms) {
    uint8_t regs[2][amp::kRegCount] = {};
    if (svc.amps != nullptr) {
        svc.amps->get_cached_registers(regs);
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    const uint8_t a1 = std::min<uint8_t>((regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2, 2);
    const uint8_t d1 = std::min<uint8_t>((regs[0][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4, 3);
    const uint8_t a2 = std::min<uint8_t>((regs[1][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2, 2);
    const uint8_t d2 = std::min<uint8_t>((regs[1][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4, 3);
    const uint8_t pwm = std::min<uint8_t>((regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x70) >> 4, 7);
    const uint8_t fs = (cfg.framerate <= 3) ? cfg.framerate : 1U;

    const bool force = (s.selected_amp_field != s.amp_last_field);
    if (force) {
        s.amp_last_field = s.selected_amp_field;
    }

    auto draw_amp_box = [&](int idx, const char *lbl, const char *val, bool hl) {
        draw_labeled_rect(tft, theme, kRectsAmp[idx], lbl, val,
                          theme.bg_surface,
                          hl ? kColorAccentOrange : theme.text_secondary,
                          theme.text_primary, theme.border, 2, 2);
    };

    if (force || s.amp_last_a1 != a1) {
        draw_amp_box(0, "Gain Ana 1", kAnalogGainNames[a1], s.selected_amp_field == 0);
        s.amp_last_a1 = a1;
    }
    if (force || s.amp_last_d1 != d1) {
        draw_amp_box(1, "Gain Num 1", kDigitalGainNames[d1], s.selected_amp_field == 1);
        s.amp_last_d1 = d1;
    }
    if (force || s.amp_last_a2 != a2) {
        draw_amp_box(2, "Gain Ana 2", kAnalogGainNames[a2], s.selected_amp_field == 2);
        s.amp_last_a2 = a2;
    }
    if (force || s.amp_last_d2 != d2) {
        draw_amp_box(3, "Gain Num 2", kDigitalGainNames[d2], s.selected_amp_field == 3);
        s.amp_last_d2 = d2;
    }
    if (force || s.amp_last_fs != fs) {
        draw_amp_box(4, "Frequence FS:", kSampleRateNames[fs], s.selected_amp_field == 4);
        s.amp_last_fs = fs;
    }
    if (force || s.amp_last_pwm != pwm) {
        char pwm_txt[10];
        std::snprintf(pwm_txt, sizeof(pwm_txt), "x%d", kPwmMultipliers[pwm]);
        draw_amp_box(5, "PWM Ampli:", pwm_txt, s.selected_amp_field == 5);
        s.amp_last_pwm = pwm;
    }

    if (svc.amps != nullptr && (s.amp_last_err_check_ms == 0 || (now_ms - s.amp_last_err_check_ms) >= 5000)) {
        s.amp_last_err_check_ms = now_ms;
        static constexpr const char *kErrLabels[4] = {"CLKE", "OCE", "DCE", "OTE"};
        for (int amp = 0; amp < 2; ++amp) {
            const auto amp_idx = static_cast<amp::AmpIndex>(amp);
            const auto errs = svc.amps->is_present(amp_idx)
                                  ? svc.amps->read_errors(amp_idx)
                                  : amp::AmpErrors{};
            const uint8_t cur[4] = {
                errs.clke ? uint8_t{1} : uint8_t{0},
                errs.oce ? uint8_t{1} : uint8_t{0},
                errs.dce ? uint8_t{1} : uint8_t{0},
                errs.ote ? uint8_t{1} : uint8_t{0},
            };
            const int16_t y = static_cast<int16_t>(245 + amp * 35);
            for (int e = 0; e < 4; ++e) {
                if (s.amp_last_errors[amp][e] != cur[e]) {
                    s.amp_last_errors[amp][e] = cur[e];
                    const int16_t x = static_cast<int16_t>(280 + e * 37);
                    const uint16_t col = cur[e] ? theme.accent_error : theme.accent_success;
                    tft.fill_round_rect(x, y, 32, 25, 4, col);
                    tft.draw_round_rect(x, y, 32, 25, 4, theme.border);
                    tft.draw_text(kErrLabels[e], static_cast<int16_t>(x + 16),
                                  static_cast<int16_t>(y + 12), 1,
                                  kColorBlack, col, TextDatum::MiddleCenter);
                }
            }
        }
    }
}

bool page_amp_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (kRectsAmp[6].contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    if (kRectsAmp[7].contains(x, y)) {
        request_page(s, PageId::Registers);
        return true;
    }
    if (kErrZone.contains(x, y) && svc.amps != nullptr) {
        svc.amps->reset_oce_error_all();
        s.amp_last_err_check_ms = 0;
        return true;
    }
    if (svc.amps == nullptr) {
        return false;
    }

    uint8_t regs[2][amp::kRegCount] = {};
    svc.amps->get_cached_registers(regs);

    if (kRectsAmp[0].contains(x, y)) {
        s.selected_amp_field = 0;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2) + 1) % 3);
        svc.amps->set_gain(next, false, amp::AmpIndex::kAmp0);
        sync_amp_regs_to_config(svc);
        return true;
    }
    if (kRectsAmp[1].contains(x, y)) {
        s.selected_amp_field = 1;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[0][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4) + 1) % 4);
        svc.amps->set_gain(next, true, amp::AmpIndex::kAmp0);
        sync_amp_regs_to_config(svc);
        return true;
    }
    if (kRectsAmp[2].contains(x, y)) {
        s.selected_amp_field = 2;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[1][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2) + 1) % 3);
        svc.amps->set_gain(next, false, amp::AmpIndex::kAmp1);
        sync_amp_regs_to_config(svc);
        return true;
    }
    if (kRectsAmp[3].contains(x, y)) {
        s.selected_amp_field = 3;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[1][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4) + 1) % 4);
        svc.amps->set_gain(next, true, amp::AmpIndex::kAmp1);
        sync_amp_regs_to_config(svc);
        return true;
    }
    if (kRectsAmp[4].contains(x, y) && svc.audio != nullptr) {
        s.selected_amp_field = 4;
        const uint8_t next_fs = static_cast<uint8_t>(
            (static_cast<uint8_t>(svc.audio->current_sample_rate()) + 1U) % 4U);
        svc.audio->select_sample_rate(static_cast<audio::SampleRate>(next_fs), false);
        return true;
    }
    if (kRectsAmp[5].contains(x, y)) {
        s.selected_amp_field = 5;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x70) >> 4) + 1) % 8);
        svc.amps->set_pwm_mode(next);
        sync_amp_regs_to_config(svc);
        return true;
    }
    return false;
}

// =============================================================================
// Page Registers
// =============================================================================
void page_registers_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    tft.fill_screen(theme.bg_deep);
    tft.draw_text("Amp 1", 120, 25, 2, theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    tft.draw_text("Amp 2", 340, 25, 2, theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    draw_neon_button(tft, theme, kRectRegBack, "RETOUR", theme.accent_primary, false);

    std::memset(s.reg_last_vals, 255, sizeof(s.reg_last_vals));
    s.reg_last_check_ms = 0;
    for (int amp = 0; amp < 2; ++amp) {
        for (int r = 0; r < 8; ++r) {
            draw_reg_cell(tft, theme, amp, r, 0xFF);
        }
    }
}

void page_registers_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                           const UiServices &svc, int64_t now_ms) {
    if (svc.amps == nullptr ||
        (s.reg_last_check_ms != 0 && (now_ms - s.reg_last_check_ms) < 1000)) {
        return;
    }
    s.reg_last_check_ms = now_ms;

    for (int amp = 0; amp < 2; ++amp) {
        const auto amp_idx = static_cast<amp::AmpIndex>(amp);
        for (int r = 0; r < 8; ++r) {
            uint8_t val = 0xFF;
            if (svc.amps->is_present(amp_idx)) {
                (void)svc.amps->read_register(amp_idx, kDisplayRegs[r], &val);
            }
            if (s.reg_last_vals[amp][r] != val) {
                s.reg_last_vals[amp][r] = val;
                draw_reg_cell(tft, theme, amp, r, val);
            }
        }
    }
}

bool page_registers_touch(int16_t x, int16_t y, UiState &s) {
    if (kRectRegBack.contains(x, y)) {
        request_page(s, PageId::Amp);
        return true;
    }
    return false;
}

// =============================================================================
// Page LcdConfig
// =============================================================================
void page_lcdcfg_begin(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiServices &svc, int64_t now_ms) {
    if (s.selected_lcd_field < 0 || s.selected_lcd_field > 1) {
        s.selected_lcd_field = 0;
    }
    s.input_block_until_ms = now_ms + 400;

    tft.fill_screen(theme.bg_deep);
    tft.draw_text("CONFIG LCD", St7796Spi::kWidth / 2, 18, 3,
                  theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    draw_lcdcfg_btn(tft, theme, kLcdBrMinus, "-", theme.accent_error);
    draw_lcdcfg_btn(tft, theme, kLcdBrPlus, "+", theme.accent_success);
    draw_lcdcfg_btn(tft, theme, kLcdToMinus, "-", theme.accent_error);
    draw_lcdcfg_btn(tft, theme, kLcdToPlus, "+", theme.accent_success);

    tft.draw_text("Theme:", 150, 248, 2, theme.text_secondary, theme.bg_deep, TextDatum::MiddleLeft);
    draw_lcdcfg_btn(tft, theme, kLcdThemePrev, "<", theme.accent_secondary);
    draw_lcdcfg_btn(tft, theme, kLcdThemeNext, ">", theme.accent_secondary);
    draw_neon_button(tft, theme, kLcdBack, "RETOUR", theme.accent_primary, false);

    s.lcd_last_field = -1;
    s.lcd_last_brightness = 255;
    s.lcd_last_timeout_ms = 0xFFFF;
    s.lcd_last_theme = 255;

    page_lcdcfg_update(tft, theme, s, svc);
}

void page_lcdcfg_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    const bool force_field = (s.selected_lcd_field != s.lcd_last_field);
    if (force_field || cfg.lcd.brightness != s.lcd_last_brightness) {
        tft.fill_rect(30, 48, 220, 26, theme.bg_deep);
        tft.draw_text("Luminosite LCD:", 30, 60, 2,
                      (s.selected_lcd_field == 0) ? theme.accent_secondary : theme.text_secondary,
                      theme.bg_deep, TextDatum::MiddleLeft);
        draw_slider(tft, theme, kLcdBrSlider, static_cast<float>(cfg.lcd.brightness), 0.0f, 255.0f);

        char br_str[8];
        std::snprintf(br_str, sizeof(br_str), "%u", static_cast<unsigned>(cfg.lcd.brightness));
        tft.fill_rect(kLcdBrVal.x, kLcdBrVal.y, kLcdBrVal.w, kLcdBrVal.h, theme.bg_deep);
        tft.draw_text(br_str, kLcdBrVal.center_x(), kLcdBrVal.center_y(), 2,
                      theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        s.lcd_last_brightness = cfg.lcd.brightness;
    }

    if (force_field || cfg.lcd.timeout_ms != s.lcd_last_timeout_ms) {
        tft.fill_rect(30, 138, 200, 26, theme.bg_deep);
        tft.draw_text("Timeout LCD:", 30, 150, 2,
                      (s.selected_lcd_field == 1) ? theme.accent_secondary : theme.text_secondary,
                      theme.bg_deep, TextDatum::MiddleLeft);
        const int sec = std::clamp<int>(cfg.lcd.timeout_ms / 1000, 1, 61);
        draw_slider(tft, theme, kLcdToSlider, static_cast<float>(sec), 1.0f, 61.0f);

        tft.fill_rect(kLcdToVal.x, kLcdToVal.y, kLcdToVal.w, kLcdToVal.h, theme.bg_deep);
        if (sec >= 61) {
            tft.draw_text("ALWAYS", kLcdToVal.center_x(), kLcdToVal.center_y(), 2,
                          theme.accent_success, theme.bg_deep, TextDatum::MiddleCenter);
            draw_always_on_badge(tft, theme, true);
        } else {
            char sec_str[16];
            std::snprintf(sec_str, sizeof(sec_str), "%ds", sec);
            tft.draw_text(sec_str, kLcdToVal.center_x(), kLcdToVal.center_y(), 2,
                          theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
            draw_always_on_badge(tft, theme, false);
        }
        s.lcd_last_timeout_ms = cfg.lcd.timeout_ms;
    }

    if (cfg.lcd.theme_id != s.lcd_last_theme) {
        tft.fill_rect(kLcdThemeName.x, kLcdThemeName.y, kLcdThemeName.w, kLcdThemeName.h, theme.bg_deep);
        tft.draw_text(theme.name, kLcdThemeName.center_x(), kLcdThemeName.center_y(), 2,
                      theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        s.lcd_last_theme = cfg.lcd.theme_id;
    }

    if (force_field) {
        s.lcd_last_field = s.selected_lcd_field;
    }
}

bool page_lcdcfg_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, bool &theme_changed) {
    theme_changed = false;
    if (kLcdBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    if (svc.config == nullptr) {
        return false;
    }

    auto set_brightness = [&](int val) {
        const uint8_t br = static_cast<uint8_t>(std::clamp(val, 5, 255));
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
    };

    auto set_timeout_sec = [&](int sec) {
        const uint16_t ms = static_cast<uint16_t>(std::clamp(sec, 1, 61) * 1000);
        SemaphoreHandle_t mtx = svc.config->mutex();
        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            svc.config->config().lcd.timeout_ms = ms;
            svc.config->mark_dirty(cfg::SaveMask::LcdCfg);
            if (mtx != nullptr) {
                xSemaphoreGive(mtx);
            }
        }
    };

    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if (kLcdBrMinus.contains(x, y)) {
        s.selected_lcd_field = 0;
        set_brightness(static_cast<int>(cfg.lcd.brightness) - 5);
        return true;
    }
    if (kLcdBrPlus.contains(x, y)) {
        s.selected_lcd_field = 0;
        set_brightness(static_cast<int>(cfg.lcd.brightness) + 5);
        return true;
    }
    if (kLcdBrSlider.contains(x, y)) {
        s.selected_lcd_field = 0;
        const float norm = std::clamp(
            static_cast<float>(x - kLcdBrSlider.x) / static_cast<float>(kLcdBrSlider.w),
            0.0f, 1.0f);
        set_brightness(static_cast<int>(5.0f + norm * 250.0f));
        return true;
    }
    if (kLcdToMinus.contains(x, y)) {
        s.selected_lcd_field = 1;
        set_timeout_sec(static_cast<int>(cfg.lcd.timeout_ms / 1000) - 1);
        return true;
    }
    if (kLcdToPlus.contains(x, y)) {
        s.selected_lcd_field = 1;
        set_timeout_sec(static_cast<int>(cfg.lcd.timeout_ms / 1000) + 1);
        return true;
    }
    if (kLcdToSlider.contains(x, y)) {
        s.selected_lcd_field = 1;
        const float norm = std::clamp(
            static_cast<float>(x - kLcdToSlider.x) / static_cast<float>(kLcdToSlider.w),
            0.0f, 1.0f);
        set_timeout_sec(static_cast<int>(1.0f + norm * 60.0f));
        return true;
    }
    if (kLcdThemePrev.contains(x, y) || kLcdThemeNext.contains(x, y)) {
        const uint8_t next_theme = (cfg.lcd.theme_id == 0) ? 1U : 0U;
        SemaphoreHandle_t mtx = svc.config->mutex();
        if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) == pdTRUE) {
            svc.config->config().lcd.theme_id = next_theme;
            svc.config->mark_dirty(cfg::SaveMask::LcdCfg);
            if (mtx != nullptr) {
                xSemaphoreGive(mtx);
            }
        }
        s.theme_id = static_cast<ThemeId>(next_theme);
        theme_changed = true;
        return true;
    }
    return false;
}

// =============================================================================
// Page BluetoothInfo
// =============================================================================
void page_btinfo_begin(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiServices &svc, int64_t now_ms) {
    tft.fill_screen(theme.bg_deep);
    draw_neon_button(tft, theme, kBtBack, "RETOUR", theme.accent_error, false);
    s.btinfo_last_check_ms = 0;
    s.btinfo_last_conn = false;
    s.btinfo_last_ble = false;
    s.btinfo_last_spp = false;
    s.btinfo_last_name[0] = '\0';
    s.btinfo_last_mac[0] = '\0';
    s.btinfo_last_artist[0] = '\0';
    s.btinfo_last_title[0] = '\0';
    s.btinfo_last_album[0] = '\0';

    page_btinfo_update(tft, theme, s, svc, now_ms);
}

void page_btinfo_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                        const UiServices &svc, int64_t now_ms) {
    if (s.btinfo_last_check_ms != 0 && (now_ms - s.btinfo_last_check_ms) < 500) {
        return;
    }
    s.btinfo_last_check_ms = now_ms;

    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    bool conn = false;
    bool ble = false;
    bool spp = false;
    char mac[18] = "N/A";
    char artist[64] = "";
    char title[64] = "";
    char album[64] = "";

    if (svc.bt != nullptr) {
        conn = svc.bt->is_a2dp_connected();
        ble = svc.bt->is_ble_connected();
        spp = svc.bt->is_spp_connected();
        svc.bt->get_device_mac(mac);
        bt::BtMetadata meta{};
        if (svc.bt->get_metadata(meta)) {
            if (conn) {
                std::snprintf(artist, sizeof(artist), "%.63s",
                              meta.artist[0] ? meta.artist : "Inconnu");
                std::snprintf(title, sizeof(title), "%.63s",
                              meta.title[0] ? meta.title : "Inconnu");
                std::snprintf(album, sizeof(album), "%.63s",
                              meta.album[0] ? meta.album : "Inconnu");
            }
        }
    }

    auto draw_fit = [&](int idx, const char *lbl, const char *val, uint16_t bg_ov, uint16_t val_ov) {
        char clipped[20];
        std::snprintf(clipped, sizeof(clipped), "%.19s", val ? val : "");
        if (std::strlen(clipped) > 15) {
            clipped[12] = '.';
            clipped[13] = '.';
            clipped[14] = '.';
            clipped[15] = '\0';
        }
        draw_labeled_rect(tft, theme, bt_info_rect(idx), lbl, clipped,
                          bg_ov, theme.text_secondary, val_ov, theme.border, 2, 2);
    };

    const bool changed = (s.btinfo_last_conn != conn || s.btinfo_last_ble != ble ||
                          s.btinfo_last_spp != spp ||
                          std::strncmp(s.btinfo_last_name, cfg.bt_name, sizeof(s.btinfo_last_name) - 1) != 0 ||
                          std::strcmp(s.btinfo_last_mac, mac) != 0 ||
                          std::strcmp(s.btinfo_last_artist, artist) != 0 ||
                          std::strcmp(s.btinfo_last_title, title) != 0 ||
                          std::strcmp(s.btinfo_last_album, album) != 0);
    if (!changed && s.btinfo_last_mac[0] != '\0') {
        return;
    }

    s.btinfo_last_conn = conn;
    s.btinfo_last_ble = ble;
    s.btinfo_last_spp = spp;
    std::snprintf(s.btinfo_last_name, sizeof(s.btinfo_last_name), "%.31s", cfg.bt_name);
    std::snprintf(s.btinfo_last_mac, sizeof(s.btinfo_last_mac), "%s", mac);
    std::snprintf(s.btinfo_last_artist, sizeof(s.btinfo_last_artist), "%s", artist);
    std::snprintf(s.btinfo_last_title, sizeof(s.btinfo_last_title), "%s", title);
    std::snprintf(s.btinfo_last_album, sizeof(s.btinfo_last_album), "%s", album);

    draw_fit(0, "Statut:", conn ? "Connecte" : "Deconnecte",
             conn ? theme.accent_success : theme.accent_error, kColorBlack);
    draw_fit(1, "Nom BT:", cfg.bt_name[0] ? cfg.bt_name : CONFIG_DSPROAMP_BT_DEFAULT_NAME,
             theme.bg_surface, theme.text_primary);
    draw_fit(2, "Artiste:", artist, theme.bg_surface, theme.text_primary);
    draw_fit(3, "Titre:", title, theme.bg_surface, theme.text_primary);
    draw_fit(4, "Album:", album, theme.bg_surface, theme.text_primary);

    char link_buf[24];
    std::snprintf(link_buf, sizeof(link_buf), "BLE:%d SPP:%d", ble ? 1 : 0, spp ? 1 : 0);
    draw_fit(5, mac, link_buf, theme.bg_surface, theme.text_primary);
}

bool page_btinfo_touch(int16_t x, int16_t y, UiState &s) {
    if (kBtBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    return false;
}

// =============================================================================
// Page General
// =============================================================================
void page_general_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    tft.fill_screen(theme.bg_deep);
    tft.draw_text("GENERALE", St7796Spi::kWidth / 2, 25, 3,
                  theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);

    const bool boot0 = hal::GpioCtrl::get_stm32_boot0();
    const bool spdif = hal::GpioCtrl::get_spdif_switch();
    const uint8_t hsb = gpio_get_level(pins::kStm32FrHsb) ? 1U : 0U;
    const uint8_t lsb = gpio_get_level(pins::kStm32FrLsb) ? 1U : 0U;

    draw_checkbox(tft, theme, kGenBoot0, "Mode Boot STM32", boot0);
    draw_checkbox(tft, theme, kGenSpdif, "Input SPDIF", spdif);
    draw_led_indicator(tft, theme, kGenLeds[0], "IO34", hsb != 0);
    draw_led_indicator(tft, theme, kGenLeds[1], "IO35", lsb != 0);
    draw_neon_button(tft, theme, kGenBack, "RETOUR", theme.accent_primary, false);

    s.gen_last_boot0 = boot0;
    s.gen_last_spdif = spdif;
    s.gen_last_hsb = hsb;
    s.gen_last_lsb = lsb;
}

void page_general_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    const bool boot0 = hal::GpioCtrl::get_stm32_boot0();
    const bool spdif = hal::GpioCtrl::get_spdif_switch();
    const uint8_t hsb = gpio_get_level(pins::kStm32FrHsb) ? 1U : 0U;
    const uint8_t lsb = gpio_get_level(pins::kStm32FrLsb) ? 1U : 0U;

    if (s.gen_last_boot0 != boot0) {
        draw_checkbox(tft, theme, kGenBoot0, "Mode Boot STM32", boot0);
        s.gen_last_boot0 = boot0;
    }
    if (s.gen_last_spdif != spdif) {
        draw_checkbox(tft, theme, kGenSpdif, "Input SPDIF", spdif);
        s.gen_last_spdif = spdif;
    }
    if (s.gen_last_hsb != hsb) {
        draw_led_indicator(tft, theme, kGenLeds[0], "IO34", hsb != 0);
        s.gen_last_hsb = hsb;
    }
    if (s.gen_last_lsb != lsb) {
        draw_led_indicator(tft, theme, kGenLeds[1], "IO35", lsb != 0);
        s.gen_last_lsb = lsb;
    }
}

bool page_general_touch(int16_t x, int16_t y, St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (kGenBoot0.contains(x, y)) {
        hal::GpioCtrl::toggle_stm32_boot0();
        const bool boot0 = hal::GpioCtrl::get_stm32_boot0();
        draw_checkbox(tft, theme, kGenBoot0, "Mode Boot STM32", boot0);
        s.gen_last_boot0 = boot0;
        return true;
    }
    if (kGenSpdif.contains(x, y)) {
        const bool next_spdif = !hal::GpioCtrl::get_spdif_switch();
        hal::GpioCtrl::set_spdif_switch(next_spdif);
        draw_checkbox(tft, theme, kGenSpdif, "Input SPDIF", next_spdif);
        s.gen_last_spdif = next_spdif;
        return true;
    }
    if (kGenBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
