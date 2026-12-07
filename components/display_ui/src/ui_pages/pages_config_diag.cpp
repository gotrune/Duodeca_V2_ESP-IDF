#include "ui_widgets.hpp"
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
// Page Système : 5 tuiles (2 colonnes) + nom de la map
constexpr int kConfigTileCount = 5;
constexpr Rect kRectsConfig[kConfigTileCount] = {
    {10, 8, 226, 77},    // 0: Ampli
    {244, 8, 226, 77},   // 1: Bluetooth
    {10, 93, 226, 77},   // 2: Ecran
    {244, 93, 226, 77},  // 3: General
    {10, 178, 226, 77},  // 4: Calibration
};
constexpr Rect kRectConfigMap{244, 178, 226, 77};

constexpr const char *kConfigTitles[kConfigTileCount] = {
    "AMPLI", "BLUETOOTH", "ECRAN", "GENERAL", "CALIBRATION",
};

constexpr Rect kRectsAmp[7] = {
    {10, 54, 226, 47},   // 0: Gain Ana AMP0
    {244, 54, 226, 47},  // 1: Gain Num AMP0
    {10, 109, 226, 47},  // 2: Gain Ana AMP1
    {244, 109, 226, 47}, // 3: Gain Num AMP1
    {10, 164, 226, 47},  // 4: Frequence FS
    {244, 164, 226, 47}, // 5: PWM Ampli
    {390, 219, 80, 38},  // 6: REG
};

constexpr Rect kErrZone{10, 218, 370, 42};

constexpr uint8_t kDisplayRegs[8] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x10, 0x11};

constexpr Rect kLcdRows[2] = {{10, 54, 460, 62}, {10, 124, 460, 62}};
constexpr Rect kLcdTheme{10, 194, 460, 62};
constexpr Rect kLcdThemePrev{94, 203, 44, 44};
constexpr Rect kLcdThemeNext{418, 203, 44, 44};

constexpr Rect kGenBoot0{10, 54, 460, 62};
constexpr Rect kGenSpdif{10, 124, 460, 62};
constexpr Rect kGenLeds[2] = {
    {10, 194, 226, 62},
    {244, 194, 226, 62},
};

Rect reg_cell_rect(int amp, int reg) {
    const int row = reg / 2;
    const int col = reg % 2;
    const int base_x = (amp == 0) ? 10 : 248;
    return Rect{static_cast<int16_t>(base_x + col * 114),
                static_cast<int16_t>(80 + row * 45), 108, 40};
}

Rect bt_info_rect(int idx) {
    return Rect{static_cast<int16_t>(10 + (idx % 2) * 234),
                static_cast<int16_t>(54 + (idx / 2) * 70), 226, 62};
}

Rect bt_edit_rect() {
    const Rect r = bt_info_rect(1);
    return Rect{static_cast<int16_t>(r.x + r.w - 76), static_cast<int16_t>(r.y + 11), 68, 40};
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
    tft.draw_text(hex, r.center_x(), r.center_y(), 2,
                  theme.text_primary, theme.bg_surface, TextDatum::MiddleCenter);
}

void draw_switch_row(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label, bool on) {
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.border);
    tft.draw_text(label, r.x + 14, r.center_y(), 2, theme.text_primary, theme.bg_surface, TextDatum::MiddleLeft);
    draw_toggle_switch(tft, theme, static_cast<int16_t>(r.x + r.w - 64), static_cast<int16_t>(r.center_y() - 13), on);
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
    static constexpr PageId kPages[kConfigTileCount] = {
        PageId::Amp, PageId::BluetoothInfo, PageId::LcdConfig, PageId::General, PageId::Calib,
    };
    (void)svc;
    if (idx >= 0 && idx < kConfigTileCount) {
        request_page(s, kPages[idx]);
    }
}

void page_config_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (!s.ir_config_active) {
        s.ir_config_active = true;
    }
    if (s.ir_config_index < 0 || s.ir_config_index >= kConfigTileCount) {
        s.ir_config_index = 0;
    }
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Config, svc);

    // Map DSP active (son nom est celui donné dans l'appli)
    const Rect &m = kRectConfigMap;
    tft.draw_round_rect(m.x, m.y, m.w, m.h, 12, theme.border);
    tft.draw_text("Map DSP", m.x + 12, m.center_y() - 12, 1, theme.text_muted, theme.bg_deep, TextDatum::MiddleLeft);
    char map_name[18];
    std::snprintf(map_name, sizeof(map_name), "%.17s", map_view().map_name);
    tft.draw_text(map_name, m.x + 12, m.center_y() + 6, 2, theme.text_secondary, theme.bg_deep,
                  TextDatum::MiddleLeft);
    s.config_page.last_ir_idx = -1;
    page_config_update(tft, theme, s, svc);
}

void page_config_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (s.config_page.last_ir_idx == s.ir_config_index) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;
    for (int i = 0; i < kConfigTileCount; ++i) {
        if (s.config_page.last_ir_idx >= 0 && i != s.config_page.last_ir_idx && i != s.ir_config_index) {
            continue;
        }
        char sub[32] = "";
        switch (i) {
            case 0:
                std::snprintf(sub, sizeof(sub), "%s", kSampleRateNames[(cfg.framerate <= 3) ? cfg.framerate : 1]);
                break;
            case 1:
                std::snprintf(sub, sizeof(sub), "%s",
                              (svc.bt != nullptr && svc.bt->is_a2dp_connected()) ? "Connecté" : "Déconnecté");
                break;
            case 2:
                std::snprintf(sub, sizeof(sub), "%s", theme.name);
                break;
            case 3:
                std::snprintf(sub, sizeof(sub), "SPDIF %s", hal::GpioCtrl::get_spdif_switch() ? "On" : "Off");
                break;
            default:
                std::snprintf(sub, sizeof(sub), "Écran tactile");
                break;
        }
        const Rect &r = kRectsConfig[i];
        const bool hl = (i == s.ir_config_index);
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 12, theme.bg_surface);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 12, hl ? theme.accent_primary : theme.border);
        tft.draw_text(kConfigTitles[i], r.x + 18, r.center_y() - 10, 2, theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleLeft);
        tft.draw_text(sub, r.x + 18, r.center_y() + 14, 1, theme.text_secondary, theme.bg_surface,
                      TextDatum::MiddleLeft);
        tft.draw_text(">", r.x + r.w - 18, r.center_y(), 2, theme.accent_primary, theme.bg_surface,
                      TextDatum::MiddleCenter);
    }
    s.config_page.last_ir_idx = s.ir_config_index;
}

bool page_config_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, int64_t now_ms) {
    (void)now_ms;
    if (tab_bar_touch(x, y, PageId::Config, s, svc)) {
        return true;
    }
    for (int i = 0; i < kConfigTileCount; ++i) {
        if (kRectsConfig[i].contains(x, y)) {
            s.ir_config_index = i;
            open_config_submenu_by_index(i, s, svc);
            return true;
        }
    }
    return false;
}

// =============================================================================
// Page Amp
// =============================================================================
void page_amp_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Amp, svc);
    draw_sub_header(tft, theme, "AMPLI");
    draw_neon_button(tft, theme, kRectsAmp[6], "REG", theme.accent_secondary, false);
    tft.draw_text("A1", 10, 238, 1, theme.text_secondary, theme.bg_deep, TextDatum::MiddleLeft);
    tft.draw_text("A2", 196, 238, 1, theme.text_secondary, theme.bg_deep, TextDatum::MiddleLeft);

    s.amp.last_field = -1;
    s.amp.last_a1 = s.amp.last_d1 = 255;
    s.amp.last_a2 = s.amp.last_d2 = 255;
    s.amp.last_pwm = s.amp.last_fs = 255;
    std::memset(s.amp.last_errors, 255, sizeof(s.amp.last_errors));
    s.amp.last_err_check_ms = 0;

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

    const bool force = (s.selected_amp_field != s.amp.last_field);
    if (force) {
        s.amp.last_field = s.selected_amp_field;
    }

    auto draw_amp_box = [&](int idx, const char *lbl, const char *val, bool hl) {
        draw_param_card(tft, theme, kRectsAmp[idx], lbl, val, hl);
    };

    if (force || s.amp.last_a1 != a1) {
        draw_amp_box(0, "Gain analogique Ampli 1", kAnalogGainNames[a1], s.selected_amp_field == 0);
        s.amp.last_a1 = a1;
    }
    if (force || s.amp.last_d1 != d1) {
        draw_amp_box(1, "Gain numérique Ampli 1", kDigitalGainNames[d1], s.selected_amp_field == 1);
        s.amp.last_d1 = d1;
    }
    if (force || s.amp.last_a2 != a2) {
        draw_amp_box(2, "Gain analogique Ampli 2", kAnalogGainNames[a2], s.selected_amp_field == 2);
        s.amp.last_a2 = a2;
    }
    if (force || s.amp.last_d2 != d2) {
        draw_amp_box(3, "Gain numérique Ampli 2", kDigitalGainNames[d2], s.selected_amp_field == 3);
        s.amp.last_d2 = d2;
    }
    if (force || s.amp.last_fs != fs) {
        draw_amp_box(4, "Fréquence FS", kSampleRateNames[fs], s.selected_amp_field == 4);
        s.amp.last_fs = fs;
    }
    if (force || s.amp.last_pwm != pwm) {
        char pwm_txt[10];
        std::snprintf(pwm_txt, sizeof(pwm_txt), "x%d", kPwmMultipliers[pwm]);
        draw_amp_box(5, "PWM ampli", pwm_txt, s.selected_amp_field == 5);
        s.amp.last_pwm = pwm;
    }

    if (svc.amps != nullptr && (s.amp.last_err_check_ms == 0 || (now_ms - s.amp.last_err_check_ms) >= 5000)) {
        s.amp.last_err_check_ms = now_ms;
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
            for (int e = 0; e < 4; ++e) {
                if (s.amp.last_errors[amp][e] != cur[e]) {
                    s.amp.last_errors[amp][e] = cur[e];
                    const int16_t x = static_cast<int16_t>(28 + amp * 186 + e * 41);
                    constexpr int16_t y = 223;
                    const uint16_t col = cur[e] ? theme.accent_error : theme.accent_success;
                    tft.fill_round_rect(x, y, 38, 30, 4, col);
                    tft.draw_round_rect(x, y, 38, 30, 4, theme.border);
                    tft.draw_text(kErrLabels[e], static_cast<int16_t>(x + 19),
                                  static_cast<int16_t>(y + 15), 1,
                                  kColorBlack, col, TextDatum::MiddleCenter);
                }
            }
        }
    }
}

bool page_amp_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Amp, s, svc)) {
        return true;
    }
    if (kRectSubBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    if (kRectsAmp[6].contains(x, y)) {
        request_page(s, PageId::Registers);
        return true;
    }
    if (kErrZone.contains(x, y) && svc.amps != nullptr) {
        ui_amp_reset_oce(svc);
        s.amp.last_err_check_ms = 0;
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
        ui_amp_set_gain(svc, next, false, static_cast<uint8_t>(amp::AmpIndex::kAmp0));
        return true;
    }
    if (kRectsAmp[1].contains(x, y)) {
        s.selected_amp_field = 1;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[0][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4) + 1) % 4);
        ui_amp_set_gain(svc, next, true, static_cast<uint8_t>(amp::AmpIndex::kAmp0));
        return true;
    }
    if (kRectsAmp[2].contains(x, y)) {
        s.selected_amp_field = 2;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[1][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2) + 1) % 3);
        ui_amp_set_gain(svc, next, false, static_cast<uint8_t>(amp::AmpIndex::kAmp1));
        return true;
    }
    if (kRectsAmp[3].contains(x, y)) {
        s.selected_amp_field = 3;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[1][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4) + 1) % 4);
        ui_amp_set_gain(svc, next, true, static_cast<uint8_t>(amp::AmpIndex::kAmp1));
        return true;
    }
    if (kRectsAmp[4].contains(x, y) && svc.audio != nullptr) {
        s.selected_amp_field = 4;
        const uint8_t next_fs = static_cast<uint8_t>(
            (static_cast<uint8_t>(svc.audio->current_sample_rate()) + 1U) % 4U);
        ui_select_sample_rate(svc, static_cast<uint8_t>(next_fs));
        return true;
    }
    if (kRectsAmp[5].contains(x, y)) {
        s.selected_amp_field = 5;
        const uint8_t next = static_cast<uint8_t>(
            (((regs[0][static_cast<size_t>(amp::Register::AnalogControl)] & 0x70) >> 4) + 1) % 8);
        ui_amp_set_pwm(svc, next);
        return true;
    }
    return false;
}

// =============================================================================
// Page Registers
// =============================================================================
void page_registers_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Registers, svc);
    draw_sub_header(tft, theme, "REGISTRES");
    tft.draw_text("Ampli 1", 121, 65, 2, theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
    tft.draw_text("Ampli 2", 359, 65, 2, theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);

    std::memset(s.reg.last_vals, 255, sizeof(s.reg.last_vals));
    s.reg.last_check_ms = 0;
    for (int amp = 0; amp < 2; ++amp) {
        for (int r = 0; r < 8; ++r) {
            draw_reg_cell(tft, theme, amp, r, 0xFF);
        }
    }
}

void page_registers_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                           const UiServices &svc, int64_t now_ms) {
    if (svc.amps == nullptr ||
        (s.reg.last_check_ms != 0 && (now_ms - s.reg.last_check_ms) < 1000)) {
        return;
    }
    s.reg.last_check_ms = now_ms;

    for (int amp = 0; amp < 2; ++amp) {
        const auto amp_idx = static_cast<amp::AmpIndex>(amp);
        for (int r = 0; r < 8; ++r) {
            uint8_t val = 0xFF;
            if (svc.amps->is_present(amp_idx)) {
                (void)svc.amps->read_register(amp_idx, kDisplayRegs[r], &val);
            }
            if (s.reg.last_vals[amp][r] != val) {
                s.reg.last_vals[amp][r] = val;
                draw_reg_cell(tft, theme, amp, r, val);
            }
        }
    }
}

bool page_registers_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Registers, s, svc)) {
        return true;
    }
    if (kRectSubBack.contains(x, y)) {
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
    if (s.selected_lcd_field < 0 || s.selected_lcd_field > 2) {
        s.selected_lcd_field = 0;
    }
    (void)now_ms;
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::LcdConfig, svc);
    draw_sub_header(tft, theme, "ECRAN");
    tft.fill_round_rect(kLcdTheme.x, kLcdTheme.y, kLcdTheme.w, kLcdTheme.h, 10, theme.bg_surface);
    tft.draw_round_rect(kLcdTheme.x, kLcdTheme.y, kLcdTheme.w, kLcdTheme.h, 10, theme.border);
    tft.draw_text("Thème", kLcdTheme.x + 12, kLcdTheme.center_y(), 2, theme.text_secondary, theme.bg_surface,
                  TextDatum::MiddleLeft);
    draw_flat_button(tft, theme, kLcdThemePrev, "<", theme.accent_secondary);
    draw_flat_button(tft, theme, kLcdThemeNext, ">", theme.accent_secondary);

    s.lcdcfg.last_field = -1;
    s.lcdcfg.last_brightness = 255;
    s.lcdcfg.last_timeout_ms = 0xFFFF;
    s.lcdcfg.last_theme = 255;

    page_lcdcfg_update(tft, theme, s, svc);
}

void page_lcdcfg_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    const bool force_field = (s.selected_lcd_field != s.lcdcfg.last_field);
    if (force_field || cfg.lcd.brightness != s.lcdcfg.last_brightness) {
        char txt[8];
        std::snprintf(txt, sizeof(txt), "%u %%",
                      static_cast<unsigned>((cfg.lcd.brightness * 100U + 127U) / 255U));
        draw_slider_row(tft, theme, kLcdRows[0], "Luminosité", txt, static_cast<float>(cfg.lcd.brightness), 5.0f,
                        255.0f, s.selected_lcd_field == 0, force_field);
        s.lcdcfg.last_brightness = cfg.lcd.brightness;
    }
    if (force_field || cfg.lcd.timeout_ms != s.lcdcfg.last_timeout_ms) {
        const int sec = std::clamp<int>(cfg.lcd.timeout_ms / 1000, 1, 61);
        char txt[12];
        if (sec >= 61) {
            std::snprintf(txt, sizeof(txt), "Toujours");
        } else {
            std::snprintf(txt, sizeof(txt), "%d s", sec);
        }
        draw_slider_row(tft, theme, kLcdRows[1], "Veille", txt, static_cast<float>(sec), 1.0f, 61.0f,
                        s.selected_lcd_field == 1, force_field);
        s.lcdcfg.last_timeout_ms = cfg.lcd.timeout_ms;
    }
    if (force_field) {
        draw_focus_ring(tft, theme, kLcdTheme, s.selected_lcd_field == 2);
    }
    if (cfg.lcd.theme_id != s.lcdcfg.last_theme) {
        tft.draw_text(theme.name, 278, kLcdTheme.center_y(), 2, theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleCenter);
        s.lcdcfg.last_theme = cfg.lcd.theme_id;
    }

    if (force_field) {
        s.lcdcfg.last_field = s.selected_lcd_field;
    }
}

bool page_lcdcfg_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, bool &theme_changed) {
    theme_changed = false;
    if (tab_bar_touch(x, y, PageId::LcdConfig, s, svc)) {
        return true;
    }
    if (kRectSubBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    if (svc.config == nullptr) {
        return false;
    }

    auto set_brightness = [&](int val) {
        const uint8_t br = static_cast<uint8_t>(std::clamp(val, 5, 255));
        svc.config->update(cfg::SaveMask::LcdCfg, [&](cfg::AppConfig &c) {
            c.lcd.brightness = br;
        });
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
        hal::GpioCtrl::set_backlight(br);
#endif
    };

    auto set_timeout_sec = [&](int sec) {
        const uint16_t ms = static_cast<uint16_t>(std::clamp(sec, 1, 61) * 1000);
        svc.config->update(cfg::SaveMask::LcdCfg, [&](cfg::AppConfig &c) {
            c.lcd.timeout_ms = ms;
        });
    };

    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    for (int f = 0; f < 2; ++f) {
        float norm = 0.0f;
        const RowHit hit = slider_row_hit(kLcdRows[f], x, y, norm);
        if (hit == RowHit::None) {
            continue;
        }
        s.selected_lcd_field = f;
        const int cur = (f == 0) ? static_cast<int>(cfg.lcd.brightness) : static_cast<int>(cfg.lcd.timeout_ms / 1000);
        int next = cur;
        if (hit == RowHit::Minus) {
            next = cur - ((f == 0) ? 5 : 1);
        } else if (hit == RowHit::Plus) {
            next = cur + ((f == 0) ? 5 : 1);
        } else if (hit == RowHit::Slider) {
            next = static_cast<int>((f == 0) ? 5.0f + norm * 250.0f : 1.0f + norm * 60.0f);
        } else {
            return true;
        }
        s.touch_repeatable = true;
        if (f == 0) {
            set_brightness(next);
        } else {
            set_timeout_sec(next);
        }
        return true;
    }
    if (kLcdThemePrev.contains(x, y) || kLcdThemeNext.contains(x, y)) {
        s.selected_lcd_field = 2;
        lcd_toggle_theme(s, svc);
        theme_changed = true;
        return true;
    }
    return false;
}

void lcd_toggle_theme(UiState &s, const UiServices &svc) {
    if (svc.config == nullptr) {
        return;
    }
    // Bascule à partir du thème affiché (la config peut ne pas encore le refléter)
    const uint8_t next_theme = (s.theme_id == ThemeId::Classic) ? 1U : 0U;
    svc.config->update(cfg::SaveMask::LcdCfg, [&](cfg::AppConfig &c) {
        c.lcd.theme_id = next_theme;
    });
    s.theme_id = static_cast<ThemeId>(next_theme);
}

// =============================================================================
// Page BluetoothInfo
// =============================================================================
void page_btinfo_begin(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiServices &svc, int64_t now_ms) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::BluetoothInfo, svc);
    draw_sub_header(tft, theme, "BLUETOOTH");
    s.btinfo.last_check_ms = 0;
    s.btinfo.last_conn = false;
    s.btinfo.last_ble = false;
    s.btinfo.last_spp = false;
    s.btinfo.last_name[0] = '\0';
    s.btinfo.last_mac[0] = '\0';
    s.btinfo.last_artist[0] = '\0';
    s.btinfo.last_title[0] = '\0';
    s.btinfo.last_album[0] = '\0';
    s.btinfo.last_pair_s = 0xFFFFFFFFu;

    page_btinfo_update(tft, theme, s, svc, now_ms);
}

void page_btinfo_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                        const UiServices &svc, int64_t now_ms) {
    if (s.btinfo.last_check_ms != 0 && (now_ms - s.btinfo.last_check_ms) < 250) {
        return;
    }
    s.btinfo.last_check_ms = now_ms;

    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    bool conn = false;
    bool ble = false;
    bool spp = false;
    char mac[18] = "N/A";
    char artist[64] = "";
    char title[64] = "";
    char album[64] = "";
    uint32_t pair_s = 0;

    if (svc.bt != nullptr) {
        pair_s = svc.bt->pairing_seconds_left();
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

    auto draw_fit = [&](int idx, const char *lbl, const char *val) {
        char clipped[20];
        std::snprintf(clipped, sizeof(clipped), "%.19s", val ? val : "");
        if (std::strlen(clipped) > 15) {
            clipped[12] = '.';
            clipped[13] = '.';
            clipped[14] = '.';
            clipped[15] = '\0';
        }
        draw_param_card(tft, theme, bt_info_rect(idx), lbl, clipped, false);
    };

    const bool changed = (s.btinfo.last_conn != conn || s.btinfo.last_ble != ble ||
                          s.btinfo.last_spp != spp ||
                          std::strncmp(s.btinfo.last_name, cfg.bt_name, sizeof(s.btinfo.last_name) - 1) != 0 ||
                          std::strcmp(s.btinfo.last_mac, mac) != 0 ||
                          std::strcmp(s.btinfo.last_artist, artist) != 0 ||
                          std::strcmp(s.btinfo.last_title, title) != 0 ||
                          std::strcmp(s.btinfo.last_album, album) != 0 ||
                          s.btinfo.last_pair_s != pair_s);
    if (!changed && s.btinfo.last_mac[0] != '\0') {
        return;
    }

    s.btinfo.last_conn = conn;
    s.btinfo.last_ble = ble;
    s.btinfo.last_spp = spp;
    std::snprintf(s.btinfo.last_name, sizeof(s.btinfo.last_name), "%.31s", cfg.bt_name);
    std::snprintf(s.btinfo.last_mac, sizeof(s.btinfo.last_mac), "%s", mac);
    std::snprintf(s.btinfo.last_artist, sizeof(s.btinfo.last_artist), "%s", artist);
    std::snprintf(s.btinfo.last_title, sizeof(s.btinfo.last_title), "%s", title);
    std::snprintf(s.btinfo.last_album, sizeof(s.btinfo.last_album), "%s", album);
    s.btinfo.last_pair_s = pair_s;

    {
        const Rect r = bt_info_rect(0);
        const uint16_t bg = conn ? theme.accent_success : theme.accent_error;
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, bg);
        char lbl[32];
        std::snprintf(lbl, sizeof(lbl), "Statut  BLE:%d SPP:%d", ble ? 1 : 0, spp ? 1 : 0);
        tft.draw_text(lbl, r.x + 10, r.y + 7, 1, kColorBlack, bg, TextDatum::TopLeft);
        tft.draw_text(conn ? "Connecté" : "Déconnecté", r.center_x(), r.center_y() + 7, 2, kColorBlack, bg,
                      TextDatum::MiddleCenter);
    }
    {
        const Rect r = bt_info_rect(1);
        const char *name = cfg.bt_name[0] ? cfg.bt_name : CONFIG_DSPROAMP_BT_DEFAULT_NAME;
        const bool small = std::strlen(name) > 11;
        char clipped[24];
        std::snprintf(clipped, sizeof(clipped), "%.22s", name);
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.border);
        tft.draw_text("Nom BT", r.x + 10, r.y + 7, 1, theme.text_secondary, theme.bg_surface, TextDatum::TopLeft);
        tft.draw_text(clipped, r.x + 10, r.center_y() + 7, small ? 1 : 2, theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleLeft);
        const Rect e = bt_edit_rect();
        tft.draw_round_rect(e.x, e.y, e.w, e.h, 14, theme.accent_secondary);
        tft.draw_text("EDIT", e.center_x(), e.center_y(), 2, theme.accent_secondary, theme.bg_surface,
                      TextDatum::MiddleCenter);
    }
    draw_fit(2, "Artiste", artist);
    draw_fit(3, "Titre", title);
    draw_fit(4, "Album", album);

    {
        // Fenêtre d'appairage des nouveaux appareils : toucher la case pour l'ouvrir (2 min)
        const Rect r = bt_info_rect(5);
        const bool open = pair_s > 0;
        const uint16_t bg = open ? theme.accent_primary : theme.bg_surface;
        const uint16_t fg = open ? kColorBlack : theme.accent_secondary;
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, bg);
        if (!open) {
            tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.accent_secondary);
        }
        tft.draw_text(mac, r.x + 10, r.y + 7, 1, open ? kColorBlack : theme.text_secondary, bg,
                      TextDatum::TopLeft);
        char val[24];
        if (open) {
            std::snprintf(val, sizeof(val), "Appairage %lus", static_cast<unsigned long>(pair_s));
        } else {
            std::snprintf(val, sizeof(val), "APPAIRER");
        }
        tft.draw_text(val, r.center_x(), r.center_y() + 7, 2, fg, bg, TextDatum::MiddleCenter);
    }
}

void btinfo_edit_name(UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    open_azerty_keyboard(s, s.scratch_cfg.bt_name, 20);
}

bool page_btinfo_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::BluetoothInfo, s, svc)) {
        return true;
    }
    if (bt_edit_rect().contains(x, y)) {
        btinfo_edit_name(s, svc);
        return true;
    }
    if (bt_info_rect(5).contains(x, y) && svc.bt != nullptr) {
        // Ouvre la fenêtre d'appairage (ou la ferme si elle l'est déjà)
        if (svc.bt->is_pairing_open()) {
            svc.bt->close_pairing_window();
        } else {
            svc.bt->open_pairing_window();
        }
        s.btinfo.last_check_ms = 0;
        return true;
    }
    if (kRectSubBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    return false;
}

// =============================================================================
// Page General
// =============================================================================
void page_general_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::General, svc);
    draw_sub_header(tft, theme, "GENERAL");

    const bool boot0 = hal::GpioCtrl::get_stm32_boot0();
    const bool spdif = hal::GpioCtrl::get_spdif_switch();
    const uint8_t hsb = gpio_get_level(pins::kStm32FrHsb) ? 1U : 0U;
    const uint8_t lsb = gpio_get_level(pins::kStm32FrLsb) ? 1U : 0U;

    draw_switch_row(tft, theme, kGenBoot0, "Mode Boot STM32", boot0);
    draw_switch_row(tft, theme, kGenSpdif, "Entrée SPDIF", spdif);
    draw_led_indicator(tft, theme, kGenLeds[0], "IO34", hsb != 0);
    draw_led_indicator(tft, theme, kGenLeds[1], "IO35", lsb != 0);

    s.gen.last_boot0 = boot0;
    s.gen.last_spdif = spdif;
    s.gen.last_hsb = hsb;
    s.gen.last_lsb = lsb;
    s.gen.last_field = -1;
    page_general_update(tft, theme, s);
}

void general_toggle(UiState &s) {
    if (s.gen.field == 0) {
        hal::GpioCtrl::toggle_stm32_boot0();
    } else {
        hal::GpioCtrl::set_spdif_switch(!hal::GpioCtrl::get_spdif_switch());
    }
}

void page_general_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    const bool boot0 = hal::GpioCtrl::get_stm32_boot0();
    const bool spdif = hal::GpioCtrl::get_spdif_switch();
    const uint8_t hsb = gpio_get_level(pins::kStm32FrHsb) ? 1U : 0U;
    const uint8_t lsb = gpio_get_level(pins::kStm32FrLsb) ? 1U : 0U;

    if (s.gen.last_boot0 != boot0) {
        draw_switch_row(tft, theme, kGenBoot0, "Mode Boot STM32", boot0);
        s.gen.last_boot0 = boot0;
    }
    if (s.gen.last_spdif != spdif) {
        draw_switch_row(tft, theme, kGenSpdif, "Entrée SPDIF", spdif);
        s.gen.last_spdif = spdif;
    }
    if (s.gen.last_hsb != hsb) {
        draw_led_indicator(tft, theme, kGenLeds[0], "IO34", hsb != 0);
        s.gen.last_hsb = hsb;
    }
    if (s.gen.last_lsb != lsb) {
        draw_led_indicator(tft, theme, kGenLeds[1], "IO35", lsb != 0);
        s.gen.last_lsb = lsb;
    }
    if (s.gen.last_field != s.gen.field) {  // cadre télécommande (l'ancien d'abord : les cadres se touchent)
        draw_focus_ring(tft, theme, kGenBoot0, false);
        draw_focus_ring(tft, theme, kGenSpdif, false);
        draw_focus_ring(tft, theme, (s.gen.field == 0) ? kGenBoot0 : kGenSpdif, true);
        s.gen.last_field = s.gen.field;
    }
}

bool page_general_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::General, s, svc)) {
        return true;
    }
    if (kRectSubBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    // L'affichage suit l'état réel des broches (page_general_update)
    if (kGenBoot0.contains(x, y) || kGenSpdif.contains(x, y)) {
        s.gen.field = kGenBoot0.contains(x, y) ? 0 : 1;
        general_toggle(s);
        return true;
    }
    return false;
}

// =============================================================================
// Confirmation d'appairage Bluetooth (code SSP à 6 chiffres, comme l'ancien firmware)
// =============================================================================
namespace {
constexpr Rect kPairAccept{40, 226, 180, 56};
constexpr Rect kPairRefuse{260, 226, 180, 56};
}  // namespace

void draw_pairing_buttons(St7796Spi &tft, const UiTheme &theme, int focus) {
    draw_flat_button(tft, theme, kPairAccept, "ACCEPTER", theme.accent_success);
    draw_flat_button(tft, theme, kPairRefuse, "REFUSER", theme.accent_error);
    draw_focus_ring(tft, theme, kPairAccept, focus == 0);
    draw_focus_ring(tft, theme, kPairRefuse, focus == 1);
}

void draw_pairing_screen(St7796Spi &tft, const UiTheme &theme, uint32_t code, int focus) {
    tft.fill_screen(theme.bg_deep);
    tft.draw_text("APPAIRAGE BLUETOOTH", St7796Spi::kWidth / 2, 28, 3, theme.text_primary,
                  theme.bg_deep, TextDatum::MiddleCenter);
    tft.draw_text("Verifiez que le meme code", St7796Spi::kWidth / 2, 72, 2,
                  theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);
    tft.draw_text("s'affiche sur l'appareil :", St7796Spi::kWidth / 2, 96, 2,
                  theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);

    char digits[8];
    std::snprintf(digits, sizeof(digits), "%03lu %03lu",
                  static_cast<unsigned long>((code / 1000U) % 1000U),
                  static_cast<unsigned long>(code % 1000U));
    tft.fill_round_rect(70, 124, 340, 80, 14, theme.bg_surface);
    tft.draw_round_rect(70, 124, 340, 80, 14, theme.accent_primary);
    tft.draw_text(digits, St7796Spi::kWidth / 2, 164, 7, theme.accent_primary, theme.bg_surface,
                  TextDatum::MiddleCenter);

    draw_pairing_buttons(tft, theme, focus);
    tft.draw_text("OK : valider    MENU : refuser", St7796Spi::kWidth / 2, 304, 1,
                  theme.text_muted, theme.bg_deep, TextDatum::MiddleCenter);
}

int pairing_screen_hit(int16_t x, int16_t y) {
    if (kPairAccept.contains(x, y)) {
        return 0;
    }
    if (kPairRefuse.contains(x, y)) {
        return 1;
    }
    return -1;
}

}  // namespace dsproamp::ui
