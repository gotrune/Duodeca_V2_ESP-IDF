#include "ui_internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "adau1701.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace dsproamp::ui {

namespace {
constexpr float kPiF = 3.14159265f;
constexpr float kDegToRad = kPiF / 180.0f;
}  // namespace

bool snapshot_config(const UiServices &svc, cfg::AppConfig &out_cfg) {
    if (svc.config == nullptr) {
        out_cfg = cfg::AppConfig{};
        return false;
    }
    SemaphoreHandle_t mtx = svc.config->mutex();
    if (mtx != nullptr && xSemaphoreTake(mtx, pdMS_TO_TICKS(20)) != pdTRUE) {
        return false;
    }
    out_cfg = svc.config->config();
    if (mtx != nullptr) {
        xSemaphoreGive(mtx);
    }
    return true;
}

void open_numeric_keypad(UiState &s, const char *title, KeypadTarget target,
                         uint8_t eq_idx, const char *init_val, uint8_t max_len,
                         bool dec_allowed, bool neg_allowed, PageId return_page) {
    std::snprintf(s.keypad_title, sizeof(s.keypad_title), "%s",
                  (title != nullptr) ? title : "");
    std::snprintf(s.keypad_val, sizeof(s.keypad_val), "%s",
                  (init_val != nullptr) ? init_val : "0");
    s.keypad_last_val[0] = '\0';
    s.keypad_target = target;
    s.keypad_eq_idx = eq_idx;
    s.keypad_max_len = std::min<uint8_t>(max_len, sizeof(s.keypad_val) - 1);
    s.keypad_dec = dec_allowed;
    s.keypad_neg = neg_allowed;
    s.keypad_return_page = return_page;
    request_page(s, PageId::NumericKeypad);
}

void open_azerty_keyboard(UiState &s, const char *initial_text, uint8_t max_len) {
    const char *src = (initial_text != nullptr) ? initial_text : "";
    std::snprintf(s.azerty_text, sizeof(s.azerty_text), "%s", src);
    std::snprintf(s.azerty_orig_text, sizeof(s.azerty_orig_text), "%s", src);
    s.azerty_last_text[0] = '\0';
    s.azerty_max_len = std::min<uint8_t>(max_len, sizeof(s.azerty_text) - 1);
    request_page(s, PageId::AzertyKeyboard);
}

void draw_circular_gauge(St7796Spi &tft, const UiTheme &theme, const GaugeConfig &cfg,
                         float value, bool highlighted, bool full_clear,
                         int16_t *io_last_active_steps) {
    const float span = std::max(cfg.max_value - cfg.min_value, 1e-3f);
    const float norm = std::clamp((value - cfg.min_value) / span, 0.0f, 1.0f);

    // Sommets quantifiés sur un pas fixe de 1.5° (180 segments sur 270°) pour zéro frange
    constexpr float kStepDeg = 1.5f;
    const int total_steps = std::max(
        1, static_cast<int>(std::round(static_cast<float>(cfg.end_angle - cfg.start_angle) / kStepDeg)));
    const int active_steps = static_cast<int>(std::round(norm * static_cast<float>(total_steps)));
    const float active_end_deg =
        static_cast<float>(cfg.start_angle) + static_cast<float>(active_steps) * kStepDeg;

    const bool has_prev = (!full_clear && io_last_active_steps != nullptr &&
                           *io_last_active_steps >= 0 && *io_last_active_steps <= total_steps);
    const int16_t disk_r = cfg.show_value ? static_cast<int16_t>(cfg.inner_radius - 4) : 0;

    if (full_clear || !has_prev) {
        // Rendu intégral en une seule passe SPI DMA (~30 ms)
        tft.draw_arc_gauge(cfg.cx, cfg.cy, cfg.inner_radius, cfg.outer_radius,
                           cfg.start_angle, cfg.end_angle, active_end_deg,
                           cfg.active_color, cfg.inactive_color, theme.bg_deep,
                           disk_r, theme.bg_surface);
    } else if (*io_last_active_steps != active_steps) {
        // Mise à jour incrémentale au pixel exact (même formule que le rendu complet, zéro artefact)
        const int prev = *io_last_active_steps;
        const float deg_a =
            static_cast<float>(cfg.start_angle) + static_cast<float>(std::min(prev, active_steps)) * kStepDeg - 2.0f;
        const float deg_b =
            static_cast<float>(cfg.start_angle) + static_cast<float>(std::max(prev, active_steps)) * kStepDeg + 2.0f;
        if ((deg_b - deg_a) >= 45.0f) {
            tft.draw_arc_gauge(cfg.cx, cfg.cy, cfg.inner_radius, cfg.outer_radius,
                               cfg.start_angle, cfg.end_angle, active_end_deg,
                               cfg.active_color, cfg.inactive_color, theme.bg_deep,
                               disk_r, theme.bg_surface);
        } else {
            int16_t bx0 = St7796Spi::kWidth;
            int16_t by0 = St7796Spi::kHeight;
            int16_t bx1 = 0;
            int16_t by1 = 0;
            const float sample_degs[3] = {deg_a, 0.5f * (deg_a + deg_b), deg_b};
            for (float d : sample_degs) {
                const float rad = d * kDegToRad;
                const float c = std::cos(rad);
                const float s = std::sin(rad);
                const int16_t xi = static_cast<int16_t>(cfg.cx + static_cast<float>(cfg.inner_radius) * c);
                const int16_t yi = static_cast<int16_t>(cfg.cy + static_cast<float>(cfg.inner_radius) * s);
                const int16_t xo = static_cast<int16_t>(cfg.cx + static_cast<float>(cfg.outer_radius) * c);
                const int16_t yo = static_cast<int16_t>(cfg.cy + static_cast<float>(cfg.outer_radius) * s);
                bx0 = std::min(bx0, std::min(xi, xo));
                by0 = std::min(by0, std::min(yi, yo));
                bx1 = std::max(bx1, std::max(xi, xo));
                by1 = std::max(by1, std::max(yi, yo));
            }
            bx0 = std::max<int16_t>(0, static_cast<int16_t>(bx0 - 4));
            by0 = std::max<int16_t>(0, static_cast<int16_t>(by0 - 4));
            bx1 = std::min<int16_t>(St7796Spi::kWidth - 1, static_cast<int16_t>(bx1 + 4));
            by1 = std::min<int16_t>(St7796Spi::kHeight - 1, static_cast<int16_t>(by1 + 4));
            tft.draw_arc_gauge(cfg.cx, cfg.cy, cfg.inner_radius, cfg.outer_radius,
                               cfg.start_angle, cfg.end_angle, active_end_deg,
                               cfg.active_color, cfg.inactive_color, theme.bg_deep,
                               disk_r, theme.bg_surface, bx0, by0, bx1, by1);
        }
    }

    if (io_last_active_steps != nullptr) {
        *io_last_active_steps = static_cast<int16_t>(active_steps);
    }

    if (cfg.show_value) {
        char raw_val[12];
        if (std::fabs(value) >= 100.0f) {
            std::snprintf(raw_val, sizeof(raw_val), "%d", static_cast<int>(value));
        } else {
            std::snprintf(raw_val, sizeof(raw_val), "%.1f", static_cast<double>(value));
        }
        // Padding fixe pour effacer proprement les anciens chiffres sans flash du disque
        char padded_val[16];
        std::snprintf(padded_val, sizeof(padded_val), " %s ", raw_val);
        tft.fill_rect(static_cast<int16_t>(cfg.cx - 60), static_cast<int16_t>(cfg.cy - 19),
                      120, 27, theme.bg_surface);
        const uint16_t val_fg = highlighted ? kColorAccentRed : theme.text_primary;
        tft.draw_text(padded_val, cfg.cx, static_cast<int16_t>(cfg.cy - 5), 3,
                      val_fg, theme.bg_surface, TextDatum::MiddleCenter);
        tft.draw_text(cfg.unit ? cfg.unit : "dB", cfg.cx,
                      static_cast<int16_t>(cfg.cy + 18), 1,
                      theme.text_secondary, theme.bg_surface, TextDatum::MiddleCenter);
    }
}

void draw_glass_panel(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *title, bool highlighted) {
    const uint8_t radius = theme.corner_radius;
    if (theme.use_glassmorphism) {
        const uint16_t outer_col =
            highlighted ? blend_rgb565(theme.accent_primary, theme.bg_deep, 0.7f) : theme.bg_deep;
        tft.fill_round_rect(r.x - 2, r.y - 2, r.w + 4, r.h + 4,
                            static_cast<int16_t>(radius + 2), outer_col);
        tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, theme.bg_surface);
        tft.draw_fast_hline(r.x + radius, r.y + 1, r.w - 2 * radius,
                            blend_rgb565(theme.text_primary, theme.bg_surface, 0.9f));
        tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, theme.border);
    } else {
        tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, theme.bg_surface);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, theme.border);
    }

    if (title != nullptr && title[0] != '\0') {
        const uint16_t title_color = highlighted ? theme.accent_primary : theme.text_secondary;
        tft.draw_text(title, r.x + 12, r.y + 8, 2, title_color, theme.bg_surface,
                      TextDatum::TopLeft);
    }
}

void draw_glass_panel_with_value(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                                 const char *label, const char *value,
                                 bool highlighted, uint8_t value_size) {
    draw_glass_panel(tft, theme, r, label, highlighted);
    if (value != nullptr && value[0] != '\0') {
        const int16_t y_off = (label != nullptr && label[0] != '\0') ? 12 : 0;
        tft.draw_text(value, r.center_x(), static_cast<int16_t>(r.center_y() + y_off),
                      value_size, theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleCenter);
    }
}

void draw_labeled_rect(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                       const char *label, const char *value,
                       uint16_t bg_color, uint16_t label_color, uint16_t value_color,
                       uint16_t border_color, uint8_t label_size, uint8_t value_size) {
    const uint8_t radius = theme.corner_radius;
    tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, bg_color);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, border_color);

    if (label != nullptr && label[0] != '\0') {
        tft.draw_text(label, r.x + 12, r.y + 10, label_size, label_color, bg_color,
                      TextDatum::TopLeft);
        tft.draw_text(value ? value : "", r.center_x(), static_cast<int16_t>(r.center_y() + 12),
                      value_size, value_color, bg_color, TextDatum::MiddleCenter);
    } else {
        tft.draw_text(value ? value : "", r.center_x(), r.center_y(),
                      value_size, value_color, bg_color, TextDatum::MiddleCenter);
    }
}

void draw_labeled_rect_highlighted(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                                   const char *label, const char *value,
                                   bool highlighted, uint8_t size) {
    const uint16_t lbl_col = highlighted ? kColorAccentRed : theme.text_secondary;
    draw_labeled_rect(tft, theme, r, label, value,
                      theme.bg_surface, lbl_col, theme.text_primary, theme.border, size, size);
}

void draw_neon_button(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *text, uint16_t color, bool highlighted) {
    if (highlighted) {
        tft.fill_round_rect(r.x - 3, r.y - 3, r.w + 6, r.h + 6, 17,
                            blend_rgb565(color, kColorBlack, 0.3f));
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 15, color);
        tft.draw_round_rect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, 14, kColorAccentOrange);
        tft.draw_round_rect(r.x + 2, r.y + 2, r.w - 4, r.h - 4, 13, kColorAccentOrange);
        tft.draw_text(text ? text : "", r.center_x(), r.center_y(), 2,
                      kColorBlack, color, TextDatum::MiddleCenter);
    } else {
        tft.fill_round_rect(r.x - 3, r.y - 3, r.w + 6, r.h + 6, 17, theme.bg_deep);
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 15, theme.bg_elevated);
        tft.draw_round_rect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, 14, color);
        tft.draw_text(text ? text : "", r.center_x(), r.center_y(), 2,
                      color, theme.bg_elevated, TextDatum::MiddleCenter);
    }
}

void draw_icon_button(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *label, uint16_t color, bool active) {
    const uint8_t radius = theme.corner_radius;
    if (theme.use_glassmorphism) {
        const uint16_t outer_col =
            active ? blend_rgb565(color, theme.bg_deep, 0.6f) : theme.bg_deep;
        tft.fill_round_rect(r.x - 2, r.y - 2, r.w + 4, r.h + 4,
                            static_cast<int16_t>(radius + 2), outer_col);
    }
    tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, color);
    if (theme.use_glassmorphism) {
        tft.draw_fast_hline(r.x + radius, r.y + 1, r.w - 2 * radius,
                            blend_rgb565(theme.text_primary, color, 0.7f));
    }
    const uint16_t border_col = active ? theme.accent_primary
                                       : blend_rgb565(theme.text_primary, color, 0.8f);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, border_col);
    const uint16_t fg_col = active ? theme.text_primary : kColorBlack;
    tft.draw_text(label ? label : "", r.center_x(), r.center_y(), 2,
                  fg_col, color, TextDatum::MiddleCenter);
}

void draw_toggle_switch(St7796Spi &tft, const UiTheme &theme, int16_t x, int16_t y, bool state) {
    constexpr int16_t kW = 50;
    constexpr int16_t kH = 26;
    constexpr int16_t kR = kH / 2;
    constexpr int16_t kKnobR = kR - 3;

    const uint16_t bg_col = state ? theme.accent_success : theme.bg_surface;
    tft.fill_round_rect(x, y, kW, kH, kR, bg_col);
    tft.draw_round_rect(x, y, kW, kH, kR, state ? theme.accent_success : theme.border);
    if (theme.use_glassmorphism && state) {
        tft.draw_round_rect(x - 1, y - 1, kW + 2, kH + 2, kR + 1,
                            blend_rgb565(theme.accent_success, theme.bg_deep, 0.5f));
    }
    const int16_t knob_x = state ? (x + kW - kR) : (x + kR);
    tft.fill_circle(knob_x, y + kR, kKnobR, theme.text_primary);
    tft.draw_circle(knob_x, y + kR, kKnobR, theme.border);
}

void draw_slider(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                 float value, float min_v, float max_v) {
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 8, theme.bg_deep);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 8, theme.border);

    const float denom = std::max(max_v - min_v, 1e-3f);
    const float norm = std::clamp((value - min_v) / denom, 0.0f, 1.0f);
    const int16_t cursor_x = static_cast<int16_t>(
        r.x + static_cast<int16_t>(norm * static_cast<float>(r.w - 20)) + 10);

    tft.fill_circle(cursor_x, r.center_y(), 8, theme.accent_success);
    tft.draw_circle(cursor_x, r.center_y(), 8, theme.border);
}

void draw_eq_mini_curve(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                        const cfg::AppConfig &cfg, uint8_t selected_band) {
    if (r.w < 20 || r.h < 16) {
        return;
    }

    tft.fill_round_rect(r.x, r.y, r.w, r.h, 6, theme.bg_deep);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 6, theme.border);

    const int16_t mid_y = r.center_y();
    tft.draw_fast_hline(r.x + 2, mid_y, r.w - 4, theme.border);

    const float fs_hz = audio::AudioManager::rate_to_hz(
        static_cast<audio::SampleRate>((cfg.framerate <= 3) ? cfg.framerate : 1));

    // N'inclure que les 12 bandes EQ globales (1..12), plus uniquement la paire
    // de filtres crossover de la sortie en cours d'édition (13-14, 15-16 ou 17-18).
    auto band_included = [selected_band](uint8_t k) -> bool {
        if (k >= 1 && k <= dsp::kNumUserEqBands) {
            return true;
        }
        if (selected_band > dsp::kNumUserEqBands && selected_band < dsp::kNumEqBands) {
            const uint8_t xover_start = static_cast<uint8_t>(dsp::kNumUserEqBands + 1U);
            const uint8_t pair_base = static_cast<uint8_t>(
                xover_start + ((selected_band - xover_start) / 2U) * 2U);
            return (k == pair_base || k == static_cast<uint8_t>(pair_base + 1U));
        }
        return false;
    };

    dsp::BiquadCoeffs coeffs[dsp::kNumEqBands];
    bool active[dsp::kNumEqBands] = {};
    for (uint8_t k = 1; k < dsp::kNumEqBands; ++k) {
        if (band_included(k) && cfg.eq_bands[k].state == dsp::EqState::On) {
            coeffs[k] = dsp::compute_biquad(cfg.eq_bands[k], fs_hz);
            active[k] = true;
        }
    }

    // Repère visuel de la fréquence de la bande en cours d'édition
    if (selected_band >= 1 && selected_band < dsp::kNumEqBands) {
        const float f = std::clamp(cfg.eq_bands[selected_band].freq, 20.0f, 20000.0f);
        const float pos = std::log10(f / 20.0f) / 3.0f;  // log10(20000/20) = 3.0
        const int16_t fx = static_cast<int16_t>(
            r.x + 3 + static_cast<int16_t>(std::clamp(pos, 0.0f, 1.0f) * static_cast<float>(r.w - 6)));
        tft.draw_fast_vline(fx, r.y + 3, r.h - 6, theme.accent_warning);
    }

    const int16_t plot_w = r.w - 6;
    const float half_h = static_cast<float>(r.h - 8) * 0.5f;
    int16_t prev_x = 0;
    int16_t prev_y = mid_y;
    bool has_prev = false;

    for (int16_t px = 0; px <= plot_w; px += 3) {
        const float ratio = static_cast<float>(px) / static_cast<float>(std::max<int16_t>(plot_w, 1));
        const float freq = 20.0f * std::pow(1000.0f, ratio);
        const float w = 2.0f * kPiF * std::min(freq, fs_hz * 0.49f) / fs_hz;
        const float cos1 = std::cos(w);
        const float sin1 = std::sin(w);
        const float cos2 = std::cos(2.0f * w);
        const float sin2 = std::sin(2.0f * w);

        float mag2_total = 1.0f;
        for (uint8_t k = 1; k < dsp::kNumEqBands; ++k) {
            if (!active[k]) {
                continue;
            }
            const auto &c = coeffs[k];
            const float num_re = c.b0 + c.b1 * cos1 + c.b2 * cos2;
            const float num_im = -(c.b1 * sin1 + c.b2 * sin2);
            // compute_biquad inverse les signes de a1/a2 pour l'ADAU1701
            const float den_re = 1.0f - c.a1 * cos1 - c.a2 * cos2;
            const float den_im = c.a1 * sin1 + c.a2 * sin2;
            const float den2 = std::max(den_re * den_re + den_im * den_im, 1e-12f);
            const float num2 = num_re * num_re + num_im * num_im;
            mag2_total = std::clamp(mag2_total * (num2 / den2), 1e-10f, 1e10f);
        }

        if (!std::isfinite(mag2_total)) {
            mag2_total = 1.0f;
        }
        const float db = std::clamp(10.0f * std::log10(std::max(mag2_total, 1e-6f)), -18.0f, 18.0f);
        const int16_t x = static_cast<int16_t>(r.x + 3 + px);
        const int16_t y = static_cast<int16_t>(
            std::clamp(static_cast<float>(mid_y) - (db / 18.0f) * half_h,
                       static_cast<float>(r.y + 3),
                       static_cast<float>(r.y + r.h - 4)));

        if (has_prev) {
            tft.draw_line(prev_x, prev_y, x, y, theme.accent_secondary);
        }
        prev_x = x;
        prev_y = y;
        has_prev = true;
    }
}

}  // namespace dsproamp::ui
