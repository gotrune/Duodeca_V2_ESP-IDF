#include "ui_widgets.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "adau1701.hpp"
#include "dspmap_service.hpp"
#include "ui_map_view.hpp"

namespace dsproamp::ui {

namespace {

constexpr int16_t kTabW = 80;
constexpr int16_t kTabH = St7796Spi::kHeight - kTabBarY;
constexpr int kTabCount = static_cast<int>(Tab::Count);
constexpr const char *kTabLabels[kTabCount] = {"ACCUEIL", "EQ", "FILTRES", "COMP", "SORTIES", "SYSTEME"};

}  // namespace

Tab tab_of_page(PageId page) {
    switch (page) {
        case PageId::Main: return Tab::Home;
        case PageId::Eq: return Tab::Eq;
        case PageId::Filters: return Tab::Filters;
        case PageId::Comp:
        case PageId::Modules: return Tab::Comp;
        case PageId::Delay:
        case PageId::AnalogVolume: return Tab::Outputs;
        default: return Tab::System;
    }
}

namespace {

void thick_line(St7796Spi &tft, int x0, int y0, int x1, int y1, uint16_t c) {
    tft.draw_line(x0, y0, x1, y1, c);
    if (std::abs(x1 - x0) >= std::abs(y1 - y0)) {
        tft.draw_line(x0, y0 + 1, x1, y1 + 1, c);
    } else {
        tft.draw_line(x0 + 1, y0, x1 + 1, y1, c);
    }
}

void draw_tab_icon(St7796Spi &tft, Tab tab, int x, int y, uint16_t c, uint16_t bg) {
    auto ln = [&](int x0, int y0, int x1, int y1) { thick_line(tft, x + x0, y + y0, x + x1, y + y1, c); };
    switch (tab) {
        case Tab::Home:
            ln(-11, 0, 0, -10); ln(0, -10, 11, 0);
            ln(-7, -2, -7, 9); ln(-7, 9, 7, 9); ln(7, 9, 7, -2);
            break;
        case Tab::Eq: {
            static constexpr int8_t kX[3] = {-8, 0, 8};
            static constexpr int8_t kY[3] = {-3, 4, -6};
            for (int i = 0; i < 3; ++i) {
                ln(kX[i], -10, kX[i], 10);
                tft.fill_circle(x + kX[i], y + kY[i], 4, c);
            }
            break;
        }
        case Tab::Filters:
            ln(-11, 8, -6, -5); ln(-6, -5, -3, -7); ln(-3, -7, 3, -7); ln(3, -7, 6, -5); ln(6, -5, 11, 8);
            break;
        case Tab::Comp:
            ln(-10, -10, -10, 10); ln(-10, 10, 10, 10); ln(-10, 10, 0, -2); ln(0, -2, 10, -7);
            break;
        case Tab::Outputs:
            tft.fill_rect(x - 10, y - 4, 5, 9, c);
            tft.fill_triangle(x - 6, y, x + 1, y - 9, x + 1, y + 9, c);
            ln(5, -4, 7, 0); ln(7, 0, 5, 4);
            ln(9, -8, 12, 0); ln(12, 0, 9, 8);
            break;
        case Tab::System:
        default:
            for (int k = 0; k < 8; ++k) {
                const float a = static_cast<float>(k) * 0.785398f;
                ln(static_cast<int>(std::lround(7.0f * std::cos(a))), static_cast<int>(std::lround(7.0f * std::sin(a))),
                   static_cast<int>(std::lround(11.0f * std::cos(a))), static_cast<int>(std::lround(11.0f * std::sin(a))));
            }
            tft.fill_circle(x, y, 8, c);
            tft.fill_circle(x, y, 5, bg);
            tft.fill_circle(x, y, 2, c);
            break;
    }
}

}  // namespace

// =============================================================================
// Barre d'onglets
// =============================================================================
PageId tab_target(Tab tab, const UiServices &svc) {
    switch (tab) {
        case Tab::Eq:
            return (mv_band_count(kGroupEq) > 0) ? PageId::Eq : PageId::Main;
        case Tab::Filters:
            return (mv_band_count(kGroupFilter) > 0) ? PageId::Filters : PageId::Main;
        case Tab::Comp: {
            const CtrlView &cv = ctrl_view(svc);
            if (cv.comp_count > 0) return PageId::Comp;
            return (cv.other_count > 0) ? PageId::Modules : PageId::Main;
        }
        case Tab::Outputs:
            return delay_or_volume_page();
        case Tab::System:
            return PageId::Config;
        case Tab::Home:
        default:
            return PageId::Main;
    }
}

bool tab_available(Tab tab, const UiServices &svc) {
    return tab == Tab::Home || tab_target(tab, svc) != PageId::Main;
}

void draw_tab_bar(St7796Spi &tft, const UiTheme &theme, PageId page, const UiServices &svc, Tab focus) {
    const Tab active = tab_of_page(page);
    tft.fill_rect(0, kTabBarY, St7796Spi::kWidth, kTabH, theme.bg_surface);
    tft.draw_fast_hline(0, kTabBarY, St7796Spi::kWidth, theme.border);
    for (int i = 0; i < kTabCount; ++i) {
        const Tab tab = static_cast<Tab>(i);
        const int16_t x = static_cast<int16_t>(i * kTabW);
        const bool on = (tab == active);
        const uint16_t bg = on ? theme.bg_elevated : theme.bg_surface;
        uint16_t c = on ? theme.accent_secondary : theme.text_secondary;
        if (!tab_available(tab, svc)) {
            c = blend_rgb565(theme.text_muted, theme.bg_surface, 0.5f);
        }
        if (on) {
            tft.fill_round_rect(x + 4, kTabBarY + 3, kTabW - 8, kTabH - 6, 10, bg);
            tft.fill_rect(x + 16, kTabBarY, kTabW - 32, 3, theme.accent_secondary);
        }
        if (tab == focus) {
            tft.draw_round_rect(x + 3, kTabBarY + 2, kTabW - 6, kTabH - 4, 10, kColorAccentOrange);
            tft.draw_round_rect(x + 4, kTabBarY + 3, kTabW - 8, kTabH - 6, 9, kColorAccentOrange);
        }
        draw_tab_icon(tft, tab, x + kTabW / 2, kTabBarY + 20, c, bg);
        tft.draw_text(kTabLabels[i], static_cast<int16_t>(x + kTabW / 2), kTabBarY + 45, 1, c, bg,
                      TextDatum::MiddleCenter);
    }
}

bool tab_bar_touch(int16_t x, int16_t y, PageId page, UiState &s, const UiServices &svc) {
    if (y < kTabBarY) {
        return false;
    }
    const Tab tab = static_cast<Tab>(std::clamp<int>(x / kTabW, 0, kTabCount - 1));
    if (tab_available(tab, svc)) {
        const PageId target = tab_target(tab, svc);
        if (target != page) {
            request_page(s, target);
        }
    }
    return true;
}

// =============================================================================
// Petits composants
// =============================================================================
void draw_focus_ring(St7796Spi &tft, const UiTheme &theme, const Rect &r, bool on, int16_t gap) {
    const uint16_t c = on ? kColorAccentOrange : theme.bg_deep;
    for (int16_t g = gap; g <= gap + 1; ++g) {
        tft.draw_round_rect(static_cast<int16_t>(r.x - g), static_cast<int16_t>(r.y - g),
                            static_cast<int16_t>(r.w + 2 * g), static_cast<int16_t>(r.h + 2 * g),
                            static_cast<int16_t>(10 + g), c);
    }
}

void draw_flat_button(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                      uint16_t color) {
    const int16_t radius = std::min<int16_t>(12, std::min(r.w, r.h) / 2);
    tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, color);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, blend_rgb565(theme.text_primary, color, 0.8f));
    tft.draw_text(label, r.center_x(), r.center_y(), 2, kColorBlack, color, TextDatum::MiddleCenter);
}

void draw_step_button(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label) {
    // Contour seulement : la valeur réglée reste l'élément le plus visible de la ligne
    const int16_t radius = std::min<int16_t>(12, std::min(r.w, r.h) / 2);
    tft.fill_round_rect(r.x, r.y, r.w, r.h, radius, theme.bg_elevated);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, radius, theme.accent_secondary);
    tft.draw_round_rect(r.x + 1, r.y + 1, r.w - 2, r.h - 2, radius > 1 ? radius - 1 : radius,
                        theme.accent_secondary);
    tft.draw_text(label, r.center_x(), r.center_y(), 2, theme.accent_secondary, theme.bg_elevated,
                  TextDatum::MiddleCenter);
}

void draw_sub_header(St7796Spi &tft, const UiTheme &theme, const char *title) {
    draw_flat_button(tft, theme, kRectSubBack, "<", theme.accent_primary);
    tft.draw_text(title, St7796Spi::kWidth / 2, 27, 3, theme.text_primary, theme.bg_deep,
                  TextDatum::MiddleCenter);
}

void draw_param_card(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                     const char *value, bool selected) {
    tft.draw_round_rect(r.x - 2, r.y - 2, r.w + 4, r.h + 4, 12, selected ? theme.accent_primary : theme.bg_deep);
    tft.draw_round_rect(r.x - 1, r.y - 1, r.w + 2, r.h + 2, 11, selected ? theme.accent_primary : theme.bg_deep);
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, selected ? theme.accent_primary : theme.border);
    tft.draw_text(label, r.x + 10, r.y + 7, 1, selected ? theme.accent_primary : theme.text_secondary,
                  theme.bg_surface, TextDatum::TopLeft);
    const uint8_t size = (static_cast<int>(std::strlen(value)) * 12 <= r.w - 6) ? 2 : 1;
    tft.draw_text(value, r.center_x(), static_cast<int16_t>(r.center_y() + 7), size, theme.text_primary,
                  theme.bg_surface, TextDatum::MiddleCenter);
}

void draw_segments(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *const *labels,
                   int count, int active, uint8_t enabled) {
    const int16_t cw = static_cast<int16_t>(r.w / std::max(1, count));
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.border);
    for (int i = 0; i < count; ++i) {
        const int16_t x = static_cast<int16_t>(r.x + i * cw);
        const bool on = (i == active);
        uint16_t fg = on ? kColorBlack : theme.text_secondary;
        if (((enabled >> i) & 1U) == 0U) {
            fg = blend_rgb565(theme.text_muted, theme.bg_surface, 0.5f);
        }
        const uint16_t bg = on ? theme.accent_primary : theme.bg_surface;
        if (on) {
            tft.fill_round_rect(x + 2, r.y + 2, cw - 4, r.h - 4, 9, bg);
        }
        tft.draw_text(labels[i], static_cast<int16_t>(x + cw / 2), r.center_y(), 2, fg, bg,
                      TextDatum::MiddleCenter);
    }
}

int segments_hit(const Rect &r, int count, int16_t x, int16_t y) {
    if (count <= 0 || !r.contains(x, y)) {
        return -1;
    }
    return std::clamp<int>((x - r.x) * count / r.w, 0, count - 1);
}

// =============================================================================
// Ligne de réglage
// =============================================================================
namespace {
Rect row_minus(const Rect &r) {
    return Rect{static_cast<int16_t>(r.x + 8), static_cast<int16_t>(r.y + 27), 50, static_cast<int16_t>(r.h - 31)};
}
Rect row_plus(const Rect &r) {
    return Rect{static_cast<int16_t>(r.x + r.w - 58), static_cast<int16_t>(r.y + 27), 50,
                static_cast<int16_t>(r.h - 31)};
}
Rect row_slider(const Rect &r) {
    const Rect m = row_minus(r);
    return Rect{static_cast<int16_t>(r.x + 66), static_cast<int16_t>(m.center_y() - 10),
                static_cast<int16_t>(r.w - 132), 20};
}
}  // namespace

void draw_slider_row(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *label,
                     const char *value, float v, float lo, float hi, bool selected, bool full) {
    if (full) {
        const uint16_t edge = selected ? theme.accent_primary : theme.bg_deep;
        tft.draw_round_rect(r.x - 2, r.y - 2, r.w + 4, r.h + 4, 12, edge);
        tft.draw_round_rect(r.x - 1, r.y - 1, r.w + 2, r.h + 2, 11, edge);
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, selected ? theme.accent_primary : theme.border);
        tft.draw_text(label, r.x + 12, r.y + 7, 2, selected ? theme.accent_primary : theme.text_secondary,
                      theme.bg_surface, TextDatum::TopLeft);
        draw_step_button(tft, theme, row_minus(r), "-");
        draw_step_button(tft, theme, row_plus(r), "+");
    }
    char padded[16];
    std::snprintf(padded, sizeof(padded), "%9.9s", value);  // largeur fixe : efface l'ancienne valeur
    tft.draw_text(padded, static_cast<int16_t>(r.x + r.w - 10), static_cast<int16_t>(r.y + 7), 2,
                  theme.text_primary, theme.bg_surface, TextDatum::TopRight);
    draw_slider(tft, theme, row_slider(r), v, lo, hi);
}

RowHit slider_row_hit(const Rect &r, int16_t x, int16_t y, float &out_norm) {
    out_norm = 0.0f;
    if (!r.contains(x, y)) {
        return RowHit::None;
    }
    if (y < r.y + 25) {
        return (x > r.x + r.w - 125) ? RowHit::Value : RowHit::Body;
    }
    if (x < r.x + 62) {
        return RowHit::Minus;
    }
    if (x > r.x + r.w - 62) {
        return RowHit::Plus;
    }
    const Rect sl = row_slider(r);
    out_norm = std::clamp(static_cast<float>(x - sl.x - 10) / static_cast<float>(sl.w - 20), 0.0f, 1.0f);
    return RowHit::Slider;
}

// =============================================================================
// Courbes
// =============================================================================
namespace {

constexpr int kCurveStep = 3;
constexpr int kCurveMaxPts = 156;

struct CurveCache {  // dernière courbe affichée (une seule à l'écran à la fois)
    bool valid = false;
    int count = 0;
    int16_t y[kCurveMaxPts] = {};
    int16_t marker_x = -1;
    uint8_t dot_count = 0;
    int16_t dot_x[12] = {};
    int16_t dot_y[12] = {};
};
CurveCache s_curve;

int16_t freq_x(const Rect &r, float f) {
    const float pos = std::log10(std::clamp(f, 20.0f, 20000.0f) / 20.0f) / 3.0f;
    return static_cast<int16_t>(r.x + 3 + static_cast<int>(pos * static_cast<float>(r.w - 7)));
}

void curve_polyline(St7796Spi &tft, const Rect &r, uint16_t color) {
    for (int i = 1; i < s_curve.count; ++i) {
        const int16_t x1 = static_cast<int16_t>(r.x + 3 + i * kCurveStep);
        const int16_t x0 = static_cast<int16_t>(x1 - kCurveStep);
        tft.draw_line(x0, s_curve.y[i - 1], x1, s_curve.y[i], color);
        tft.draw_line(x0, static_cast<int16_t>(s_curve.y[i - 1] + 1), x1,
                      static_cast<int16_t>(s_curve.y[i] + 1), color);
    }
}

}  // namespace

void draw_response_curve(St7796Spi &tft, const UiTheme &theme, const Rect &r, const cfg::AppConfig &cfg,
                         CurveMode mode, uint8_t band_a, uint8_t band_b, uint8_t marker_band, bool full) {
    const float db_max = (mode == CurveMode::Eq) ? 12.0f : 6.0f;
    const float db_min = (mode == CurveMode::Eq) ? -12.0f : -36.0f;
    auto db_y = [&](float db) {
        const float n = (db_max - std::clamp(db, db_min, db_max)) / (db_max - db_min);
        return static_cast<int16_t>(r.y + 4 + static_cast<int>(n * static_cast<float>(r.h - 10)));
    };

    if (full || !s_curve.valid) {
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 6, theme.bg_deep);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 6, theme.border);
    } else {  // effacement ciblé de l'affichage précédent
        curve_polyline(tft, r, theme.bg_deep);
        if (s_curve.marker_x >= 0) {
            tft.draw_fast_vline(s_curve.marker_x, r.y + 3, r.h - 6, theme.bg_deep);
        }
        for (int i = 0; i < s_curve.dot_count; ++i) {
            tft.fill_circle(s_curve.dot_x[i], s_curve.dot_y[i], 5, theme.bg_deep);
        }
    }

    // Grille
    tft.draw_fast_hline(r.x + 2, db_y(0.0f), r.w - 4, theme.border);
    static constexpr float kGridF[3] = {100.0f, 1000.0f, 10000.0f};
    static constexpr const char *kGridL[3] = {"100", "1k", "10k"};
    for (int i = 0; i < 3; ++i) {
        const int16_t gx = freq_x(r, kGridF[i]);
        tft.draw_fast_vline(gx, r.y + 2, r.h - 4, theme.border);
        tft.draw_text(kGridL[i], static_cast<int16_t>(gx + 3), static_cast<int16_t>(r.y + r.h - 11), 1,
                      theme.text_muted, theme.bg_deep, TextDatum::TopLeft);
    }

    // Réponse cumulée des bandes actives
    const float fs = audio::AudioManager::rate_to_hz(
        static_cast<audio::SampleRate>((cfg.framerate <= 3) ? cfg.framerate : 1));
    dsp::BiquadCoeffs coeffs[dsp::kNumEqBands];
    bool active[dsp::kNumEqBands] = {};
    for (uint8_t k = 1; k < dsp::kNumEqBands; ++k) {
        const bool wanted = (mode == CurveMode::Eq) ? (k <= dsp::kNumUserEqBands && mv_has_band(k, kGroupEq))
                                                    : (k == band_a || k == band_b);
        if (wanted && cfg.eq_bands[k].state == dsp::EqState::On) {
            coeffs[k] = dsp::compute_biquad(cfg.eq_bands[k], fs);
            active[k] = true;
        }
    }
    const int n = std::min<int>(kCurveMaxPts, (r.w - 7) / kCurveStep + 1);
    for (int i = 0; i < n; ++i) {
        const float f = 20.0f * std::pow(1000.0f, static_cast<float>(i * kCurveStep) / static_cast<float>(r.w - 7));
        const float w = 2.0f * 3.14159265f * std::min(f, fs * 0.49f) / fs;
        const float c1 = std::cos(w);
        const float s1 = std::sin(w);
        const float c2 = std::cos(2.0f * w);
        const float s2 = std::sin(2.0f * w);
        float mag2 = 1.0f;
        for (uint8_t k = 1; k < dsp::kNumEqBands; ++k) {
            if (!active[k]) {
                continue;
            }
            const auto &q = coeffs[k];
            const float nr = q.b0 + q.b1 * c1 + q.b2 * c2;
            const float ni = -(q.b1 * s1 + q.b2 * s2);
            const float dr = 1.0f - q.a1 * c1 - q.a2 * c2;  // a1/a2 de signe ADAU1701
            const float di = q.a1 * s1 + q.a2 * s2;
            mag2 = std::clamp(mag2 * ((nr * nr + ni * ni) / std::max(dr * dr + di * di, 1e-12f)), 1e-10f, 1e10f);
        }
        if (!std::isfinite(mag2)) {
            mag2 = 1.0f;
        }
        s_curve.y[i] = db_y(10.0f * std::log10(mag2));
    }
    s_curve.count = n;

    s_curve.marker_x = -1;
    if (marker_band >= 1 && marker_band < dsp::kNumEqBands) {
        s_curve.marker_x = freq_x(r, cfg.eq_bands[marker_band].freq);
        tft.draw_fast_vline(s_curve.marker_x, r.y + 3, r.h - 6, theme.accent_warning);
    }
    curve_polyline(tft, r, theme.accent_secondary);

    s_curve.dot_count = 0;
    if (mode == CurveMode::Eq) {
        for (uint8_t k = 1; k <= dsp::kNumUserEqBands; ++k) {
            if (!mv_has_band(k, kGroupEq)) {
                continue;
            }
            const auto &b = cfg.eq_bands[k];
            const int16_t px = std::clamp<int16_t>(freq_x(r, b.freq), r.x + 8, r.x + r.w - 9);
            const int16_t py = std::clamp<int16_t>(db_y(b.boost), r.y + 8, r.y + r.h - 9);
            if (k == marker_band) {
                tft.fill_circle(px, py, 5, theme.accent_warning);
                tft.draw_circle(px, py, 5, theme.text_primary);
            } else if (b.state == dsp::EqState::On) {
                tft.fill_circle(px, py, 4, theme.accent_secondary);
            } else {
                tft.draw_circle(px, py, 3, theme.text_muted);
            }
            s_curve.dot_x[s_curve.dot_count] = px;
            s_curve.dot_y[s_curve.dot_count] = py;
            ++s_curve.dot_count;
        }
    }
    s_curve.valid = true;
}

void draw_comp_curve(St7796Spi &tft, const UiTheme &theme, const Rect &r, float threshold_db, float ratio,
                     float min_db) {
    const float lo = std::min(min_db, -20.0f);
    auto px = [&](float db) {
        return static_cast<int16_t>(r.x + 4 + static_cast<int>((db - lo) / -lo * static_cast<float>(r.w - 9)));
    };
    auto py = [&](float db) {
        return static_cast<int16_t>(r.y + r.h - 5 - static_cast<int>((db - lo) / -lo * static_cast<float>(r.h - 9)));
    };
    const float th = std::clamp(threshold_db, lo, 0.0f);
    const float out0 = th - th / std::max(ratio, 1.0f);  // niveau de sortie pour 0 dB en entrée

    tft.fill_round_rect(r.x, r.y, r.w, r.h, 6, theme.bg_deep);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 6, theme.border);
    for (float d = -20.0f; d > lo + 1.0f; d -= 20.0f) {
        tft.draw_fast_vline(px(d), r.y + 2, r.h - 4, theme.border);
        tft.draw_fast_hline(r.x + 2, py(d), r.w - 4, theme.border);
    }
    tft.draw_line(px(lo), py(lo), px(0.0f), py(0.0f), theme.border);
    tft.draw_fast_vline(px(th), r.y + 3, r.h - 6, theme.accent_warning);
    thick_line(tft, px(lo), py(lo), px(th), py(th), theme.accent_secondary);
    thick_line(tft, px(th), py(th), px(0.0f), py(out0), theme.accent_secondary);
    tft.fill_circle(px(th), py(th), 5, theme.accent_warning);
    tft.draw_circle(px(th), py(th), 5, theme.text_primary);
}

// =============================================================================
// Contrôles de la map
// =============================================================================
namespace {
CtrlView s_ctrl_view;

/** @brief Retire le suffixe « Seuil » ; retourne la voie (0 = G, 1 = D, -1 = mono) et la retire aussi. */
int split_comp_label(const char *label, char (&name)[17]) {
    std::snprintf(name, sizeof(name), "%s", label);
    auto chop = [&](const char *suffix) {
        const size_t n = std::strlen(name);
        const size_t m = std::strlen(suffix);
        if (n > m && std::strcmp(name + n - m, suffix) == 0) {
            name[n - m] = '\0';
            return true;
        }
        return false;
    };
    // Le libellé (16 caractères max) peut tronquer « Seuil »
    for (const char *sfx : {" Seuil", " Seui", " Seu", " Se", " S"}) {
        if (chop(sfx)) {
            break;
        }
    }
    if (chop(" G")) return 0;
    if (chop(" D")) return 1;
    return -1;
}
}  // namespace

const CtrlView &ctrl_view(const UiServices &svc) {
    CtrlView &cv = s_ctrl_view;
    if (svc.dsp_map == nullptr) {
        return cv;
    }
    const uint32_t gen = svc.dsp_map->ctrl_generation();
    if (cv.built && cv.generation == gen) {
        return cv;
    }
    cv = CtrlView{};
    cv.generation = gen;
    cv.built = true;

    const int n = std::min<int>(svc.dsp_map->ctrl_count(), 64);
    bool used[64] = {};
    dspmap::CtrlItem it{};
    float v = 0.0f;
    for (int i = 0; i < n; ++i) {
        if (!svc.dsp_map->ctrl_at(static_cast<uint8_t>(i), it, v) ||
            it.family != dspmap::CtrlFamily::CompThreshold) {
            continue;
        }
        char name[17];
        const int side = split_comp_label(it.label, name);
        const uint8_t group = it.group;
        // Gain de sortie : contrôle GainDb du même bloc
        int gain = -1;
        dspmap::CtrlItem g{};
        for (int j = 0; j < n && gain < 0; ++j) {
            if (j != i && !used[j] && svc.dsp_map->ctrl_at(static_cast<uint8_t>(j), g, v) && g.group == group &&
                g.family == dspmap::CtrlFamily::GainDb) {
                gain = j;
            }
        }
        // Voie opposée déjà rencontrée : même compresseur à l'écran
        CompUnit *unit = nullptr;
        const int slot = (side == 1) ? 1 : 0;
        for (int u = 0; side >= 0 && u < cv.comp_count; ++u) {
            CompUnit &c = cv.comps[u];
            if (c.thr[slot] < 0 && c.thr[1 - slot] >= 0 && std::strcmp(c.name, name) == 0) {
                unit = &c;
                break;
            }
        }
        if (unit == nullptr) {
            if (cv.comp_count >= kMaxCompUnits) {
                continue;  // reste dans « Autres blocs »
            }
            unit = &cv.comps[cv.comp_count++];
            std::snprintf(unit->name, sizeof(unit->name), "%s", name);
        }
        unit->thr[slot] = static_cast<int8_t>(i);
        unit->gain[slot] = static_cast<int8_t>(gain);
        used[i] = true;
        if (gain >= 0) {
            used[gain] = true;
        }
    }
    // Voie seule : toujours rangée en première position
    for (int u = 0; u < cv.comp_count; ++u) {
        CompUnit &c = cv.comps[u];
        if (c.thr[0] < 0) {
            std::swap(c.thr[0], c.thr[1]);
            std::swap(c.gain[0], c.gain[1]);
        }
    }
    for (int i = 0; i < n; ++i) {
        if (!used[i]) {
            cv.others[cv.other_count++] = static_cast<uint8_t>(i);
        }
    }
    return cv;
}

void open_ctrl_keypad(UiState &s, const UiServices &svc, int index, int index2, PageId return_page) {
    dspmap::CtrlItem it{};
    float v = 0.0f;
    if (svc.dsp_map == nullptr || index < 0 || !svc.dsp_map->ctrl_at(static_cast<uint8_t>(index), it, v) ||
        it.family == dspmap::CtrlFamily::Bool || it.family == dspmap::CtrlFamily::Index) {
        return;
    }
    s.keypad.ctrl_id = it.id;
    s.keypad.ctrl_id2 = 0;
    s.keypad.min = it.min;
    s.keypad.max = it.max;
    s.keypad.step = it.step;
    dspmap::CtrlItem it2{};
    float v2 = 0.0f;
    if (index2 >= 0 && svc.dsp_map->ctrl_at(static_cast<uint8_t>(index2), it2, v2)) {
        s.keypad.ctrl_id2 = it2.id;
    }
    char buf[12];
    const bool is_hz = (it.family == dspmap::CtrlFamily::FilterFreq);
    std::snprintf(buf, sizeof(buf), is_hz ? "%.0f" : "%.1f", static_cast<double>(v));
    open_numeric_keypad(s, it.label, KeypadTarget::Ctrl, 0, buf, 6, true, it.min < 0.0f, return_page);
}

}  // namespace dsproamp::ui
