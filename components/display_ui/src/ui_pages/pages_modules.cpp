#include "ui_internal.hpp"

#include <algorithm>
#include <cstdio>
#include "ctrl_table.hpp"
#include "dspmap_service.hpp"

/**
 * @file pages_modules.cpp
 * @brief Page « Modules » : réglages des blocs exposés par la map active (enregistrement CTRL).
 *        Le firmware écrit seulement la Parameter RAM et mémorise en NVS ; la map n'est jamais
 *        modifiée.
 */

namespace dsproamp::ui {

namespace {

constexpr int kRowsPerPage = 4;

constexpr Rect kRowRects[kRowsPerPage] = {
    {20, 15, 440, 52},
    {20, 72, 440, 52},
    {20, 129, 440, 52},
    {20, 186, 440, 52},
};
constexpr Rect kRectBack{20, 250, 120, 50};
constexpr Rect kRectPrev{180, 250, 120, 50};
constexpr Rect kRectNext{340, 250, 120, 50};

Rect minus_rect(const Rect &r) { return Rect{static_cast<int16_t>(r.x + 310), static_cast<int16_t>(r.y + 6), 55, 40}; }
Rect plus_rect(const Rect &r) { return Rect{static_cast<int16_t>(r.x + 375), static_cast<int16_t>(r.y + 6), 55, 40}; }

int ctrl_total(const UiServices &svc) {
    return (svc.dsp_map != nullptr) ? svc.dsp_map->ctrl_count() : 0;
}

void clamp_selection(UiState &s, int n) {
    if (n <= 0) {
        s.mod_sel = 0;
        s.mod_first = 0;
        return;
    }
    s.mod_sel = std::clamp(s.mod_sel, 0, n - 1);
    if (s.mod_sel < s.mod_first || s.mod_sel >= s.mod_first + kRowsPerPage) {
        s.mod_first = (s.mod_sel / kRowsPerPage) * kRowsPerPage;
    }
}

void draw_row(St7796Spi &tft, const UiTheme &theme, int row, const dspmap::CtrlItem &it, float value,
              bool selected) {
    const Rect &r = kRowRects[row];
    const uint16_t bg = selected ? theme.accent_primary : theme.bg_surface;
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, bg);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, theme.border);
    tft.draw_text(it.label, r.x + 12, r.y + r.h / 2, 2, theme.text_primary, bg, TextDatum::MiddleLeft);
    char val[20];
    dspmap::format_ctrl_value(it, value, val, sizeof(val));
    tft.draw_text(val, static_cast<int16_t>(r.x + 300), static_cast<int16_t>(r.y + r.h / 2), 2,
                  theme.text_primary, bg, TextDatum::MiddleRight);
    const bool is_bool = (it.family == dspmap::CtrlFamily::Bool);
    draw_icon_button(tft, theme, minus_rect(r), is_bool ? "Off" : "-", theme.accent_secondary, false);
    draw_icon_button(tft, theme, plus_rect(r), is_bool ? "On" : "+", theme.accent_success, false);
}

void clear_row(St7796Spi &tft, const UiTheme &theme, int row) {
    const Rect &r = kRowRects[row];
    tft.fill_rect(r.x, r.y, static_cast<int16_t>(r.w + 1), static_cast<int16_t>(r.h + 1), theme.bg_deep);
}

}  // namespace

void modules_adjust(UiState &s, const UiServices &svc, int index, int steps) {
    if (svc.dsp_map == nullptr || steps == 0) {
        return;
    }
    dspmap::CtrlItem it{};
    float v = 0.0f;
    if (!svc.dsp_map->ctrl_at(static_cast<uint8_t>(index), it, v)) {
        return;
    }
    float next = v;
    if (it.family == dspmap::CtrlFamily::Bool) {
        next = (steps > 0) ? 1.0f : 0.0f;
    } else {
        next = v + static_cast<float>(steps) * it.step;
    }
    svc.dsp_map->ctrl_set(it.id, next);
    (void)s;
}

void modules_select(UiState &s, const UiServices &svc, int dir) {
    const int n = ctrl_total(svc);
    if (n <= 0) {
        return;
    }
    s.mod_sel = ((s.mod_sel + dir) % n + n) % n;
    clamp_selection(s, n);
}

void page_modules_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    clamp_selection(s, ctrl_total(svc));
    for (int i = 0; i < kRowsPerPage; ++i) {
        s.mod_last_vals[i] = -1e9f;
    }
    s.mod_last_sel = -1;
    s.mod_last_first = -1;
    s.mod_last_gen = (svc.dsp_map != nullptr) ? svc.dsp_map->ctrl_generation() : 0;
    draw_neon_button(tft, theme, kRectBack, "RETOUR", theme.accent_primary, false);
    page_modules_update(tft, theme, s, svc);
}

void page_modules_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (svc.dsp_map == nullptr) {
        return;
    }
    const uint32_t gen = svc.dsp_map->ctrl_generation();
    if (gen != s.mod_last_gen) {  // nouvelle map : tout redessiner
        s.mod_last_gen = gen;
        s.force_redraw = true;
        return;
    }
    const int n = ctrl_total(svc);
    clamp_selection(s, n);
    const bool page_changed = (s.mod_first != s.mod_last_first);
    if (page_changed) {
        draw_neon_button(tft, theme, kRectPrev, "PREC", theme.accent_secondary, false);
        draw_neon_button(tft, theme, kRectNext, "SUIV", theme.accent_secondary, false);
        char pg[16];
        std::snprintf(pg, sizeof(pg), "%d/%d", s.mod_first / kRowsPerPage + 1,
                      std::max(1, (n + kRowsPerPage - 1) / kRowsPerPage));
        tft.fill_rect(140, 300, 200, 20, theme.bg_deep);
        tft.draw_text(pg, St7796Spi::kWidth / 2, 310, 1, theme.text_secondary, theme.bg_deep,
                      TextDatum::MiddleCenter);
    }
    for (int row = 0; row < kRowsPerPage; ++row) {
        const int idx = s.mod_first + row;
        dspmap::CtrlItem it{};
        float v = 0.0f;
        if (idx >= n || !svc.dsp_map->ctrl_at(static_cast<uint8_t>(idx), it, v)) {
            if (page_changed) {
                clear_row(tft, theme, row);
            }
            continue;
        }
        const bool sel = (idx == s.mod_sel);
        const bool sel_changed = (sel != (idx == s.mod_last_sel));
        if (page_changed || sel_changed || v != s.mod_last_vals[row]) {
            draw_row(tft, theme, row, it, v, sel);
            s.mod_last_vals[row] = v;
        }
    }
    s.mod_last_sel = s.mod_sel;
    s.mod_last_first = s.mod_first;
}

bool page_modules_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (kRectBack.contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    const int n = ctrl_total(svc);
    if (kRectPrev.contains(x, y)) {
        if (s.mod_first >= kRowsPerPage) {
            s.mod_first -= kRowsPerPage;
            s.mod_sel = s.mod_first;
        }
        return true;
    }
    if (kRectNext.contains(x, y)) {
        if (s.mod_first + kRowsPerPage < n) {
            s.mod_first += kRowsPerPage;
            s.mod_sel = s.mod_first;
        }
        return true;
    }
    for (int row = 0; row < kRowsPerPage; ++row) {
        const int idx = s.mod_first + row;
        if (idx >= n || !kRowRects[row].contains(x, y)) {
            continue;
        }
        s.mod_sel = idx;
        if (minus_rect(kRowRects[row]).contains(x, y)) {
            modules_adjust(s, svc, idx, -1);
        } else if (plus_rect(kRowRects[row]).contains(x, y)) {
            modules_adjust(s, svc, idx, +1);
        }
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
