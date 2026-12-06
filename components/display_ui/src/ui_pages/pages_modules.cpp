#include "ui_widgets.hpp"

#include <algorithm>
#include <cstdio>
#include "ctrl_table.hpp"
#include "dspmap_service.hpp"

/**
 * @file pages_modules.cpp
 * @brief Page « Autres blocs » (onglet COMP) : réglages des blocs exposés par la map active
 *        (enregistrement CTRL), hors compresseurs. Le firmware écrit seulement la Parameter RAM et
 *        mémorise en NVS ; la map n'est jamais modifiée. `mod_sel` / `mod_first` = positions dans
 *        ctrl_view().others.
 */

namespace dsproamp::ui {

namespace {

constexpr int kRowsPerPage = 4;
constexpr Rect kModSegs{10, 8, 460, 36};
constexpr const char *kModSegLabels[2] = {"COMPRESSEURS", "AUTRES BLOCS"};
constexpr Rect kRectPrev{418, 52, 52, 98};
constexpr Rect kRectNext{418, 158, 52, 98};

bool mod_paged(int n) { return n > kRowsPerPage; }

Rect row_rect(int row, int n) {
    return Rect{10, static_cast<int16_t>(52 + row * 53), static_cast<int16_t>(mod_paged(n) ? 400 : 460), 45};
}
Rect minus_rect(const Rect &r) { return Rect{static_cast<int16_t>(r.x + r.w - 118), static_cast<int16_t>(r.y + 3), 54, 39}; }
Rect plus_rect(const Rect &r) { return Rect{static_cast<int16_t>(r.x + r.w - 58), static_cast<int16_t>(r.y + 3), 54, 39}; }

/** @brief Contrôle n° `pos` de la liste « autres blocs ». */
bool mod_item(const UiServices &svc, int pos, dspmap::CtrlItem &it, float &v) {
    const CtrlView &cv = ctrl_view(svc);
    return svc.dsp_map != nullptr && pos >= 0 && pos < cv.other_count &&
           svc.dsp_map->ctrl_at(cv.others[pos], it, v);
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

void draw_row(St7796Spi &tft, const UiTheme &theme, const Rect &r, const dspmap::CtrlItem &it, float value,
              bool selected, bool full) {
    const bool is_bool = (it.family == dspmap::CtrlFamily::Bool);
    if (full) {
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 10, theme.bg_surface);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 10, selected ? theme.accent_primary : theme.border);
        // Libellé lisible (échelle 2) s'il tient avant la valeur (9 caractères d'échelle 2 alignés
        // à droite à r.w - 126), sinon échelle 1
        const int16_t avail = static_cast<int16_t>(r.w - 126 - 9 * 12 - 16);
        const uint8_t lbl_size = (St7796Spi::text_width(it.label, 2) <= avail) ? 2 : 1;
        tft.draw_text(it.label, r.x + 12, r.center_y(), lbl_size, theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleLeft);
        if (!is_bool) {
            draw_step_button(tft, theme, minus_rect(r), "-");
            draw_step_button(tft, theme, plus_rect(r), "+");
        }
    }
    char val[20];
    dspmap::format_ctrl_value(it, value, val, sizeof(val));
    char padded[24];
    std::snprintf(padded, sizeof(padded), "%9.9s", val);
    tft.draw_text(padded, static_cast<int16_t>(r.x + r.w - 126), r.center_y(), 2, theme.text_primary,
                  theme.bg_surface, TextDatum::MiddleRight);
    if (is_bool) {
        draw_toggle_switch(tft, theme, static_cast<int16_t>(r.x + r.w - 86), static_cast<int16_t>(r.y + 9),
                           value >= 0.5f);
    }
}

}  // namespace

void modules_adjust(UiState &s, const UiServices &svc, int index, int steps) {
    dspmap::CtrlItem it{};
    float v = 0.0f;
    if (steps == 0 || !mod_item(svc, index, it, v)) {
        return;
    }
    float next = v + static_cast<float>(steps) * it.step;
    if (it.family == dspmap::CtrlFamily::Bool) {
        next = (steps > 0) ? 1.0f : 0.0f;
    }
    svc.dsp_map->ctrl_set(it.id, next);
    (void)s;
}

void modules_select(UiState &s, const UiServices &svc, int dir) {
    const int n = ctrl_view(svc).other_count;
    if (n <= 0 || dir == 0) {
        return;
    }
    // Position -1 : sélecteur COMPRESSEURS / AUTRES BLOCS (télécommande, bouton)
    const int cur = s.mod_seg_focus ? -1 : s.mod_sel;
    const int next = ((cur + 1 + dir) % (n + 1) + (n + 1)) % (n + 1) - 1;
    s.mod_seg_focus = (next < 0);
    if (next >= 0) s.mod_sel = next;
    clamp_selection(s, n);
}

void modules_ok(UiState &s, const UiServices &svc) {
    if (s.mod_seg_focus) {
        if (ctrl_view(svc).comp_count > 0) request_page(s, PageId::Comp);
        return;
    }
    dspmap::CtrlItem it{};
    float v = 0.0f;
    if (mod_item(svc, s.mod_sel, it, v) && it.family == dspmap::CtrlFamily::Bool) {
        modules_adjust(s, svc, s.mod_sel, (v >= 0.5f) ? -1 : +1);
    }
}

void page_modules_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Modules, svc);
    const CtrlView &cv = ctrl_view(svc);
    draw_segments(tft, theme, kModSegs, kModSegLabels, 2, 1, (cv.comp_count > 0) ? 0x03 : 0x02);
    clamp_selection(s, cv.other_count);
    s.mod_last_sel = -2;
    s.mod_last_first = -1;
    s.mod_last_gen = cv.generation;
    if (mod_paged(cv.other_count)) {
        draw_flat_button(tft, theme, kRectPrev, "<", theme.accent_secondary);
        draw_flat_button(tft, theme, kRectNext, ">", theme.accent_secondary);
    }
    page_modules_update(tft, theme, s, svc);
}

void page_modules_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const CtrlView &cv = ctrl_view(svc);
    if (cv.generation != s.mod_last_gen) {  // nouvelle map : tout redessiner
        s.mod_last_gen = cv.generation;
        if (cv.other_count == 0) {
            request_page(s, tab_target(Tab::Comp, svc));
        }
        s.force_redraw = true;
        return;
    }
    const int n = cv.other_count;
    clamp_selection(s, n);
    const bool page_changed = (s.mod_first != s.mod_last_first);
    for (int row = 0; row < kRowsPerPage; ++row) {
        const int pos = s.mod_first + row;
        const Rect r = row_rect(row, n);
        dspmap::CtrlItem it{};
        float v = 0.0f;
        if (!mod_item(svc, pos, it, v)) {
            if (page_changed) {
                tft.fill_rect(r.x, r.y, static_cast<int16_t>(r.w + 1), static_cast<int16_t>(r.h + 1), theme.bg_deep);
            }
            continue;
        }
        const int eff = s.mod_seg_focus ? -1 : s.mod_sel;
        const bool sel = (pos == eff);
        const bool full = page_changed || (sel != (pos == s.mod_last_sel));
        if (full || v != s.mod_last_vals[row]) {
            draw_row(tft, theme, r, it, v, sel, full);
            s.mod_last_vals[row] = v;
        }
    }
    const int eff = s.mod_seg_focus ? -1 : s.mod_sel;
    if ((eff == -1) != (s.mod_last_sel == -1)) {
        draw_focus_ring(tft, theme, kModSegs, eff == -1);
    }
    s.mod_last_sel = eff;
    s.mod_last_first = s.mod_first;
}

bool page_modules_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Modules, s, svc)) {
        return true;
    }
    const CtrlView &cv = ctrl_view(svc);
    const int seg = segments_hit(kModSegs, 2, x, y);
    if (seg >= 0) {
        if (seg == 0 && cv.comp_count > 0) {
            request_page(s, PageId::Comp);
        }
        return true;
    }
    const int n = cv.other_count;
    if (mod_paged(n) && (kRectPrev.contains(x, y) || kRectNext.contains(x, y))) {
        const int next = s.mod_first + (kRectNext.contains(x, y) ? kRowsPerPage : -kRowsPerPage);
        if (next >= 0 && next < n) {
            s.mod_first = next;
            s.mod_sel = next;
            s.mod_seg_focus = false;
        }
        return true;
    }
    for (int row = 0; row < kRowsPerPage; ++row) {
        const int pos = s.mod_first + row;
        const Rect r = row_rect(row, n);
        dspmap::CtrlItem it{};
        float v = 0.0f;
        if (!r.contains(x, y) || !mod_item(svc, pos, it, v)) {
            continue;
        }
        s.mod_sel = pos;
        s.mod_seg_focus = false;
        if (it.family == dspmap::CtrlFamily::Bool) {
            if (x >= r.x + r.w - 118) {
                modules_adjust(s, svc, pos, (v >= 0.5f) ? -1 : +1);
            }
        } else if (minus_rect(r).contains(x, y) || plus_rect(r).contains(x, y)) {
            s.touch_repeatable = true;
            modules_adjust(s, svc, pos, plus_rect(r).contains(x, y) ? +1 : -1);
        } else if (x > r.x + r.w - 236) {
            open_ctrl_keypad(s, svc, cv.others[pos], -1, PageId::Modules);  // toucher la valeur : clavier
        }
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
