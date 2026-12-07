#include "ui_widgets.hpp"
#include "ui_map_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "dspmap_service.hpp"

/**
 * @file pages_dsp.cpp
 * @brief Pages « Filtres » (passe-haut / passe-bas de chaque sortie, rôles 13..18) et
 *        « Compresseur » (contrôles CompThreshold de la map, avec leur gain de sortie).
 */

namespace dsproamp::ui {

void band_param_adjust(const UiServices &svc, uint8_t band, int param, int dir, dsp::EqBandConfig b) {
    if (svc.audio == nullptr || dir == 0) {
        return;
    }
    switch (param) {
        case 1:
            b.state = (dir > 0) ? dsp::EqState::On : dsp::EqState::Off;
            break;
        case 2:
            b.freq = std::clamp(b.freq * ((dir > 0) ? 1.1f : 0.9f), 20.0f, 20000.0f);
            break;
        case 3:
            b.boost = std::clamp(b.boost + ((dir > 0) ? 0.5f : -0.5f), -15.0f, 15.0f);
            break;
        case 4:
            b.Q = std::clamp(b.Q + ((dir > 0) ? 0.01f : -0.01f), 0.1f, 10.0f);
            break;
        case 5: {
            const int t = ((static_cast<int>(b.filter_type) + ((dir > 0) ? 1 : -1)) % 12 + 12) % 12;
            b.filter_type = static_cast<dsp::FilterType>(t);
            break;
        }
        default:
            return;
    }
    ui_apply_eq_band(svc, band, b);
}

// =============================================================================
// Page Filtres
// =============================================================================
namespace {

constexpr uint8_t kPairs[3][2] = {{18, 17}, {16, 15}, {14, 13}};  // {passe-haut, passe-bas} par voie
constexpr const char *kLineNames[3] = {"Ampli 1", "Ampli 2", "Analogique"};

constexpr Rect kFltSegs{10, 8, 460, 36};
constexpr Rect kFltCurve{10, 50, 460, 58};
constexpr int16_t kFltCardY = 114;
constexpr int16_t kFltCardH = 144;

struct FilterLines {
    int count = 0;
    uint8_t pair[3] = {};
    char labels[3][13] = {};
};

/** @brief Voies dont la map contient au moins un filtre. */
FilterLines filter_lines() {
    FilterLines fl;
    for (uint8_t p = 0; p < 3; ++p) {
        const uint8_t ph = kPairs[p][0];
        const uint8_t pb = kPairs[p][1];
        const bool has_ph = mv_has_band(ph, kGroupFilter);
        if (!has_ph && !mv_has_band(pb, kGroupFilter)) {
            continue;
        }
        // « PH Salon » -> « Salon » ; sinon nom de la voie
        const char *lbl = mv_band_label(has_ph ? ph : pb);
        const bool prefixed = (std::strncmp(lbl, "PH ", 3) == 0 || std::strncmp(lbl, "PB ", 3) == 0);
        std::snprintf(fl.labels[fl.count], sizeof(fl.labels[0]), "%.12s", prefixed ? lbl + 3 : kLineNames[p]);
        fl.pair[fl.count++] = p;
    }
    return fl;
}

uint8_t filter_band(const UiState &s, const FilterLines &fl, int side) {
    if (fl.count == 0) {
        return 0;
    }
    const uint8_t b = kPairs[fl.pair[std::clamp(s.flt.line, 0, fl.count - 1)]][side];
    return mv_has_band(b, kGroupFilter) ? b : 0;
}

/** @brief Garde une voie et un filtre existants sélectionnés. */
void filter_clamp(UiState &s, const FilterLines &fl) {
    s.flt.line = std::clamp(s.flt.line, 0, std::max(0, fl.count - 1));
    if (filter_band(s, fl, s.flt.side) == 0) {
        s.flt.side = 1 - s.flt.side;
    }
}

Rect flt_card(int side) { return Rect{static_cast<int16_t>(10 + side * 234), kFltCardY, 226, kFltCardH}; }
Rect flt_sub(int side, int16_t dx, int16_t dy, int16_t w, int16_t h) {
    const Rect c = flt_card(side);
    return Rect{static_cast<int16_t>(c.x + dx), static_cast<int16_t>(c.y + dy), w, h};
}
Rect flt_toggle(int side) { return flt_sub(side, 160, 0, 66, 34); }
Rect flt_freq(int side) { return flt_sub(side, 4, 34, 218, 28); }
Rect flt_type(int side) { return flt_sub(side, 4, 64, 74, 32); }
Rect flt_q(int side) { return flt_sub(side, 82, 64, 62, 32); }
Rect flt_gain(int side) { return flt_sub(side, 148, 64, 74, 32); }
Rect flt_minus(int side) { return flt_sub(side, 8, 100, 102, 39); }
Rect flt_plus(int side) { return flt_sub(side, 116, 100, 102, 39); }

struct FltShown {
    dsp::EqBandConfig band{};
    int field = -2;
    bool drawn = false;
};
FltShown s_flt[2];
int s_flt_line = -1;
int s_flt_ring = -1;  // cadre télécommande du sélecteur de voie

void small_field(St7796Spi &tft, const UiTheme &theme, const Rect &r, const char *txt, bool sel) {
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 8, theme.bg_elevated);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 8, sel ? theme.accent_primary : theme.border);
    const uint8_t size = (St7796Spi::text_width(txt, 2) <= r.w - 2) ? 2 : 1;  // lisible si la place le permet
    tft.draw_text(txt, r.center_x(), r.center_y(), size, sel ? theme.accent_primary : theme.text_primary,
                  theme.bg_elevated, TextDatum::MiddleCenter);
}

/** @brief `field` : champ sélectionné (2 fréq, 5 type, 4 Q, 3 gain), -1 si l'autre filtre est actif. */
void draw_filter_card(St7796Spi &tft, const UiTheme &theme, int side, uint8_t band,
                      const dsp::EqBandConfig &b, int field, bool full) {
    const Rect c = flt_card(side);
    FltShown &sh = s_flt[side];
    const bool sel = (field >= 0);
    full = full || !sh.drawn || ((sh.field >= 0) != sel);
    const bool field_changed = full || sh.field != field;

    if (full) {
        tft.fill_round_rect(c.x, c.y, c.w, c.h, 12, theme.bg_surface);
        tft.draw_round_rect(c.x, c.y, c.w, c.h, 12, sel ? theme.accent_primary : theme.border);
        char title[13];
        std::snprintf(title, sizeof(title), "%.12s", mv_band_label(band));
        tft.draw_text(title, c.x + 10, c.y + 10, 2, sel ? theme.accent_primary : theme.text_secondary,
                      theme.bg_surface, TextDatum::TopLeft);
        draw_step_button(tft, theme, flt_minus(side), "-");
        draw_step_button(tft, theme, flt_plus(side), "+");
    }
    if (full || sh.band.state != b.state) {
        draw_toggle_switch(tft, theme, static_cast<int16_t>(c.x + 166), static_cast<int16_t>(c.y + 6),
                           b.state == dsp::EqState::On);
    }
    char buf[16];
    if (field_changed || sh.band.freq != b.freq) {
        std::snprintf(buf, sizeof(buf), "%d Hz", static_cast<int>(b.freq));
        char padded[20];
        const int pad = std::max(0, 10 - static_cast<int>(std::strlen(buf))) / 2;
        std::snprintf(padded, sizeof(padded), "%*s%s%*s", pad, "", buf, pad, "");
        tft.fill_rect(c.x + 8, c.y + 36, c.w - 16, 25, theme.bg_surface);
        tft.draw_text(padded, c.center_x(), static_cast<int16_t>(c.y + 48), 3,
                      (field == 2) ? theme.accent_primary : theme.text_primary, theme.bg_surface,
                      TextDatum::MiddleCenter);
    }
    if (field_changed || sh.band.filter_type != b.filter_type) {
        const uint8_t t = static_cast<uint8_t>(b.filter_type);
        small_field(tft, theme, flt_type(side), (t < 12) ? kFilterTypeShort[t] : "?", field == 5);
    }
    if (field_changed || sh.band.Q != b.Q) {
        std::snprintf(buf, sizeof(buf), "Q%.2f", static_cast<double>(b.Q));
        small_field(tft, theme, flt_q(side), buf, field == 4);
    }
    if (field_changed || sh.band.boost != b.boost) {
        std::snprintf(buf, sizeof(buf), "%+.1fdB", static_cast<double>(b.boost));
        small_field(tft, theme, flt_gain(side), buf, field == 3);
    }
    sh.band = b;
    sh.field = field;
    sh.drawn = true;
}

}  // namespace

void filters_adjust(UiState &s, const UiServices &svc, int dir) {
    const FilterLines fl = filter_lines();
    filter_clamp(s, fl);
    if (s.flt.field == 0) {  // sélecteur de voie
        if (fl.count > 0 && dir != 0) {
            s.flt.line = (s.flt.line + ((dir > 0) ? 1 : fl.count - 1)) % fl.count;
            filter_clamp(s, fl);
        }
        return;
    }
    const uint8_t band = filter_band(s, fl, s.flt.side);
    if (band == 0) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    band_param_adjust(svc, band, s.flt.field, dir, s.scratch_cfg.eq_bands[band]);
}

void filters_cycle(UiState &s, int dir) {
    const FilterLines fl = filter_lines();
    filter_clamp(s, fl);
    static constexpr int kFields[4] = {2, 5, 4, 3};
    int side_of[9] = {0};
    int field_of[9] = {0};
    int n = 1;  // position 0 : sélecteur de voie
    for (int side = 0; side < 2; ++side) {
        if (filter_band(s, fl, side) == 0) {
            continue;
        }
        for (int f : kFields) {
            side_of[n] = side;
            field_of[n] = f;
            ++n;
        }
    }
    int cur = 0;
    for (int i = 1; i < n; ++i) {
        if (s.flt.field != 0 && side_of[i] == s.flt.side && field_of[i] == s.flt.field) cur = i;
    }
    cur = ((cur + dir) % n + n) % n;
    s.flt.field = field_of[cur];
    if (cur > 0) s.flt.side = side_of[cur];
}

void filters_toggle(UiState &s, const UiServices &svc) {
    const FilterLines fl = filter_lines();
    filter_clamp(s, fl);
    const uint8_t band = filter_band(s, fl, s.flt.side);
    if (band == 0 || svc.audio == nullptr) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    dsp::EqBandConfig b = s.scratch_cfg.eq_bands[band];
    b.state = (b.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
    ui_apply_eq_band(svc, band, b);
}

void page_filters_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Filters, svc);
    s_flt_line = -1;
    s_flt_ring = -1;
    page_filters_update(tft, theme, s, svc);
}

void page_filters_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const FilterLines fl = filter_lines();
    if (fl.count == 0) {
        return;
    }
    filter_clamp(s, fl);
    if (!snapshot_config(svc, s.scratch_cfg)) {
        return;
    }
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const bool line_changed = (s_flt_line != s.flt.line);
    if (line_changed) {
        const char *labels[3] = {fl.labels[0], fl.labels[1], fl.labels[2]};
        draw_segments(tft, theme, kFltSegs, labels, fl.count, s.flt.line);
        tft.fill_rect(0, kFltCardY - 4, St7796Spi::kWidth, kTabBarY - kFltCardY + 4, theme.bg_deep);
        s_flt[0].drawn = s_flt[1].drawn = false;
    }
    bool curve_changed = line_changed;
    for (int side = 0; side < 2; ++side) {
        const uint8_t band = filter_band(s, fl, side);
        if (band == 0) {
            continue;
        }
        const dsp::EqBandConfig &b = cfg.eq_bands[band];
        const FltShown &sh = s_flt[side];
        const int field = (side == s.flt.side && s.flt.field >= 2) ? s.flt.field : -1;
        curve_changed = curve_changed || !sh.drawn || sh.field != field || sh.band.freq != b.freq ||
                        sh.band.Q != b.Q || sh.band.boost != b.boost || sh.band.state != b.state ||
                        sh.band.filter_type != b.filter_type;
        draw_filter_card(tft, theme, side, band, b, field, line_changed);
    }
    if (curve_changed) {
        draw_response_curve(tft, theme, kFltCurve, cfg, CurveMode::Pair, filter_band(s, fl, 0),
                            filter_band(s, fl, 1), filter_band(s, fl, s.flt.side), line_changed);
    }
    if (s_flt_ring != (s.flt.field == 0 ? 1 : 0)) {
        s_flt_ring = (s.flt.field == 0) ? 1 : 0;
        draw_focus_ring(tft, theme, kFltSegs, s_flt_ring == 1);
    }
    s_flt_line = s.flt.line;
}

bool page_filters_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Filters, s, svc)) {
        return true;
    }
    const FilterLines fl = filter_lines();
    const int seg = segments_hit(kFltSegs, fl.count, x, y);
    if (seg >= 0) {
        s.flt.line = seg;
        filter_clamp(s, fl);
        if (s.flt.field == 0) s.flt.field = 2;
        return true;
    }
    for (int side = 0; side < 2; ++side) {
        const uint8_t band = filter_band(s, fl, side);
        if (band == 0 || !flt_card(side).contains(x, y)) {
            continue;
        }
        const bool was_sel = (s.flt.side == side && s.flt.field != 0);
        s.flt.side = side;
        if (s.flt.field == 0) s.flt.field = 2;
        if (flt_toggle(side).contains(x, y)) {
            filters_toggle(s, svc);
            return true;
        }
        if (flt_minus(side).contains(x, y) || flt_plus(side).contains(x, y)) {
            if (!was_sel) {
                s.flt.field = 2;  // l'autre filtre était réglé : on repart sur la fréquence
            }
            s.touch_repeatable = true;
            filters_adjust(s, svc, flt_plus(side).contains(x, y) ? +1 : -1);
            return true;
        }
        snapshot_config(svc, s.scratch_cfg);
        const dsp::EqBandConfig &b = s.scratch_cfg.eq_bands[band];
        char buf[12];
        struct Field { Rect r; int param; };
        const Field fields[4] = {{flt_freq(side), 2}, {flt_type(side), 5}, {flt_q(side), 4}, {flt_gain(side), 3}};
        for (const Field &f : fields) {
            if (!f.r.contains(x, y)) {
                continue;
            }
            if (!was_sel || s.flt.field != f.param) {
                s.flt.field = f.param;  // 1er toucher : sélection
                return true;
            }
            switch (f.param) {  // 2e toucher : saisie
                case 2:
                    std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(b.freq));
                    open_numeric_keypad(s, mv_band_label(band), KeypadTarget::EqFreq, band, buf, 5, false, false,
                                        PageId::Filters);
                    break;
                case 3:
                    std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(b.boost));
                    open_numeric_keypad(s, mv_band_label(band), KeypadTarget::EqGain, band, buf, 5, true, true,
                                        PageId::Filters);
                    break;
                case 4:
                    std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(b.Q));
                    open_numeric_keypad(s, mv_band_label(band), KeypadTarget::EqQ, band, buf, 4, true, false,
                                        PageId::Filters);
                    break;
                default:
                    band_param_adjust(svc, band, 5, +1, b);
                    break;
            }
            return true;
        }
        return true;
    }
    return false;
}

// =============================================================================
// Page Compresseur
// =============================================================================
namespace {

constexpr const char *kCompSegLabels[2] = {"COMPRESSEURS", "AUTRES BLOCS"};
constexpr Rect kCompSegs{10, 8, 460, 36};
constexpr Rect kCompCurve{10, 52, 150, 156};
constexpr Rect kCompRows[2] = {{170, 54, 300, 74}, {170, 136, 300, 74}};
constexpr Rect kCompPrev{10, 214, 40, 42};
constexpr Rect kCompNext{120, 214, 40, 42};
constexpr Rect kCompSide[3] = {{170, 218, 94, 40}, {273, 218, 94, 40}, {376, 218, 94, 40}};
constexpr const char *kCompSideLabels[3] = {"G", "D", "G+D"};
constexpr Rect kCompSideZone{170, 218, 300, 40};
constexpr Rect kCompUnitZone{10, 214, 150, 42};

struct CompShown {
    uint32_t generation = 0;
    int unit = -1;
    int side = -1;
    int field = -1;
    float val[2] = {-1e9f, -1e9f};
};
CompShown s_comp;

const CompUnit *comp_unit(UiState &s, const CtrlView &cv) {
    if (cv.comp_count == 0) {
        return nullptr;
    }
    s.comp.unit = std::clamp<int>(s.comp.unit, 0, cv.comp_count - 1);
    const CompUnit &u = cv.comps[s.comp.unit];
    if (u.thr[1] < 0) {
        s.comp.side = 0;  // compresseur mono
    }
    return &u;
}

/** @brief Index CTRL à régler : `out[0]` affiché, `out[1]` = voie liée (-1 sinon). */
void comp_targets(const UiState &s, const CompUnit &u, int field, int (&out)[2]) {
    const int8_t *idx = (field == 0) ? u.thr : u.gain;
    out[0] = idx[(s.comp.side == 1) ? 1 : 0];
    out[1] = (s.comp.side == 2) ? idx[1] : -1;
}

void comp_set(const UiServices &svc, const int (&idx)[2], float value) {
    dspmap::CtrlItem it{};
    float v = 0.0f;
    for (int i : idx) {
        if (i >= 0 && svc.dsp_map->ctrl_at(static_cast<uint8_t>(i), it, v)) {
            ui_ctrl_set(svc, it.id, value);
        }
    }
}

}  // namespace

void comp_adjust(UiState &s, const UiServices &svc, int steps) {
    if (svc.dsp_map == nullptr || steps == 0) {
        return;
    }
    const CtrlView &cv = ctrl_view(svc);
    const CompUnit *u = comp_unit(s, cv);
    if (u == nullptr) {
        return;
    }
    const int dir = (steps > 0) ? 1 : -1;
    switch (s.comp.field) {
        case -1:  // sélecteur : « Autres blocs »
            if (cv.other_count > 0) request_page(s, PageId::Modules);
            return;
        case 2:  // voie G / D / G+D
            if (u->thr[1] >= 0) s.comp.side = (s.comp.side + dir + 3) % 3;
            return;
        case 3:  // compresseur
            if (cv.comp_count > 1) {
                s.comp.unit = (s.comp.unit + dir + cv.comp_count) % cv.comp_count;
                s.comp.side = 2;
            }
            return;
        default:
            break;
    }
    int idx[2];
    comp_targets(s, *u, s.comp.field, idx);
    dspmap::CtrlItem it{};
    float v = 0.0f;
    if (idx[0] >= 0 && svc.dsp_map->ctrl_at(static_cast<uint8_t>(idx[0]), it, v)) {
        comp_set(svc, idx, v + static_cast<float>(steps) * it.step);
    }
}

void comp_cycle(UiState &s, const UiServices &svc, int dir) {
    const CtrlView &cv = ctrl_view(svc);
    const CompUnit *u = comp_unit(s, cv);
    if (u == nullptr) {
        return;
    }
    int order[5];
    int n = 0;
    order[n++] = -1;
    order[n++] = 0;
    if (u->gain[0] >= 0) order[n++] = 1;
    if (u->thr[1] >= 0) order[n++] = 2;
    if (cv.comp_count > 1) order[n++] = 3;
    int cur = 1;
    for (int i = 0; i < n; ++i) {
        if (order[i] == s.comp.field) cur = i;
    }
    s.comp.field = order[((cur + dir) % n + n) % n];
}

void comp_next_side(UiState &s, const UiServices &svc) {
    const CtrlView &cv = ctrl_view(svc);
    const CompUnit *u = comp_unit(s, cv);
    if (u == nullptr) {
        return;
    }
    if (u->thr[1] >= 0 && s.comp.side != 1) {
        s.comp.side = (s.comp.side == 2) ? 0 : 1;  // G+D -> G -> D
        return;
    }
    s.comp.unit = (s.comp.unit + 1) % cv.comp_count;
    s.comp.side = 2;
}

void page_comp_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Comp, svc);
    const CtrlView &cv = ctrl_view(svc);
    draw_segments(tft, theme, kCompSegs, kCompSegLabels, 2, 0, (cv.other_count > 0) ? 0x03 : 0x01);
    s_comp = CompShown{};
    s_comp.generation = cv.generation;
    page_comp_update(tft, theme, s, svc);
}

void page_comp_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const CtrlView &cv = ctrl_view(svc);
    if (cv.generation != s_comp.generation) {  // nouvelle map : tout redessiner
        s_comp.generation = cv.generation;
        if (cv.comp_count == 0) {
            request_page(s, tab_target(Tab::Comp, svc));
        }
        s.force_redraw = true;
        return;
    }
    const CompUnit *u = comp_unit(s, cv);
    if (u == nullptr) {
        return;
    }
    if ((u->gain[0] < 0 && s.comp.field == 1) || (u->thr[1] < 0 && s.comp.field == 2) ||
        (cv.comp_count < 2 && s.comp.field == 3)) {
        s.comp.field = 0;
    }
    const bool unit_changed = (s_comp.unit != s.comp.unit);
    const bool side_changed = unit_changed || (s_comp.side != s.comp.side);
    const bool field_changed = (s_comp.field != s.comp.field);

    if (unit_changed) {
        tft.fill_rect(0, 210, 166, kTabBarY - 210, theme.bg_deep);
        const bool many = (cv.comp_count > 1);
        if (many) {
            draw_flat_button(tft, theme, kCompPrev, "<", theme.accent_secondary);
            draw_flat_button(tft, theme, kCompNext, ">", theme.accent_secondary);
        }
        char name[13];
        std::snprintf(name, sizeof(name), many ? "%.11s" : "%.12s", u->name);
        const int16_t room = many ? 66 : 150;  // entre les flèches, ou toute la zone
        const uint8_t ns = (St7796Spi::text_width(name, 2) <= room) ? 2 : 1;
        tft.draw_text(name, 85, 235, ns, theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        tft.fill_rect(168, 132, 312, kTabBarY - 132, theme.bg_deep);
    }
    if (side_changed && u->thr[1] >= 0) {
        for (int i = 0; i < 3; ++i) {
            draw_neon_button(tft, theme, kCompSide[i], kCompSideLabels[i], theme.accent_secondary, i == s.comp.side);
        }
    }

    static constexpr const char *kRowLabels[2] = {"Seuil", "Gain sortie"};
    for (int f = 0; f < 2; ++f) {
        int idx[2];
        comp_targets(s, *u, f, idx);
        dspmap::CtrlItem it{};
        float v = 0.0f;
        if (idx[0] < 0 || svc.dsp_map == nullptr || !svc.dsp_map->ctrl_at(static_cast<uint8_t>(idx[0]), it, v)) {
            continue;
        }
        const bool full = unit_changed || field_changed;
        if (!full && !side_changed && s_comp.val[f] == v) {
            continue;
        }
        char txt[20];
        dspmap::format_ctrl_value(it, v, txt, sizeof(txt));
        draw_slider_row(tft, theme, kCompRows[f], kRowLabels[f], txt, v, it.min, it.max, f == s.comp.field, full);
        if (f == 0 && (unit_changed || side_changed || s_comp.val[0] != v)) {
            draw_comp_curve(tft, theme, kCompCurve, v, it.comp_ratio, it.min);
            char ratio[16];
            std::snprintf(ratio, sizeof(ratio), "Ratio %.1f:1", static_cast<double>(it.comp_ratio));
            const uint8_t rs = (St7796Spi::text_width(ratio, 2) <= kCompCurve.w - 12) ? 2 : 1;
            tft.draw_text(ratio, kCompCurve.x + 6, kCompCurve.y + 6, rs, theme.text_secondary, theme.bg_deep,
                          TextDatum::TopLeft);
        }
        s_comp.val[f] = v;
    }
    if (unit_changed || field_changed) {  // cadres télécommande (le changement de compresseur les efface)
        draw_focus_ring(tft, theme, kCompSegs, s.comp.field == -1);
        if (u->thr[1] >= 0) draw_focus_ring(tft, theme, kCompSideZone, s.comp.field == 2, 4);
        if (cv.comp_count > 1) draw_focus_ring(tft, theme, kCompUnitZone, s.comp.field == 3);
    }
    s_comp.unit = s.comp.unit;
    s_comp.side = s.comp.side;
    s_comp.field = s.comp.field;
}

bool page_comp_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Comp, s, svc)) {
        return true;
    }
    const CtrlView &cv = ctrl_view(svc);
    const int seg = segments_hit(kCompSegs, 2, x, y);
    if (seg >= 0) {
        if (seg == 1 && cv.other_count > 0) {
            request_page(s, PageId::Modules);
        }
        return true;
    }
    const CompUnit *u = comp_unit(s, cv);
    if (u == nullptr || svc.dsp_map == nullptr) {
        return false;
    }
    if (cv.comp_count > 1 && (kCompPrev.contains(x, y) || kCompNext.contains(x, y))) {
        const int d = kCompNext.contains(x, y) ? 1 : cv.comp_count - 1;
        s.comp.unit = (s.comp.unit + d) % cv.comp_count;
        s.comp.side = 2;
        if (s.comp.field > 1 || s.comp.field < 0) s.comp.field = 0;
        return true;
    }
    for (int i = 0; u->thr[1] >= 0 && i < 3; ++i) {
        if (kCompSide[i].contains(x, y)) {
            s.comp.side = i;
            if (s.comp.field > 1 || s.comp.field < 0) s.comp.field = 0;
            return true;
        }
    }
    for (int f = 0; f < 2; ++f) {
        float norm = 0.0f;
        const RowHit hit = slider_row_hit(kCompRows[f], x, y, norm);
        if (hit == RowHit::None) {
            continue;
        }
        int idx[2];
        comp_targets(s, *u, f, idx);
        dspmap::CtrlItem it{};
        float v = 0.0f;
        if (idx[0] < 0 || !svc.dsp_map->ctrl_at(static_cast<uint8_t>(idx[0]), it, v)) {
            return true;
        }
        s.comp.field = f;
        switch (hit) {
            case RowHit::Minus:
            case RowHit::Plus:
                s.touch_repeatable = true;
                comp_adjust(s, svc, (hit == RowHit::Plus) ? +1 : -1);
                break;
            case RowHit::Slider: {
                s.touch_repeatable = true;
                const float step = std::max(it.step, 0.1f);
                const float raw = it.min + norm * (it.max - it.min);
                comp_set(svc, idx, std::round(raw / step) * step);
                break;
            }
            case RowHit::Value:
                open_ctrl_keypad(s, svc, idx[0], idx[1], PageId::Comp);
                break;
            default:
                break;
        }
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
