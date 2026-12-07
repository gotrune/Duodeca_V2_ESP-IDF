#include "ui_widgets.hpp"
#include "ui_map_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dsproamp::ui {

namespace {
constexpr Rect kRectsMain[5] = {
    {20, 30, 155, 55},   // 0: Source
    {20, 100, 155, 55},  // 1: Balance
    {180, 5, 220, 220},  // 2: Jauge Volume
    {415, 30, 52, 52},   // 3: Vol +
    {415, 140, 52, 52},  // 4: Vol -
};

/** @brief Onglet visé par la télécommande sur l'accueil. */
Tab main_focus_tab(const UiState &s) {
    switch (s.selected_param) {
        case param_id::kMainEq: return Tab::Eq;
        case param_id::kMainFilters: return Tab::Filters;
        case param_id::kMainComp: return Tab::Comp;
        case param_id::kMainDelay: return Tab::Outputs;
        case param_id::kMainConfig: return Tab::System;
        default: return Tab::Count;
    }
}

GaugeConfig make_vol_gauge(const UiTheme &theme) {
    return GaugeConfig{
        kRectsMain[2].center_x(),
        kRectsMain[2].center_y(),
        98,
        82,
        -103.5f,
        24.0f,
        135,
        405,
        theme.accent_primary,
        theme.bg_elevated,
        true,
        "dB",
    };
}

}  // namespace

// =============================================================================
// Page Initialization
// =============================================================================
void page_init_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    s.init.last_progress = 255;
    s.init.last_title[0] = '\0';
    s.init.last_status[0] = '\0';
    tft.fill_screen(theme.bg_deep);
    page_init_update(tft, theme, s);
}

void page_init_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (std::strcmp(s.init.title, s.init.last_title) != 0) {
        tft.fill_rect(20, 35, St7796Spi::kWidth - 40, 50, theme.bg_deep);
        tft.draw_text(s.init.title, St7796Spi::kWidth / 2, 60, 3,
                      theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        std::snprintf(s.init.last_title, sizeof(s.init.last_title), "%s", s.init.title);
    }

    if (s.init.progress != s.init.last_progress) {
        const uint8_t pct = std::min<uint8_t>(s.init.progress, 100);
        constexpr int16_t kBarW = St7796Spi::kWidth - 80;
        constexpr int16_t kBarH = 40;
        constexpr int16_t kBarX = 40;
        constexpr int16_t kBarY = 140;

        tft.fill_round_rect(kBarX, kBarY, kBarW, kBarH, 8, theme.bg_surface);
        tft.draw_round_rect(kBarX, kBarY, kBarW, kBarH, 8, theme.border);
        if (pct > 0) {
            const int16_t fill_w = static_cast<int16_t>((static_cast<int32_t>(pct) * (kBarW - 4)) / 100);
            if (fill_w > 4) {
                tft.fill_round_rect(kBarX + 2, kBarY + 2, fill_w, kBarH - 4, 6, theme.accent_success);
            }
        }
        char pct_str[8];
        std::snprintf(pct_str, sizeof(pct_str), "%3u%%", static_cast<unsigned>(pct));
        tft.draw_text(pct_str, kBarX + kBarW / 2, kBarY - 24, 3,
                      theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        s.init.last_progress = s.init.progress;
    }

    if (std::strcmp(s.init.status, s.init.last_status) != 0) {
        tft.fill_rect(20, 200, St7796Spi::kWidth - 40, 40, theme.bg_deep);
        tft.draw_text(s.init.status, St7796Spi::kWidth / 2, 220, 2,
                      theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);
        std::snprintf(s.init.last_status, sizeof(s.init.last_status), "%s", s.init.status);
    }
}

// =============================================================================
// Page Main
// =============================================================================
void page_main_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    tft.fill_screen(theme.bg_deep);
    draw_glass_panel(tft, theme, kRectsMain[0], "Source:", false);
    draw_glass_panel(tft, theme, kRectsMain[1], "Balance:", false);
    s.home.last_vol_steps = -1;
    draw_circular_gauge(tft, theme, make_vol_gauge(theme), cfg.volume_general_db,
                        s.selected_param == param_id::kMainVolume, true, &s.home.last_vol_steps);
    draw_icon_button(tft, theme, kRectsMain[3], "+", theme.accent_secondary, false);
    draw_icon_button(tft, theme, kRectsMain[4], "-", theme.accent_secondary, false);

    draw_tab_bar(tft, theme, PageId::Main, svc, main_focus_tab(s));

    // La jauge vient d'être dessinée avec la valeur et la sélection courantes ;
    // forcer les champs dynamiques (Source, Balance, BT) au premier tick update.
    s.home.last_vol = cfg.volume_general_db;
    s.home.last_vol_sel = (s.selected_param == param_id::kMainVolume);
    s.home.last_bal = -999.0f;
    s.home.last_src = 255;
    s.home.last_bt_src = 255;
    s.home.last_bt_text[0] = '\0';
    s.home.last_bt_conn = false;
    s.home.last_playing = false;
    s.home.last_focus = static_cast<int>(main_focus_tab(s));

    page_main_update(tft, theme, s, svc);
}

void page_main_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const uint8_t cur_src = (cfg.src <= 3) ? cfg.src : 1U;

    const bool src_sel = (s.selected_param == param_id::kMainSource);
    const bool bal_sel = (s.selected_param == param_id::kMainBalance);
    const bool vol_sel = (s.selected_param == param_id::kMainVolume);

    if (s.home.last_src != cur_src || s.home.last_src_sel != src_sel) {
        draw_labeled_rect_highlighted(tft, theme, kRectsMain[0], "Source:",
                                      mv_source_label(cur_src), src_sel, 2);
        s.home.last_src = cur_src;
        s.home.last_src_sel = src_sel;
    }

    if (s.home.last_bal != cfg.balance_db || s.home.last_bal_sel != bal_sel) {
        char bal_buf[16];
        std::snprintf(bal_buf, sizeof(bal_buf), "%.1f dB", static_cast<double>(cfg.balance_db));
        draw_labeled_rect_highlighted(tft, theme, kRectsMain[1], "Balance:", bal_buf, bal_sel, 2);
        s.home.last_bal = cfg.balance_db;
        s.home.last_bal_sel = bal_sel;
    }

    if (s.home.last_vol != cfg.volume_general_db || s.home.last_vol_sel != vol_sel) {
        draw_circular_gauge(tft, theme, make_vol_gauge(theme),
                            cfg.volume_general_db, vol_sel, false, &s.home.last_vol_steps);
        s.home.last_vol = cfg.volume_general_db;
        s.home.last_vol_sel = vol_sel;
    }

    // Bandeau métadonnées Bluetooth
    char bt_text[64] = "";
    bool bt_conn = false;
    bool bt_playing = false;
    if (cur_src == 1 && svc.bt != nullptr) {
        bt_conn = svc.bt->is_a2dp_connected();
        bt_playing = svc.bt->is_a2dp_streaming();
        if (bt_conn) {
            bt::BtMetadata meta{};
            svc.bt->get_metadata(meta);

            auto trim_copy = [](const char *src, char *dst, size_t dst_cap) {
                if (src == nullptr || dst == nullptr || dst_cap == 0) {
                    return;
                }
                while (*src == ' ' || *src == '\t' || *src == '\r' || *src == '\n') {
                    ++src;
                }
                size_t len = std::strlen(src);
                while (len > 0 && (src[len - 1] == ' ' || src[len - 1] == '\t' ||
                                   src[len - 1] == '\r' || src[len - 1] == '\n')) {
                    --len;
                }
                const size_t n = std::min(len, dst_cap - 1);
                std::memcpy(dst, src, n);
                dst[n] = '\0';
            };

            char artist[40] = {};
            char title[40] = {};
            trim_copy(meta.artist, artist, sizeof(artist));
            trim_copy(meta.title, title, sizeof(title));

            if (artist[0] != '\0' && title[0] != '\0') {
                std::snprintf(bt_text, sizeof(bt_text), "%s - %s", artist, title);
            } else if (title[0] != '\0') {
                std::snprintf(bt_text, sizeof(bt_text), "%s", title);
            } else if (artist[0] != '\0') {
                std::snprintf(bt_text, sizeof(bt_text), "%s", artist);
            } else {
                std::snprintf(bt_text, sizeof(bt_text), "Connecté");
            }
        } else {
            std::snprintf(bt_text, sizeof(bt_text), "Déconnecté");
        }
    }

    if (s.home.last_bt_src != cur_src || s.home.last_bt_conn != bt_conn ||
        s.home.last_playing != bt_playing || std::strcmp(s.home.last_bt_text, bt_text) != 0) {
        s.home.last_bt_src = cur_src;
        s.home.last_bt_conn = bt_conn;
        s.home.last_playing = bt_playing;
        std::snprintf(s.home.last_bt_text, sizeof(s.home.last_bt_text), "%s", bt_text);

        constexpr int16_t kMetaY = 224;
        constexpr int16_t kMetaH = 24;
        tft.fill_rect(0, kMetaY, St7796Spi::kWidth, kMetaH, theme.bg_deep);
        if (cur_src == 1 && bt_text[0] != '\0') {
            const int16_t y_mid = kMetaY + kMetaH / 2;
            if (bt_conn) {
                if (bt_playing) {
                    tft.fill_triangle(12, y_mid - 7, 12, y_mid + 7, 22, y_mid,
                                      theme.accent_success);
                } else {
                    tft.fill_rect(12, y_mid - 7, 3, 14, theme.accent_warning);
                    tft.fill_rect(18, y_mid - 7, 3, 14, theme.accent_warning);
                }
                if (std::strlen(bt_text) > 36) {
                    bt_text[33] = '.';
                    bt_text[34] = '.';
                    bt_text[35] = '.';
                    bt_text[36] = '\0';
                }
                tft.draw_text(bt_text, 32, y_mid, 2, theme.text_secondary, theme.bg_deep,
                              TextDatum::MiddleLeft);
            } else {
                tft.draw_text(bt_text, 10, y_mid, 2, theme.text_secondary, theme.bg_deep,
                              TextDatum::MiddleLeft);
            }
        }
    }

    const int focus = static_cast<int>(main_focus_tab(s));
    if (focus != s.home.last_focus) {
        draw_tab_bar(tft, theme, PageId::Main, svc, main_focus_tab(s));
        s.home.last_focus = focus;
    }
}

bool page_main_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Main, s, svc)) {
        return true;
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if (kRectsMain[0].contains(x, y)) {
        if (svc.audio != nullptr) {
            const uint8_t next_src = mv_step_source(cfg.src, +1);
            ui_select_source(svc, static_cast<uint8_t>(next_src));
        }
        return true;
    }
    if (kRectsMain[1].contains(x, y)) {
        char buf[12];
        std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.balance_db));
        open_numeric_keypad(s, "Balance", KeypadTarget::Balance, 0, buf, 5, true, true, PageId::Main);
        return true;
    }
    if (kRectsMain[2].contains(x, y)) {
        char buf[12];
        std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(cfg.volume_general_db));
        open_numeric_keypad(s, "Volume", KeypadTarget::Volume, 0, buf, 6, true, true, PageId::Main);
        return true;
    }
    if (kRectsMain[3].contains(x, y)) {
        s.touch_repeatable = true;
        if (svc.audio != nullptr) {
            const float v = std::min(cfg.volume_general_db + 0.5f, 24.0f);
            ui_set_volume_balance(svc, v, cfg.balance_db);
        }
        return true;
    }
    if (kRectsMain[4].contains(x, y)) {
        s.touch_repeatable = true;
        if (svc.audio != nullptr) {
            const float v = std::max(cfg.volume_general_db - 0.5f, -103.5f);
            ui_set_volume_balance(svc, v, cfg.balance_db);
        }
        return true;
    }
    return false;
}

// =============================================================================
// Page EQ (bandes utilisateur 1..12 de la map)
// =============================================================================
namespace {

constexpr Rect kEqCurve{10, 8, 460, 104};
constexpr Rect kEqToggle{8, 216, 60, 42};
constexpr Rect kEqMinus{250, 214, 104, 44};
constexpr Rect kEqPlus{366, 214, 104, 44};
constexpr const char *kEqCardLabels[4] = {"Freq", "Gain", "Q", "Type"};

Rect eq_card(int i) { return Rect{static_cast<int16_t>(10 + i * 116), 158, 110, 50}; }

/** @brief Vignette n° `slot` sur `slots` cases dans la rangée des bandes. */
Rect eq_chip(int slot, int slots) {
    const int16_t step = static_cast<int16_t>(std::min(76, 460 / std::max(1, slots)));
    return Rect{static_cast<int16_t>(10 + slot * step), 118, static_cast<int16_t>(step - 3), 34};
}

/**
 * Bandes affichées : au plus 6 à la fois (cases d'au moins ~62 px pour le doigt). Au-delà, deux
 * groupes (1-6 / 7-12) et une case de bascule ; le groupe affiché est celui de la bande en cours.
 */
constexpr int kEqChipsPerGroup = 6;

struct EqChipRow {
    uint8_t bands[dsp::kNumUserEqBands] = {};  // bandes de la map, dans l'ordre
    int count = 0;
    int first = 0;      // indice (dans bands) de la première bande affichée
    int shown = 0;      // nombre de bandes affichées
    bool grouped = false;
    int slots = 0;      // cases de la rangée (bandes affichées + bascule)
};

EqChipRow eq_chip_row(uint8_t current) {
    EqChipRow r;
    for (uint8_t k = 1; k <= dsp::kNumUserEqBands; ++k) {
        if (mv_has_band(k, kGroupEq)) {
            r.bands[r.count++] = k;
        }
    }
    r.grouped = r.count > kEqChipsPerGroup;
    int cur_pos = 0;
    for (int i = 0; i < r.count; ++i) {
        if (r.bands[i] == current) {
            cur_pos = i;
        }
    }
    r.first = r.grouped ? (cur_pos / kEqChipsPerGroup) * kEqChipsPerGroup : 0;
    r.shown = r.grouped ? std::min(kEqChipsPerGroup, r.count - r.first) : r.count;
    r.slots = r.grouped ? kEqChipsPerGroup + 1 : r.count;
    return r;
}

void eq_value_text(const dsp::EqBandConfig &b, int card, char (&out)[16]) {
    const uint8_t t = static_cast<uint8_t>(b.filter_type);
    switch (card) {
        case 0: std::snprintf(out, sizeof(out), "%d Hz", static_cast<int>(b.freq)); break;
        case 1: std::snprintf(out, sizeof(out), "%+.1f dB", static_cast<double>(b.boost)); break;
        case 2: std::snprintf(out, sizeof(out), "%.2f", static_cast<double>(b.Q)); break;
        default: std::snprintf(out, sizeof(out), "%s", (t < 12) ? kFilterTypeNames[t] : "?"); break;
    }
}

void draw_eq_chips(St7796Spi &tft, const UiTheme &theme, const cfg::AppConfig &cfg, uint8_t current) {
    const EqChipRow row = eq_chip_row(current);
    tft.fill_rect(10, 118, 460, 34, theme.bg_deep);  // le groupe affiché peut changer
    if (row.grouped) {
        // Case de bascule vers l'autre groupe (ex. « 7-12 »)
        const int other = (row.first == 0) ? kEqChipsPerGroup : 0;
        const int other_last = std::min(row.count, other + kEqChipsPerGroup) - 1;
        const Rect t = eq_chip(kEqChipsPerGroup, row.slots);
        char lbl[8];
        std::snprintf(lbl, sizeof(lbl), "%u-%u", static_cast<unsigned>(row.bands[other]),
                      static_cast<unsigned>(row.bands[other_last]));
        tft.fill_round_rect(t.x, t.y, t.w, t.h, 8, theme.bg_elevated);
        tft.draw_round_rect(t.x, t.y, t.w, t.h, 8, theme.accent_secondary);
        tft.draw_text(lbl, t.center_x(), t.center_y(), 2, theme.accent_secondary, theme.bg_elevated,
                      TextDatum::MiddleCenter);
    }
    for (int i = 0; i < row.shown; ++i) {
        const uint8_t k = row.bands[row.first + i];
        const Rect r = eq_chip(i, row.slots);
        const bool cur = (k == current);
        const bool on = (cfg.eq_bands[k].state == dsp::EqState::On);
        const uint16_t bg = cur ? theme.accent_primary : theme.bg_surface;
        tft.fill_round_rect(r.x, r.y, r.w, r.h, 8, bg);
        tft.draw_round_rect(r.x, r.y, r.w, r.h, 8, on ? theme.accent_success : theme.border);
        char num[4];
        std::snprintf(num, sizeof(num), "%u", static_cast<unsigned>(k));
        tft.draw_text(num, r.center_x(), r.center_y(), 2,
                      cur ? kColorBlack : (on ? theme.text_primary : theme.text_muted), bg,
                      TextDatum::MiddleCenter);
    }
}

}  // namespace

void eq_adjust(UiState &s, const UiServices &svc, int dir) {
    const uint8_t idx = s.current_eq_index;
    if (dir == 0 || !mv_has_band(idx, kGroupEq)) {
        return;
    }
    if (s.selected_eq_param == 0) {
        s.current_eq_index = mv_step_band(idx, dir, kGroupEq);  // bandes présentes dans la map
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    band_param_adjust(svc, idx, s.selected_eq_param, dir, s.scratch_cfg.eq_bands[idx]);
}

void page_eq_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Eq, svc);
    draw_step_button(tft, theme, kEqMinus, "-");
    draw_step_button(tft, theme, kEqPlus, "+");
    s.eq.last_idx = 255;
    page_eq_update(tft, theme, s, svc);
}

void page_eq_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (!mv_has_band(s.current_eq_index, kGroupEq)) {
        s.current_eq_index = mv_first_band(kGroupEq);
    }
    const uint8_t idx = s.current_eq_index;
    if (idx == 0 || idx >= dsp::kNumEqBands || !snapshot_config(svc, s.scratch_cfg)) {
        return;
    }
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const dsp::EqBandConfig &b = cfg.eq_bands[idx];
    const bool enabled = (b.state == dsp::EqState::On);
    const uint8_t ftype = static_cast<uint8_t>(b.filter_type);
    const bool first = (s.eq.last_idx == 255);
    const bool band_changed = (s.eq.last_idx != idx);
    const bool state_changed = band_changed || (s.eq.last_enabled != enabled);
    const bool sel_changed = first || (s.eq.last_sel != s.selected_eq_param);
    const bool changed[4] = {band_changed || s.eq.last_freq != b.freq, band_changed || s.eq.last_gain != b.boost,
                             band_changed || s.eq.last_q != b.Q, band_changed || s.eq.last_type != ftype};

    if (state_changed) {
        draw_eq_chips(tft, theme, cfg, idx);
        draw_toggle_switch(tft, theme, 14, 224, enabled);
    }
    if (band_changed || sel_changed) {
        char name[20];
        std::snprintf(name, sizeof(name), "%-14.14s", mv_band_label(idx));
        tft.draw_text(name, 74, 237, 2, (s.selected_eq_param <= 1) ? theme.accent_primary : theme.text_secondary,
                      theme.bg_deep, TextDatum::MiddleLeft);
    }
    static constexpr int kCardParam[4] = {2, 3, 4, 5};
    bool curve = state_changed;
    for (int i = 0; i < 4; ++i) {
        curve = curve || changed[i];
        if (changed[i] || sel_changed) {
            char txt[16];
            eq_value_text(b, i, txt);
            draw_param_card(tft, theme, eq_card(i), kEqCardLabels[i], txt, s.selected_eq_param == kCardParam[i]);
        }
    }
    if (curve) {
        draw_response_curve(tft, theme, kEqCurve, cfg, CurveMode::Eq, 0, 0, idx, first);
    }
    s.eq.last_idx = idx;
    s.eq.last_enabled = enabled;
    s.eq.last_freq = b.freq;
    s.eq.last_gain = b.boost;
    s.eq.last_q = b.Q;
    s.eq.last_type = ftype;
    s.eq.last_sel = s.selected_eq_param;
}

bool page_eq_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Eq, s, svc)) {
        return true;
    }
    const uint8_t idx = s.current_eq_index;
    if (idx == 0 || idx >= dsp::kNumEqBands || !mv_has_band(idx, kGroupEq)) {
        return false;
    }
    const EqChipRow row = eq_chip_row(idx);
    for (int i = 0; i < row.shown; ++i) {
        if (eq_chip(i, row.slots).contains(x, y)) {
            s.current_eq_index = row.bands[row.first + i];
            return true;
        }
    }
    if (row.grouped && eq_chip(kEqChipsPerGroup, row.slots).contains(x, y)) {
        // Bascule 1-6 / 7-12 : première bande de l'autre groupe
        s.current_eq_index = row.bands[(row.first == 0) ? kEqChipsPerGroup : 0];
        return true;
    }
    if (kEqMinus.contains(x, y) || kEqPlus.contains(x, y)) {
        s.touch_repeatable = (s.selected_eq_param >= 2 && s.selected_eq_param <= 4);
        eq_adjust(s, svc, kEqPlus.contains(x, y) ? +1 : -1);
        return true;
    }
    snapshot_config(svc, s.scratch_cfg);
    dsp::EqBandConfig band = s.scratch_cfg.eq_bands[idx];
    if (kEqToggle.contains(x, y)) {
        band.state = (band.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
        if (svc.audio != nullptr) {
            ui_apply_eq_band(svc, idx, band);
        }
        return true;
    }
    for (int i = 0; i < 4; ++i) {
        if (!eq_card(i).contains(x, y)) {
            continue;
        }
        const int param = i + 2;
        if (s.selected_eq_param != param) {
            s.selected_eq_param = param;  // 1er toucher : sélection
            return true;
        }
        char buf[12];  // 2e toucher : saisie au clavier (type suivant pour « Type »)
        if (i == 0) {
            std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(band.freq));
            open_numeric_keypad(s, "Fréquence", KeypadTarget::EqFreq, idx, buf, 5, false, false, PageId::Eq);
        } else if (i == 1) {
            std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(band.boost));
            open_numeric_keypad(s, "Gain", KeypadTarget::EqGain, idx, buf, 5, true, true, PageId::Eq);
        } else if (i == 2) {
            std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(band.Q));
            open_numeric_keypad(s, "Q", KeypadTarget::EqQ, idx, buf, 4, true, false, PageId::Eq);
        } else {
            band_param_adjust(svc, idx, 5, +1, band);
        }
        return true;
    }
    return false;
}

// =============================================================================
// Onglet Sorties : délais et volumes analogiques
// =============================================================================
namespace {

constexpr Rect kOutSegs{10, 8, 460, 36};
constexpr const char *kOutSegLabels[2] = {"DELAIS", "VOLUMES"};
constexpr Rect kDelayRows[3] = {{10, 54, 460, 62}, {10, 124, 460, 62}, {10, 194, 460, 62}};
constexpr Rect kAVolRows[2] = {{10, 54, 460, 73}, {10, 135, 460, 73}};
constexpr Rect kAVolLink{13, 217, 454, 40};
int s_out_ring = -1;  // cadre télécommande du sélecteur DELAIS / VOLUMES

void draw_out_segments(St7796Spi &tft, const UiTheme &theme, int active) {
    s_out_ring = -1;
    const UiMapView &mv = map_view();
    const uint8_t enabled = static_cast<uint8_t>((mv.delay_count > 0 ? 0x01 : 0) | (mv.vol_count > 0 ? 0x02 : 0));
    draw_segments(tft, theme, kOutSegs, kOutSegLabels, 2, active, enabled);
}

void draw_out_ring(St7796Spi &tft, const UiTheme &theme, const UiState &s) {
    const int on = s.out_seg_focus ? 1 : 0;
    if (on != s_out_ring) {
        draw_focus_ring(tft, theme, kOutSegs, on == 1);
        s_out_ring = on;
    }
}

bool out_segments_touch(int16_t x, int16_t y, int active, UiState &s) {
    const int seg = segments_hit(kOutSegs, 2, x, y);
    if (seg < 0) {
        return false;
    }
    if (seg != active) {
        if (seg == 0 && map_view().delay_count > 0) request_page(s, PageId::Delay);
        if (seg == 1 && map_view().vol_count > 0) request_page(s, PageId::AnalogVolume);
    }
    return true;
}

float delay_value(const cfg::AppConfig &cfg, int slot) {
    const uint8_t cell = mv_delay_cell(slot);
    return (cell >= 1 && cell <= 3) ? cfg.delays_ms[cell - 1] : 0.0f;
}

bool avol_value(const UiServices &svc, int slot, float &out_db) {
    const uint8_t ch = mv_vol_channel(slot);
    return ch <= 1 && svc.audio != nullptr && svc.audio->analog_volume_db(ch, out_db);
}

void draw_avol_link_button(St7796Spi &tft, const UiTheme &theme, bool linked) {
    draw_neon_button(tft, theme, kAVolLink, linked ? "G + D LIES" : "G / D SEPARES", theme.accent_secondary,
                     linked);
}

}  // namespace

void page_delay_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (s.selected_param >= param_id::kDelay1 && s.selected_param <= param_id::kDelay3) {
        s.selected_delay_index = s.selected_param - param_id::kDelay1;
    } else {
        s.selected_delay_index = 0;
        s.selected_param = param_id::kDelay1;
    }
    if (s.selected_delay_index >= map_view().delay_count) {
        s.selected_delay_index = 0;
        s.selected_param = param_id::kDelay1;
    }
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::Delay, svc);
    draw_out_segments(tft, theme, 0);
    s.delay.last_sel = -2;
    page_delay_update(tft, theme, s, svc);
}

void page_delay_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const int sel = s.out_seg_focus ? -1 : s.selected_delay_index;
    const bool full = (cfg.framerate != s.delay.last_fs) || (sel != s.delay.last_sel);
    for (int i = 0; i < map_view().delay_count; ++i) {
        const float v = delay_value(cfg, i);
        if (full || s.delay.last_vals[i] != v) {
            char txt[16];
            std::snprintf(txt, sizeof(txt), "%.1f ms", static_cast<double>(v));
            draw_slider_row(tft, theme, kDelayRows[i], mv_delay_label(i), txt, v, 0.0f,
                            mv_delay_max_ms(i, cfg.framerate), i == sel, full);
            s.delay.last_vals[i] = v;
        }
    }
    draw_out_ring(tft, theme, s);
    s.delay.last_fs = cfg.framerate;
    s.delay.last_sel = sel;
}

bool page_delay_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::Delay, s, svc) || out_segments_touch(x, y, 0, s)) {
        return true;
    }
    for (int i = 0; i < map_view().delay_count; ++i) {
        float norm = 0.0f;
        const RowHit hit = slider_row_hit(kDelayRows[i], x, y, norm);
        if (hit == RowHit::None) {
            continue;
        }
        s.selected_delay_index = i;
        s.out_seg_focus = false;
        s.selected_param = param_id::kDelay1 + i;
        if (svc.audio == nullptr || hit == RowHit::Body || hit == RowHit::Value) {
            return true;
        }
        s.touch_repeatable = true;
        snapshot_config(svc, s.scratch_cfg);
        const float max_ms = mv_delay_max_ms(i, s.scratch_cfg.framerate);
        float v = delay_value(s.scratch_cfg, i);
        if (hit == RowHit::Slider) {
            v = norm * max_ms;
        } else {
            v += (hit == RowHit::Plus) ? 0.1f : -0.1f;
        }
        ui_set_delay(svc, mv_delay_cell(i), std::clamp(v, 0.0f, max_ms));
        return true;
    }
    return false;
}

PageId delay_or_volume_page() {
    const UiMapView &mv = map_view();
    if (mv.delay_count > 0) return PageId::Delay;
    if (mv.vol_count > 0) return PageId::AnalogVolume;
    return PageId::Main;
}

void avol_adjust(UiState &s, const UiServices &svc, int slot, float delta_db) {
    const uint8_t ch = mv_vol_channel(slot);
    float cur = 0.0f;
    if (ch > 1 || svc.audio == nullptr || !svc.audio->analog_volume_db(ch, cur)) {
        return;
    }
    const float next = std::clamp(cur + delta_db, cfg::kAnalogVolMinDb, cfg::kAnalogVolMaxDb);
    const bool both = s.avol.linked && map_view().vol_count >= 2;
    const uint8_t mask = both ? 0x03U : static_cast<uint8_t>(1U << ch);
    ui_set_analog_volume(svc, mask, next);
}

void page_avol_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const int n = map_view().vol_count;
    if (s.selected_avol_index > ((n >= 2) ? n : n - 1)) {  // n : bouton G + D
        s.selected_avol_index = 0;
    }
    if (s.selected_avol_index < n) {
        s.selected_param = param_id::kAnaVol1 + s.selected_avol_index;
    }
    tft.fill_screen(theme.bg_deep);
    draw_tab_bar(tft, theme, PageId::AnalogVolume, svc);
    draw_out_segments(tft, theme, 1);
    s.avol.last_sel = -2;
    s.avol.last_linked = !s.avol.linked;
    page_avol_update(tft, theme, s, svc);
}

void page_avol_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const int n = map_view().vol_count;
    const int sel = s.out_seg_focus ? -1 : s.selected_avol_index;
    const bool full = (sel != s.avol.last_sel);
    for (int i = 0; i < n; ++i) {
        float v = 0.0f;
        const bool ok = avol_value(svc, i, v);
        const float shown = ok ? v : -999.0f;
        if (full || s.avol.last_vals[i] != shown) {
            char txt[16];
            if (ok) {
                std::snprintf(txt, sizeof(txt), "%+.1f dB", static_cast<double>(v));
            } else {
                std::snprintf(txt, sizeof(txt), "--");
            }
            draw_slider_row(tft, theme, kAVolRows[i], mv_vol_label(i), txt, ok ? v : cfg::kAnalogVolMinDb,
                            cfg::kAnalogVolMinDb, cfg::kAnalogVolMaxDb, i == sel, full);
            s.avol.last_vals[i] = shown;
        }
    }
    if (n >= 2 && s.avol.last_linked != s.avol.linked) {
        draw_avol_link_button(tft, theme, s.avol.linked);
    }
    if (n >= 2 && full) {
        draw_focus_ring(tft, theme, kAVolLink, sel == n, 5);
    }
    draw_out_ring(tft, theme, s);
    s.avol.last_sel = sel;
    s.avol.last_linked = s.avol.linked;
}

bool page_avol_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (tab_bar_touch(x, y, PageId::AnalogVolume, s, svc) || out_segments_touch(x, y, 1, s)) {
        return true;
    }
    const int n = map_view().vol_count;
    if (n >= 2 && kAVolLink.contains(x, y)) {
        s.avol.linked = !s.avol.linked;
        s.out_seg_focus = false;
        return true;
    }
    for (int i = 0; i < n; ++i) {
        float norm = 0.0f;
        const RowHit hit = slider_row_hit(kAVolRows[i], x, y, norm);
        if (hit == RowHit::None) {
            continue;
        }
        s.selected_avol_index = i;
        s.out_seg_focus = false;
        s.selected_param = param_id::kAnaVol1 + i;
        float cur = 0.0f;
        if (hit == RowHit::Minus || hit == RowHit::Plus) {
            s.touch_repeatable = true;
            avol_adjust(s, svc, i, (hit == RowHit::Plus) ? 0.5f : -0.5f);
        } else if (hit == RowHit::Slider && avol_value(svc, i, cur)) {
            s.touch_repeatable = true;
            const float target = cfg::kAnalogVolMinDb + norm * (cfg::kAnalogVolMaxDb - cfg::kAnalogVolMinDb);
            avol_adjust(s, svc, i, std::round(target * 2.0f) / 2.0f - cur);  // pas de 0,5 dB
        }
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
