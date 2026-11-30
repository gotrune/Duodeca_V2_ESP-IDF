#include "ui_internal.hpp"
#include "ui_map_view.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace dsproamp::ui {

namespace {
constexpr Rect kRectsMain[8] = {
    {20, 30, 155, 55},   // 0: Source
    {20, 100, 155, 55},  // 1: Balance
    {180, 5, 220, 220},  // 2: Jauge Volume
    {415, 30, 52, 52},   // 3: Vol +
    {415, 140, 52, 52},  // 4: Vol -
    {20, 250, 100, 50},  // 5: CONFIG
    {180, 250, 130, 50}, // 6: EQ
    {330, 250, 130, 50}, // 7: DELAY
};

constexpr Rect kRectsEq[8] = {
    {20, 20, 440, 60},   // 0: Header EQ N + mini-courbe + switch
    {20, 100, 200, 60},  // 1: Freq
    {240, 100, 200, 60}, // 2: Gain
    {20, 180, 200, 60},  // 3: Q
    {240, 180, 200, 60}, // 4: Type
    {20, 250, 120, 50},  // 5: RETOUR
    {180, 250, 120, 50}, // 6: -
    {340, 250, 120, 50}, // 7: +
};

constexpr Rect kRectsDelay[4] = {
    {40, 20, 400, 65},   // 0: Delai 1 (Analogique)
    {40, 95, 400, 65},   // 1: Delai 2 (Numerique 1)
    {40, 170, 400, 65},  // 2: Delai 3 (Numerique 2)
    {20, 250, 120, 50},  // 3: RETOUR
};

constexpr Rect kRectDelayToVol{340, 250, 120, 50};  // Page Delay : accès aux volumes analogiques

constexpr Rect kRectsAVol[5] = {
    {40, 30, 400, 85},    // 0: Volume analogique, emplacement 0 (G)
    {40, 130, 400, 85},   // 1: Volume analogique, emplacement 1 (D)
    {20, 250, 120, 50},   // 2: RETOUR
    {180, 250, 120, 50},  // 3: LIER G/D
    {340, 250, 120, 50},  // 4: DELAY (si la map a des délais)
};

/** @brief Libellé du bouton d'accueil menant aux délais / volumes analogiques. */
const char *main_delay_btn_label() {
    const UiMapView &mv = map_view();
    return (mv.delay_count == 0 && mv.vol_count > 0) ? "VOLUME" : "DELAY";
}

bool avol_value(const UiServices &svc, int slot, float &out_db) {
    const uint8_t ch = mv_vol_channel(slot);
    return ch <= 1 && svc.audio != nullptr && svc.audio->analog_volume_db(ch, out_db);
}

void draw_avol_card(St7796Spi &tft, const UiTheme &theme, int slot, bool ok, float value_db,
                    bool is_selected) {
    const Rect &r = kRectsAVol[slot];
    const uint16_t bg_col = is_selected ? theme.accent_primary : theme.bg_surface;
    tft.fill_round_rect(r.x, r.y, r.w, r.h, 12, bg_col);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 12, theme.border);
    tft.draw_text(mv_vol_label(slot), r.x + 15, r.y + 14, 2, theme.text_primary, bg_col,
                  TextDatum::TopLeft);
    char val_str[16];
    if (ok) {
        std::snprintf(val_str, sizeof(val_str), "%+.1f dB", static_cast<double>(value_db));
    } else {
        std::snprintf(val_str, sizeof(val_str), "--");
    }
    tft.draw_text(val_str, static_cast<int16_t>(r.x + r.w - 15), static_cast<int16_t>(r.y + 12),
                  2, theme.text_primary, bg_col, TextDatum::TopRight);
    const Rect slider_rect{static_cast<int16_t>(r.x + 15), static_cast<int16_t>(r.y + 50),
                           static_cast<int16_t>(r.w - 30), 20};
    draw_slider(tft, theme, slider_rect, ok ? value_db : cfg::kAnalogVolMinDb,
                cfg::kAnalogVolMinDb, cfg::kAnalogVolMaxDb);
}

void draw_avol_link_button(St7796Spi &tft, const UiTheme &theme, bool linked) {
    draw_neon_button(tft, theme, kRectsAVol[3], linked ? "G+D LIES" : "G / D", theme.accent_secondary,
                     linked);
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

/** @brief Carte du délai n° `index` de la map active (libellé et maximum de la map). */
void draw_delay_card(St7796Spi &tft, const UiTheme &theme, int index,
                     float value_ms, bool is_selected, float max_ms) {
    const Rect &r = kRectsDelay[index];
    const uint16_t bg_col = is_selected ? theme.accent_primary : theme.bg_surface;

    tft.fill_round_rect(r.x, r.y, r.w, r.h, 12, bg_col);
    tft.draw_round_rect(r.x, r.y, r.w, r.h, 12, theme.border);
    tft.draw_text(mv_delay_label(index), r.x + 15, r.y + 14, 1, theme.text_primary, bg_col,
                  TextDatum::TopLeft);

    char val_str[16];
    std::snprintf(val_str, sizeof(val_str), "%.1f ms", static_cast<double>(value_ms));
    tft.draw_text(val_str, static_cast<int16_t>(r.x + r.w - 15), static_cast<int16_t>(r.y + 12),
                  2, theme.text_primary, bg_col, TextDatum::TopRight);

    const Rect slider_rect{static_cast<int16_t>(r.x + 15), static_cast<int16_t>(r.y + 40),
                           static_cast<int16_t>(r.w - 30), 20};
    draw_slider(tft, theme, slider_rect, value_ms, 0.0f, max_ms);
}

float delay_value(const cfg::AppConfig &cfg, int slot) {
    const uint8_t cell = mv_delay_cell(slot);
    return (cell >= 1 && cell <= 3) ? cfg.delays_ms[cell - 1] : 0.0f;
}
}  // namespace

// =============================================================================
// Page Initialization
// =============================================================================
void page_init_begin(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    s.last_init_progress = 255;
    s.last_init_title[0] = '\0';
    s.last_init_status[0] = '\0';
    tft.fill_screen(theme.bg_deep);
    page_init_update(tft, theme, s);
}

void page_init_update(St7796Spi &tft, const UiTheme &theme, UiState &s) {
    if (std::strcmp(s.init_title, s.last_init_title) != 0) {
        tft.fill_rect(20, 35, St7796Spi::kWidth - 40, 50, theme.bg_deep);
        tft.draw_text(s.init_title, St7796Spi::kWidth / 2, 60, 3,
                      theme.text_primary, theme.bg_deep, TextDatum::MiddleCenter);
        std::snprintf(s.last_init_title, sizeof(s.last_init_title), "%s", s.init_title);
    }

    if (s.init_progress != s.last_init_progress) {
        const uint8_t pct = std::min<uint8_t>(s.init_progress, 100);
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
        s.last_init_progress = s.init_progress;
    }

    if (std::strcmp(s.init_status, s.last_init_status) != 0) {
        tft.fill_rect(20, 200, St7796Spi::kWidth - 40, 40, theme.bg_deep);
        tft.draw_text(s.init_status, St7796Spi::kWidth / 2, 220, 2,
                      theme.text_secondary, theme.bg_deep, TextDatum::MiddleCenter);
        std::snprintf(s.last_init_status, sizeof(s.last_init_status), "%s", s.init_status);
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
    s.main_last_vol_steps = -1;
    draw_circular_gauge(tft, theme, make_vol_gauge(theme), cfg.volume_general_db,
                        s.selected_param == param_id::kMainVolume, true, &s.main_last_vol_steps);
    draw_icon_button(tft, theme, kRectsMain[3], "+", theme.accent_secondary, false);
    draw_icon_button(tft, theme, kRectsMain[4], "-", theme.accent_secondary, false);

    draw_neon_button(tft, theme, kRectsMain[5], "CONFIG", theme.accent_primary,
                     s.selected_param == param_id::kMainConfig);
    draw_neon_button(tft, theme, kRectsMain[6], "EQ", theme.accent_success,
                     s.selected_param == param_id::kMainEq);
    draw_neon_button(tft, theme, kRectsMain[7], main_delay_btn_label(), theme.accent_error,
                     s.selected_param == param_id::kMainDelay);

    // La jauge vient d'être dessinée avec la valeur et la sélection courantes ;
    // forcer les champs dynamiques (Source, Balance, BT) au premier tick update.
    s.main_last_vol = cfg.volume_general_db;
    s.main_last_vol_sel = (s.selected_param == param_id::kMainVolume);
    s.main_last_bal = -999.0f;
    s.main_last_src = 255;
    s.main_last_bt_src = 255;
    s.main_last_bt_text[0] = '\0';
    s.main_last_bt_conn = false;
    s.main_last_playing = false;
    s.main_last_hl_cfg = (s.selected_param == param_id::kMainConfig);
    s.main_last_hl_eq = (s.selected_param == param_id::kMainEq);
    s.main_last_hl_delay = (s.selected_param == param_id::kMainDelay);

    page_main_update(tft, theme, s, svc);
}

void page_main_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const uint8_t cur_src = (cfg.src <= 3) ? cfg.src : 1U;

    const bool src_sel = (s.selected_param == param_id::kMainSource);
    const bool bal_sel = (s.selected_param == param_id::kMainBalance);
    const bool vol_sel = (s.selected_param == param_id::kMainVolume);

    if (s.main_last_src != cur_src || s.main_last_src_sel != src_sel) {
        draw_labeled_rect_highlighted(tft, theme, kRectsMain[0], "Source:",
                                      mv_source_label(cur_src), src_sel, 2);
        s.main_last_src = cur_src;
        s.main_last_src_sel = src_sel;
    }

    if (s.main_last_bal != cfg.balance_db || s.main_last_bal_sel != bal_sel) {
        char bal_buf[16];
        std::snprintf(bal_buf, sizeof(bal_buf), "%.1f dB", static_cast<double>(cfg.balance_db));
        draw_labeled_rect_highlighted(tft, theme, kRectsMain[1], "Balance:", bal_buf, bal_sel, 2);
        s.main_last_bal = cfg.balance_db;
        s.main_last_bal_sel = bal_sel;
    }

    if (s.main_last_vol != cfg.volume_general_db || s.main_last_vol_sel != vol_sel) {
        draw_circular_gauge(tft, theme, make_vol_gauge(theme),
                            cfg.volume_general_db, vol_sel, false, &s.main_last_vol_steps);
        s.main_last_vol = cfg.volume_general_db;
        s.main_last_vol_sel = vol_sel;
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
                std::snprintf(bt_text, sizeof(bt_text), "Connecte");
            }
        } else {
            std::snprintf(bt_text, sizeof(bt_text), "Deconnecte");
        }
    }

    if (s.main_last_bt_src != cur_src || s.main_last_bt_conn != bt_conn ||
        s.main_last_playing != bt_playing || std::strcmp(s.main_last_bt_text, bt_text) != 0) {
        s.main_last_bt_src = cur_src;
        s.main_last_bt_conn = bt_conn;
        s.main_last_playing = bt_playing;
        std::snprintf(s.main_last_bt_text, sizeof(s.main_last_bt_text), "%s", bt_text);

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

    const bool hl_cfg = (s.selected_param == param_id::kMainConfig);
    const bool hl_eq = (s.selected_param == param_id::kMainEq);
    const bool hl_del = (s.selected_param == param_id::kMainDelay);

    if (hl_cfg != s.main_last_hl_cfg) {
        draw_neon_button(tft, theme, kRectsMain[5], "CONFIG", theme.accent_primary, hl_cfg);
        s.main_last_hl_cfg = hl_cfg;
    }
    if (hl_eq != s.main_last_hl_eq) {
        draw_neon_button(tft, theme, kRectsMain[6], "EQ", theme.accent_success, hl_eq);
        s.main_last_hl_eq = hl_eq;
    }
    if (hl_del != s.main_last_hl_delay) {
        draw_neon_button(tft, theme, kRectsMain[7], main_delay_btn_label(), theme.accent_error, hl_del);
        s.main_last_hl_delay = hl_del;
    }
}

bool page_main_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if (kRectsMain[0].contains(x, y)) {
        if (svc.audio != nullptr) {
            const uint8_t next_src = mv_step_source(cfg.src, +1);
            svc.audio->select_source(static_cast<audio::AudioSource>(next_src));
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
        if (svc.audio != nullptr) {
            const float v = std::min(cfg.volume_general_db + 0.5f, 24.0f);
            svc.audio->set_volume_balance(v, cfg.balance_db);
        }
        return true;
    }
    if (kRectsMain[4].contains(x, y)) {
        if (svc.audio != nullptr) {
            const float v = std::max(cfg.volume_general_db - 0.5f, -103.5f);
            svc.audio->set_volume_balance(v, cfg.balance_db);
        }
        return true;
    }
    if (kRectsMain[5].contains(x, y)) {
        request_page(s, PageId::Config);
        return true;
    }
    if (kRectsMain[6].contains(x, y)) {
        if (map_view().band_count > 0) request_page(s, PageId::Eq);  // map sans EQ : rien à régler
        return true;
    }
    if (kRectsMain[7].contains(x, y)) {
        const PageId next = delay_or_volume_page();  // délais, sinon volumes analogiques
        if (next != PageId::Main) request_page(s, next);
        return true;
    }
    return false;
}

// =============================================================================
// Page EQ
// =============================================================================
void page_eq_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    if (!mv_has_band(s.current_eq_index)) {
        s.current_eq_index = mv_first_band();
    }

    tft.fill_screen(theme.bg_deep);
    draw_glass_panel(tft, theme, kRectsEq[0], mv_band_label(s.current_eq_index), false);
    draw_glass_panel_with_value(tft, theme, kRectsEq[1], "Freq:", "1000 Hz", false);
    draw_glass_panel_with_value(tft, theme, kRectsEq[2], "Gain:", "0.0 dB", false);
    draw_glass_panel_with_value(tft, theme, kRectsEq[3], "Q:", "1.00", false);
    draw_glass_panel_with_value(tft, theme, kRectsEq[4], "Type:", "Peaking", false);
    draw_icon_button(tft, theme, kRectsEq[5], "RETOUR", theme.accent_primary, false);
    draw_icon_button(tft, theme, kRectsEq[6], "-", theme.accent_secondary, false);
    draw_icon_button(tft, theme, kRectsEq[7], "+", theme.accent_success, false);

    s.eq_last_idx = 255;
    s.eq_last_freq = -999.0f;
    s.eq_last_gain = -999.0f;
    s.eq_last_q = -999.0f;
    s.eq_last_type = 255;
    s.eq_last_enabled = false;
    s.eq_last_band_sel = false;
    s.eq_last_freq_sel = false;
    s.eq_last_gain_sel = false;
    s.eq_last_q_sel = false;
    s.eq_last_type_sel = false;

    page_eq_update(tft, theme, s, svc);
}

void page_eq_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const uint8_t idx = s.current_eq_index;
    if (idx == 0 || idx >= dsp::kNumEqBands) {
        return;
    }
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;
    const auto &b = cfg.eq_bands[idx];
    const bool enabled = (b.state == dsp::EqState::On);
    const uint8_t ftype = static_cast<uint8_t>(b.filter_type);

    const bool band_sel = (s.selected_param == param_id::kEqBand);
    const bool freq_sel = (s.selected_param == param_id::kEqFreq);
    const bool gain_sel = (s.selected_param == param_id::kEqGain);
    const bool q_sel = (s.selected_param == param_id::kEqQ);
    const bool type_sel = (s.selected_param == param_id::kEqType);

    const bool band_changed = (s.eq_last_idx != idx || s.eq_last_band_sel != band_sel ||
                               s.eq_last_enabled != enabled);
    const bool param_changed = (s.eq_last_freq != b.freq || s.eq_last_gain != b.boost ||
                                s.eq_last_q != b.Q || s.eq_last_type != ftype);

    if (band_changed || param_changed) {
        // Libellé de la bande dans la map active (« EQ 3 », « PH Ampli 1 », « Salon 2 »…)
        draw_glass_panel(tft, theme, kRectsEq[0], mv_band_label(idx), band_sel);

        const int16_t sw_x = static_cast<int16_t>(kRectsEq[0].x + kRectsEq[0].w - 64);
        const int16_t sw_y = static_cast<int16_t>(kRectsEq[0].y + (kRectsEq[0].h - 26) / 2);
        draw_toggle_switch(tft, theme, sw_x, sw_y, enabled);

        const Rect curve_rect{static_cast<int16_t>(kRectsEq[0].x + 210),
                              static_cast<int16_t>(kRectsEq[0].y + 6),
                              165, 48};
        draw_eq_mini_curve(tft, theme, curve_rect, cfg, idx);

        s.eq_last_idx = idx;
        s.eq_last_band_sel = band_sel;
        s.eq_last_enabled = enabled;
    }

    if (s.eq_last_freq != b.freq || s.eq_last_freq_sel != freq_sel) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%d Hz", static_cast<int>(b.freq));
        draw_glass_panel_with_value(tft, theme, kRectsEq[1], "Freq:", buf, freq_sel, 2);
        s.eq_last_freq = b.freq;
        s.eq_last_freq_sel = freq_sel;
    }

    if (s.eq_last_gain != b.boost || s.eq_last_gain_sel != gain_sel) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%.1f dB", static_cast<double>(b.boost));
        draw_glass_panel_with_value(tft, theme, kRectsEq[2], "Gain:", buf, gain_sel, 2);
        s.eq_last_gain = b.boost;
        s.eq_last_gain_sel = gain_sel;
    }

    if (s.eq_last_q != b.Q || s.eq_last_q_sel != q_sel) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(b.Q));
        draw_glass_panel_with_value(tft, theme, kRectsEq[3], "Q:", buf, q_sel, 2);
        s.eq_last_q = b.Q;
        s.eq_last_q_sel = q_sel;
    }

    if (s.eq_last_type != ftype || s.eq_last_type_sel != type_sel) {
        const char *name = (ftype < 12) ? kFilterTypeNames[ftype] : "?";
        draw_glass_panel_with_value(tft, theme, kRectsEq[4], "Type:", name, type_sel, 2);
        s.eq_last_type = ftype;
        s.eq_last_type_sel = type_sel;
    }
}

bool page_eq_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (kRectsEq[5].contains(x, y)) {
        request_page(s, PageId::Main);
        return true;
    }
    if (kRectsEq[6].contains(x, y)) {
        s.current_eq_index = mv_step_band(s.current_eq_index, -1);
        return true;
    }
    if (kRectsEq[7].contains(x, y)) {
        s.current_eq_index = mv_step_band(s.current_eq_index, +1);
        return true;
    }

    const uint8_t idx = s.current_eq_index;
    if (idx == 0 || idx >= dsp::kNumEqBands || !mv_has_band(idx)) {
        return false;
    }
    snapshot_config(svc, s.scratch_cfg);
    dsp::EqBandConfig band = s.scratch_cfg.eq_bands[idx];

    if (kRectsEq[0].contains(x, y)) {
        band.state = (band.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
        if (svc.audio != nullptr) {
            svc.audio->apply_eq_band(idx, band);
        }
        s.selected_param = param_id::kEqBand;
        s.selected_eq_param = 0;
        return true;
    }
    if (kRectsEq[1].contains(x, y)) {
        char buf[12];
        std::snprintf(buf, sizeof(buf), "%d", static_cast<int>(band.freq));
        s.selected_param = param_id::kEqFreq;
        s.selected_eq_param = 2;
        open_numeric_keypad(s, "Frequence", KeypadTarget::EqFreq, idx, buf, 5, false, false, PageId::Eq);
        return true;
    }
    if (kRectsEq[2].contains(x, y)) {
        char buf[12];
        std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(band.boost));
        s.selected_param = param_id::kEqGain;
        s.selected_eq_param = 3;
        open_numeric_keypad(s, "Gain", KeypadTarget::EqGain, idx, buf, 5, true, true, PageId::Eq);
        return true;
    }
    if (kRectsEq[3].contains(x, y)) {
        char buf[12];
        std::snprintf(buf, sizeof(buf), "%.2f", static_cast<double>(band.Q));
        s.selected_param = param_id::kEqQ;
        s.selected_eq_param = 4;
        open_numeric_keypad(s, "Q", KeypadTarget::EqQ, idx, buf, 4, true, false, PageId::Eq);
        return true;
    }
    if (kRectsEq[4].contains(x, y)) {
        const uint8_t next_t = static_cast<uint8_t>((static_cast<uint8_t>(band.filter_type) + 1U) % 12U);
        band.filter_type = static_cast<dsp::FilterType>(next_t);
        if (svc.audio != nullptr) {
            svc.audio->apply_eq_band(idx, band);
        }
        s.selected_param = param_id::kEqType;
        s.selected_eq_param = 5;
        return true;
    }
    return false;
}

// =============================================================================
// Page Delay
// =============================================================================
void page_delay_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    if (s.selected_param >= param_id::kDelay1 && s.selected_param <= param_id::kDelay3) {
        s.selected_delay_index = s.selected_param - param_id::kDelay1;
    } else {
        s.selected_delay_index = 0;
        s.selected_param = param_id::kDelay1;
    }

    const int n = map_view().delay_count;
    if (s.selected_delay_index >= n) {
        s.selected_delay_index = 0;
        s.selected_param = param_id::kDelay1;
    }
    tft.fill_screen(theme.bg_deep);
    for (int i = 0; i < n; ++i) {
        draw_delay_card(tft, theme, i, delay_value(cfg, i), (i == s.selected_delay_index),
                        mv_delay_max_ms(i, cfg.framerate));
        s.delay_last_vals[i] = delay_value(cfg, i);
    }
    draw_neon_button(tft, theme, kRectsDelay[3], "RETOUR", theme.accent_primary, false);
    if (map_view().vol_count > 0) {
        draw_neon_button(tft, theme, kRectDelayToVol, "VOL ANA", theme.accent_secondary, false);
    }
    s.delay_last_fs = cfg.framerate;
    s.delay_last_sel = s.selected_delay_index;
}

void page_delay_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    snapshot_config(svc, s.scratch_cfg);
    const cfg::AppConfig &cfg = s.scratch_cfg;

    const bool fs_changed = (cfg.framerate != s.delay_last_fs);
    const bool sel_changed = (s.selected_delay_index != s.delay_last_sel);
    for (int i = 0; i < map_view().delay_count; ++i) {
        const float v = delay_value(cfg, i);
        if (fs_changed || sel_changed || s.delay_last_vals[i] != v) {
            draw_delay_card(tft, theme, i, v, (i == s.selected_delay_index),
                            mv_delay_max_ms(i, cfg.framerate));
            s.delay_last_vals[i] = v;
        }
    }
    s.delay_last_fs = cfg.framerate;
    s.delay_last_sel = s.selected_delay_index;
}

bool page_delay_touch(int16_t x, int16_t y, St7796Spi &tft, const UiTheme &theme,
                      UiState &s, const UiServices &svc) {
    if (kRectsDelay[3].contains(x, y)) {
        request_page(s, PageId::Main);
        return true;
    }
    if (map_view().vol_count > 0 && kRectDelayToVol.contains(x, y)) {
        request_page(s, PageId::AnalogVolume);
        return true;
    }

    for (int i = 0; i < map_view().delay_count; ++i) {
        if (kRectsDelay[i].contains(x, y)) {
            s.selected_delay_index = i;
            s.selected_param = param_id::kDelay1 + i;

            const Rect slider_rect{static_cast<int16_t>(kRectsDelay[i].x + 15),
                                   static_cast<int16_t>(kRectsDelay[i].y + 40),
                                   static_cast<int16_t>(kRectsDelay[i].w - 30), 20};
            if (slider_rect.contains(x, y) && svc.audio != nullptr) {
                snapshot_config(svc, s.scratch_cfg);
                const float norm = std::clamp(
                    static_cast<float>(x - slider_rect.x) / static_cast<float>(slider_rect.w),
                    0.0f, 1.0f);
                const float new_ms = norm * mv_delay_max_ms(i, s.scratch_cfg.framerate);
                svc.audio->set_delay_ms(mv_delay_cell(i), new_ms);
            }
            page_delay_update(tft, theme, s, svc);
            return true;
        }
    }
    return false;
}

// =============================================================================
// Page AnalogVolume (rôles VOL_ANALOG_L / VOL_ANALOG_R de la map active)
// =============================================================================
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
    const bool both = s.avol_linked && map_view().vol_count >= 2;
    const uint8_t mask = both ? 0x03U : static_cast<uint8_t>(1U << ch);
    svc.audio->set_analog_volume_db(mask, next);
}

void page_avol_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const int n = map_view().vol_count;
    if (s.selected_avol_index >= n) {
        s.selected_avol_index = 0;
    }
    s.selected_param = param_id::kAnaVol1 + s.selected_avol_index;
    tft.fill_screen(theme.bg_deep);
    for (int i = 0; i < n; ++i) {
        float v = 0.0f;
        const bool ok = avol_value(svc, i, v);
        draw_avol_card(tft, theme, i, ok, v, i == s.selected_avol_index);
        s.avol_last_vals[i] = ok ? v : -999.0f;
    }
    draw_neon_button(tft, theme, kRectsAVol[2], "RETOUR", theme.accent_primary, false);
    if (n >= 2) {
        draw_avol_link_button(tft, theme, s.avol_linked);
    }
    if (map_view().delay_count > 0) {
        draw_neon_button(tft, theme, kRectsAVol[4], "DELAY", theme.accent_error, false);
    }
    s.avol_last_sel = s.selected_avol_index;
    s.avol_last_linked = s.avol_linked;
}

void page_avol_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc) {
    const int n = map_view().vol_count;
    const bool sel_changed = (s.selected_avol_index != s.avol_last_sel);
    for (int i = 0; i < n; ++i) {
        float v = 0.0f;
        const bool ok = avol_value(svc, i, v);
        const float shown = ok ? v : -999.0f;
        if (sel_changed || s.avol_last_vals[i] != shown) {
            draw_avol_card(tft, theme, i, ok, v, i == s.selected_avol_index);
            s.avol_last_vals[i] = shown;
        }
    }
    if (n >= 2 && s.avol_last_linked != s.avol_linked) {
        draw_avol_link_button(tft, theme, s.avol_linked);
    }
    s.avol_last_sel = s.selected_avol_index;
    s.avol_last_linked = s.avol_linked;
}

bool page_avol_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc) {
    if (kRectsAVol[2].contains(x, y)) {
        request_page(s, PageId::Main);
        return true;
    }
    const int n = map_view().vol_count;
    if (n >= 2 && kRectsAVol[3].contains(x, y)) {
        s.avol_linked = !s.avol_linked;
        return true;
    }
    if (map_view().delay_count > 0 && kRectsAVol[4].contains(x, y)) {
        request_page(s, PageId::Delay);
        return true;
    }
    for (int i = 0; i < n; ++i) {
        if (!kRectsAVol[i].contains(x, y)) {
            continue;
        }
        s.selected_avol_index = i;
        s.selected_param = param_id::kAnaVol1 + i;
        const Rect &r = kRectsAVol[i];
        const Rect slider_rect{static_cast<int16_t>(r.x + 15), static_cast<int16_t>(r.y + 40),
                               static_cast<int16_t>(r.w - 30), 40};  // zone tactile élargie
        float cur = 0.0f;
        if (slider_rect.contains(x, y) && avol_value(svc, i, cur)) {
            const float norm = std::clamp(
                static_cast<float>(x - slider_rect.x) / static_cast<float>(slider_rect.w), 0.0f, 1.0f);
            const float target = cfg::kAnalogVolMinDb + norm * (cfg::kAnalogVolMaxDb - cfg::kAnalogVolMinDb);
            avol_adjust(s, svc, i, std::round(target * 2.0f) / 2.0f - cur);  // pas de 0,5 dB
        }
        return true;
    }
    return false;
}

}  // namespace dsproamp::ui
