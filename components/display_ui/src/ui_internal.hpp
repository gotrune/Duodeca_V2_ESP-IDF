#pragma once

#include <cstdint>
#include "audio_manager.hpp"
#include "bt_subsystem.hpp"
#include "config_manager.hpp"
#include "display_ui.hpp"
#include "tas5760m.hpp"

namespace dsproamp::input {
struct IrEvent;
}

namespace dsproamp::ui {

namespace param_id {
inline constexpr int kNone = -1;
inline constexpr int kMainVolume = 0;
inline constexpr int kMainBalance = 1;
inline constexpr int kMainSource = 2;
inline constexpr int kMainConfig = 15;
inline constexpr int kMainEq = 16;
inline constexpr int kMainDelay = 17;
inline constexpr int kMainFilters = 20;
inline constexpr int kMainComp = 21;

inline constexpr int kEqBand = 3;
inline constexpr int kEqFreq = 4;
inline constexpr int kEqQ = 5;
inline constexpr int kEqGain = 6;
inline constexpr int kEqState = 13;
inline constexpr int kEqType = 14;

inline constexpr int kDelay1 = 9;
inline constexpr int kDelay2 = 10;
inline constexpr int kDelay3 = 11;

inline constexpr int kAnaVol1 = 18;  // volume analogique, emplacement 0 de la map
inline constexpr int kAnaVol2 = 19;  // volume analogique, emplacement 1 de la map
}  // namespace param_id

inline constexpr uint16_t kColorBlack = 0x0000;
inline constexpr uint16_t kColorWhite = 0xFFFF;
inline constexpr uint16_t kColorRed = 0xF800;
inline constexpr uint16_t kColorGreen = 0x07E0;
inline constexpr uint16_t kColorAccentRed = 0xF904;
inline constexpr uint16_t kColorAccentOrange = 0xFB60;

enum class KeypadTarget : uint8_t {
    None = 0,
    Volume,
    Balance,
    EqFreq,
    EqGain,
    EqQ,
    Ctrl,  // contrôle générique de la map (keypad_ctrl_id)
};

enum class CalibState : uint8_t {
    Idle = 0,
    WaitCorner,
    WaitRelease,
    Done,
};

struct UiDrivers {
    St7796Spi *tft = nullptr;
    Xpt2046Touch *touch = nullptr;
    Lcd16x2Pcf8574 *lcd16x2 = nullptr;
};

struct UiState {
    int selected_param = param_id::kMainVolume;
    uint8_t current_eq_index = 1;
    int selected_eq_param = 0;
    int selected_delay_index = 0;
    int selected_amp_field = 0;
    int selected_lcd_field = 0;
    int ir_config_index = 0;
    bool ir_config_active = false;
    int selected_keypad_key = 15;

    bool screen_off = false;
    int64_t last_activity_ms = 0;
    int64_t input_block_until_ms = 0;
    int64_t last_touch_ms = 0;
    bool touch_down = false;        // doigt posé depuis le toucher précédent
    uint8_t touch_misses = 0;
    bool touch_repeatable = false;  // la zone touchée accepte la répétition (+, -, curseur)
    bool force_redraw = false;

    PageId *current_page_ptr = nullptr;
    PageId previous_page = PageId::Main;
    bool pending_page_change = false;
    PageId requested_page = PageId::Main;
    ThemeId theme_id = ThemeId::ObsidianGlow;

    // Page Initialization
    char init_title[32] = "Demarrage Duodeca";
    char init_status[48] = "Initialisation...";
    uint8_t init_progress = 0;
    uint8_t last_init_progress = 255;
    char last_init_title[32] = "";
    char last_init_status[48] = "";

    // Page Main
    float main_last_vol = -999.0f;
    int16_t main_last_vol_steps = -1;
    float main_last_bal = -999.0f;
    uint8_t main_last_src = 255;
    bool main_last_vol_sel = false;
    bool main_last_bal_sel = false;
    bool main_last_src_sel = false;
    int main_last_focus = -1;  // onglet visé par la télécommande
    bool main_last_bt_conn = false;
    bool main_last_playing = false;
    uint8_t main_last_bt_src = 255;
    char main_last_bt_text[64] = "";

    // Page EQ
    uint8_t eq_last_idx = 255;
    float eq_last_freq = -999.0f;
    float eq_last_gain = -999.0f;
    float eq_last_q = -999.0f;
    uint8_t eq_last_type = 255;
    bool eq_last_enabled = false;
    int eq_last_sel = -1;

    // Page Filters
    int flt_line = 0;
    int flt_side = 0;   // 0 = passe-haut, 1 = passe-bas
    int flt_field = 2;  // 0 voie (télécommande), 2 fréquence, 3 gain, 4 Q, 5 type

    // Page Comp
    int comp_unit = 0;
    int comp_side = 2;  // 0 = G, 1 = D, 2 = G+D
    int comp_field = 0; // -1 sélecteur, 0 seuil, 1 gain, 2 voie, 3 compresseur
    bool mod_seg_focus = false;  // télécommande : sélecteur COMPRESSEURS / AUTRES BLOCS
    bool out_seg_focus = false;  // télécommande : sélecteur DELAIS / VOLUMES
    int gen_field = 0;           // page Général : 0 Boot STM32, 1 SPDIF
    int gen_last_field = -1;
    int azerty_sel = 0;          // touche du clavier AZERTY choisie à la télécommande
    int azerty_last_sel = -1;

    // Page Delay
    float delay_last_vals[3] = {-999.0f, -999.0f, -999.0f};
    uint8_t delay_last_fs = 255;
    int delay_last_sel = -1;

    // Page AnalogVolume
    int selected_avol_index = 0;
    bool avol_linked = true;  // G et D réglés ensemble (si les deux rôles existent)
    float avol_last_vals[2] = {-999.0f, -999.0f};
    int avol_last_sel = -1;
    bool avol_last_linked = false;

    // Page Modules (contrôles génériques de la map)
    int mod_sel = 0;
    int mod_first = 0;
    float mod_last_vals[4] = {};
    int mod_last_sel = -1;
    int mod_last_first = -1;
    uint32_t mod_last_gen = 0;

    // Page Config
    int cfg_last_ir_idx = -1;
    bool cfg_last_ir_active = false;

    // Page Amp & Registers
    int amp_last_field = -1;
    uint8_t amp_last_a1 = 255;
    uint8_t amp_last_d1 = 255;
    uint8_t amp_last_a2 = 255;
    uint8_t amp_last_d2 = 255;
    uint8_t amp_last_pwm = 255;
    uint8_t amp_last_fs = 255;
    uint8_t amp_last_errors[2][4] = {
        {255, 255, 255, 255},
        {255, 255, 255, 255},
    };
    int64_t amp_last_err_check_ms = 0;

    uint8_t reg_last_vals[2][8] = {
        {255, 255, 255, 255, 255, 255, 255, 255},
        {255, 255, 255, 255, 255, 255, 255, 255},
    };
    int64_t reg_last_check_ms = 0;

    // Page LcdConfig
    int lcd_last_field = -1;
    uint8_t lcd_last_brightness = 255;
    uint16_t lcd_last_timeout_ms = 0xFFFF;
    uint8_t lcd_last_theme = 255;

    // Page BluetoothInfo
    int64_t btinfo_last_check_ms = 0;
    bool btinfo_last_conn = false;
    bool btinfo_last_ble = false;
    bool btinfo_last_spp = false;
    char btinfo_last_name[32] = "";
    char btinfo_last_mac[18] = "";
    char btinfo_last_artist[64] = "";
    char btinfo_last_title[64] = "";
    char btinfo_last_album[64] = "";
    uint32_t btinfo_last_pair_s = 0xFFFFFFFFu;  // secondes restantes de la fenêtre d'appairage

    // Page General
    bool gen_last_boot0 = false;
    bool gen_last_spdif = false;
    uint8_t gen_last_hsb = 255;
    uint8_t gen_last_lsb = 255;

    // Page Calib
    CalibState calib_state = CalibState::Idle;
    uint8_t calib_corner = 0;
    uint8_t calib_sample_count = 0;
    int32_t calib_accum_x = 0;
    int32_t calib_accum_y = 0;
    int32_t calib_corners[8] = {};
    int64_t calib_wait_until_ms = 0;
    int64_t calib_done_ms = 0;

    // NumericKeypad
    KeypadTarget keypad_target = KeypadTarget::None;
    uint8_t keypad_eq_idx = 1;
    uint8_t keypad_max_len = 8;
    bool keypad_dec = true;
    bool keypad_neg = true;
    char keypad_title[24] = "";
    char keypad_val[16] = "0";
    char keypad_last_val[16] = "";
    int keypad_last_hl = -1;
    PageId keypad_return_page = PageId::Main;
    uint16_t keypad_ctrl_id = 0;
    uint16_t keypad_ctrl_id2 = 0;  // voie liée (0 = aucune)
    float keypad_min = 0.0f;
    float keypad_max = 0.0f;
    float keypad_step = 0.5f;

    // AzertyKeyboard
    char azerty_text[32] = "";
    char azerty_last_text[32] = "";
    char azerty_orig_text[32] = "";
    uint8_t azerty_max_len = 20;

    // LCD 16x2
    uint8_t lcd_page = 0;
    int lcd_index_menu = 0;
    uint8_t lcd_eq_pos = 1;
    bool lcd_amp_select = false;
    bool lcd_need_redraw = true;
    bool lcd_blink_on = true;
    int64_t lcd_last_refresh_ms = 0;
    int64_t lcd_last_blink_ms = 0;
    int64_t lcd_menu_activity_ms = 0;
    int64_t lcd_bl_activity_ms = 0;
    bool lcd_bl_is_on = true;

    // Tampon de travail partagé sur ui_render pour limiter l'empreinte pile FreeRTOS
    cfg::AppConfig scratch_cfg{};
};

struct GaugeConfig {
    int16_t cx;
    int16_t cy;
    int16_t outer_radius;
    int16_t inner_radius;
    float min_value;
    float max_value;
    int16_t start_angle;
    int16_t end_angle;
    uint16_t active_color;
    uint16_t inactive_color;
    bool show_value;
    const char *unit;
};

inline constexpr const char *kSourceNames[4] = {"Analogique", "Bluetooth", "USB", "SPDIF"};
inline constexpr const char *kSampleRateNames[4] = {"44.1 kHz", "48 kHz", "88.2 kHz", "96 kHz"};
inline constexpr const char *kAnalogGainNames[3] = {"19.2dB", "22.6dB", "25dB  "};
inline constexpr const char *kDigitalGainNames[4] = {"0dB ", "6dB ", "12dB", "18dB"};
inline constexpr int kPwmMultipliers[8] = {6, 8, 10, 12, 14, 16, 20, 24};
inline constexpr const char *kFilterTypeNames[12] = {
    "Peaking", "Parametric", "LowShelf", "HighShelf",
    "Lowpass", "Highpass", "Bandpass", "Bandstop",
    "ButterLow", "ButterHigh", "BesselLow", "BesselHigh",
};

inline void request_page(UiState &s, PageId next) {
    s.requested_page = next;
    s.pending_page_change = true;
}

bool snapshot_config(const UiServices &svc, cfg::AppConfig &out_cfg);
void open_numeric_keypad(UiState &s, const char *title, KeypadTarget target,
                         uint8_t eq_idx, const char *init_val, uint8_t max_len,
                         bool dec_allowed, bool neg_allowed, PageId return_page);
void open_azerty_keyboard(UiState &s, const char *initial_text, uint8_t max_len);

// Composants UI (ui_components.cpp)
void draw_circular_gauge(St7796Spi &tft, const UiTheme &theme, const GaugeConfig &cfg,
                         float value, bool highlighted, bool full_clear = false,
                         int16_t *io_last_active_steps = nullptr);
void draw_glass_panel(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *title, bool highlighted);
void draw_glass_panel_with_value(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                                 const char *label, const char *value,
                                 bool highlighted, uint8_t value_size = 2);
void draw_labeled_rect(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                       const char *label, const char *value,
                       uint16_t bg_color, uint16_t label_color, uint16_t value_color,
                       uint16_t border_color, uint8_t label_size = 2, uint8_t value_size = 2);
void draw_labeled_rect_highlighted(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                                   const char *label, const char *value,
                                   bool highlighted, uint8_t size = 2);
void draw_neon_button(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *text, uint16_t color, bool highlighted = false);
void draw_icon_button(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                      const char *label, uint16_t color, bool active = false);
void draw_toggle_switch(St7796Spi &tft, const UiTheme &theme, int16_t x, int16_t y, bool state);
void draw_slider(St7796Spi &tft, const UiTheme &theme, const Rect &r,
                 float value, float min_v, float max_v);

// Pages Main & Audio (pages_main_audio.cpp)
void page_init_begin(St7796Spi &tft, const UiTheme &theme, UiState &s);
void page_init_update(St7796Spi &tft, const UiTheme &theme, UiState &s);

void page_main_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_main_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_main_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);

void page_eq_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_eq_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_eq_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
/** @brief Règle le paramètre sélectionné de la bande courante (0 = bande suivante). */
void eq_adjust(UiState &s, const UiServices &svc, int dir);

void page_delay_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_delay_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_delay_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);

void page_avol_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_avol_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_avol_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
/** @brief Règle le volume analogique de l'emplacement `slot` (et l'autre voie si liées). */
void avol_adjust(UiState &s, const UiServices &svc, int slot, float delta_db);
/** @brief Page de l'onglet SORTIES : Delay si la map a des délais, sinon AnalogVolume, sinon Main. */
PageId delay_or_volume_page();

// Page Modules (pages_modules.cpp)
void page_modules_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_modules_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_modules_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
/** @brief Règle le contrôle n° `index` de `steps` pas (booléen : >0 = On, <0 = Off). */
void modules_adjust(UiState &s, const UiServices &svc, int index, int steps);
/** @brief Contrôle suivant / précédent (boucle). */
void modules_select(UiState &s, const UiServices &svc, int dir);

// Pages Config & Diagnostics (pages_config_diag.cpp)
void page_config_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_config_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_config_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, int64_t now_ms);
void open_config_submenu_by_index(int idx, UiState &s, const UiServices &svc);

void page_amp_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_amp_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc,
                     int64_t now_ms);
bool page_amp_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);

void page_registers_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_registers_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                           const UiServices &svc, int64_t now_ms);
bool page_registers_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);

void page_lcdcfg_begin(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiServices &svc, int64_t now_ms);
void page_lcdcfg_update(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
bool page_lcdcfg_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc, bool &theme_changed);

void page_btinfo_begin(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiServices &svc, int64_t now_ms);
void page_btinfo_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                        const UiServices &svc, int64_t now_ms);
bool page_btinfo_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
void btinfo_edit_name(UiState &s, const UiServices &svc);

void page_general_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiServices &svc);
void page_general_update(St7796Spi &tft, const UiTheme &theme, UiState &s);
bool page_general_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);

// Molette, bouton et télécommande (ui_input.cpp, TFT)
void reset_focus_for_page(PageId page, UiState &s, int64_t now_ms);
void cycle_parameter(int dir, PageId page, UiState &s, const UiServices &svc);
void handle_encoder_tft(int32_t raw_delta, int32_t accel_delta, PageId page, UiState &s, const UiServices &svc);
void handle_ir_tft(const input::IrEvent &ir, PageId page, UiState &s, const UiServices &svc, int64_t now_ms);
void adjust_amp_field(int field, int delta, const UiServices &svc);
void adjust_lcd_field(int field, int delta, UiState &s, const UiServices &svc);
void lcd_toggle_theme(UiState &s, const UiServices &svc);
void general_toggle(UiState &s);
void modules_ok(UiState &s, const UiServices &svc);

// Pages Calibration & Claviers (pages_calib_keyboards.cpp)
void page_calib_begin(St7796Spi &tft, const UiTheme &theme, UiState &s, const UiDrivers &drv);
void page_calib_update(St7796Spi &tft, const UiTheme &theme, UiState &s,
                       const UiDrivers &drv, const UiServices &svc, int64_t now_ms);
bool page_calib_touch(int16_t x, int16_t y, St7796Spi &tft, const UiTheme &theme,
                      UiState &s, int64_t now_ms);

void page_keypad_begin(St7796Spi &tft, const UiTheme &theme, UiState &s);
void page_keypad_update(St7796Spi &tft, const UiTheme &theme, UiState &s);
bool page_keypad_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
void keypad_handle_btn(int idx, UiState &s, const UiServices &svc);
void keypad_adjust_encoder(int32_t steps, UiState &s);

void page_azerty_begin(St7796Spi &tft, const UiTheme &theme, UiState &s);
void page_azerty_update(St7796Spi &tft, const UiTheme &theme, UiState &s);
bool page_azerty_touch(int16_t x, int16_t y, UiState &s, const UiServices &svc);
/** @brief Télécommande : ▲▼◀▶ déplacent la touche choisie, OK la saisit. */
void azerty_ir(UiState &s, const UiServices &svc, int ud, int lr, bool ok);

#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
void lcd2x16_render_tick(Lcd16x2Pcf8574 &lcd, UiState &s, const UiServices &svc, int64_t now_ms);
void lcd2x16_handle_encoder(Lcd16x2Pcf8574 &lcd, int32_t raw_delta, UiState &s,
                            const UiServices &svc, int64_t now_ms);
void lcd2x16_handle_button(Lcd16x2Pcf8574 &lcd, bool long_press, UiState &s,
                           const UiServices &svc, int64_t now_ms);
#endif

}  // namespace dsproamp::ui
