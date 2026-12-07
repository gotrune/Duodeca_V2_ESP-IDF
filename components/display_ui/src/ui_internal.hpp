#pragma once

#include <cstdint>
#include "audio_manager.hpp"
#include "bt_subsystem.hpp"
#include "config_manager.hpp"
#include "display_ui.hpp"
#include "tas5760m.hpp"
#include "ui_actions.hpp"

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

/** Page Initialization (démarrage). */
struct InitPageState {
    char title[32] = "Demarrage Duodeca";
    char status[48] = "Initialisation...";
    uint8_t progress = 0;
    uint8_t last_progress = 255;
    char last_title[32] = "";
    char last_status[48] = "";
};

/** Page Main (accueil) : dernières valeurs dessinées. */
struct HomePageState {
    float last_vol = -999.0f;
    int16_t last_vol_steps = -1;
    float last_bal = -999.0f;
    uint8_t last_src = 255;
    bool last_vol_sel = false;
    bool last_bal_sel = false;
    bool last_src_sel = false;
    int last_focus = -1;  // onglet visé par la télécommande
    bool last_bt_conn = false;
    bool last_playing = false;
    uint8_t last_bt_src = 255;
    char last_bt_text[64] = "";
};

/** Page Eq. */
struct EqPageState {
    uint8_t last_idx = 255;
    float last_freq = -999.0f;
    float last_gain = -999.0f;
    float last_q = -999.0f;
    uint8_t last_type = 255;
    bool last_enabled = false;
    int last_sel = -1;
};

/** Page Filters. */
struct FiltersPageState {
    int line = 0;
    int side = 0;   // 0 = passe-haut, 1 = passe-bas
    int field = 2;  // 0 voie (télécommande), 2 fréquence, 3 gain, 4 Q, 5 type
};

/** Page Comp. */
struct CompPageState {
    int unit = 0;
    int side = 2;  // 0 = G, 1 = D, 2 = G+D
    int field = 0; // -1 sélecteur, 0 seuil, 1 gain, 2 voie, 3 compresseur
};

/** Pages Comp / Modules (contrôles génériques de la map). */
struct ModulesPageState {
    bool seg_focus = false;  // télécommande : sélecteur COMPRESSEURS / AUTRES BLOCS
    int sel = 0;
    int first = 0;
    float last_vals[4] = {};
    int last_sel = -1;
    int last_first = -1;
    uint32_t last_gen = 0;
};

/** Page Delay. */
struct DelayPageState {
    float last_vals[3] = {-999.0f, -999.0f, -999.0f};
    uint8_t last_fs = 255;
    int last_sel = -1;
};

/** Page AnalogVolume. */
struct AnalogVolumePageState {
    bool linked = true;  // G et D réglés ensemble (si les deux rôles existent)
    float last_vals[2] = {-999.0f, -999.0f};
    int last_sel = -1;
    bool last_linked = false;
};

/** Page Config. */
struct ConfigPageState {
    int last_ir_idx = -1;
    bool last_ir_active = false;
};

/** Page Amp. */
struct AmpPageState {
    int last_field = -1;
    uint8_t last_a1 = 255;
    uint8_t last_d1 = 255;
    uint8_t last_a2 = 255;
    uint8_t last_d2 = 255;
    uint8_t last_pwm = 255;
    uint8_t last_fs = 255;
    uint8_t last_errors[2][4] = {
        {255, 255, 255, 255},
        {255, 255, 255, 255},
    };
    int64_t last_err_check_ms = 0;
};

/** Page Registers. */
struct RegistersPageState {
    uint8_t last_vals[2][8] = {
        {255, 255, 255, 255, 255, 255, 255, 255},
        {255, 255, 255, 255, 255, 255, 255, 255},
    };
    int64_t last_check_ms = 0;
};

/** Page LcdConfig (réglages de l'écran). */
struct LcdConfigPageState {
    int last_field = -1;
    uint8_t last_brightness = 255;
    uint16_t last_timeout_ms = 0xFFFF;
    uint8_t last_theme = 255;
};

/** Page BluetoothInfo. */
struct BtInfoPageState {
    int64_t last_check_ms = 0;
    bool last_conn = false;
    bool last_ble = false;
    bool last_spp = false;
    char last_name[32] = "";
    char last_mac[18] = "";
    char last_artist[64] = "";
    char last_title[64] = "";
    char last_album[64] = "";
    uint32_t last_pair_s = 0xFFFFFFFFu;  // secondes restantes de la fenêtre d'appairage
};

/** Écran de confirmation d'un appairage Bluetooth (affiché par-dessus la page courante). */
struct PairingOverlayState {
    bool shown = false;
    uint32_t code = 0;
    int focus = 0;  // 0 ACCEPTER, 1 REFUSER (télécommande / molette)
};

/** Page General. */
struct GeneralPageState {
    int field = 0;           // page Général : 0 Boot STM32, 1 SPDIF
    int last_field = -1;
    bool last_boot0 = false;
    bool last_spdif = false;
    uint8_t last_hsb = 255;
    uint8_t last_lsb = 255;
};

/** Page Calib. */
struct CalibPageState {
    CalibState state = CalibState::Idle;
    uint8_t corner = 0;
    uint8_t sample_count = 0;
    int32_t accum_x = 0;
    int32_t accum_y = 0;
    int32_t corners[8] = {};
    int64_t wait_until_ms = 0;
    int64_t done_ms = 0;
};

/** Page NumericKeypad. */
struct KeypadPageState {
    KeypadTarget target = KeypadTarget::None;
    uint8_t eq_idx = 1;
    uint8_t max_len = 8;
    bool dec = true;
    bool neg = true;
    char title[24] = "";
    char val[16] = "0";
    char last_val[16] = "";
    int last_hl = -1;
    PageId return_page = PageId::Main;
    uint16_t ctrl_id = 0;
    uint16_t ctrl_id2 = 0;  // voie liée (0 = aucune)
    float min = 0.0f;
    float max = 0.0f;
    float step = 0.5f;
};

/** Page AzertyKeyboard. */
struct AzertyPageState {
    int sel = 0;          // touche du clavier AZERTY choisie à la télécommande
    int last_sel = -1;
    char text[32] = "";
    char last_text[32] = "";
    char orig_text[32] = "";
    uint8_t max_len = 20;
};

/** Variante LCD 16x2 (menus de l'afficheur 2 lignes). */
struct Lcd16x2State {
    uint8_t page = 0;
    int index_menu = 0;
    uint8_t eq_pos = 1;
    bool amp_select = false;
    bool need_redraw = true;
    bool blink_on = true;
    int64_t last_refresh_ms = 0;
    int64_t last_blink_ms = 0;
    int64_t menu_activity_ms = 0;
    int64_t bl_activity_ms = 0;
    bool bl_is_on = true;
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
    bool out_seg_focus = false;  // télécommande : sélecteur DELAIS / VOLUMES
    int selected_avol_index = 0;
    // Tampon de travail partagé sur ui_render pour limiter l'empreinte pile FreeRTOS
    cfg::AppConfig scratch_cfg{};

    // --- État propre à chaque page (sous-structures ci-dessus) ---
    InitPageState init{};
    HomePageState home{};
    EqPageState eq{};
    FiltersPageState flt{};
    CompPageState comp{};
    ModulesPageState mod{};
    DelayPageState delay{};
    AnalogVolumePageState avol{};
    ConfigPageState config_page{};
    AmpPageState amp{};
    RegistersPageState reg{};
    LcdConfigPageState lcdcfg{};
    BtInfoPageState btinfo{};
    GeneralPageState gen{};
    CalibPageState calib{};
    KeypadPageState keypad{};
    AzertyPageState azerty{};
    Lcd16x2State lcd16{};
    PairingOverlayState pairing{};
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
/** Noms courts (6 caractères au plus) pour les cases étroites, lisibles en taille 2. */
inline constexpr const char *kFilterTypeShort[12] = {
    "Peak", "Param", "LoShlf", "HiShlf", "LowPas", "HiPass",
    "BandPs", "Notch", "BwLow", "BwHigh", "BsLow", "BsHigh",
};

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

// Confirmation d'appairage Bluetooth (code à 6 chiffres), TFT
void draw_pairing_screen(St7796Spi &tft, const UiTheme &theme, uint32_t code, int focus);
void draw_pairing_buttons(St7796Spi &tft, const UiTheme &theme, int focus);
/** @brief 0 = ACCEPTER, 1 = REFUSER, -1 = hors des boutons. */
int pairing_screen_hit(int16_t x, int16_t y);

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
