#pragma once

#include <cstddef>
#include <cstdint>
#include "driver/i2c_types.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::audio {
class AudioManager;
}
namespace dsproamp::amp {
class Tas5760mAmp;
}
namespace dsproamp::bt {
class BtSubsystem;
}
namespace dsproamp::cfg {
class ConfigManager;
}

namespace dsproamp::dspmap {
class DspMapService;
}  // namespace dsproamp::dspmap

namespace dsproamp::ui {

enum class PageId : uint8_t {
    Main = 0,
    Eq = 1,
    Config = 2,
    Amp = 3,
    Registers = 4,
    Delay = 5,
    Calib = 6,
    Initialization = 7,
    LcdConfig = 8,
    BluetoothInfo = 9,
    General = 10,
    NumericKeypad = 11,
    AzertyKeyboard = 12,
    AnalogVolume = 13,  // volumes analogiques DSP (rôles VOL_ANALOG_L/R de la map)
    Modules = 14,       // autres blocs exposés par la map (enregistrement CTRL)
    Filters = 15,       // passe-haut / passe-bas des sorties (rôles 13..18)
    Comp = 16,          // compresseurs de la map
};

enum class ThemeId : uint8_t {
    Classic = 0,
    ObsidianGlow = 1,
};

enum class TextDatum : uint8_t {
    TopLeft = 0,
    TopCenter,
    TopRight,
    MiddleLeft,
    MiddleCenter,
    MiddleRight,
};

struct Rect {
    int16_t x = 0;
    int16_t y = 0;
    int16_t w = 0;
    int16_t h = 0;

    constexpr bool contains(int16_t px, int16_t py) const {
        return (px >= x && px <= (x + w) && py >= y && py <= (y + h));
    }
    constexpr int16_t center_x() const { return static_cast<int16_t>(x + w / 2); }
    constexpr int16_t center_y() const { return static_cast<int16_t>(y + h / 2); }
};

struct UiTheme {
    const char *name;
    uint16_t bg_deep;
    uint16_t bg_surface;
    uint16_t bg_elevated;
    uint16_t accent_primary;
    uint16_t accent_secondary;
    uint16_t accent_success;
    uint16_t accent_error;
    uint16_t accent_warning;
    uint16_t text_primary;
    uint16_t text_secondary;
    uint16_t text_muted;
    uint16_t border;
    uint16_t glow;
    uint8_t corner_radius;
    uint8_t glow_intensity;
    bool use_glassmorphism;
};

const UiTheme &get_theme(ThemeId id);
uint16_t blend_rgb565(uint16_t c1, uint16_t c2, float t);

/**
 * @brief Pilote SPI DMA natif ESP-IDF pour l'écran TFT ST7796 480x320 paysage.
 */
class St7796Spi {
public:
    static constexpr int16_t kWidth = 480;
    static constexpr int16_t kHeight = 320;
    static constexpr size_t kDmaBufPixels = 2048;

    St7796Spi() = default;
    ~St7796Spi();

    St7796Spi(const St7796Spi &) = delete;
    St7796Spi &operator=(const St7796Spi &) = delete;

    esp_err_t init();
    esp_err_t deinit();

    bool is_initialized() const { return initialized_; }

    esp_err_t send_cmd(uint8_t cmd);
    esp_err_t send_data(const uint8_t *data, size_t len);
    esp_err_t send_cmd_data(uint8_t cmd, const uint8_t *data, size_t len);
    void refresh_guard_registers();

    void set_addr_window(int16_t x0, int16_t y0, int16_t x1, int16_t y1);
    void push_color_repeat(uint16_t color, uint32_t count);
    void push_pixels_be(const uint16_t *pixels_be, uint32_t count);

    void fill_screen(uint16_t color);
    void fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
    void draw_pixel(int16_t x, int16_t y, uint16_t color);
    void draw_fast_hline(int16_t x, int16_t y, int16_t w, uint16_t color);
    void draw_fast_vline(int16_t x, int16_t y, int16_t h, uint16_t color);
    void draw_line(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color);
    void draw_rect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
    void draw_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color);
    void fill_circle(int16_t cx, int16_t cy, int16_t r, uint16_t color);
    void draw_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color);
    void fill_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t color);
    void fill_triangle(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                       int16_t x2, int16_t y2, uint16_t color);
    void draw_arc_gauge(int16_t cx, int16_t cy, int16_t inner_r, int16_t outer_r,
                        int16_t start_deg, int16_t end_deg, float active_end_deg,
                        uint16_t active_color, uint16_t inactive_color,
                        uint16_t bg_color, int16_t center_disk_r, uint16_t center_disk_color,
                        int16_t clip_x0 = -1, int16_t clip_y0 = -1,
                        int16_t clip_x1 = -1, int16_t clip_y1 = -1);

    void draw_text(const char *str, int16_t x, int16_t y, uint8_t size,
                   uint16_t fg, uint16_t bg, TextDatum datum = TextDatum::TopLeft);
    static int16_t text_width(const char *str, uint8_t size);

private:
    esp_err_t send_cmd_locked(uint8_t cmd, bool keep_cs_active);
    esp_err_t send_data_locked(const uint8_t *data, size_t len, bool keep_cs_active);
    esp_err_t send_cmd_data_locked(uint8_t cmd, const uint8_t *data, size_t len);
    void set_addr_window_and_ramwr_locked(int16_t x0, int16_t y0, int16_t x1, int16_t y1);
    void fill_circle_helper(int16_t cx, int16_t cy, int16_t r, uint8_t cornername,
                            int16_t delta, uint16_t color);
    void draw_circle_helper(int16_t cx, int16_t cy, int16_t r, uint8_t cornername,
                            uint16_t color);

    spi_device_handle_t dev_handle_ = nullptr;
    uint16_t *dma_buf_ = nullptr;
    bool initialized_ = false;
};

/**
 * @brief Pilote SPI de la dalle tactile résistive XPT2046 (2.5 MHz, filtrage médian).
 */
class Xpt2046Touch {
public:
    Xpt2046Touch() = default;
    ~Xpt2046Touch();

    Xpt2046Touch(const Xpt2046Touch &) = delete;
    Xpt2046Touch &operator=(const Xpt2046Touch &) = delete;

    esp_err_t init();
    esp_err_t deinit();

    bool is_initialized() const { return initialized_; }

    void set_calibration(const uint16_t cal[5]);
    void get_calibration(uint16_t out_cal[5]) const;
    static bool is_calibration_valid(const uint16_t cal[5]);

    uint16_t read_raw_z();
    bool read_raw_xy(uint16_t *out_x, uint16_t *out_y);
    bool read_raw_xyz(uint16_t *out_x, uint16_t *out_y, uint16_t *out_z);
    bool valid_touch(uint16_t *raw_x, uint16_t *raw_y, uint16_t threshold = 350);
    bool get_touch(uint16_t *out_x, uint16_t *out_y, uint16_t threshold = 350);
    void convert_raw_xy(uint16_t raw_x, uint16_t raw_y, uint16_t *out_x, uint16_t *out_y) const;
    static void compute_calibration_from_corners(const int32_t corner_xy[8], uint16_t out_cal[5]);

private:
    uint16_t read_channel(uint8_t cmd);

    spi_device_handle_t dev_handle_ = nullptr;
    bool initialized_ = false;
    mutable portMUX_TYPE cal_lock_ = portMUX_INITIALIZER_UNLOCKED;
    uint16_t cal_data_[5] = {275, 3620, 264, 3532, 1};
    int64_t press_until_ms_ = 0;
};

/**
 * @brief Pilote afficheur caractère LCD 16x2 I2C (PCF8574 4-bit sur I2C1).
 */
class Lcd16x2Pcf8574 {
public:
    Lcd16x2Pcf8574() = default;
    ~Lcd16x2Pcf8574();

    esp_err_t init();
    esp_err_t deinit();
    bool is_initialized() const { return initialized_; }

    esp_err_t clear();
    esp_err_t set_cursor(uint8_t col, uint8_t row);
    esp_err_t print(const char *text);
    esp_err_t print_line(uint8_t row, const char *text);
    esp_err_t set_backlight(bool on);
    bool is_backlight_on() const { return backlight_mask_ != 0U; }

private:
    esp_err_t write_nibble(uint8_t nibble, uint8_t mode_bits);
    esp_err_t send_byte(uint8_t val, uint8_t mode_bits);
    esp_err_t expander_write(uint8_t data);

    i2c_master_dev_handle_t i2c_dev_ = nullptr;
    uint8_t backlight_mask_ = 0x08;
    bool initialized_ = false;
};

struct UiServices {
    audio::AudioManager *audio = nullptr;
    amp::Tas5760mAmp *amps = nullptr;
    bt::BtSubsystem *bt = nullptr;
    cfg::ConfigManager *config = nullptr;
    QueueHandle_t input_queue = nullptr;
    dspmap::DspMapService *dsp_map = nullptr;  // profil IHM de la map active (pages, libellés)
    /** File de la tâche commandes : les réglages de l'écran y sont déposés (ui_actions.hpp). */
    QueueHandle_t command_queue = nullptr;
};

struct UiStats {
    uint32_t frames = 0;
    uint32_t touch_events = 0;
    uint32_t input_events = 0;
    bool screen_off = false;
    PageId active_page = PageId::Initialization;
};

struct UiState;

/**
 * @brief Façade principale de l'interface homme-machine (17 pages TFT ou 10 menus LCD 16x2)
 *        avec tâche dédiée FreeRTOS Core 1 priorité 5.
 */
class DisplayUi {
public:
    DisplayUi() = default;
    ~DisplayUi();

    DisplayUi(const DisplayUi &) = delete;
    DisplayUi &operator=(const DisplayUi &) = delete;

    esp_err_t init();
    esp_err_t deinit();
    void attach_services(const UiServices &services);

    esp_err_t start_ui_task(BaseType_t core_id = 1, UBaseType_t priority = 5);
    esp_err_t stop_ui_task();
    bool is_running() const { return ui_task_handle_ != nullptr; }

    esp_err_t show_boot_progress(const char *title, uint8_t percent, const char *message);
    void set_page(PageId page);
    PageId get_page() const { return current_page_; }
    void force_redraw();
    void wake_screen();
    void set_theme(ThemeId id);
    ThemeId theme_id() const { return theme_id_; }
    UiStats get_stats() const;
    void render_tick();

    St7796Spi &tft() { return tft_; }
    Xpt2046Touch &touch() { return touch_; }
    Lcd16x2Pcf8574 &lcd16x2() { return lcd16x2_; }

private:
    static void ui_task_entry(void *arg);
    void ui_task_loop();
    void wake_screen_from_ui_task();
    /** Demande d'appairage Bluetooth en attente : affiche son code et traite la réponse.
     *  Vrai tant que l'écran de confirmation occupe l'affichage (page courante suspendue). */
    bool pairing_overlay_tick(UiState &s, int64_t now_ms);

    St7796Spi tft_;
    Xpt2046Touch touch_;
    Lcd16x2Pcf8574 lcd16x2_;
    UiServices services_{};
    UiState *state_ = nullptr;

    mutable portMUX_TYPE ui_lock_ = portMUX_INITIALIZER_UNLOCKED;
    TaskHandle_t ui_task_handle_ = nullptr;
    volatile bool stop_requested_ = false;
    bool force_redraw_ = false;
    bool ext_wake_pending_ = false;
    bool ext_page_pending_ = false;
    PageId ext_requested_page_ = PageId::Main;
    bool ext_theme_pending_ = false;
    ThemeId ext_requested_theme_ = ThemeId::ObsidianGlow;
    bool initialized_ = false;

    PageId current_page_ = PageId::Initialization;
    PageId last_rendered_page_ = PageId::Initialization;
    ThemeId theme_id_ = ThemeId::ObsidianGlow;
    UiStats stats_{};
};

}  // namespace dsproamp::ui
