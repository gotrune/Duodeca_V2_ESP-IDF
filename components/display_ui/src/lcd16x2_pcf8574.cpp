#include "ui_internal.hpp"
#include "ui_map_view.hpp"
#include "ctrl_table.hpp"
#include "dspmap_service.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "board_pins.hpp"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.hpp"

namespace dsproamp::ui {

namespace {
constexpr const char *kTag = "lcd16x2_pcf8574";
}  // namespace

#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)

namespace {
constexpr uint8_t kBitRs = pins::kLcdPcfBitRs;
constexpr uint8_t kBitEn = pins::kLcdPcfBitEn;
constexpr uint8_t kBitBacklight = pins::kLcdPcfBitBacklight;
}  // namespace

Lcd16x2Pcf8574::~Lcd16x2Pcf8574() {
    deinit();
}

esp_err_t Lcd16x2Pcf8574::expander_write(uint8_t data) {
    if (i2c_dev_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t payload = static_cast<uint8_t>(data | backlight_mask_);
    return hal::i2c1().transmit(i2c_dev_, &payload, 1, 50);
}

esp_err_t Lcd16x2Pcf8574::write_nibble(uint8_t nibble_hi, uint8_t mode_bits) {
    const uint8_t val = static_cast<uint8_t>((nibble_hi & 0xF0U) | mode_bits);
    esp_err_t err = expander_write(static_cast<uint8_t>(val | kBitEn));
    if (err != ESP_OK) {
        return err;
    }
    esp_rom_delay_us(2);
    err = expander_write(static_cast<uint8_t>(val & static_cast<uint8_t>(~kBitEn)));
    esp_rom_delay_us(50);
    return err;
}

esp_err_t Lcd16x2Pcf8574::send_byte(uint8_t val, uint8_t mode_bits) {
    esp_err_t err = write_nibble(static_cast<uint8_t>(val & 0xF0U), mode_bits);
    if (err != ESP_OK) {
        return err;
    }
    return write_nibble(static_cast<uint8_t>((val << 4) & 0xF0U), mode_bits);
}

esp_err_t Lcd16x2Pcf8574::init() {
    if (initialized_) {
        return ESP_OK;
    }
    if (!hal::i2c1().is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = hal::i2c1().add_device(pins::kLcdI2cAddr, pins::kI2c1FreqHz, &i2c_dev_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec ajout PCF8574 (0x%02X): %s",
                 static_cast<unsigned>(pins::kLcdI2cAddr), esp_err_to_name(err));
        return err;
    }

    backlight_mask_ = kBitBacklight;
    vTaskDelay(pdMS_TO_TICKS(50));
    if (hal::i2c1().probe(pins::kLcdI2cAddr, 50) != ESP_OK) {
        ESP_LOGW(kTag, "LCD PCF8574 absent en 0x%02X", static_cast<unsigned>(pins::kLcdI2cAddr));
        deinit();
        return ESP_OK;
    }

    // Séquence HD44780 passage mode 4-bit
    expander_write(0x00);
    vTaskDelay(pdMS_TO_TICKS(5));
    write_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    write_nibble(0x30, 0);
    esp_rom_delay_us(150);
    write_nibble(0x30, 0);
    esp_rom_delay_us(150);
    write_nibble(0x20, 0);

    send_byte(0x28, 0);  // 4-bit, 2 lignes, 5x8
    send_byte(0x0C, 0);  // Display ON, curseur OFF
    send_byte(0x01, 0);  // Clear
    vTaskDelay(pdMS_TO_TICKS(3));
    send_byte(0x06, 0);  // Entry mode increment

    initialized_ = true;
    set_backlight(true);
    ESP_LOGI(kTag, "LCD 16x2 PCF8574 initialise (I2C1 0x%02X, backlight ON)",
             static_cast<unsigned>(pins::kLcdI2cAddr));
    return ESP_OK;
}

esp_err_t Lcd16x2Pcf8574::deinit() {
    if (i2c_dev_ != nullptr) {
        hal::i2c1().remove_device(i2c_dev_);
        i2c_dev_ = nullptr;
    }
    initialized_ = false;
    return ESP_OK;
}

esp_err_t Lcd16x2Pcf8574::clear() {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = send_byte(0x01, 0);
    vTaskDelay(pdMS_TO_TICKS(3));
    return err;
}

esp_err_t Lcd16x2Pcf8574::set_cursor(uint8_t col, uint8_t row) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t r = (row > 0) ? 1U : 0U;
    const uint8_t c = (col > 15) ? 15U : col;
    return send_byte(static_cast<uint8_t>(0x80U | (r * 0x40U + c)), 0);
}

esp_err_t Lcd16x2Pcf8574::print(const char *text) {
    if (!initialized_ || text == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    for (size_t i = 0; text[i] != '\0' && i < 16; ++i) {
        esp_err_t err = send_byte(static_cast<uint8_t>(text[i]), kBitRs);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t Lcd16x2Pcf8574::print_line(uint8_t row, const char *text) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    char line[17];
    std::memset(line, ' ', 16);
    line[16] = '\0';
    if (text != nullptr) {
        for (size_t i = 0; i < 16 && text[i] != '\0'; ++i) {
            line[i] = text[i];
        }
    }
    esp_err_t err = set_cursor(0, row);
    if (err != ESP_OK) {
        return err;
    }
    return print(line);
}

esp_err_t Lcd16x2Pcf8574::set_backlight(bool on) {
    backlight_mask_ = on ? kBitBacklight : 0x00U;
    if (!initialized_) {
        return ESP_OK;
    }
    return expander_write(0x00);
}

namespace {
constexpr const char *kFsLcd[4] = {"44", "48", "88", "96"};
constexpr uint8_t kLcdPageCount = 10;  // 0..7 historiques, 8 = volumes analogiques, 9 = modules
constexpr int kLcdMenuCount = kLcdPageCount * 5;
constexpr uint8_t kCoordsMenu[kLcdMenuCount][2] = {
    {3, 1},  {2, 0},  {10, 0}, {13, 1}, {13, 1},
    {2, 0},  {7, 0},  {15, 0}, {1, 1},  {11, 1},
    {2, 0},  {4, 1},  {2, 0},  {2, 0},  {2, 0},
    {3, 0},  {9, 0},  {1, 1},  {10, 1}, {15, 1},
    {3, 0},  {15, 0}, {4, 1},  {15, 1}, {15, 1},
    {1, 1},  {6, 1},  {11, 1}, {15, 1}, {15, 1},
    {3, 0},  {9, 0},  {8, 1},  {15, 1}, {15, 1},
    {15, 0}, {15, 0}, {15, 0}, {15, 1}, {15, 1},
    {5, 0},  {5, 1},  {15, 1}, {15, 1}, {15, 1},
    {0, 1},  {0, 1},  {0, 1},  {0, 1},  {0, 1},
};

/** @brief Page LCD disponible pour la map active (pages EQ / filtres / délais masquées si vides). */
const UiServices *s_lcd_svc = nullptr;  // pour lcd_page_available (page Modules)

bool lcd_page_available(uint8_t page) {
    switch (page) {
        case 1:
        case 2: return mv_band_count(kGroupEq) > 0;
        case 3:
        case 4: return mv_band_count(kGroupFilter) > 0;
        case 5: return map_view().delay_count > 0;
        case 8: return map_view().vol_count > 0;
        case 9: return s_lcd_svc != nullptr && s_lcd_svc->dsp_map != nullptr && s_lcd_svc->dsp_map->ctrl_count() > 0;
        default: return true;
    }
}

int lcd_page_group(uint8_t page) {
    return (page == 3 || page == 4) ? kGroupFilter : kGroupEq;
}

void refresh_lcd_menu(Lcd16x2Pcf8574 &lcd, UiState &s, const UiServices &svc) {
    cfg::AppConfig cfg{};
    snapshot_config(svc, cfg);
    char l0[64] = {};
    char l1[64] = {};
    if (s.lcd16.page >= 1 && s.lcd16.page <= 4 && !mv_has_band(s.lcd16.eq_pos, lcd_page_group(s.lcd16.page))) {
        s.lcd16.eq_pos = mv_first_band(lcd_page_group(s.lcd16.page));
    }
    if (!lcd_page_available(s.lcd16.page)) {
        s.lcd16.page = 0;
        s.lcd16.index_menu = 0;
    }

    switch (s.lcd16.page) {
        case 0: {  // Menu principal
            const uint8_t src = (cfg.src <= 3) ? cfg.src : 1U;
            const uint8_t fs = (cfg.framerate <= 3) ? cfg.framerate : 1U;
            char src_buf[5];
            std::snprintf(l0, sizeof(l0), "In:%-4sBal:%+5.1f",
                          mv_source_short(src, src_buf), static_cast<double>(cfg.balance_db));
            if (cfg.volume_general_db <= -100.0f) {
                std::snprintf(l1, sizeof(l1), "Vol: Mute   F:%s", kFsLcd[fs]);
            } else {
                std::snprintf(l1, sizeof(l1), "Vol:%+5.1fdB F:%s",
                              static_cast<double>(cfg.volume_general_db), kFsLcd[fs]);
            }
            break;
        }
        case 1: {  // EQ user 1..12
            const auto &b = cfg.eq_bands[s.lcd16.eq_pos];
            const char st = (s.lcd16.index_menu == 7 && !s.lcd16.blink_on)
                                ? ' '
                                : ((b.state == dsp::EqState::On) ? 'E' : 'D');
            std::snprintf(l0, sizeof(l0), "Eq:%-2u F:%-6d %c",
                          static_cast<unsigned>(s.lcd16.eq_pos),
                          static_cast<int>(b.freq), st);
            std::snprintf(l1, sizeof(l1), "G:%-+6.1f Q:%4.2f",
                          static_cast<double>(b.boost), static_cast<double>(b.Q));
            break;
        }
        case 2: {  // Type EQ 1..12 (+ libellé de la bande dans la map)
            const auto &b = cfg.eq_bands[s.lcd16.eq_pos];
            const uint8_t ft = static_cast<uint8_t>(b.filter_type);
            std::snprintf(l0, sizeof(l0), "Eq:%-2u %-10.10s", static_cast<unsigned>(s.lcd16.eq_pos),
                          mv_band_label(s.lcd16.eq_pos));
            std::snprintf(l1, sizeof(l1), "Type:%-11s", (ft < 12) ? kFilterTypeNames[ft] : "?");
            break;
        }
        case 3: {  // Filtres de sortie 13..18 (libellé de la map, 7 caractères)
            const auto &b = cfg.eq_bands[s.lcd16.eq_pos];
            std::snprintf(l0, sizeof(l0), "%-7.7s F:%-5d",
                          (s.lcd16.index_menu == 15 && s.lcd16.blink_on) ? "" : mv_band_label(s.lcd16.eq_pos),
                          static_cast<int>(b.freq));
            std::snprintf(l1, sizeof(l1), "G:%-+5.1f Q:%4.2f",
                          static_cast<double>(b.boost), static_cast<double>(b.Q));
            break;
        }
        case 4: {  // Type des filtres de sortie 13..18
            const auto &b = cfg.eq_bands[s.lcd16.eq_pos];
            const uint8_t ft = static_cast<uint8_t>(b.filter_type);
            std::snprintf(l0, sizeof(l0), "%-7.7s  %-7s",
                          (s.lcd16.index_menu == 20 && s.lcd16.blink_on) ? "" : mv_band_label(s.lcd16.eq_pos),
                          (b.state == dsp::EqState::On) ? "Enable" : "Disable");
            std::snprintf(l1, sizeof(l1), "Type:%-11s", (ft < 12) ? kFilterTypeNames[ft] : "?");
            break;
        }
        case 5: {  // Délais de la map : libellé du délai sélectionné, puis les valeurs (ms)
            const UiMapView &mv = map_view();
            const int slot = (s.lcd16.index_menu >= 25 && s.lcd16.index_menu < 25 + mv.delay_count)
                                 ? s.lcd16.index_menu - 25
                                 : 0;
            std::snprintf(l0, sizeof(l0), "D:%-14.14s", mv_delay_label(slot));
            char v[3][4] = {"   ", "   ", "   "};
            for (int i = 0; i < mv.delay_count && i < 3; ++i) {
                std::snprintf(v[i], sizeof(v[i]), "%3d",
                              static_cast<int>(cfg.delays_ms[mv_delay_cell(i) - 1]));
            }
            std::snprintf(l1, sizeof(l1), "  %s  %s  %s ", v[0], v[1], v[2]);
            break;
        }
        case 6: {  // Config Ampli
            uint8_t regs[2][amp::kRegCount] = {};
            if (svc.amps != nullptr) {
                svc.amps->get_cached_registers(regs);
            }
            const int ai = s.lcd16.amp_select ? 1 : 0;
            const uint8_t dn = std::min<uint8_t>((regs[ai][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4, 3);
            const uint8_t an = std::min<uint8_t>((regs[ai][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2, 2);
            std::snprintf(l0, sizeof(l0), "Amp:%d Num:%s", ai, kDigitalGainNames[dn]);
            std::snprintf(l1, sizeof(l1), "Gain Ana:%s", kAnalogGainNames[an]);
            break;
        }
        case 8: {  // Volumes analogiques DSP (rôles 48/49 de la map) : une ligne par voie
            const UiMapView &mv = map_view();
            char *lines[2] = {l0, l1};
            for (int i = 0; i < 2; ++i) {
                float v = 0.0f;
                const uint8_t ch = mv_vol_channel(i);
                if (i < mv.vol_count && ch <= 1 && svc.audio != nullptr &&
                    svc.audio->analog_volume_db(ch, v)) {
                    std::snprintf(lines[i], 64, "Vol.%c %+6.1f dB", ch == 0 ? 'G' : 'D',
                                  static_cast<double>(v));
                } else {
                    lines[i][0] = '\0';
                }
            }
            break;
        }
        case 9: {  // Modules : réglages des blocs exposés par la map (enregistrement CTRL)
            dspmap::CtrlItem it{};
            float v = 0.0f;
            const int n = (svc.dsp_map != nullptr) ? svc.dsp_map->ctrl_count() : 0;
            if (n > 0) {
                s.mod.sel = std::clamp(s.mod.sel, 0, n - 1);
            }
            if (n > 0 && svc.dsp_map->ctrl_at(static_cast<uint8_t>(s.mod.sel), it, v)) {
                char val[20];
                dspmap::format_ctrl_value(it, v, val, sizeof(val));
                std::snprintf(l0, sizeof(l0), "%-16.16s", it.label);
                std::snprintf(l1, sizeof(l1), " %-10.10s%2d/%-2d", val, s.mod.sel + 1, n);
            }
            break;
        }
        case 7:
        default: {  // Info BT
            const bool a2dp = (svc.bt != nullptr) && svc.bt->is_a2dp_connected();
            std::snprintf(l0, sizeof(l0), "BT:%-13.13s", cfg.bt_name[0] ? cfg.bt_name : CONFIG_DSPROAMP_BT_DEFAULT_NAME);
            if ((s.lcd16.last_blink_ms / 2000) % 2 == 0) {
                std::snprintf(l1, sizeof(l1), "Audio:%-10.10s", a2dp ? "Connecte" : "Attente");
            } else {
                // En alternance : nom de la map DSP active
                std::snprintf(l1, sizeof(l1), "Map:%-12.12s", map_view().map_name);
            }
            break;
        }
    }
    if (svc.audio != nullptr && svc.audio->rate_blocked()) {
        // Source 88,2/96 kHz refusée : map DSP trop lourde (> 512 instructions)
        std::snprintf(l0, sizeof(l0), "%-16.16s", "96kHz refuse");
        std::snprintf(l1, sizeof(l1), "%-16.16s", "Map DSP trop gde");
    }
    lcd.print_line(0, l0);
    lcd.print_line(1, l1);
    if (s.lcd16.index_menu >= 0 && s.lcd16.index_menu < kLcdMenuCount && s.lcd16.index_menu != 7) {
        lcd.set_cursor(kCoordsMenu[s.lcd16.index_menu][0], kCoordsMenu[s.lcd16.index_menu][1]);
        lcd.print(s.lcd16.blink_on ? ":" : " ");
    }
}
}  // namespace

void lcd2x16_render_tick(Lcd16x2Pcf8574 &lcd, UiState &s, const UiServices &svc, int64_t now_ms) {
    s_lcd_svc = &svc;  // services persistants (DisplayUi::services_)
    if (!lcd.is_initialized()) {
        return;
    }
    if (s.lcd16.bl_activity_ms == 0) {
        s.lcd16.bl_activity_ms = now_ms;
    }
    if (s.lcd16.menu_activity_ms == 0) {
        s.lcd16.menu_activity_ms = now_ms;
    }

    // Garantir la cohérence du bit rétroéclairage PCF8574
    if (s.lcd16.bl_is_on && !lcd.is_backlight_on()) {
        lcd.set_backlight(true);
    }

    snapshot_config(svc, s.scratch_cfg);
    const uint16_t raw_timeout = s.scratch_cfg.lcd.timeout_ms;
    const uint32_t bl_timeout_ms =
        (raw_timeout == 0U) ? pins::kLcdDefaultBacklightTimeoutMs : static_cast<uint32_t>(raw_timeout);

    if (s.lcd16.bl_is_on && raw_timeout < 61000U &&
        (now_ms - s.lcd16.bl_activity_ms) >= static_cast<int64_t>(bl_timeout_ms)) {
        s.lcd16.bl_is_on = false;
        lcd.set_backlight(false);
    }
    if (s.lcd16.page != 0 && (now_ms - s.lcd16.menu_activity_ms) >= 20000) {
        s.lcd16.page = 0;
        s.lcd16.index_menu = 0;
        s.lcd16.need_redraw = true;
    }
    if ((now_ms - s.lcd16.last_blink_ms) >= 500) {
        s.lcd16.last_blink_ms = now_ms;
        s.lcd16.blink_on = !s.lcd16.blink_on;
        s.lcd16.need_redraw = true;
    }
    if (s.lcd16.need_redraw || (now_ms - s.lcd16.last_refresh_ms) >= 150) {
        s.lcd16.last_refresh_ms = now_ms;
        s.lcd16.need_redraw = false;
        refresh_lcd_menu(lcd, s, svc);
    }
}

void lcd2x16_handle_encoder(Lcd16x2Pcf8574 &lcd, int32_t raw_delta, UiState &s,
                            const UiServices &svc, int64_t now_ms) {
    s_lcd_svc = &svc;  // services persistants (DisplayUi::services_)
    s.lcd16.bl_activity_ms = now_ms;
    s.lcd16.menu_activity_ms = now_ms;
    if (!s.lcd16.bl_is_on || !lcd.is_backlight_on()) {
        s.lcd16.bl_is_on = true;
        lcd.set_backlight(true);
        s.lcd16.need_redraw = true;
        return;
    }
    cfg::AppConfig cfg{};
    snapshot_config(svc, cfg);

    switch (s.lcd16.index_menu) {
        case 0:
            if (svc.audio != nullptr) {
                const float v = std::clamp(cfg.volume_general_db + 0.5f * static_cast<float>(raw_delta),
                                           -100.0f, 24.0f);
                ui_set_volume_balance(svc, v, cfg.balance_db);
            }
            break;
        case 1:
            if (svc.audio != nullptr) {
                const uint8_t next_s = mv_step_source(cfg.src, raw_delta);  // sources de la map
                if (next_s != cfg.src) {
                    ui_select_source(svc, static_cast<uint8_t>(next_s));
                }
            }
            break;
        case 2:
            if (svc.audio != nullptr) {
                const float b = std::clamp(cfg.balance_db + 0.5f * static_cast<float>(raw_delta),
                                           -15.0f, 15.0f);
                ui_set_volume_balance(svc, cfg.volume_general_db, b);
            }
            break;
        case 3:
            if (svc.audio != nullptr) {
                const int next_r = ((static_cast<int>(cfg.framerate) + raw_delta) % 4 + 4) % 4;
                ui_select_sample_rate(svc, static_cast<uint8_t>(next_r));
            }
            break;
        case 5:
        case 10:
            s.lcd16.eq_pos = mv_step_band(s.lcd16.eq_pos, raw_delta, kGroupEq);
            break;
        case 15:
        case 20:
            s.lcd16.eq_pos = mv_step_band(s.lcd16.eq_pos, raw_delta, kGroupFilter);
            break;
        case 6:
        case 7:
        case 8:
        case 9:
        case 11:
        case 16:
        case 17:
        case 18:
        case 19:
        case 21:
        case 22: {
            if (svc.audio == nullptr || !mv_has_band(s.lcd16.eq_pos)) break;
            dsp::EqBandConfig b = cfg.eq_bands[s.lcd16.eq_pos];
            const int m = s.lcd16.index_menu;
            if (m == 6 || m == 16) {
                b.freq = std::clamp(b.freq + static_cast<float>(raw_delta) * 10.0f, 20.0f, 20000.0f);
            } else if (m == 7 || m == 21) {
                b.state = (b.state == dsp::EqState::On) ? dsp::EqState::Off : dsp::EqState::On;
            } else if (m == 8 || m == 17) {
                b.boost = std::clamp(b.boost + static_cast<float>(raw_delta) * 0.1f, -15.0f, 15.0f);
            } else if (m == 9 || m == 18) {
                b.Q = std::clamp(b.Q + static_cast<float>(raw_delta) * 0.01f, 0.1f, 10.0f);
            } else if (m == 11 || m == 22) {
                const int ft = ((static_cast<int>(b.filter_type) + raw_delta) % 12 + 12) % 12;
                b.filter_type = static_cast<dsp::FilterType>(ft);
            }
            ui_apply_eq_band(svc, s.lcd16.eq_pos, b);
            break;
        }
        case 25:
        case 26:
        case 27:
            if (svc.audio != nullptr) {
                const int slot = s.lcd16.index_menu - 25;
                const uint8_t cell = mv_delay_cell(slot);
                if (cell != 0) {
                    const float d = std::clamp(cfg.delays_ms[cell - 1] + static_cast<float>(raw_delta),
                                               0.0f, mv_delay_max_ms(slot, cfg.framerate));
                    ui_set_delay(svc, cell, d);
                }
            }
            break;
        case 30:
            s.lcd16.amp_select = !s.lcd16.amp_select;
            break;
        case 45:  // Modules : rotation = réglage du contrôle affiché
            modules_adjust(s, svc, s.mod.sel, static_cast<int>(raw_delta));
            break;
        case 40:
        case 41: {
            // Pas de 0,5 dB ; les deux voies restent liées si s.avol.linked (par défaut)
            avol_adjust(s, svc, s.lcd16.index_menu - 40, 0.5f * static_cast<float>(raw_delta));
            break;
        }
        case 31:
        case 32:
            if (svc.amps != nullptr) {
                uint8_t regs[2][amp::kRegCount] = {};
                svc.amps->get_cached_registers(regs);
                const int ai = s.lcd16.amp_select ? 1 : 0;
                const auto amp_idx = s.lcd16.amp_select ? amp::AmpIndex::kAmp1 : amp::AmpIndex::kAmp0;
                if (s.lcd16.index_menu == 31) {
                    const int cur = (regs[ai][static_cast<size_t>(amp::Register::DigitalControl)] & 0x30) >> 4;
                    const int nxt = ((cur + raw_delta) % 4 + 4) % 4;
                    ui_amp_set_gain(svc, static_cast<uint8_t>(nxt), true, static_cast<uint8_t>(amp_idx));
                } else {
                    const int cur = (regs[ai][static_cast<size_t>(amp::Register::AnalogControl)] & 0x0C) >> 2;
                    const int nxt = ((cur + raw_delta) % 3 + 3) % 3;
                    ui_amp_set_gain(svc, static_cast<uint8_t>(nxt), false, static_cast<uint8_t>(amp_idx));
                }
            }
            break;
        default:
            break;
    }
    s.lcd16.need_redraw = true;
}

void lcd2x16_handle_button(Lcd16x2Pcf8574 &lcd, bool long_press, UiState &s,
                           const UiServices &svc, int64_t now_ms) {
    s_lcd_svc = &svc;  // services persistants (DisplayUi::services_)
    s.lcd16.bl_activity_ms = now_ms;
    s.lcd16.menu_activity_ms = now_ms;
    if (!s.lcd16.bl_is_on || !lcd.is_backlight_on()) {
        s.lcd16.bl_is_on = true;
        lcd.set_backlight(true);
    }
    if (long_press) {
        // Page suivante parmi celles qui ont un sens pour la map active
        do {
            s.lcd16.page = static_cast<uint8_t>((s.lcd16.page + 1U) % kLcdPageCount);
        } while (!lcd_page_available(s.lcd16.page));
        s.lcd16.index_menu = s.lcd16.page * 5;
        if (s.lcd16.page >= 1 && s.lcd16.page <= 4) s.lcd16.eq_pos = mv_first_band(lcd_page_group(s.lcd16.page));
    } else {
        ++s.lcd16.index_menu;
        if (s.lcd16.page == 0 && s.lcd16.index_menu >= 4) s.lcd16.index_menu = 0;
        if (s.lcd16.page == 1 && s.lcd16.index_menu >= 10) s.lcd16.index_menu = 5;
        if (s.lcd16.page == 2 && s.lcd16.index_menu >= 12) s.lcd16.index_menu = 10;
        if (s.lcd16.page == 3 && s.lcd16.index_menu >= 19) s.lcd16.index_menu = 15;
        if (s.lcd16.page == 4 && s.lcd16.index_menu >= 23) s.lcd16.index_menu = 20;
        if (s.lcd16.page == 5 && s.lcd16.index_menu >= 25 + map_view().delay_count) s.lcd16.index_menu = 25;
        if (s.lcd16.page == 6 && s.lcd16.index_menu >= 33) s.lcd16.index_menu = 30;
        if (s.lcd16.page == 7 && s.lcd16.index_menu >= 37) s.lcd16.index_menu = 35;
        if (s.lcd16.page == 8 && s.lcd16.index_menu >= 40 + map_view().vol_count) s.lcd16.index_menu = 40;
        if (s.lcd16.page == 9) {  // appui court : contrôle suivant
            s.lcd16.index_menu = 45;
            modules_select(s, svc, +1);
        }
    }
    s.lcd16.need_redraw = true;
}

#else  // CONFIG_DSPROAMP_HW_TFT_TOUCH

Lcd16x2Pcf8574::~Lcd16x2Pcf8574() = default;
esp_err_t Lcd16x2Pcf8574::init() { return ESP_OK; }
esp_err_t Lcd16x2Pcf8574::deinit() { return ESP_OK; }
esp_err_t Lcd16x2Pcf8574::clear() { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t Lcd16x2Pcf8574::set_cursor(uint8_t col, uint8_t row) { (void)col; (void)row; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t Lcd16x2Pcf8574::print(const char *text) { (void)text; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t Lcd16x2Pcf8574::print_line(uint8_t row, const char *text) { (void)row; (void)text; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t Lcd16x2Pcf8574::set_backlight(bool on) { (void)on; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t Lcd16x2Pcf8574::write_nibble(uint8_t nibble, uint8_t mode_bits) {
    (void)nibble; (void)mode_bits; return ESP_ERR_NOT_SUPPORTED;
}
esp_err_t Lcd16x2Pcf8574::send_byte(uint8_t val, uint8_t mode_bits) {
    (void)val; (void)mode_bits; return ESP_ERR_NOT_SUPPORTED;
}
esp_err_t Lcd16x2Pcf8574::expander_write(uint8_t data) {
    (void)data; return ESP_ERR_NOT_SUPPORTED;
}

#endif

}  // namespace dsproamp::ui
