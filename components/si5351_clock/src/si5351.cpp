#include "si5351.hpp"

#include <cstring>
#include <numeric>
#include "board_pins.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.hpp"
#include "sdkconfig.h"

namespace dsproamp::clock {

namespace {
constexpr const char *kTag = "si5351_clock";

// Registres AN619 Si5351A
constexpr uint8_t kRegDeviceStatus = 0x00;
constexpr uint8_t kRegOutputEnable = 0x03;
constexpr uint8_t kRegClk0Ctrl = 16;
constexpr uint8_t kRegPllAParams = 26;
constexpr uint8_t kRegPllBParams = 34;
constexpr uint8_t kRegClk0Params = 42;
constexpr uint8_t kRegVcxoParamsLow = 162;
constexpr uint8_t kRegPllReset = 177;
constexpr uint8_t kRegCrystalLoad = 183;

constexpr uint8_t kCrystalLoad10Pf = 0xD2;  // bits 7:6 = 11 (10 pF) + bits réservés 0b00010010
constexpr uint8_t kClkCtrlMsSrc = 0x0C;     // Source MultiSynth n (bits 3:2 = 11)
constexpr uint8_t kClkCtrlPllB = 0x20;      // Bit 5 : sélection PLLB
constexpr uint8_t kClkCtrlIntMode = 0x40;   // Bit 6 : MSx_INT (diviseur entier pair)
constexpr uint8_t kClkCtrlDrive2Ma = 0x00;
constexpr uint8_t kClkCtrlDrive4Ma = 0x01;
constexpr uint8_t kClkCtrlDrive8Ma = 0x03;

constexpr uint64_t kPllFreqHz = 800000000ULL;  // 25 MHz * 32 = 800 MHz
constexpr uint32_t kRfracFallbackDenom = 1000000U;
constexpr uint32_t kRfracMaxDenom = 1048575U;
}  // namespace

esp_err_t Si5351Clock::init() {
    auto &bus = hal::i2c0();
    if (!bus.is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }

    if (i2c_dev_ == nullptr) {
        esp_err_t err = bus.add_device(pins::kAddrSi5351, pins::kI2c0FreqHz, &i2c_dev_);
        if (err != ESP_OK) {
            return err;
        }
    }

    present_ = (bus.probe(pins::kAddrSi5351, 25) == ESP_OK);
    ESP_LOGI(kTag, "Si5351A (0x%02X) : %s", pins::kAddrSi5351,
             present_ ? "detecte" : "absent");
    return ESP_OK;
}

esp_err_t Si5351Clock::deinit() {
    if (i2c_dev_ != nullptr) {
        hal::i2c0().remove_device(i2c_dev_);
        i2c_dev_ = nullptr;
    }
    present_ = false;
    clocks_started_ = false;
    return ESP_OK;
}

esp_err_t Si5351Clock::write_reg(uint8_t reg, uint8_t value) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    const uint8_t buf[2] = {reg, value};
    return hal::i2c0().transmit(i2c_dev_, buf, sizeof(buf), 50);
}

esp_err_t Si5351Clock::write_bulk(uint8_t start_reg, const uint8_t *data, size_t len) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (data == nullptr || len == 0 || len > 16) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t buf[17];
    buf[0] = start_reg;
    std::memcpy(&buf[1], data, len);
    return hal::i2c0().transmit(i2c_dev_, buf, 1 + len, 50);
}

esp_err_t Si5351Clock::read_reg(uint8_t reg, uint8_t *out_value) {
    if (!present_ || i2c_dev_ == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    if (out_value == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    return hal::i2c0().transmit_receive(i2c_dev_, &reg, 1, out_value, 1, 50);
}

esp_err_t Si5351Clock::read_status(uint8_t *out_status) {
    return read_reg(kRegDeviceStatus, out_status);
}

esp_err_t Si5351Clock::set_pll_800mhz(uint8_t pll_reg_base) {
    // a = 32, b = 0, c = 1 (XTAL 25 MHz -> 800 MHz) => P1 = 128*32 - 512 = 3584 (0x000E00), P2 = 0, P3 = 1
    const uint8_t params[8] = {0x00, 0x01, 0x00, 0x0E, 0x00, 0x00, 0x00, 0x00};
    return write_bulk(pll_reg_base, params, sizeof(params));
}

esp_err_t Si5351Clock::set_output_enable_mask(uint8_t enable_mask) {
    // Registre 3 : 0 = sortie active, 1 = sortie désactivée
    return write_reg(kRegOutputEnable, static_cast<uint8_t>(~enable_mask));
}

esp_err_t Si5351Clock::reset_plls() {
    // Bits 7 (PLLB_RST) et 5 (PLLA_RST)
    return write_reg(kRegPllReset, 0xA0);
}

esp_err_t Si5351Clock::set_ms_freq(uint8_t clk_output, uint32_t freq_hz) {
    if (clk_output > 2) {
        return ESP_ERR_INVALID_ARG;
    }
    if (freq_hz < 8000U || freq_hz > 100000000U) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t r_div = 0;
    uint64_t ms_freq = freq_hz;
    while (ms_freq < 500000ULL && r_div < 7) {
        ms_freq <<= 1;
        ++r_div;
    }

    const uint64_t a = kPllFreqHz / ms_freq;
    const uint64_t rem = kPllFreqHz % ms_freq;

    uint32_t b = 0;
    uint32_t c = 1;
    if (rem != 0) {
        const uint64_t g = std::gcd(rem, ms_freq);
        const uint64_t b_exact = rem / g;
        const uint64_t c_exact = ms_freq / g;
        if (c_exact <= kRfracMaxDenom) {
            b = static_cast<uint32_t>(b_exact);
            c = static_cast<uint32_t>(c_exact);
        } else {
            c = kRfracFallbackDenom;
            b = static_cast<uint32_t>((rem * kRfracFallbackDenom) / ms_freq);
        }
    }

    const uint32_t p1 = static_cast<uint32_t>(128ULL * a + ((128ULL * b) / c) - 512ULL);
    const uint32_t p2 = static_cast<uint32_t>(128ULL * b - static_cast<uint64_t>(c) * ((128ULL * b) / c));
    const uint32_t p3 = c;

    uint8_t ms_params[8];
    ms_params[0] = static_cast<uint8_t>((p3 >> 8) & 0xFFU);
    ms_params[1] = static_cast<uint8_t>(p3 & 0xFFU);
    ms_params[2] = static_cast<uint8_t>(((r_div & 0x07U) << 4) | ((p1 >> 16) & 0x03U));
    ms_params[3] = static_cast<uint8_t>((p1 >> 8) & 0xFFU);
    ms_params[4] = static_cast<uint8_t>(p1 & 0xFFU);
    ms_params[5] = static_cast<uint8_t>(((p3 >> 12) & 0xF0U) | ((p2 >> 16) & 0x0FU));
    ms_params[6] = static_cast<uint8_t>((p2 >> 8) & 0xFFU);
    ms_params[7] = static_cast<uint8_t>(p2 & 0xFFU);

    const uint8_t param_reg = static_cast<uint8_t>(kRegClk0Params + (clk_output * 8U));
    esp_err_t err = write_bulk(param_reg, ms_params, sizeof(ms_params));
    if (err != ESP_OK) {
        return err;
    }

    // Mettre à jour MSx_INT uniquement (mode entier pair) tout en préservant PLL, source et drive
    uint8_t ctrl = 0;
    const uint8_t ctrl_reg = static_cast<uint8_t>(kRegClk0Ctrl + clk_output);
    err = read_reg(ctrl_reg, &ctrl);
    if (err != ESP_OK) {
        return err;
    }
    const bool int_mode = (b == 0U) && ((a % 2ULL) == 0ULL);
    if (int_mode) {
        ctrl |= kClkCtrlIntMode;
    } else {
        ctrl &= static_cast<uint8_t>(~kClkCtrlIntMode);
    }
    return write_reg(ctrl_reg, ctrl);
}

esp_err_t Si5351Clock::configure_default_clocks() {
    if (!present_) {
        return ESP_ERR_NOT_FOUND;
    }

    // 1. Attendre la fin d'initialisation interne (SYS_INIT == 0, timeout 200 ms)
    uint8_t status = 0x80;
    esp_err_t err = ESP_OK;
    for (int attempt = 0; attempt < 40; ++attempt) {
        err = read_status(&status);
        if (err != ESP_OK) {
            return err;
        }
        if ((status & 0x80U) == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if ((status & 0x80U) != 0) {
        ESP_LOGE(kTag, "Timeout attente SYS_INIT Si5351A (status=0x%02X)", status);
        return ESP_ERR_TIMEOUT;
    }

    // 2. Couper toutes les sorties et mettre CLK0..CLK7 en power-down
    err = write_reg(kRegOutputEnable, 0xFF);
    if (err != ESP_OK) {
        return err;
    }
    for (uint8_t reg = kRegClk0Ctrl; reg <= kRegClk0Ctrl + 7U; ++reg) {
        err = write_reg(reg, 0x80);
        if (err != ESP_OK) {
            return err;
        }
    }

    // 3. Capacité de charge quartz = 10 pF
    err = write_reg(kRegCrystalLoad, kCrystalLoad10Pf);
    if (err != ESP_OK) {
        return err;
    }

    // 4. Mettre à zéro les paramètres VCXO (registres 162..164)
    const uint8_t vcxo_zero[3] = {0x00, 0x00, 0x00};
    err = write_bulk(kRegVcxoParamsLow, vcxo_zero, sizeof(vcxo_zero));
    if (err != ESP_OK) {
        return err;
    }

    // 5. PLLA et PLLB à 800 MHz
    err = set_pll_800mhz(kRegPllAParams);
    if (err != ESP_OK) {
        return err;
    }
    err = set_pll_800mhz(kRegPllBParams);
    if (err != ESP_OK) {
        return err;
    }

    // 6. Configuration des registres CLKx_CTRL puis fréquences par variante matérielle
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    err = write_reg(kRegClk0Ctrl + 0, kClkCtrlMsSrc | kClkCtrlPllB | kClkCtrlDrive4Ma);
    if (err != ESP_OK) {
        return err;
    }
    err = write_reg(kRegClk0Ctrl + 1, kClkCtrlMsSrc | kClkCtrlPllB | kClkCtrlDrive2Ma);
    if (err != ESP_OK) {
        return err;
    }
    err = write_reg(kRegClk0Ctrl + 2, kClkCtrlMsSrc | kClkCtrlPllB | kClkCtrlDrive8Ma);
    if (err != ESP_OK) {
        return err;
    }

    err = set_ms_freq(0, 8000000U);   // CLK0 : 8.000 MHz HSE STM32
    if (err != ESP_OK) {
        return err;
    }
    err = set_ms_freq(1, 12288000U);  // CLK1 : 12.288 MHz MCLK ADAU1701 & ASRC
    if (err != ESP_OK) {
        return err;
    }
    err = set_ms_freq(2, 12288000U);  // CLK2 : 12.288 MHz OUT2_PLL / MCLK Amplis
    if (err != ESP_OK) {
        return err;
    }
    constexpr uint8_t kEnableMask = 0x07;  // CLK0, CLK1, CLK2
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    err = write_reg(kRegClk0Ctrl + 1, kClkCtrlMsSrc | kClkCtrlDrive8Ma);  // PLLA + 8 mA
    if (err != ESP_OK) {
        return err;
    }
    err = set_ms_freq(1, 12288000U);  // CLK1 : 12.288 MHz MCLK
    if (err != ESP_OK) {
        return err;
    }
    constexpr uint8_t kEnableMask = 0x02;  // CLK1 uniquement
#endif

    // 7. Reset des PLL puis activation des sorties horloge
    err = reset_plls();
    if (err != ESP_OK) {
        return err;
    }
    err = set_output_enable_mask(kEnableMask);
    if (err != ESP_OK) {
        return err;
    }

    vTaskDelay(pdMS_TO_TICKS(15));

    err = read_status(&status);
    if (err != ESP_OK) {
        return err;
    }

    current_family_ = ClockFamily::kBase48k0_12_288MHz;
    clocks_started_ = true;

#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    ESP_LOGI(kTag,
             "Si5351A (TFT) configure : CLK0=8.000MHz, CLK1/2=12.288MHz | "
             "Status=0x%02X (SYS_INIT=%u LOL_B=%u LOL_A=%u LOS=%u REVID=%u)",
             status, (status >> 7) & 1U, (status >> 6) & 1U,
             (status >> 5) & 1U, (status >> 4) & 1U, status & 0x03U);
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
    ESP_LOGI(kTag,
             "Si5351A (LCD 16x2) configure : CLK1=12.288MHz (PLLA 8mA) | "
             "Status=0x%02X (SYS_INIT=%u LOL_B=%u LOL_A=%u LOS=%u REVID=%u)",
             status, (status >> 7) & 1U, (status >> 6) & 1U,
             (status >> 5) & 1U, (status >> 4) & 1U, status & 0x03U);
#endif
    return ESP_OK;
}

esp_err_t Si5351Clock::set_mclk_family(ClockFamily family) {
    if (!present_) {
        return ESP_ERR_NOT_FOUND;
    }
    const uint32_t freq_hz = (family == ClockFamily::kBase44k1_11_2896MHz) ? 11289600U : 12288000U;
    esp_err_t err = set_freq_hz(1, freq_hz);
    if (err != ESP_OK) {
        return err;
    }
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
    err = set_freq_hz(2, freq_hz);
    if (err != ESP_OK) {
        return err;
    }
#endif
    current_family_ = family;
    ESP_LOGI(kTag, "Bascule MCLK Si5351A -> %lu Hz", static_cast<unsigned long>(freq_hz));
    return ESP_OK;
}

esp_err_t Si5351Clock::set_freq_hz(uint8_t clk_output, uint32_t freq_hz) {
    if (!present_) {
        return ESP_ERR_NOT_FOUND;
    }
    return set_ms_freq(clk_output, freq_hz);
}

}  // namespace dsproamp::clock
