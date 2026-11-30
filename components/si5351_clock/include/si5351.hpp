#pragma once

#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace dsproamp::clock {

enum class ClockFamily : uint8_t {
    kBase44k1_11_2896MHz = 0,  // 44.1 kHz / 88.2 kHz (MCLK = 11.2896 MHz)
    kBase48k0_12_288MHz = 1,   // 48.0 kHz / 96.0 kHz (MCLK = 12.2880 MHz)
};

/**
 * @brief Pilote natif ESP-IDF du synthétiseur d'horloge multi-PLL Si5351A (0x60).
 *
 * Sorties nominales (quartz 25 MHz, charge 10 pF, PLL à 800 MHz) :
 *  - CLK0 : 8.000000 MHz (HSE STM32F446)
 *  - CLK1 : 11.289600 MHz ou 12.288000 MHz (MCLK ADAU1701 & ASRC via U16)
 *  - CLK2 : 11.289600 MHz ou 12.288000 MHz (OUT2_PLL / MCLK Amplis)
 */
class Si5351Clock {
public:
    esp_err_t init();
    esp_err_t deinit();

    bool is_present() const { return present_; }
    ClockFamily current_family() const { return current_family_; }

    esp_err_t configure_default_clocks();
    esp_err_t read_status(uint8_t *out_status);
    esp_err_t set_mclk_family(ClockFamily family);
    esp_err_t set_freq_hz(uint8_t clk_output, uint32_t freq_hz);

private:
    esp_err_t write_reg(uint8_t reg, uint8_t value);
    esp_err_t write_bulk(uint8_t start_reg, const uint8_t *data, size_t len);
    esp_err_t read_reg(uint8_t reg, uint8_t *out_value);

    esp_err_t set_pll_800mhz(uint8_t pll_reg_base);
    esp_err_t set_ms_freq(uint8_t clk_output, uint32_t freq_hz);
    esp_err_t set_output_enable_mask(uint8_t enable_mask);
    esp_err_t reset_plls();

    i2c_master_dev_handle_t i2c_dev_ = nullptr;
    bool present_ = false;
    bool clocks_started_ = false;
    ClockFamily current_family_ = ClockFamily::kBase48k0_12_288MHz;
};

}  // namespace dsproamp::clock
