#pragma once

#include <cstddef>
#include <cstdint>
#include "driver/i2c_master.h"
#include "amp_types.hpp"
#include "esp_err.h"

namespace dsproamp::amp {


struct RegDump {
    uint8_t amp0[kRegCount] = {};
    uint8_t amp1[kRegCount] = {};
};

/**
 * @brief Pilote natif ESP-IDF des deux amplificateurs Classe D TI TAS5760M (0x6C & 0x6D).
 */
class Tas5760mAmp {
public:
    esp_err_t init();
    esp_err_t deinit();

    bool is_present(AmpIndex amp) const;
    void get_cached_registers(uint8_t out[2][kRegCount]) const;

    esp_err_t apply_config(const uint8_t regs[2][kRegCount]);
    esp_err_t set_volume_db(float volume_db, AmpIndex amp, bool left_channel);
    esp_err_t set_sleep(bool enable);
    esp_err_t set_frequency_mode(bool double_speed);
    esp_err_t set_gain(uint8_t gain_idx, bool digital, AmpIndex amp);
    esp_err_t set_pwm_mode(uint8_t mode);
    esp_err_t set_pbtl_mode(AmpIndex amp, bool enable);
    esp_err_t set_channel_mode(AmpIndex amp, bool left_channel);
    /** @brief Mute G + D (registre 0x03 bits 0 et 1 ; le fondu du bit 7 est conservé). */
    esp_err_t set_mute(AmpIndex amp, bool muted);

    esp_err_t write_register(AmpIndex amp, uint8_t reg, uint8_t value);
    esp_err_t read_register(AmpIndex amp, uint8_t reg, uint8_t *out_value);
    esp_err_t read_all_registers(RegDump &dump);

    AmpErrors read_errors(AmpIndex amp);
    esp_err_t reset_oce_error(AmpIndex amp);
    esp_err_t reset_oce_error_all();

private:
    void load_default_cache();
    esp_err_t modify_register_bit(AmpIndex amp, Register reg, uint8_t bit, bool value);

    i2c_master_dev_handle_t i2c_devs_[2] = {nullptr, nullptr};
    bool present_[2] = {false, false};
    uint8_t reg_cache_[2][kRegCount] = {};
};

}  // namespace dsproamp::amp
