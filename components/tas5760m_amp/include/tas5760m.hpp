#pragma once

#include <cstddef>
#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace dsproamp::amp {

enum class AmpIndex : uint8_t {
    kAmp0 = 0,
    kAmp1 = 1,
    kCount = 2,
};

enum class Register : uint8_t {
    DeviceId = 0x00,
    PowerControl = 0x01,
    DigitalControl = 0x02,
    VolumeCtrlCfg = 0x03,
    LeftVolCtrl = 0x04,
    RightVolCtrl = 0x05,
    AnalogControl = 0x06,
    Fault = 0x08,
    DigitalClipper1 = 0x10,
    DigitalClipper2 = 0x11,
};

inline constexpr size_t kRegCount = 18;

struct kDefaultRegisters {
    static constexpr uint8_t PowerControl = 0xFD;
    static constexpr uint8_t DigitalControl = 0x04;
    static constexpr uint8_t VolumeCtrlCfg = 0x80;
    static constexpr uint8_t LeftVolCtrl = 0xCF;
    static constexpr uint8_t RightVolCtrl = 0xCF;
    static constexpr uint8_t AnalogControl = 0x51;
    static constexpr uint8_t Fault = 0x00;
    static constexpr uint8_t DigitalClipper1 = 0xFF;
    static constexpr uint8_t DigitalClipper2 = 0xFC;
};

struct AmpErrors {
    bool clke = false;  // Bit 3 : Clock Error
    bool oce = false;   // Bit 2 : Over Current Error
    bool dce = false;   // Bit 1 : DC Error
    bool ote = false;   // Bit 0 : Over Temperature Error

    static AmpErrors from_fault_reg(uint8_t fault_reg) {
        AmpErrors errs;
        errs.clke = ((fault_reg >> 3) & 0x01U) != 0;
        errs.oce = ((fault_reg >> 2) & 0x01U) != 0;
        errs.dce = ((fault_reg >> 1) & 0x01U) != 0;
        errs.ote = ((fault_reg >> 0) & 0x01U) != 0;
        return errs;
    }

    bool has_errors() const { return clke || oce || dce || ote; }

    uint8_t error_count() const {
        return static_cast<uint8_t>(clke) + static_cast<uint8_t>(oce) +
               static_cast<uint8_t>(dce) + static_cast<uint8_t>(ote);
    }
};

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
