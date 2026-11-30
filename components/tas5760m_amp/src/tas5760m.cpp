#include "tas5760m.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include "board_pins.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.hpp"

namespace dsproamp::amp {

namespace {
constexpr const char *kTag = "tas5760m_amp";

constexpr uint8_t kInitRegAddrs[] = {
    static_cast<uint8_t>(Register::PowerControl),
    static_cast<uint8_t>(Register::DigitalControl),
    static_cast<uint8_t>(Register::VolumeCtrlCfg),
    static_cast<uint8_t>(Register::LeftVolCtrl),
    static_cast<uint8_t>(Register::RightVolCtrl),
    static_cast<uint8_t>(Register::AnalogControl),
    static_cast<uint8_t>(Register::Fault),
    static_cast<uint8_t>(Register::DigitalClipper1),
    static_cast<uint8_t>(Register::DigitalClipper2),
};
}  // namespace

void Tas5760mAmp::load_default_cache() {
    std::memset(reg_cache_, 0, sizeof(reg_cache_));
    for (size_t i = 0; i < 2; ++i) {
        reg_cache_[i][static_cast<size_t>(Register::PowerControl)] =
            kDefaultRegisters::PowerControl;
        reg_cache_[i][static_cast<size_t>(Register::DigitalControl)] =
            kDefaultRegisters::DigitalControl;
        reg_cache_[i][static_cast<size_t>(Register::VolumeCtrlCfg)] =
            kDefaultRegisters::VolumeCtrlCfg;
        reg_cache_[i][static_cast<size_t>(Register::LeftVolCtrl)] =
            kDefaultRegisters::LeftVolCtrl;
        reg_cache_[i][static_cast<size_t>(Register::RightVolCtrl)] =
            kDefaultRegisters::RightVolCtrl;
        reg_cache_[i][static_cast<size_t>(Register::AnalogControl)] =
            kDefaultRegisters::AnalogControl;
        reg_cache_[i][static_cast<size_t>(Register::Fault)] = kDefaultRegisters::Fault;
        reg_cache_[i][static_cast<size_t>(Register::DigitalClipper1)] =
            kDefaultRegisters::DigitalClipper1;
        reg_cache_[i][static_cast<size_t>(Register::DigitalClipper2)] =
            kDefaultRegisters::DigitalClipper2;
    }
}

esp_err_t Tas5760mAmp::init() {
    load_default_cache();

    auto &bus = hal::i2c0();
    if (!bus.is_initialized()) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t addrs[2] = {pins::kAddrTasAmp0, pins::kAddrTasAmp1};
    for (size_t i = 0; i < 2; ++i) {
        if (i2c_devs_[i] == nullptr) {
            esp_err_t err = bus.add_device(addrs[i], pins::kI2c0FreqHz, &i2c_devs_[i]);
            if (err != ESP_OK) {
                return err;
            }
        }
        present_[i] = (bus.probe(addrs[i], 25) == ESP_OK);
        ESP_LOGI(kTag, "TAS5760M AMP%u (0x%02X) : %s", static_cast<unsigned>(i), addrs[i],
                 present_[i] ? "detecte" : "absent");
    }
    return ESP_OK;
}

esp_err_t Tas5760mAmp::deinit() {
    for (size_t i = 0; i < 2; ++i) {
        if (i2c_devs_[i] != nullptr) {
            hal::i2c0().remove_device(i2c_devs_[i]);
            i2c_devs_[i] = nullptr;
        }
        present_[i] = false;
    }
    return ESP_OK;
}

bool Tas5760mAmp::is_present(AmpIndex amp) const {
    const size_t idx = static_cast<size_t>(amp);
    return (idx < 2) ? present_[idx] : false;
}

void Tas5760mAmp::get_cached_registers(uint8_t out[2][kRegCount]) const {
    if (out != nullptr) {
        std::memcpy(out, reg_cache_, sizeof(reg_cache_));
    }
}

esp_err_t Tas5760mAmp::write_register(AmpIndex amp, uint8_t reg, uint8_t value) {
    const size_t idx = static_cast<size_t>(amp);
    if (idx >= 2 || reg >= kRegCount) {
        return ESP_ERR_INVALID_ARG;
    }
    reg_cache_[idx][reg] = value;
    if (!present_[idx] || i2c_devs_[idx] == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    const uint8_t buf[2] = {reg, value};
    return hal::i2c0().transmit(i2c_devs_[idx], buf, sizeof(buf), 100);
}

esp_err_t Tas5760mAmp::read_register(AmpIndex amp, uint8_t reg, uint8_t *out_value) {
    const size_t idx = static_cast<size_t>(amp);
    if (idx >= 2 || reg >= kRegCount || out_value == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!present_[idx] || i2c_devs_[idx] == nullptr) {
        return ESP_ERR_NOT_FOUND;
    }
    return hal::i2c0().transmit_receive(i2c_devs_[idx], &reg, 1, out_value, 1, 100);
}

esp_err_t Tas5760mAmp::modify_register_bit(AmpIndex amp, Register reg, uint8_t bit, bool value) {
    const size_t idx = static_cast<size_t>(amp);
    const uint8_t reg_addr = static_cast<uint8_t>(reg);
    if (idx >= 2 || reg_addr >= kRegCount || bit > 7) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t cur = reg_cache_[idx][reg_addr];
    if (value) {
        cur = static_cast<uint8_t>(cur | (1U << bit));
    } else {
        cur = static_cast<uint8_t>(cur & ~(1U << bit));
    }
    return write_register(amp, reg_addr, cur);
}

esp_err_t Tas5760mAmp::set_mute(AmpIndex amp, bool muted) {
    const size_t idx = static_cast<size_t>(amp);
    if (idx >= 2) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t reg = static_cast<uint8_t>(Register::VolumeCtrlCfg);
    const uint8_t cur = reg_cache_[idx][reg];
    const uint8_t next = muted ? static_cast<uint8_t>(cur | 0x03U) : static_cast<uint8_t>(cur & ~0x03U);
    if (next == cur && present_[idx]) {
        return ESP_OK;
    }
    return write_register(amp, reg, next);
}

esp_err_t Tas5760mAmp::apply_config(const uint8_t regs[2][kRegCount]) {
    if (regs == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    std::memcpy(reg_cache_, regs, sizeof(reg_cache_));

    bool any_written = false;
    for (size_t i = 0; i < 2; ++i) {
        if (!present_[i]) {
            continue;
        }
        any_written = true;
        const AmpIndex amp = static_cast<AmpIndex>(i);
        for (uint8_t reg_addr : kInitRegAddrs) {
            esp_err_t err = write_register(amp, reg_addr, reg_cache_[i][reg_addr]);
            if (err != ESP_OK) {
                return err;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return any_written ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t Tas5760mAmp::set_volume_db(float volume_db, AmpIndex amp, bool left_channel) {
    const float clamped = std::clamp(volume_db, -103.5f, 24.0f);
    const uint8_t val = static_cast<uint8_t>(std::lround(clamped * 2.0f + 207.0f));
    const Register reg = left_channel ? Register::LeftVolCtrl : Register::RightVolCtrl;
    return write_register(amp, static_cast<uint8_t>(reg), val);
}

esp_err_t Tas5760mAmp::set_sleep(bool enable) {
    bool any_written = false;
    for (size_t i = 0; i < 2; ++i) {
        if (!present_[i]) {
            continue;
        }
        any_written = true;
        esp_err_t err = modify_register_bit(static_cast<AmpIndex>(i), Register::PowerControl, 1, enable);
        if (err != ESP_OK) {
            return err;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    return any_written ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t Tas5760mAmp::set_frequency_mode(bool double_speed) {
    bool any_written = false;
    for (size_t i = 0; i < 2; ++i) {
        if (!present_[i]) {
            continue;
        }
        any_written = true;
        esp_err_t err = modify_register_bit(static_cast<AmpIndex>(i), Register::DigitalControl, 3,
                                            double_speed);
        if (err != ESP_OK) {
            return err;
        }
    }
    return any_written ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t Tas5760mAmp::set_gain(uint8_t gain_idx, bool digital, AmpIndex amp) {
    const size_t idx = static_cast<size_t>(amp);
    if (idx >= 2) {
        return ESP_ERR_INVALID_ARG;
    }

    if (digital) {
        if (gain_idx > 3) {
            return ESP_ERR_INVALID_ARG;
        }
        constexpr uint8_t kReg = static_cast<uint8_t>(Register::DigitalControl);
        const uint8_t next = static_cast<uint8_t>((reg_cache_[idx][kReg] & 0xCFU) |
                                                  ((gain_idx & 0x03U) << 4));
        return write_register(amp, kReg, next);
    }

    if (gain_idx > 2) {
        return ESP_ERR_INVALID_ARG;
    }
    constexpr uint8_t kReg = static_cast<uint8_t>(Register::AnalogControl);
    const uint8_t next = static_cast<uint8_t>((reg_cache_[idx][kReg] & 0xF3U) |
                                              ((gain_idx & 0x03U) << 2));
    return write_register(amp, kReg, next);
}

esp_err_t Tas5760mAmp::set_pwm_mode(uint8_t mode) {
    if (mode > 7) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = set_sleep(true);
    if (err != ESP_OK) {
        return err;
    }

    constexpr uint8_t kReg = static_cast<uint8_t>(Register::AnalogControl);
    for (size_t i = 0; i < 2; ++i) {
        if (!present_[i]) {
            continue;
        }
        const uint8_t next = static_cast<uint8_t>((reg_cache_[i][kReg] & 0x8FU) |
                                                  ((mode & 0x07U) << 4));
        err = write_register(static_cast<AmpIndex>(i), kReg, next);
        if (err != ESP_OK) {
            return err;
        }
    }
    return set_sleep(false);
}

esp_err_t Tas5760mAmp::set_pbtl_mode(AmpIndex amp, bool enable) {
    return modify_register_bit(amp, Register::AnalogControl, 7, enable);
}

esp_err_t Tas5760mAmp::set_channel_mode(AmpIndex amp, bool left_channel) {
    return modify_register_bit(amp, Register::AnalogControl, 1, left_channel);
}

esp_err_t Tas5760mAmp::read_all_registers(RegDump &dump) {
    std::memset(&dump, 0xFF, sizeof(dump));
    bool any_read = false;

    for (uint8_t reg = 0; reg < kRegCount; ++reg) {
        if (present_[0]) {
            uint8_t v = 0xFF;
            if (read_register(AmpIndex::kAmp0, reg, &v) == ESP_OK) {
                dump.amp0[reg] = v;
                any_read = true;
            }
        }
        if (present_[1]) {
            uint8_t v = 0xFF;
            if (read_register(AmpIndex::kAmp1, reg, &v) == ESP_OK) {
                dump.amp1[reg] = v;
                any_read = true;
            }
        }
    }
    return any_read ? ESP_OK : ESP_ERR_NOT_FOUND;
}

}  // namespace dsproamp::amp
