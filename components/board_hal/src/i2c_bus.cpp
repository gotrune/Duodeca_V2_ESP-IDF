#include "i2c_bus.hpp"

#include "board_pins.hpp"
#include "esp_log.h"
#include "esp_rom_sys.h"

namespace dsproamp::hal {

namespace {
constexpr const char *kTag = "i2c_bus";
constexpr TickType_t kLockTimeoutTicks = pdMS_TO_TICKS(100);

const char *describe_known_device(uint8_t addr) {
    switch (addr) {
        case pins::kAddrAdau1701:
            return "ADAU1701 SigmaDSP";
        case pins::kAddrEeprom:
            return "24LCxx EEPROM";
        case pins::kAddrSi5351:
            return "Si5351A Clock Gen";
        case pins::kAddrTasAmp0:
            return "TAS5760M AMP0";
        case pins::kAddrTasAmp1:
            return "TAS5760M AMP1";
        default:
            return "Périphérique I2C";
    }
}
}  // namespace

I2cBus::~I2cBus() {
    deinit();
}

esp_err_t I2cBus::init(i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl,
                       uint32_t default_freq_hz, bool enable_internal_pullup) {
    if (bus_handle_ != nullptr) {
        return ESP_OK;
    }

    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
        if (mutex_ == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = port;
    bus_cfg.sda_io_num = sda;
    bus_cfg.scl_io_num = scl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = enable_internal_pullup ? 1 : 0;

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec init bus I2C%d (SDA=%d SCL=%d): %s",
                 static_cast<int>(port), static_cast<int>(sda),
                 static_cast<int>(scl), esp_err_to_name(err));
        return err;
    }

    port_ = port;
    default_freq_hz_ = default_freq_hz;
    ESP_LOGI(kTag, "Bus I2C%d initialise (SDA=%d, SCL=%d, %lu Hz)",
             static_cast<int>(port), static_cast<int>(sda),
             static_cast<int>(scl), static_cast<unsigned long>(default_freq_hz));
    return ESP_OK;
}

esp_err_t I2cBus::deinit() {
    if (bus_handle_ != nullptr) {
        esp_err_t err = i2c_del_master_bus(bus_handle_);
        bus_handle_ = nullptr;
        if (err != ESP_OK) {
            return err;
        }
    }
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
    return ESP_OK;
}

esp_err_t I2cBus::add_device(uint16_t addr_7bit, uint32_t scl_speed_hz,
                             i2c_master_dev_handle_t *out_handle) {
    if (bus_handle_ == nullptr || out_handle == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr_7bit;
    dev_cfg.scl_speed_hz = (scl_speed_hz > 0) ? scl_speed_hz : default_freq_hz_;

    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_bus_add_device(bus_handle_, &dev_cfg, out_handle);
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::remove_device(i2c_master_dev_handle_t handle) {
    if (bus_handle_ == nullptr || handle == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_bus_rm_device(handle);
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::transmit(i2c_master_dev_handle_t dev, const uint8_t *write_buf,
                           size_t write_len, int timeout_ms) {
    if (bus_handle_ == nullptr || dev == nullptr || write_buf == nullptr || write_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit(dev, write_buf, write_len, timeout_ms);
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::receive(i2c_master_dev_handle_t dev, uint8_t *read_buf,
                          size_t read_len, int timeout_ms) {
    if (bus_handle_ == nullptr || dev == nullptr || read_buf == nullptr || read_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_receive(dev, read_buf, read_len, timeout_ms);
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::transmit_receive(i2c_master_dev_handle_t dev, const uint8_t *write_buf,
                                   size_t write_len, uint8_t *read_buf,
                                   size_t read_len, int timeout_ms) {
    if (bus_handle_ == nullptr || dev == nullptr || write_buf == nullptr ||
        write_len == 0 || read_buf == nullptr || read_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_transmit_receive(dev, write_buf, write_len,
                                                read_buf, read_len, timeout_ms);
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::probe(uint16_t addr_7bit, int timeout_ms) {
    if (bus_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(mutex_, kLockTimeoutTicks) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = i2c_master_probe(bus_handle_, addr_7bit, timeout_ms);
    if (err == ESP_ERR_TIMEOUT) {
        ESP_LOGW(kTag, "I2C%d probe 0x%02X timeout, reset bus",
                 static_cast<int>(port_), addr_7bit);
        (void)i2c_master_bus_reset(bus_handle_);
        esp_rom_delay_us(100);
        err = i2c_master_probe(bus_handle_, addr_7bit, timeout_ms);
    }
    xSemaphoreGive(mutex_);
    return err;
}

esp_err_t I2cBus::scan(std::vector<uint8_t> *found_addrs) {
    if (bus_handle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (found_addrs != nullptr) {
        found_addrs->clear();
    }

    ESP_LOGI(kTag, "Scan I2C%d (0x08..0x77)...", static_cast<int>(port_));
    size_t count = 0;

    // 2-of-3 confirmed probe per address under mutex eliminates transient
    // post-boot i2c_master_probe false ACKs (I2C_STATUS_DONE races) and single
    // glitch misses without busy-stalling the CPU for 56+ ms.
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        int ok_votes = 0;
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (probe(addr, 40) == ESP_OK) {
                ++ok_votes;
                if (ok_votes >= 2) {
                    break;
                }
            } else if (attempt == 1 && ok_votes == 0) {
                break;
            }
            esp_rom_delay_us(50);
        }
        if (ok_votes >= 2) {
            ESP_LOGI(kTag, "  -> 0x%02X detecte (%s)", addr, describe_known_device(addr));
            if (found_addrs != nullptr) {
                found_addrs->push_back(addr);
            }
            ++count;
        }
        esp_rom_delay_us(50);
    }

    if (count == 0) {
        ESP_LOGW(kTag, "Aucun peripherique detecte sur I2C%d", static_cast<int>(port_));
    } else {
        ESP_LOGI(kTag, "Scan I2C%d termine : %u peripherique(s)",
                 static_cast<int>(port_), static_cast<unsigned>(count));
    }
    return ESP_OK;
}

I2cBus &i2c0() {
    static I2cBus instance;
    return instance;
}

#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
I2cBus &i2c1() {
    static I2cBus instance;
    return instance;
}
#endif

}  // namespace dsproamp::hal
