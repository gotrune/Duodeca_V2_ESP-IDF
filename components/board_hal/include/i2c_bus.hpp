#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

namespace dsproamp::hal {

/**
 * @brief Gestionnaire de bus I2C Master thread-safe (ESP-IDF v5 i2c_master).
 *
 * Encapsule un bus I2C physique et protège chaque transaction via un mutex
 * FreeRTOS afin de sécuriser les accès concurrents (DSP, horloge, amplis).
 */
class I2cBus {
public:
    I2cBus() = default;
    ~I2cBus();

    I2cBus(const I2cBus &) = delete;
    I2cBus &operator=(const I2cBus &) = delete;

    esp_err_t init(i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl,
                   uint32_t default_freq_hz, bool enable_internal_pullup = true);
    esp_err_t deinit();

    bool is_initialized() const { return bus_handle_ != nullptr; }
    i2c_port_num_t port() const { return port_; }
    uint32_t default_freq_hz() const { return default_freq_hz_; }

    esp_err_t add_device(uint16_t addr_7bit, uint32_t scl_speed_hz,
                         i2c_master_dev_handle_t *out_handle);
    esp_err_t remove_device(i2c_master_dev_handle_t handle);

    esp_err_t transmit(i2c_master_dev_handle_t dev, const uint8_t *write_buf,
                       size_t write_len, int timeout_ms = 50);
    esp_err_t receive(i2c_master_dev_handle_t dev, uint8_t *read_buf,
                      size_t read_len, int timeout_ms = 50);
    esp_err_t transmit_receive(i2c_master_dev_handle_t dev, const uint8_t *write_buf,
                               size_t write_len, uint8_t *read_buf,
                               size_t read_len, int timeout_ms = 50);

    esp_err_t probe(uint16_t addr_7bit, int timeout_ms = 50);
    esp_err_t scan(std::vector<uint8_t> *found_addrs = nullptr);

private:
    i2c_master_bus_handle_t bus_handle_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;
    i2c_port_num_t port_ = I2C_NUM_0;
    uint32_t default_freq_hz_ = 400000;
};

/** @brief Accesseur singleton du bus I2C0 principal (ADAU1701, Si5351, TAS5760M). */
I2cBus &i2c0();

#if defined(CONFIG_DSPROAMP_HW_LCD_2X16)
/** @brief Accesseur singleton du bus I2C1 secondaire (LCD 16x2 PCF8574). */
I2cBus &i2c1();
#endif

}  // namespace dsproamp::hal
