#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/i2c_types.h"
#include "sdkconfig.h"

namespace dsproamp::pins {

// =============================================================================
// Variante HARDWARE_LCD_2X16 (PCF8574 I2C1 + 3 boutons façade)
// =============================================================================

// Sorties de contrôle matériel (spécifiques PCB LCD 16x2)
inline constexpr gpio_num_t kAsrcRst = GPIO_NUM_2;
inline constexpr gpio_num_t kStm32Rst = GPIO_NUM_13;
inline constexpr gpio_num_t kStm32Boot0 = GPIO_NUM_15;
inline constexpr gpio_num_t kSpkrSd = GPIO_NUM_19;
inline constexpr gpio_num_t kStm32SpdifOn = GPIO_NUM_27;

// Bus I2C1 secondaire dédié au LCD 16x2 (PCF8574)
inline constexpr i2c_port_num_t kI2c1Port = I2C_NUM_1;
inline constexpr gpio_num_t kLcdI2cSda = GPIO_NUM_18;
inline constexpr gpio_num_t kLcdI2cScl = GPIO_NUM_23;
inline constexpr uint32_t kI2c1FreqHz = CONFIG_DSPROAMP_I2C1_FREQ_HZ;
inline constexpr uint8_t kLcdI2cAddr = CONFIG_DSPROAMP_LCD_I2C_ADDR;

// Entrées physiques (spécifiques PCB LCD 16x2 — GPIO 16 est ENC_A, jamais un backlight PWM)
inline constexpr gpio_num_t kStm32FrHsb = GPIO_NUM_4;
inline constexpr gpio_num_t kStm32FrLsb = GPIO_NUM_33;
inline constexpr gpio_num_t kEncoderA = GPIO_NUM_16;
inline constexpr gpio_num_t kEncoderB = GPIO_NUM_5;
inline constexpr gpio_num_t kFrontButton = GPIO_NUM_17;
inline constexpr gpio_num_t kFrontButton1 = GPIO_NUM_12;
inline constexpr gpio_num_t kFrontButton2 = GPIO_NUM_32;

// Profil entrées & rétroéclairage PCF8574 LCD 16x2
inline constexpr uint8_t kLcdPcfBitRs = 0x01;
inline constexpr uint8_t kLcdPcfBitEn = 0x04;
inline constexpr uint8_t kLcdPcfBitBacklight = 0x08;
inline constexpr uint32_t kFrontButtonLongPressMs = 500;
inline constexpr uint32_t kLcdDefaultBacklightTimeoutMs = 10000;

}  // namespace dsproamp::pins
