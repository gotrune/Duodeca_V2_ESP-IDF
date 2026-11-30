#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/i2c_types.h"
#include "sdkconfig.h"

namespace dsproamp::pins {

// =============================================================================
// Bus I2C0 Principal (commun aux deux variantes TFT & LCD 16x2)
// =============================================================================
inline constexpr i2c_port_num_t kI2c0Port = I2C_NUM_0;
inline constexpr gpio_num_t kI2c0Sda = GPIO_NUM_21;
inline constexpr gpio_num_t kI2c0Scl = GPIO_NUM_22;
inline constexpr uint32_t kI2c0FreqHz = CONFIG_DSPROAMP_I2C0_FREQ_HZ;

// Adresses I2C 7-bit des périphériques audio (communes)
inline constexpr uint8_t kAddrAdau1701 = 0x34;
inline constexpr uint8_t kAddrEeprom = 0x50;
inline constexpr uint8_t kAddrSi5351 = 0x60;
inline constexpr uint8_t kAddrTasAmp0 = 0x6C;
inline constexpr uint8_t kAddrTasAmp1 = 0x6D;

// =============================================================================
// Bus I2S0 (Flux audio BT vers ADAU1701 / ASRC — broches définies par Kconfig)
// =============================================================================
inline constexpr gpio_num_t kI2sBclk = static_cast<gpio_num_t>(CONFIG_DSPROAMP_I2S_BCLK_GPIO);
inline constexpr gpio_num_t kI2sWs = static_cast<gpio_num_t>(CONFIG_DSPROAMP_I2S_WS_GPIO);
inline constexpr gpio_num_t kI2sDout = static_cast<gpio_num_t>(CONFIG_DSPROAMP_I2S_DOUT_GPIO);

}  // namespace dsproamp::pins

// Inclusion stricte du mapping matériel spécifique à la variante sélectionnée
#if defined(CONFIG_DSPROAMP_HW_TFT_TOUCH)
#include "board_pins_tft.hpp"
#elif defined(CONFIG_DSPROAMP_HW_LCD_2X16)
#include "board_pins_lcd2x16.hpp"
#else
#error "Aucune variante materielle selectionnee dans Kconfig (DSPROAMP_HW_VARIANT)"
#endif
