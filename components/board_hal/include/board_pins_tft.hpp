#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_common.h"
#include "sdkconfig.h"

namespace dsproamp::pins {

// =============================================================================
// Variante HARDWARE_TFT_TOUCH (ST7796 480x320 Tactile + XPT2046 + IR KY-022)
// =============================================================================

// Bus SPI2 (HSPI) — IOMUX natif sur GPIO 12/13/14/15
inline constexpr spi_host_device_t kSpiHost = SPI2_HOST;
inline constexpr gpio_num_t kTftMiso = GPIO_NUM_12;
inline constexpr gpio_num_t kTftMosi = GPIO_NUM_13;
inline constexpr gpio_num_t kTftSclk = GPIO_NUM_14;
inline constexpr gpio_num_t kTftCs = GPIO_NUM_15;
inline constexpr gpio_num_t kTftDc = GPIO_NUM_2;
inline constexpr gpio_num_t kTftRst = GPIO_NUM_NC;
inline constexpr gpio_num_t kTouchCs = GPIO_NUM_32;

// Sorties de contrôle matériel (spécifiques PCB TFT)
inline constexpr gpio_num_t kStm32Boot0 = GPIO_NUM_4;
inline constexpr gpio_num_t kStm32Rst = GPIO_NUM_5;
inline constexpr gpio_num_t kLcdBacklight = GPIO_NUM_16;
inline constexpr gpio_num_t kAsrcRst = GPIO_NUM_18;
inline constexpr gpio_num_t kStm32SpdifOn = GPIO_NUM_19;
inline constexpr gpio_num_t kSpkrSd = GPIO_NUM_33;

// Entrées physiques (ATTENTION : GPIO 34..39 sont input-only sans pull interne)
inline constexpr gpio_num_t kIrRecv = GPIO_NUM_17;
inline constexpr gpio_num_t kFrontButton = GPIO_NUM_23;
inline constexpr gpio_num_t kStm32FrHsb = GPIO_NUM_34;
inline constexpr gpio_num_t kStm32FrLsb = GPIO_NUM_35;
inline constexpr gpio_num_t kEncoderB = GPIO_NUM_36;
inline constexpr gpio_num_t kEncoderA = GPIO_NUM_39;

// Paramètres PWM rétroéclairage TFT ST7796 (31 250 Hz APB 80 MHz / 8 bits -> diviseur entier = 10)
inline constexpr ledc_mode_t kBacklightPwmSpeedMode = LEDC_HIGH_SPEED_MODE;
inline constexpr ledc_timer_t kBacklightPwmTimer = LEDC_TIMER_0;
inline constexpr ledc_channel_t kBacklightPwmChannel = LEDC_CHANNEL_0;
inline constexpr ledc_timer_bit_t kBacklightPwmResolution = LEDC_TIMER_8_BIT;
inline constexpr ledc_clk_cfg_t kBacklightPwmClkCfg = LEDC_USE_APB_CLK;
inline constexpr uint32_t kBacklightPwmFreqHz = 31250;

// Profil entrées façade TFT
inline constexpr uint32_t kFrontButtonLongPressMs = 1000;

}  // namespace dsproamp::pins
