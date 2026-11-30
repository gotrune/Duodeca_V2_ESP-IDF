#pragma once

#include "app_events.hpp"
#include "esp_err.h"

namespace dsproamp {

/**
 * @brief Exécute la séquence d'initialisation Phase 0 / Phase 1 :
 *        GPIO T0 -> NVS -> I2C0 (+ scan) -> I2C1/SPI -> I2S0 (arrêté) -> PCNT/Boutons/RMT.
 */
esp_err_t system_init(AppContext &ctx);

}  // namespace dsproamp
