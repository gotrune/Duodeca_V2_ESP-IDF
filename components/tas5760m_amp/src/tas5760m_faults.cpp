#include "tas5760m.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gpio_ctrl.hpp"

namespace dsproamp::amp {

namespace {
constexpr const char *kTag = "tas5760m_faults";
}  // namespace

AmpErrors Tas5760mAmp::read_errors(AmpIndex amp) {
    uint8_t fault_reg = 0;
    if (read_register(amp, static_cast<uint8_t>(Register::Fault), &fault_reg) != ESP_OK) {
        return AmpErrors{};
    }
    return AmpErrors::from_fault_reg(fault_reg);
}

esp_err_t Tas5760mAmp::reset_oce_error(AmpIndex amp) {
    if (!is_present(amp)) {
        return ESP_ERR_NOT_FOUND;
    }
    const AmpErrors errs = read_errors(amp);
    if (!errs.oce) {
        return ESP_OK;
    }

    ESP_LOGW(kTag, "Reset defaut OCE sur AMP%u (sleep -> SPKR_SD 20ms -> clear Fault)",
             static_cast<unsigned>(amp));

    esp_err_t err = set_sleep(true);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = hal::GpioCtrl::pulse_spkr_sd_reset(20);
    if (err != ESP_OK) {
        return err;
    }

    err = write_register(amp, static_cast<uint8_t>(Register::Fault), kDefaultRegisters::Fault);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    err = set_sleep(false);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

esp_err_t Tas5760mAmp::reset_oce_error_all() {
    const bool oce0 = is_present(AmpIndex::kAmp0) && read_errors(AmpIndex::kAmp0).oce;
    const bool oce1 = is_present(AmpIndex::kAmp1) && read_errors(AmpIndex::kAmp1).oce;
    if (!oce0 && !oce1) {
        return ESP_OK;
    }

    ESP_LOGW(kTag, "Reset defaut OCE global (AMP0=%u, AMP1=%u)", oce0 ? 1U : 0U, oce1 ? 1U : 0U);

    esp_err_t err = set_sleep(true);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = hal::GpioCtrl::pulse_spkr_sd_reset(20);
    if (err != ESP_OK) {
        return err;
    }

    for (size_t i = 0; i < 2; ++i) {
        const AmpIndex amp = static_cast<AmpIndex>(i);
        if (is_present(amp)) {
            err = write_register(amp, static_cast<uint8_t>(Register::Fault),
                                 kDefaultRegisters::Fault);
            if (err != ESP_OK) {
                return err;
            }
        }
    }
    vTaskDelay(pdMS_TO_TICKS(5));

    err = set_sleep(false);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    return ESP_OK;
}

}  // namespace dsproamp::amp
