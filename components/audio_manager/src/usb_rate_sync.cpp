#include "audio_manager.hpp"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gpio_ctrl.hpp"

namespace dsproamp::audio {

namespace {
constexpr const char *kTag = "usb_rate_sync";
constexpr BaseType_t kUsbRateCore = 0;
constexpr UBaseType_t kUsbRatePrio = 3;
constexpr uint32_t kUsbRateStackBytes = 4096;
constexpr uint32_t kPollPeriodMs = 250;

void usb_rate_sync_task(void *arg) {
    auto *audio = static_cast<AudioManager *>(arg);

    uint8_t pending_code = 0xFF;
    uint8_t stable_count = 0;

    ESP_LOGI(kTag, "Tache usb_rate_mon demarree (Core %d, prio %u, poll=%lu ms)",
             xPortGetCoreID(), static_cast<unsigned>(uxTaskPriorityGet(nullptr)),
             static_cast<unsigned long>(kPollPeriodMs));

    while (!audio->usb_rate_sync_should_stop()) {
        const AudioSource src = audio->current_source();
        if (src == AudioSource::Usb || src == AudioSource::Spdif) {
            const uint8_t code = AudioManager::read_stm32_rate_code();
            const uint8_t cur = static_cast<uint8_t>(audio->current_sample_rate());
            if (code < 4 && code != cur) {
                if (code == pending_code) {
                    ++stable_count;
                } else {
                    pending_code = code;
                    stable_count = 1;
                }
                // Anti-rebond : 2 lectures consécutives identiques à 250 ms d'intervalle
                if (stable_count >= 2) {
                    pending_code = 0xFF;
                    stable_count = 0;
                    const auto next_rate = static_cast<SampleRate>(code);
                    ESP_LOGI(kTag, "[STM32] Synchronisation cadence -> %s (code=%u)",
                             AudioManager::rate_name(next_rate), static_cast<unsigned>(code));
                    audio->select_sample_rate(next_rate, false);
                }
            } else {
                pending_code = 0xFF;
                stable_count = 0;
            }
        } else {
            pending_code = 0xFF;
            stable_count = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
    }

    ESP_LOGI(kTag, "Arret propre de usb_rate_mon");
    vTaskDelete(nullptr);
}
}  // namespace

uint8_t AudioManager::read_stm32_rate_code() {
    return hal::GpioCtrl::read_stm32_rate_code();
}

esp_err_t AudioManager::start_usb_rate_sync_task() {
    if (usb_rate_task_ != nullptr) {
        return ESP_OK;
    }

    usb_rate_task_stop_.store(false);
    BaseType_t ok = xTaskCreatePinnedToCore(
        usb_rate_sync_task, "usb_rate_mon", kUsbRateStackBytes, this,
        kUsbRatePrio, &usb_rate_task_, kUsbRateCore);
    if (ok != pdPASS) {
        usb_rate_task_ = nullptr;
        ESP_LOGE(kTag, "Echec creation tache usb_rate_mon");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t AudioManager::stop_usb_rate_sync_task() {
    if (usb_rate_task_ == nullptr) {
        return ESP_OK;
    }
    usb_rate_task_stop_.store(true);
    vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs + 50));
    usb_rate_task_ = nullptr;
    return ESP_OK;
}

}  // namespace dsproamp::audio
