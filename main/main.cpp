#include "app_events.hpp"

#include <cstdio>
#include "esp_app_desc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "system_init.hpp"

namespace {
constexpr const char *kTag = "app_main";
dsproamp::AppContext g_app;

void read_audio_snap(float &vol, float &bal) {
    vol = -20.0f;
    bal = 0.0f;
    g_app.config.read([&](const dsproamp::cfg::AppConfig &c) {
        vol = c.volume_general_db;
        bal = c.balance_db;
    });
}
/** Marge de pile restante (octets) des tâches applicatives : sert à ajuster leurs tailles. */
void log_stack_margins() {
    static constexpr const char *kTasks[] = {
        "ui_render", "cmd_dispatcher", "bt_i2s_audio", "input_scanner",
        "nvs_lazy_saver", "usb_rate_mon", "main",
    };
    char line[200];
    int pos = 0;
    for (const char *name : kTasks) {
        TaskHandle_t h = xTaskGetHandle(name);
        if (h == nullptr || pos >= static_cast<int>(sizeof(line)) - 1) {
            continue;
        }
        const unsigned free_b = static_cast<unsigned>(uxTaskGetStackHighWaterMark(h) * sizeof(StackType_t));
        pos += std::snprintf(line + pos, sizeof(line) - static_cast<size_t>(pos), "%s%s=%u",
                             pos > 0 ? " " : "", name, free_b);
    }
    ESP_LOGI(kTag, "[PILES] marge libre (o) : %s", line);
}
}  // namespace

extern "C" void app_main(void) {
    ESP_ERROR_CHECK(dsproamp::system_init(g_app));

    ESP_LOGI(kTag, "Code cadence STM32 initial : %u | firmware v%s pret",
             static_cast<unsigned>(dsproamp::audio::AudioManager::read_stm32_rate_code()),
             esp_app_get_description()->version);

    int64_t last_diag_log_ms = esp_timer_get_time() / 1000;

    while (true) {
        dsproamp::bt::BtMetadata meta{};
        if (g_app.bt.consume_metadata_if_dirty(meta)) {
            ESP_LOGI(kTag, "[AVRCP] conn=%d play=%d | Titre='%s' | Artiste='%s' | Album='%s'",
                     meta.connected ? 1 : 0, meta.playing ? 1 : 0,
                     meta.title, meta.artist, meta.album);
        }

        const int64_t now_ms = esp_timer_get_time() / 1000;
        if ((now_ms - last_diag_log_ms) >= 30000) {
            last_diag_log_ms = now_ms;
            float vol = -20.0f;
            float bal = 0.0f;
            read_audio_snap(vol, bal);

            const auto in_stats = g_app.inputs.get_stats();
            const auto ui_stats = g_app.display.get_stats();
            const auto nvs_stats = g_app.config.get_stats();
            const auto cmd_stats = g_app.cmd_dispatcher.get_stats();
            const auto bt_audio = g_app.bt.get_audio_stats();

            ESP_LOGI(kTag, "[AUDIO] Src=%s | Fs=%s | Vol=%.1f dB | Bal=%.1f dB",
                     dsproamp::audio::AudioManager::source_name(g_app.audio.current_source()),
                     dsproamp::audio::AudioManager::rate_name(g_app.audio.current_sample_rate()),
                     static_cast<double>(vol),
                     static_cast<double>(bal));
            ESP_LOGI(kTag, "[BT] A2DP=%d STRM=%d BLE=%d SPP=%d I2S=%d",
                     g_app.bt.is_a2dp_connected() ? 1 : 0,
                     g_app.bt.is_a2dp_streaming() ? 1 : 0,
                     g_app.bt.is_ble_connected() ? 1 : 0,
                     g_app.bt.is_spp_connected() ? 1 : 0,
                     g_app.audio.is_i2s_running() ? 1 : 0);
            ESP_LOGI(kTag, "[BT_AUDIO] fs=%lu pkt=%lu frames=%lu drops=%lu underrun=%lu peak=%lu/%u i2s_err=%lu",
                     static_cast<unsigned long>(bt_audio.sample_rate_hz),
                     static_cast<unsigned long>(bt_audio.rx_packets),
                     static_cast<unsigned long>(bt_audio.i2s_frames),
                     static_cast<unsigned long>(bt_audio.ringbuf_drops),
                     static_cast<unsigned long>(bt_audio.ringbuf_underruns),
                     static_cast<unsigned long>(bt_audio.ringbuf_peak_bytes),
                     static_cast<unsigned>(CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE),
                     static_cast<unsigned long>(bt_audio.i2s_write_errors));
            ESP_LOGI(kTag, "[INPUT] task=%d enc=%lu btn=%lu ir=%lu drop=%lu",
                     g_app.inputs.is_running() ? 1 : 0,
                     static_cast<unsigned long>(in_stats.encoder_events),
                     static_cast<unsigned long>(in_stats.button_events),
                     static_cast<unsigned long>(in_stats.ir_events),
                     static_cast<unsigned long>(in_stats.dropped_events));
            ESP_LOGI(kTag, "[UI] task=%d page=%u frames=%lu touch=%lu in=%lu off=%d",
                     g_app.display.is_running() ? 1 : 0,
                     static_cast<unsigned>(ui_stats.active_page),
                     static_cast<unsigned long>(ui_stats.frames),
                     static_cast<unsigned long>(ui_stats.touch_events),
                     static_cast<unsigned long>(ui_stats.input_events),
                     ui_stats.screen_off ? 1 : 0);
            ESP_LOGI(kTag, "[NVS] task=%d saves=%lu keys=%lu dirty=0x%03lX",
                     nvs_stats.task_running ? 1 : 0,
                     static_cast<unsigned long>(nvs_stats.saves_count),
                     static_cast<unsigned long>(nvs_stats.keys_written),
                     static_cast<unsigned long>(nvs_stats.pending_mask));
            ESP_LOGI(kTag, "[CMD] task=%d uart=%lu ble=%lu spp=%lu err=%lu",
                     cmd_stats.task_running ? 1 : 0,
                     static_cast<unsigned long>(cmd_stats.uart_cmds),
                     static_cast<unsigned long>(cmd_stats.ble_cmds),
                     static_cast<unsigned long>(cmd_stats.spp_cmds),
                     static_cast<unsigned long>(cmd_stats.errors));
            ESP_LOGI(kTag, "[MEM] Free=%lu o | Min=%lu o | Largest=%lu o",
                     static_cast<unsigned long>(esp_get_free_heap_size()),
                     static_cast<unsigned long>(esp_get_minimum_free_heap_size()),
                     static_cast<unsigned long>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
            log_stack_margins();
            for (uint8_t i = 0; i < static_cast<uint8_t>(dsproamp::amp::AmpIndex::kCount); ++i) {
                const auto amp_idx = static_cast<dsproamp::amp::AmpIndex>(i);
                if (g_app.amps.is_present(amp_idx)) {
                    const auto errs = g_app.amps.read_errors(amp_idx);
                    ESP_LOGI(kTag, "[AMP%u FAULT] total=%u (CLKE=%u OCE=%u DCE=%u OTE=%u)",
                             static_cast<unsigned>(i), errs.error_count(),
                             errs.clke ? 1U : 0U, errs.oce ? 1U : 0U,
                             errs.dce ? 1U : 0U, errs.ote ? 1U : 0U);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
