#include "bt_internal.hpp"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "esp_a2dp_api.h"
#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "gpio_ctrl.hpp"
#include "sdkconfig.h"

namespace dsproamp::bt {

namespace {
constexpr const char *kTag = "bt_a2dp_sink";
constexpr BaseType_t kI2sAudioCore = 0;
constexpr UBaseType_t kI2sAudioPrio = 19;
constexpr uint32_t kI2sAudioStackBytes = 6144;
constexpr size_t kPrebufferTargetBytes = 8192;  // ~46 ms à 44.1 kHz stéréo 16-bit

// Tampons statiques (tâche unique) pour éviter ~2 Ko d'allocation sur la pile de bt_i2s_audio
uint8_t s_i2s_raw_chunk[1024];
int16_t s_i2s_pcm_frames[512];  // 256 frames stéréo 16-bit = 1024 octets

BtSubsystem *s_active = nullptr;

std::atomic<bool> s_a2dp_connected{false};
std::atomic<bool> s_a2dp_streaming{false};
std::atomic<bool> s_audio_output_enabled{false};
std::atomic<bool> s_i2s_task_stop{false};
std::atomic<bool> s_flush_ringbuf{false};
std::atomic<bool> s_prebuffering{false};
std::atomic<bool> s_stream_active_frames{false};
std::atomic<uint32_t> s_a2dp_sample_rate_hz{CONFIG_DSPROAMP_I2S_SAMPLE_RATE};
std::atomic<uint32_t> s_ringbuf_drops{0};
std::atomic<uint32_t> s_a2dp_rx_packets{0};
std::atomic<uint32_t> s_a2dp_rx_bytes{0};
std::atomic<uint32_t> s_i2s_frames_written{0};
std::atomic<uint32_t> s_ringbuf_underruns{0};
std::atomic<uint32_t> s_ringbuf_peak_bytes{0};
std::atomic<uint32_t> s_i2s_write_errors{0};

SemaphoreHandle_t s_i2s_ctrl_mutex = nullptr;

// Commandes perdues (file pleine) par canal : signalées au client par le répartiteur
std::atomic<uint32_t> s_dropped_cmds[3] = {{0}, {0}, {0}};

void count_dropped(protocol::CommandChannel channel) {
    const size_t i = static_cast<size_t>(channel);
    if (i < 3) {
        s_dropped_cmds[i].fetch_add(1);
    }
}

void update_peak_bytes(size_t used_bytes) {
    const uint32_t u = static_cast<uint32_t>(used_bytes);
    uint32_t cur = s_ringbuf_peak_bytes.load(std::memory_order_relaxed);
    while (u > cur && !s_ringbuf_peak_bytes.compare_exchange_weak(
                          cur, u, std::memory_order_relaxed)) {
    }
}

void start_i2s_safe() {
    if (s_active == nullptr || s_active->audio_manager() == nullptr) {
        return;
    }
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreTake(s_i2s_ctrl_mutex, portMAX_DELAY);
    }
    auto *audio = s_active->audio_manager();
    const uint32_t sr = s_a2dp_sample_rate_hz.load();
    if (audio->i2s_sample_rate_hz() != sr) {
        audio->set_i2s_sample_rate(sr);
    }
    audio->start_i2s();
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreGive(s_i2s_ctrl_mutex);
    }
}

void stop_i2s_safe() {
    if (s_active == nullptr || s_active->audio_manager() == nullptr) {
        return;
    }
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreTake(s_i2s_ctrl_mutex, portMAX_DELAY);
    }
    s_active->audio_manager()->stop_i2s();
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreGive(s_i2s_ctrl_mutex);
    }
}

void set_i2s_sample_rate_safe(uint32_t sr) {
    if (s_active == nullptr || s_active->audio_manager() == nullptr) {
        return;
    }
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreTake(s_i2s_ctrl_mutex, portMAX_DELAY);
    }
    s_active->audio_manager()->set_i2s_sample_rate(sr);
    if (s_i2s_ctrl_mutex != nullptr) {
        xSemaphoreGive(s_i2s_ctrl_mutex);
    }
}

void coex_notify_a2dp(bool streaming) {
#if defined(CONFIG_BT_BLUEDROID_ESP_COEX_VSC)
    if (streaming) {
        esp_bt_dev_coex_status_config(ESP_BT_DEV_COEX_TYPE_BT, ESP_BT_DEV_COEX_OP_CLEAR,
                                      ESP_BT_DEV_COEX_BT_ST_A2DP_PAUSED);
        esp_bt_dev_coex_status_config(ESP_BT_DEV_COEX_TYPE_BT, ESP_BT_DEV_COEX_OP_SET,
                                      ESP_BT_DEV_COEX_BT_ST_A2DP_STREAMING);
    } else {
        esp_bt_dev_coex_status_config(ESP_BT_DEV_COEX_TYPE_BT, ESP_BT_DEV_COEX_OP_CLEAR,
                                      ESP_BT_DEV_COEX_BT_ST_A2DP_STREAMING);
        esp_bt_dev_coex_status_config(ESP_BT_DEV_COEX_TYPE_BT, ESP_BT_DEV_COEX_OP_SET,
                                      ESP_BT_DEV_COEX_BT_ST_A2DP_PAUSED);
    }
#else
    (void)streaming;
#endif
}

void bt_gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param) {
    switch (event) {
        case ESP_BT_GAP_AUTH_CMPL_EVT:
            detail::pairing_request_clear();
            if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS) {
                ESP_LOGI(kTag, "Appairage Classic BT reussi avec '%s' (%02X:%02X:%02X:%02X:%02X:%02X)",
                         reinterpret_cast<const char *>(param->auth_cmpl.device_name),
                         param->auth_cmpl.bda[0], param->auth_cmpl.bda[1], param->auth_cmpl.bda[2],
                         param->auth_cmpl.bda[3], param->auth_cmpl.bda[4], param->auth_cmpl.bda[5]);
            } else {
                ESP_LOGW(kTag, "Echec appairage Classic BT (status=%d)",
                         static_cast<int>(param->auth_cmpl.stat));
            }
            break;

        case ESP_BT_GAP_CFM_REQ_EVT: {
            // Nouvel appairage : possible seulement pendant la fenêtre d'appairage, et confirmé
            // à l'écran de l'ampli (code à 6 chiffres identique à celui de l'appareil)
            if (detail::pairing_is_open()) {
                ESP_LOGI(kTag, "Confirmation SSP (code=%06lu) : en attente de l'ecran",
                         static_cast<unsigned long>(param->cfm_req.num_val));
                detail::pairing_request_post(param->cfm_req.bda, param->cfm_req.num_val);
            } else {
                ESP_LOGI(kTag, "Confirmation SSP (code=%06lu) REFUSEE (fenetre d'appairage fermee)",
                         static_cast<unsigned long>(param->cfm_req.num_val));
                esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, false);
            }
            break;
        }

        case ESP_BT_GAP_PIN_REQ_EVT: {
            if (detail::pairing_is_open()) {
                esp_bt_pin_code_t pin_code = {'0', '0', '0', '0'};
                esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
                ESP_LOGI(kTag, "Requete PIN Legacy -> '0000' (fenetre d'appairage)");
            } else {
                esp_bt_pin_code_t none = {};
                esp_bt_gap_pin_reply(param->pin_req.bda, false, 0, none);
                ESP_LOGW(kTag, "Requete PIN Legacy REFUSEE (fenetre d'appairage fermee)");
            }
            break;
        }

        case ESP_BT_GAP_MODE_CHG_EVT:
            ESP_LOGD(kTag, "GAP mode=%u interval=%.2f ms",
                     static_cast<unsigned>(param->mode_chg.mode),
                     static_cast<double>(param->mode_chg.interval) * 0.625);
            break;

        default:
            break;
    }
}

void a2dp_event_cb(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param) {
    switch (event) {
        case ESP_A2D_PROF_STATE_EVT:
            if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) {
                ESP_LOGI(kTag, "Profil A2DP Sink initialise");
            } else if (param->a2d_prof_stat.init_state == ESP_A2D_DEINIT_SUCCESS) {
                ESP_LOGI(kTag, "Profil A2DP Sink desinitialise");
            }
            break;

        case ESP_A2D_CONNECTION_STATE_EVT: {
            const uint8_t *bda = param->conn_stat.remote_bda;
            if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
                s_a2dp_connected.store(true);
                hal::GpioCtrl::set_asrc_reset(true);
                detail::update_a2dp_connected(true);
                detail::reconnect_remember_peer(bda);
                ESP_LOGI(kTag, "A2DP connecte : %02X:%02X:%02X:%02X:%02X:%02X",
                         bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
            } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
                s_a2dp_connected.store(false);
                s_a2dp_streaming.store(false);
                s_flush_ringbuf.store(true);
                coex_notify_a2dp(false);
                // Garder l'horloge I2S active en silence (auto_clear=true) tant que la source BT
                // est sélectionnée pour éviter le décrochage PLL de l'ASRC ("tac-tac" ~1 Hz).
                if (!s_audio_output_enabled.load()) {
                    stop_i2s_safe();
                }
                detail::update_a2dp_connected(false);
                ESP_LOGI(kTag, "A2DP deconnecte (reason=%d)",
                         static_cast<int>(param->conn_stat.disc_rsn));
            } else {
                ESP_LOGD(kTag, "A2DP conn_state=%d", static_cast<int>(param->conn_stat.state));
            }
            break;
        }

        case ESP_A2D_AUDIO_STATE_EVT:
            if (param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED) {
                s_ringbuf_drops.store(0);
                s_stream_active_frames.store(false);
                coex_notify_a2dp(true);
                s_prebuffering.store(true);
                s_a2dp_streaming.store(true);
                detail::update_playback_state(true);
                if (s_audio_output_enabled.load()) {
                    start_i2s_safe();
                }
                ESP_LOGI(kTag, "Flux audio A2DP DEMARRE (%lu Hz, sortie_bt=%d)",
                         static_cast<unsigned long>(s_a2dp_sample_rate_hz.load()),
                         s_audio_output_enabled.load() ? 1 : 0);
            } else {
                s_a2dp_streaming.store(false);
                s_stream_active_frames.store(false);
                s_flush_ringbuf.store(true);
                coex_notify_a2dp(false);
                detail::update_playback_state(false);
                // Ne couper l'I2S que si la source active n'est plus Bluetooth
                if (!s_audio_output_enabled.load()) {
                    stop_i2s_safe();
                }
                ESP_LOGI(kTag,
                         "Flux audio A2DP SUSPENDU (pkt=%lu, frames=%lu, drops=%lu, underrun=%lu, peak=%lu/%u o, i2s_err=%lu)",
                         static_cast<unsigned long>(s_a2dp_rx_packets.load()),
                         static_cast<unsigned long>(s_i2s_frames_written.load()),
                         static_cast<unsigned long>(s_ringbuf_drops.load()),
                         static_cast<unsigned long>(s_ringbuf_underruns.load()),
                         static_cast<unsigned long>(s_ringbuf_peak_bytes.load()),
                         static_cast<unsigned>(CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE),
                         static_cast<unsigned long>(s_i2s_write_errors.load()));
            }
            break;

        case ESP_A2D_AUDIO_CFG_EVT:
            if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
                const uint8_t sbc0 = param->audio_cfg.mcc.cie.sbc[0];
                uint32_t sr = 44100;
                if (sbc0 & 0x80U) {
                    sr = 16000;
                } else if (sbc0 & 0x40U) {
                    sr = 32000;
                } else if (sbc0 & 0x20U) {
                    sr = 44100;
                } else if (sbc0 & 0x10U) {
                    sr = 48000;
                }
                s_a2dp_sample_rate_hz.store(sr);
                ESP_LOGI(kTag, "Codec SBC negocie : fs=%lu Hz | bitpool=[%u..%u]",
                         static_cast<unsigned long>(sr),
                         param->audio_cfg.mcc.cie.sbc[2],
                         param->audio_cfg.mcc.cie.sbc[3]);
                if (s_audio_output_enabled.load()) {
                    set_i2s_sample_rate_safe(sr);
                }
            }
            break;

        default:
            break;
    }
}

void a2dp_data_cb(const uint8_t *buf, uint32_t len) {
    if (s_active == nullptr || buf == nullptr || len == 0) {
        return;
    }
    if (!s_audio_output_enabled.load() || !s_a2dp_streaming.load()) {
        return;
    }
    RingbufHandle_t rb = s_active->audio_ringbuf();
    if (rb == nullptr) {
        return;
    }

    s_a2dp_rx_packets.fetch_add(1, std::memory_order_relaxed);
    s_a2dp_rx_bytes.fetch_add(len, std::memory_order_relaxed);

    // Ne jamais bloquer la tâche Bluedroid BTC
    if (xRingbufferSend(rb, buf, len, 0) != pdTRUE) {
        const uint32_t drops = s_ringbuf_drops.fetch_add(1) + 1;
        if (drops == 1 || (drops % 100) == 0) {
            ESP_LOGW(kTag, "RingBuffer A2DP sature : %lu paquets perdus (%lu o)",
                     static_cast<unsigned long>(drops), static_cast<unsigned long>(len));
        }
    } else {
        const size_t free_bytes = xRingbufferGetCurFreeSize(rb);
        const size_t used_bytes =
            (CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE > free_bytes)
                ? (CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE - free_bytes)
                : 0;
        update_peak_bytes(used_bytes);
    }
}

void drain_ringbuffer(RingbufHandle_t rb) {
    if (rb == nullptr) {
        return;
    }
    size_t sz = 0;
    while (void *item = xRingbufferReceiveUpTo(rb, &sz, 0, 1024)) {
        vRingbufferReturnItem(rb, item);
    }
}

void i2s_audio_task(void *arg) {
    auto *self = static_cast<BtSubsystem *>(arg);
    RingbufHandle_t rb = self->audio_ringbuf();
    audio::AudioManager *audio = self->audio_manager();

    uint8_t (&raw_chunk)[1024] = s_i2s_raw_chunk;
    int16_t (&pcm_frames)[512] = s_i2s_pcm_frames;
    uint8_t residual[4] = {};
    size_t residual_len = 0;

    ESP_LOGI(kTag, "Tache i2s_audio_task demarree (Core %d, prio %u)",
             xPortGetCoreID(), static_cast<unsigned>(uxTaskPriorityGet(nullptr)));

    while (!s_i2s_task_stop.load()) {
        if (s_flush_ringbuf.exchange(false)) {
            drain_ringbuffer(rb);
            residual_len = 0;
        }

        if (!s_audio_output_enabled.load() || !s_a2dp_streaming.load()) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        // Pré-buffering court (~45-60 ms) pour absorber le jitter BLE/RF initial
        if (s_prebuffering.load()) {
            int wait_steps = 0;
            while (!s_i2s_task_stop.load() && s_audio_output_enabled.load() &&
                   s_a2dp_streaming.load() && wait_steps < 12) {
                const size_t free_bytes = xRingbufferGetCurFreeSize(rb);
                const size_t used_bytes =
                    (CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE > free_bytes)
                        ? (CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE - free_bytes)
                        : 0;
                if (used_bytes >= kPrebufferTargetBytes) {
                    break;
                }
                ++wait_steps;
                vTaskDelay(pdMS_TO_TICKS(5));
            }
            s_prebuffering.store(false);
        }

        size_t item_size = 0;
        const size_t max_read = sizeof(raw_chunk) - residual_len;
        void *item = xRingbufferReceiveUpTo(rb, &item_size, pdMS_TO_TICKS(40), max_read);
        if (item == nullptr) {
            if (s_stream_active_frames.load() && s_audio_output_enabled.load() &&
                s_a2dp_streaming.load()) {
                s_ringbuf_underruns.fetch_add(1, std::memory_order_relaxed);
            }
            continue;
        }

        if (residual_len > 0) {
            std::memcpy(raw_chunk, residual, residual_len);
        }
        std::memcpy(raw_chunk + residual_len, item, item_size);
        vRingbufferReturnItem(rb, item);

        size_t total_bytes = residual_len + item_size;

        // Compléter si l'on vient de franchir la frontière de fin du RingBuffer avec < 4 octets
        if (total_bytes < sizeof(raw_chunk) && total_bytes < 64) {
            size_t wrap_size = 0;
            void *wrap_item = xRingbufferReceiveUpTo(
                rb, &wrap_size, 0, sizeof(raw_chunk) - total_bytes);
            if (wrap_item != nullptr) {
                std::memcpy(raw_chunk + total_bytes, wrap_item, wrap_size);
                vRingbufferReturnItem(rb, wrap_item);
                total_bytes += wrap_size;
            }
        }

        const size_t aligned_bytes = total_bytes & ~size_t(3);
        const size_t tail = total_bytes - aligned_bytes;
        if (tail > 0) {
            std::memcpy(residual, raw_chunk + aligned_bytes, tail);
        }
        residual_len = tail;

        if (aligned_bytes > 0 && s_audio_output_enabled.load() && s_a2dp_streaming.load()) {
            std::memcpy(pcm_frames, raw_chunk, aligned_bytes);
            const size_t frame_count = aligned_bytes / 4;
            const int32_t gain_q12 = detail::avrcp_volume_gain_q12();
            if (gain_q12 < 4096) {
                for (size_t i = 0; i < frame_count * 2; ++i) {
                    pcm_frames[i] = static_cast<int16_t>(
                        (static_cast<int32_t>(pcm_frames[i]) * gain_q12) >> 12);
                }
            }
            esp_err_t werr = audio->write_pcm_16bit_as_32bit(pcm_frames, frame_count, 100);
            if (werr == ESP_OK) {
                s_stream_active_frames.store(true);
                s_i2s_frames_written.fetch_add(static_cast<uint32_t>(frame_count),
                                               std::memory_order_relaxed);
            } else if (werr != ESP_ERR_TIMEOUT &&
                       s_audio_output_enabled.load() && s_a2dp_streaming.load()) {
                s_i2s_write_errors.fetch_add(1, std::memory_order_relaxed);
                ESP_LOGD(kTag, "I2S write interrompu : %s", esp_err_to_name(werr));
            }
        }
    }

    ESP_LOGI(kTag, "Arret propre de i2s_audio_task");
    vTaskDelete(nullptr);
}
}  // namespace

namespace detail {

BtSubsystem *active_instance() {
    return s_active;
}

void set_active_instance(BtSubsystem *instance) {
    s_active = instance;
}

void enqueue_line_too_long(protocol::CommandChannel channel) {
    if (s_active == nullptr || s_active->command_queue() == nullptr) {
        return;
    }
    protocol::CommandMessage msg{};
    msg.source_channel = channel;
    msg.line_too_long = true;
    if (xQueueSend(s_active->command_queue(), &msg, pdMS_TO_TICKS(20)) != pdTRUE) {
        count_dropped(channel);
    }
}

void enqueue_command(protocol::CommandChannel channel, const char *data, size_t len) {
    if (s_active == nullptr || data == nullptr || len == 0) {
        return;
    }
    QueueHandle_t q = s_active->command_queue();
    if (q == nullptr) {
        return;
    }

    auto push_slice = [&](const char *start, size_t slice_len) {
        while (slice_len > 0 && (start[0] == ' ' || start[0] == '\t' || start[0] == '\0')) {
            ++start;
            --slice_len;
        }
        while (slice_len > 0 && (start[slice_len - 1] == ' ' || start[slice_len - 1] == '\t' ||
                                 start[slice_len - 1] == '\0')) {
            --slice_len;
        }
        if (slice_len == 0) {
            return;
        }

        protocol::CommandMessage msg{};
        msg.source_channel = channel;
        const size_t copy_len = std::min(slice_len, sizeof(msg.payload) - 1);
        if (slice_len >= sizeof(msg.payload)) {
            ESP_LOGW(kTag, "Commande tronquee (%u -> %u o)",
                     static_cast<unsigned>(slice_len), static_cast<unsigned>(copy_len));
        }
        std::memcpy(msg.payload, start, copy_len);
        msg.payload[copy_len] = '\0';

        // Petite attente : absorbe une rafale sans bloquer la pile Bluetooth
        if (xQueueSend(q, &msg, pdMS_TO_TICKS(20)) != pdTRUE) {
            count_dropped(channel);
            ESP_LOGW(kTag, "File de commandes pleine : message '%s' ignore (erreur renvoyee au client)",
                     msg.payload);
        }
    };

    bool has_newline = false;
    size_t line_start = 0;
    for (size_t i = 0; i < len; ++i) {
        if (data[i] == '\n' || data[i] == '\r') {
            has_newline = true;
            if (i > line_start) {
                push_slice(data + line_start, i - line_start);
            }
            line_start = i + 1;
        }
    }
    if (has_newline) {
        if (len > line_start) {
            push_slice(data + line_start, len - line_start);
        }
    } else {
        push_slice(data, len);
    }
}

void update_a2dp_connected(bool connected) {
    if (s_active == nullptr || s_active->meta_mutex() == nullptr) {
        return;
    }
    if (xSemaphoreTake(s_active->meta_mutex(), pdMS_TO_TICKS(20)) == pdTRUE) {
        auto &meta = s_active->metadata_storage();
        if (meta.connected != connected) {
            meta.connected = connected;
            if (!connected) {
                meta.playing = false;
                meta.title[0] = '\0';
                meta.artist[0] = '\0';
                meta.album[0] = '\0';
            }
            meta.dirty = true;
        }
        xSemaphoreGive(s_active->meta_mutex());
    }
}

void update_playback_state(bool playing) {
    if (s_active == nullptr || s_active->meta_mutex() == nullptr) {
        return;
    }
    if (xSemaphoreTake(s_active->meta_mutex(), pdMS_TO_TICKS(20)) == pdTRUE) {
        auto &meta = s_active->metadata_storage();
        if (meta.playing != playing) {
            meta.playing = playing;
            meta.dirty = true;
        }
        xSemaphoreGive(s_active->meta_mutex());
    }
}

void update_metadata_field(uint8_t attr_id, const uint8_t *text, int len) {
    if (s_active == nullptr || s_active->meta_mutex() == nullptr || text == nullptr || len <= 0) {
        return;
    }
    if (xSemaphoreTake(s_active->meta_mutex(), pdMS_TO_TICKS(20)) == pdTRUE) {
        auto &meta = s_active->metadata_storage();
        char *dst = nullptr;
        size_t cap = 0;
        if (attr_id == 0x01) {
            dst = meta.title;
            cap = sizeof(meta.title);
        } else if (attr_id == 0x02) {
            dst = meta.artist;
            cap = sizeof(meta.artist);
        } else if (attr_id == 0x04) {
            dst = meta.album;
            cap = sizeof(meta.album);
        }
        if (dst != nullptr && cap > 1) {
            const size_t n = std::min(static_cast<size_t>(len), cap - 1);
            char tmp[128] = {};
            std::memcpy(tmp, text, n);
            tmp[n] = '\0';
            if (std::strcmp(dst, tmp) != 0) {
                std::memcpy(dst, tmp, n + 1);
                meta.dirty = true;
            }
        }
        xSemaphoreGive(s_active->meta_mutex());
    }
}

void clear_metadata() {
    if (s_active == nullptr || s_active->meta_mutex() == nullptr) {
        return;
    }
    if (xSemaphoreTake(s_active->meta_mutex(), pdMS_TO_TICKS(20)) == pdTRUE) {
        auto &meta = s_active->metadata_storage();
        meta.title[0] = '\0';
        meta.artist[0] = '\0';
        meta.album[0] = '\0';
        meta.playing = false;
        meta.dirty = true;
        xSemaphoreGive(s_active->meta_mutex());
    }
}

bool is_playing_cached() {
    bool playing = false;
    if (s_active != nullptr && s_active->meta_mutex() != nullptr) {
        if (xSemaphoreTake(s_active->meta_mutex(), pdMS_TO_TICKS(20)) == pdTRUE) {
            playing = s_active->metadata_storage().playing;
            xSemaphoreGive(s_active->meta_mutex());
        }
    }
    return playing;
}

}  // namespace detail

esp_err_t BtSubsystem::init(const char *device_name, QueueHandle_t command_queue,
                            audio::AudioManager *audio) {
#if !defined(CONFIG_BT_ENABLED)
    (void)device_name;
    (void)command_queue;
    (void)audio;
    ESP_LOGW(kTag, "Bluetooth desactive dans sdkconfig");
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (initialized_) {
        return ESP_OK;
    }
    if (audio == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    command_queue_ = command_queue;
    audio_ = audio;

    const char *effective_name =
        (device_name != nullptr && device_name[0] != '\0') ? device_name
                                                           : CONFIG_DSPROAMP_BT_DEFAULT_NAME;
    std::snprintf(device_name_, sizeof(device_name_), "%s", effective_name);

    if (meta_mutex_ == nullptr) {
        meta_mutex_ = xSemaphoreCreateMutex();
        if (meta_mutex_ == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_i2s_ctrl_mutex == nullptr) {
        s_i2s_ctrl_mutex = xSemaphoreCreateMutex();
        if (s_i2s_ctrl_mutex == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    s_a2dp_connected.store(false);
    s_a2dp_streaming.store(false);
    s_audio_output_enabled.store(false);
    s_i2s_task_stop.store(false);
    s_flush_ringbuf.store(false);
    s_prebuffering.store(false);
    s_stream_active_frames.store(false);
    s_a2dp_sample_rate_hz.store(CONFIG_DSPROAMP_I2S_SAMPLE_RATE);
    reset_audio_stats();
    detail::set_active_instance(this);

    const size_t heap_before = esp_get_free_heap_size();
    ESP_LOGI(kTag, "Demarrage BTDM '%s' (Heap libre avant BT : %u o)",
             device_name_, static_cast<unsigned>(heap_before));

    // Contrôleur BTDM : ne jamais appeler esp_bt_controller_mem_release() en Dual Mode
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_bt_controller_init(&bt_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_bt_controller_init echoue : %s", esp_err_to_name(err));
        return err;
    }

    err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_bt_controller_enable(BTDM) echoue : %s", esp_err_to_name(err));
        return err;
    }

    esp_bluedroid_config_t bluedroid_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    err = esp_bluedroid_init_with_cfg(&bluedroid_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_bluedroid_init_with_cfg echoue : %s", esp_err_to_name(err));
        return err;
    }

    err = esp_bluedroid_enable();
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_bluedroid_enable echoue : %s", esp_err_to_name(err));
        return err;
    }

    // Classic GAP : nom, securite SSP avec echange de code + fallback PIN legacy
    ESP_ERROR_CHECK(esp_bt_gap_register_callback(bt_gap_cb));
    ESP_ERROR_CHECK(esp_bt_gap_set_device_name(device_name_));

    esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
    esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(iocap));

    esp_bt_pin_code_t default_pin = {'0', '0', '0', '0'};
    esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_VARIABLE, 0, default_pin);

    // AVRCP doit impérativement être initialisé AVANT A2DP Sink
    err = detail::avrcp_init();
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec avrcp_init : %s", esp_err_to_name(err));
        return err;
    }

    err = esp_a2d_register_callback(a2dp_event_cb);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_a2d_sink_register_data_callback(a2dp_data_cb);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_a2d_sink_init();
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "esp_a2d_sink_init echoue : %s", esp_err_to_name(err));
        return err;
    }

    // Classic BT SPP
    err = detail::spp_init();
    if (err != ESP_OK && err != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(kTag, "spp_init avertissement : %s", esp_err_to_name(err));
    }

    // Class of Device (Audio/Video Loudspeaker + Rendering) après initialisation des profils
    esp_bt_cod_t cod = {};
    cod.major = ESP_BT_COD_MAJOR_DEV_AV;
    cod.minor = 0x05;  // Loudspeaker
    cod.service = ESP_BT_COD_SRVC_RENDERING | ESP_BT_COD_SRVC_AUDIO;
    esp_bt_gap_set_cod(cod, ESP_BT_SET_COD_ALL);
    // Découvrable seulement pendant la fenêtre d'appairage (ouverte au démarrage)
    detail::pairing_open(kBootPairingSeconds);
    // Reconnexion au dernier appareil A2DP (comme l'ancien firmware Arduino)
    detail::reconnect_start();

    // BLE GATT Server Nordic UART Service
    err = detail::ble_nus_init(device_name_);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "Echec ble_nus_init : %s", esp_err_to_name(err));
        return err;
    }

    // RingBuffer audio 32 Ko en SRAM interne
    audio_ringbuf_ = xRingbufferCreate(CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    if (audio_ringbuf_ == nullptr) {
        ESP_LOGE(kTag, "Echec allocation RingBuffer audio (%u o)",
                 static_cast<unsigned>(CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE));
        return ESP_ERR_NO_MEM;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        i2s_audio_task, "bt_i2s_audio", kI2sAudioStackBytes, this,
        kI2sAudioPrio, &i2s_task_handle_, kI2sAudioCore);
    if (ok != pdPASS) {
        ESP_LOGE(kTag, "Echec creation tache bt_i2s_audio");
        return ESP_ERR_NO_MEM;
    }

    initialized_ = true;

    char mac_str[18] = {};
    get_device_mac(mac_str);
    const size_t heap_after = esp_get_free_heap_size();
    const size_t min_heap = esp_get_minimum_free_heap_size();
    const size_t largest = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    ESP_LOGI(kTag,
             "BTDM pret | MAC=%s | RingBuf=%u o | Conso=%d o | Free=%u o | Min=%u o | Largest=%u o",
             mac_str, static_cast<unsigned>(CONFIG_DSPROAMP_BT_AUDIO_RINGBUF_SIZE),
             static_cast<int>(heap_before) - static_cast<int>(heap_after),
             static_cast<unsigned>(heap_after), static_cast<unsigned>(min_heap),
             static_cast<unsigned>(largest));

    return ESP_OK;
#endif
}

esp_err_t BtSubsystem::deinit() {
    if (!initialized_) {
        if (audio_ringbuf_ != nullptr) {
            vRingbufferDelete(audio_ringbuf_);
            audio_ringbuf_ = nullptr;
        }
        if (meta_mutex_ != nullptr) {
            vSemaphoreDelete(meta_mutex_);
            meta_mutex_ = nullptr;
        }
        return ESP_OK;
    }

#if defined(CONFIG_BT_ENABLED)
    s_audio_output_enabled.store(false);
    s_a2dp_streaming.store(false);
    s_i2s_task_stop.store(true);
    detail::reconnect_stop();
    detail::pairing_request_clear();
    vTaskDelay(pdMS_TO_TICKS(100));
    i2s_task_handle_ = nullptr;

    stop_i2s_safe();

    detail::spp_deinit();
    detail::ble_nus_deinit();
    detail::avrcp_deinit();
    esp_a2d_sink_deinit();

    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) {
        esp_bluedroid_disable();
    }
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED) {
        esp_bluedroid_deinit();
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) {
        esp_bt_controller_disable();
    }
    if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED) {
        esp_bt_controller_deinit();
    }
#endif

    if (audio_ringbuf_ != nullptr) {
        vRingbufferDelete(audio_ringbuf_);
        audio_ringbuf_ = nullptr;
    }
    if (meta_mutex_ != nullptr) {
        vSemaphoreDelete(meta_mutex_);
        meta_mutex_ = nullptr;
    }
    if (s_i2s_ctrl_mutex != nullptr) {
        vSemaphoreDelete(s_i2s_ctrl_mutex);
        s_i2s_ctrl_mutex = nullptr;
    }

    detail::set_active_instance(nullptr);
    initialized_ = false;
    return ESP_OK;
}

uint32_t BtSubsystem::take_dropped_commands(uint8_t channel) {
    return (channel < 3) ? s_dropped_cmds[channel].exchange(0) : 0U;
}

void BtSubsystem::open_pairing_window(uint32_t seconds) {
    if (initialized_) {
        detail::pairing_open(seconds);
    }
}

void BtSubsystem::close_pairing_window() {
    if (initialized_) {
        detail::pairing_close();
    }
}

bool BtSubsystem::is_pairing_open() const {
    return detail::pairing_is_open();
}

uint32_t BtSubsystem::pairing_seconds_left() const {
    return detail::pairing_seconds_left();
}

bool BtSubsystem::pairing_request(uint32_t &out_code) const {
    return detail::pairing_request_pending(out_code);
}

void BtSubsystem::answer_pairing_request(bool accept) {
    detail::pairing_request_answer(accept);
}

esp_err_t BtSubsystem::restart_with_name(const char *new_name) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (new_name == nullptr || new_name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    std::snprintf(device_name_, sizeof(device_name_), "%s", new_name);
#if defined(CONFIG_BT_ENABLED)
    esp_err_t err1 = esp_bt_gap_set_device_name(device_name_);
    esp_err_t err2 = detail::ble_nus_update_name(device_name_);
    ESP_LOGI(kTag, "Nom Bluetooth mis a jour : '%s'", device_name_);
    return (err1 != ESP_OK) ? err1 : err2;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

void BtSubsystem::set_audio_output_enabled(bool enabled) {
    const bool prev = s_audio_output_enabled.exchange(enabled);
    if (prev == enabled) {
        return;
    }
    if (enabled) {
        s_prebuffering.store(true);
        // Démarrer l'horloge I2S immédiatement (silence auto_clear) pour verrouiller l'ASRC
        start_i2s_safe();
        ESP_LOGI(kTag, "Sortie I2S Bluetooth activee (streaming=%d)",
                 s_a2dp_streaming.load() ? 1 : 0);
    } else {
        s_flush_ringbuf.store(true);
        stop_i2s_safe();
        ESP_LOGI(kTag, "Sortie I2S Bluetooth coupee (source non-BT)");
    }
}

bool BtSubsystem::is_audio_output_enabled() const {
    return s_audio_output_enabled.load();
}

bool BtSubsystem::is_a2dp_connected() const {
    return s_a2dp_connected.load();
}

bool BtSubsystem::is_a2dp_streaming() const {
    return s_a2dp_streaming.load();
}

bool BtSubsystem::is_ble_connected() const {
    return detail::ble_nus_is_connected();
}

bool BtSubsystem::is_spp_connected() const {
    return detail::spp_is_connected();
}

bool BtSubsystem::get_device_mac(char out_str[18]) const {
    if (out_str == nullptr) {
        return false;
    }
#if defined(CONFIG_BT_ENABLED)
    const uint8_t *bda = esp_bt_dev_get_address();
    if (bda == nullptr) {
        std::snprintf(out_str, 18, "00:00:00:00:00:00");
        return false;
    }
    std::snprintf(out_str, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
                  bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
    return true;
#else
    std::snprintf(out_str, 18, "00:00:00:00:00:00");
    return false;
#endif
}

BtAudioStats BtSubsystem::get_audio_stats() const {
    BtAudioStats s{};
    s.rx_packets = s_a2dp_rx_packets.load(std::memory_order_relaxed);
    s.rx_bytes = s_a2dp_rx_bytes.load(std::memory_order_relaxed);
    s.i2s_frames = s_i2s_frames_written.load(std::memory_order_relaxed);
    s.ringbuf_drops = s_ringbuf_drops.load(std::memory_order_relaxed);
    s.ringbuf_underruns = s_ringbuf_underruns.load(std::memory_order_relaxed);
    s.ringbuf_peak_bytes = s_ringbuf_peak_bytes.load(std::memory_order_relaxed);
    s.i2s_write_errors = s_i2s_write_errors.load(std::memory_order_relaxed);
    s.sample_rate_hz = s_a2dp_sample_rate_hz.load(std::memory_order_relaxed);
    return s;
}

void BtSubsystem::reset_audio_stats() {
    s_a2dp_rx_packets.store(0, std::memory_order_relaxed);
    s_a2dp_rx_bytes.store(0, std::memory_order_relaxed);
    s_i2s_frames_written.store(0, std::memory_order_relaxed);
    s_ringbuf_drops.store(0, std::memory_order_relaxed);
    s_ringbuf_underruns.store(0, std::memory_order_relaxed);
    s_ringbuf_peak_bytes.store(0, std::memory_order_relaxed);
    s_i2s_write_errors.store(0, std::memory_order_relaxed);
}

}  // namespace dsproamp::bt
