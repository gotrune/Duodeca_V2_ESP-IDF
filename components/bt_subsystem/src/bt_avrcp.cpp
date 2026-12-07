#include "bt_internal.hpp"

#include <atomic>
#include <cmath>
#include "esp_avrc_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::bt {

namespace {
constexpr const char *kTag = "bt_avrcp";

std::atomic<bool> s_avrcp_connected{false};
std::atomic<uint8_t> s_tl{0};
std::atomic<uint8_t> s_abs_volume{127};

// Gain logiciel appliqué au flux A2DP (Q12 : 4096 = 0 dB). Même courbe que l'ancien
// firmware Arduino (ESP32-A2DP, A2DPDefaultVolumeControl) : exponentielle en amplitude,
// donc linéaire en dB (~0,28 dB par pas, ~35 dB de plage, 0 = muet).
constexpr int32_t kGainUnityQ12 = 4096;
std::atomic<int32_t> s_volume_gain_q12{kGainUnityQ12};

int32_t volume_to_gain_q12(uint8_t volume) {
    if (volume >= 127) {
        return kGainUnityQ12;
    }
    constexpr float kBase = 1.4f;
    constexpr float kBits = 12.0f;
    const float zero_ofs = std::pow(kBase, -kBits);
    const float g = (std::pow(kBase, volume * kBits / 127.0f - kBits) - zero_ofs) /
                    (1.0f - zero_ofs);
    return static_cast<int32_t>(g * kGainUnityQ12);
}

void apply_abs_volume(uint8_t volume) {
    s_abs_volume.store(volume);
    s_volume_gain_q12.store(volume_to_gain_q12(volume));
}
esp_avrc_rn_evt_cap_mask_t s_peer_rn_caps{};

uint8_t next_tl() {
    return static_cast<uint8_t>(s_tl.fetch_add(1) & ESP_AVRC_TRANS_LABEL_MAX);
}

void request_metadata() {
    const uint8_t attr_mask =
        ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST | ESP_AVRC_MD_ATTR_ALBUM;
    esp_err_t err = esp_avrc_ct_send_metadata_cmd(next_tl(), attr_mask);
    if (err != ESP_OK) {
        ESP_LOGD(kTag, "send_metadata_cmd: %s", esp_err_to_name(err));
    }
}

void register_notification_if_supported(esp_avrc_rn_event_ids_t event_id, uint32_t event_param) {
    if (esp_avrc_rn_evt_bit_mask_operation(
            ESP_AVRC_BIT_MASK_OP_TEST, &s_peer_rn_caps, event_id)) {
        esp_avrc_ct_send_register_notification_cmd(
            next_tl(), static_cast<uint8_t>(event_id), event_param);
    }
}

void avrc_ct_cb(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param) {
    switch (event) {
        case ESP_AVRC_CT_PROF_STATE_EVT:
            ESP_LOGI(kTag, "AVRCP CT etat=%d", static_cast<int>(param->avrc_ct_init_stat.state));
            break;

        case ESP_AVRC_CT_CONNECTION_STATE_EVT:
            if (param->conn_stat.connected) {
                s_avrcp_connected.store(true);
                ESP_LOGI(kTag, "AVRCP CT connecte : %02X:%02X:%02X:%02X:%02X:%02X",
                         param->conn_stat.remote_bda[0], param->conn_stat.remote_bda[1],
                         param->conn_stat.remote_bda[2], param->conn_stat.remote_bda[3],
                         param->conn_stat.remote_bda[4], param->conn_stat.remote_bda[5]);
                esp_avrc_ct_send_get_rn_capabilities_cmd(next_tl());
                request_metadata();
            } else {
                s_avrcp_connected.store(false);
                s_peer_rn_caps.bits = 0;
                detail::clear_metadata();
                ESP_LOGI(kTag, "AVRCP CT deconnecte");
            }
            break;

        case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
            s_peer_rn_caps = param->get_rn_caps_rsp.evt_set;
            ESP_LOGI(kTag, "AVRCP capabilites pair : count=%u bits=0x%04X",
                     param->get_rn_caps_rsp.cap_count, s_peer_rn_caps.bits);
            register_notification_if_supported(ESP_AVRC_RN_TRACK_CHANGE, 0);
            register_notification_if_supported(ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
            request_metadata();
            break;

        case ESP_AVRC_CT_METADATA_RSP_EVT:
            detail::update_metadata_field(param->meta_rsp.attr_id, param->meta_rsp.attr_text,
                                          param->meta_rsp.attr_length);
            break;

        case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
            if (param->change_ntf.event_id == ESP_AVRC_RN_TRACK_CHANGE) {
                request_metadata();
                register_notification_if_supported(ESP_AVRC_RN_TRACK_CHANGE, 0);
            } else if (param->change_ntf.event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE) {
                const bool playing =
                    (param->change_ntf.event_parameter.playback == ESP_AVRC_PLAYBACK_PLAYING);
                detail::update_playback_state(playing);
                register_notification_if_supported(ESP_AVRC_RN_PLAY_STATUS_CHANGE, 0);
            }
            break;

        case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT:
            ESP_LOGD(kTag, "AVRCP passthrough rsp key=0x%02X state=%u code=%d",
                     param->psth_rsp.key_code, param->psth_rsp.key_state,
                     static_cast<int>(param->psth_rsp.rsp_code));
            break;

        default:
            break;
    }
}

void avrc_tg_cb(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param) {
    switch (event) {
        case ESP_AVRC_TG_PROF_STATE_EVT:
            ESP_LOGI(kTag, "AVRCP TG etat=%d", static_cast<int>(param->avrc_tg_init_stat.state));
            break;

        case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
            apply_abs_volume(param->set_abs_vol.volume & 0x7F);
            ESP_LOGI(kTag, "AVRCP volume absolu pair : %u/127 (gain Q12=%ld)",
                     static_cast<unsigned>(s_abs_volume.load()),
                     static_cast<long>(s_volume_gain_q12.load()));
            break;

        case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
            if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
                esp_avrc_rn_param_t rn_param{};
                rn_param.volume = s_abs_volume.load();
                esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM,
                                        &rn_param);
            }
            break;

        default:
            break;
    }
}
}  // namespace

namespace detail {

esp_err_t avrcp_init() {
#if defined(CONFIG_BT_CLASSIC_ENABLED)
    esp_err_t err = esp_avrc_ct_register_callback(avrc_ct_cb);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_avrc_ct_init();
    if (err != ESP_OK) {
        return err;
    }

    err = esp_avrc_tg_register_callback(avrc_tg_cb);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_avrc_tg_init();
    if (err != ESP_OK) {
        return err;
    }

    esp_avrc_rn_evt_cap_mask_t tg_caps{};
    esp_avrc_rn_evt_bit_mask_operation(
        ESP_AVRC_BIT_MASK_OP_SET, &tg_caps, ESP_AVRC_RN_VOLUME_CHANGE);
    esp_avrc_tg_set_rn_evt_cap(&tg_caps);
    return ESP_OK;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t avrcp_deinit() {
#if defined(CONFIG_BT_CLASSIC_ENABLED)
    s_avrcp_connected.store(false);
    esp_avrc_tg_deinit();
    return esp_avrc_ct_deinit();
#else
    return ESP_OK;
#endif
}

esp_err_t avrcp_send_passthrough(uint8_t key_code) {
    if (!s_avrcp_connected.load()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = esp_avrc_ct_send_passthrough_cmd(
        next_tl(), key_code, ESP_AVRC_PT_CMD_STATE_PRESSED);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    return esp_avrc_ct_send_passthrough_cmd(
        next_tl(), key_code, ESP_AVRC_PT_CMD_STATE_RELEASED);
}

bool avrcp_is_connected() {
    return s_avrcp_connected.load();
}

int32_t avrcp_volume_gain_q12() {
    return s_volume_gain_q12.load(std::memory_order_relaxed);
}

}  // namespace detail

esp_err_t BtSubsystem::avrcp_play_pause() {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t key =
        detail::is_playing_cached() ? ESP_AVRC_PT_CMD_PAUSE : ESP_AVRC_PT_CMD_PLAY;
    return detail::avrcp_send_passthrough(key);
}

esp_err_t BtSubsystem::avrcp_next() {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    return detail::avrcp_send_passthrough(ESP_AVRC_PT_CMD_FORWARD);
}

esp_err_t BtSubsystem::avrcp_prev() {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    return detail::avrcp_send_passthrough(ESP_AVRC_PT_CMD_BACKWARD);
}

bool BtSubsystem::get_metadata(BtMetadata &out_meta) const {
    if (meta_mutex_ == nullptr) {
        out_meta = metadata_;
        return true;
    }
    if (xSemaphoreTake(meta_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        out_meta = metadata_;
        xSemaphoreGive(meta_mutex_);
        return true;
    }
    return false;
}

bool BtSubsystem::consume_metadata_if_dirty(BtMetadata &out_meta) {
    if (meta_mutex_ == nullptr) {
        return false;
    }
    bool changed = false;
    if (xSemaphoreTake(meta_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (metadata_.dirty) {
            out_meta = metadata_;
            metadata_.dirty = false;
            changed = true;
        }
        xSemaphoreGive(meta_mutex_);
    }
    return changed;
}

}  // namespace dsproamp::bt
