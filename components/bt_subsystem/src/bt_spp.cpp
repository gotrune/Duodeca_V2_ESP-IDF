#include "bt_internal.hpp"

#include <algorithm>
#include <atomic>
#include "esp_log.h"
#include "esp_spp_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::bt {

#if defined(CONFIG_DSPROAMP_BT_ENABLE_SPP) && defined(CONFIG_BT_SPP_ENABLED)
namespace {
constexpr const char *kTag = "bt_spp";
constexpr const char *kSppServerName = "DUODECA_SPP";

std::atomic<bool> s_spp_connected{false};
std::atomic<bool> s_spp_congested{false};
std::atomic<uint32_t> s_spp_handle{0};

char s_rx_line[124] = {};
size_t s_rx_len = 0;

void flush_rx_line() {
    if (s_rx_len > 0) {
        s_rx_line[s_rx_len] = '\0';
        detail::enqueue_command(protocol::CommandChannel::BtSpp, s_rx_line, s_rx_len);
        s_rx_len = 0;
    }
}

void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param) {
    switch (event) {
        case ESP_SPP_INIT_EVT:
            if (param->init.status == ESP_SPP_SUCCESS) {
                esp_err_t err = esp_spp_start_srv(
                    ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, kSppServerName);
                if (err != ESP_OK) {
                    ESP_LOGE(kTag, "esp_spp_start_srv echoue : %s", esp_err_to_name(err));
                }
            } else {
                ESP_LOGE(kTag, "Echec init SPP (status=%d)", static_cast<int>(param->init.status));
            }
            break;

        case ESP_SPP_START_EVT:
            if (param->start.status == ESP_SPP_SUCCESS) {
                ESP_LOGI(kTag, "Serveur Classic BT SPP '%s' en ecoute (SCN=%u)",
                         kSppServerName, param->start.scn);
            }
            break;

        case ESP_SPP_SRV_OPEN_EVT:
            if (param->srv_open.status == ESP_SPP_SUCCESS) {
                s_spp_handle.store(param->srv_open.handle);
                s_spp_connected.store(true);
                s_spp_congested.store(false);
                s_rx_len = 0;
                ESP_LOGI(kTag, "Client SPP connecte (handle=%lu, %02X:%02X:%02X:%02X:%02X:%02X)",
                         static_cast<unsigned long>(param->srv_open.handle),
                         param->srv_open.rem_bda[0], param->srv_open.rem_bda[1],
                         param->srv_open.rem_bda[2], param->srv_open.rem_bda[3],
                         param->srv_open.rem_bda[4], param->srv_open.rem_bda[5]);
            }
            break;

        case ESP_SPP_CLOSE_EVT:
            if (param->close.handle == s_spp_handle.load()) {
                s_spp_connected.store(false);
                s_spp_handle.store(0);
                s_spp_congested.store(false);
                s_rx_len = 0;
                ESP_LOGI(kTag, "Client SPP deconnecte");
            }
            break;

        case ESP_SPP_DATA_IND_EVT:
            if (param->data_ind.data != nullptr && param->data_ind.len > 0) {
                for (uint16_t i = 0; i < param->data_ind.len; ++i) {
                    const char ch = static_cast<char>(param->data_ind.data[i]);
                    if (ch == '\n' || ch == '\r') {
                        flush_rx_line();
                    } else if (ch != '\0') {
                        s_rx_line[s_rx_len++] = ch;
                        if (s_rx_len >= sizeof(s_rx_line) - 1) {
                            flush_rx_line();
                        }
                    }
                }
            }
            break;

        case ESP_SPP_WRITE_EVT:
            if (param->write.handle == s_spp_handle.load()) {
                s_spp_congested.store(param->write.cong);
            }
            break;

        case ESP_SPP_CONG_EVT:
            if (param->cong.handle == s_spp_handle.load()) {
                s_spp_congested.store(param->cong.cong);
            }
            break;

        default:
            break;
    }
}
}  // namespace
#endif  // CONFIG_DSPROAMP_BT_ENABLE_SPP && CONFIG_BT_SPP_ENABLED

namespace detail {

esp_err_t spp_init() {
#if defined(CONFIG_DSPROAMP_BT_ENABLE_SPP) && defined(CONFIG_BT_SPP_ENABLED)
    s_spp_connected.store(false);
    s_spp_congested.store(false);
    s_spp_handle.store(0);
    s_rx_len = 0;

    esp_err_t err = esp_spp_register_callback(spp_cb);
    if (err != ESP_OK) {
        return err;
    }

    esp_spp_cfg_t spp_cfg{};
    spp_cfg.mode = ESP_SPP_MODE_CB;
    spp_cfg.enable_l2cap_ertm = true;
    spp_cfg.tx_buffer_size = 0;
    return esp_spp_enhanced_init(&spp_cfg);
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t spp_deinit() {
#if defined(CONFIG_DSPROAMP_BT_ENABLE_SPP) && defined(CONFIG_BT_SPP_ENABLED)
    s_spp_connected.store(false);
    s_spp_handle.store(0);
    s_spp_congested.store(false);
    return esp_spp_deinit();
#else
    return ESP_OK;
#endif
}

esp_err_t spp_send(const uint8_t *data, size_t len) {
#if defined(CONFIG_DSPROAMP_BT_ENABLE_SPP) && defined(CONFIG_BT_SPP_ENABLED)
    if (data == nullptr || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t offset = 0;
    while (offset < len) {
        int wait_ms = 0;
        while (s_spp_congested.load() && s_spp_connected.load() && wait_ms < 150) {
            vTaskDelay(pdMS_TO_TICKS(10));
            wait_ms += 10;
        }
        const uint32_t handle = s_spp_handle.load();
        if (!s_spp_connected.load() || handle == 0) {
            return ESP_ERR_INVALID_STATE;
        }
        if (s_spp_congested.load()) {
            return ESP_ERR_TIMEOUT;
        }
        const size_t chunk = std::min<size_t>(240, len - offset);
        esp_err_t err = esp_spp_write(handle, static_cast<int>(chunk),
                                      const_cast<uint8_t *>(data + offset));
        if (err != ESP_OK) {
            return err;
        }
        offset += chunk;
        if (offset < len) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return ESP_OK;
#else
    (void)data;
    (void)len;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

bool spp_is_connected() {
#if defined(CONFIG_DSPROAMP_BT_ENABLE_SPP) && defined(CONFIG_BT_SPP_ENABLED)
    return s_spp_connected.load();
#else
    return false;
#endif
}

}  // namespace detail

esp_err_t BtSubsystem::send_spp(const uint8_t *data, size_t len) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    return detail::spp_send(data, len);
}

}  // namespace dsproamp::bt
