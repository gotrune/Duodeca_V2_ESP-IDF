#include "bt_internal.hpp"

#include <algorithm>
#include <atomic>
#include <cstring>
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gatt_defs.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::bt {

#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
namespace {
constexpr const char *kTag = "ble_nus";
constexpr uint16_t kNusAppId = 0;
constexpr uint8_t kNusSvcInstId = 0;

enum NusAttrIdx : size_t {
    IDX_SVC = 0,
    IDX_CHAR_RX_DECL,
    IDX_CHAR_RX_VAL,
    IDX_CHAR_TX_DECL,
    IDX_CHAR_TX_VAL,
    IDX_CHAR_TX_CCCD,
    IDX_NB
};

// UUIDs Nordic UART Service en ordre little-endian (requis par Bluedroid GATTS/ADV)
// Base : 6E40xxxx-B5A3-F393-E0A9-E50E24DCCA9E
const uint8_t kNusServiceUuid128[16] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x01, 0x00, 0x40, 0x6E,
};
const uint8_t kNusRxUuid128[16] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x02, 0x00, 0x40, 0x6E,
};
const uint8_t kNusTxUuid128[16] = {
    0x9E, 0xCA, 0xDC, 0x24, 0x0E, 0xE5, 0xA9, 0xE0,
    0x93, 0xF3, 0xA3, 0xB5, 0x03, 0x00, 0x40, 0x6E,
};

const uint16_t kPriSvcUuid = ESP_GATT_UUID_PRI_SERVICE;
const uint16_t kCharDeclUuid = ESP_GATT_UUID_CHAR_DECLARE;
const uint16_t kCccdUuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;

const uint8_t kPropRx = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
const uint8_t kPropTx = ESP_GATT_CHAR_PROP_BIT_NOTIFY;

uint8_t s_rx_dummy_val[1] = {0};
uint8_t s_tx_dummy_val[1] = {0};
uint8_t s_tx_cccd_val[2] = {0x00, 0x00};

const esp_gatts_attr_db_t s_nus_attr_db[IDX_NB] = {
    // [0] Service Primaire NUS (IDX_SVC)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16,
         const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(&kPriSvcUuid)),
         ESP_GATT_PERM_READ,
         sizeof(kNusServiceUuid128),
         sizeof(kNusServiceUuid128),
         const_cast<uint8_t *>(kNusServiceUuid128)},
    },
    // [1] Déclaration Caractéristique RX (IDX_CHAR_RX_DECL)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16,
         const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(&kCharDeclUuid)),
         ESP_GATT_PERM_READ,
         sizeof(uint8_t),
         sizeof(uint8_t),
         const_cast<uint8_t *>(&kPropRx)},
    },
    // [2] Valeur Caractéristique RX (IDX_CHAR_RX_VAL)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128,
         const_cast<uint8_t *>(kNusRxUuid128),
         ESP_GATT_PERM_WRITE_ENCRYPTED,  // commandes : lien chiffré (appareil appairé) exigé
         256,
         sizeof(s_rx_dummy_val),
         s_rx_dummy_val},
    },
    // [3] Déclaration Caractéristique TX (IDX_CHAR_TX_DECL)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16,
         const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(&kCharDeclUuid)),
         ESP_GATT_PERM_READ,
         sizeof(uint8_t),
         sizeof(uint8_t),
         const_cast<uint8_t *>(&kPropTx)},
    },
    // [4] Valeur Caractéristique TX (IDX_CHAR_TX_VAL)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128,
         const_cast<uint8_t *>(kNusTxUuid128),
         ESP_GATT_PERM_READ,
         256,
         sizeof(s_tx_dummy_val),
         s_tx_dummy_val},
    },
    // [5] Descripteur CCCD 0x2902 (IDX_CHAR_TX_CCCD)
    {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16,
         const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(&kCccdUuid)),
         ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE_ENCRYPTED,
         sizeof(s_tx_cccd_val),
         sizeof(s_tx_cccd_val),
         s_tx_cccd_val},
    },
};

esp_gatt_if_t s_gatts_if = ESP_GATT_IF_NONE;
uint16_t s_handles[IDX_NB] = {};
uint16_t s_conn_id = 0;

std::atomic<bool> s_ble_connected{false};
std::atomic<bool> s_ble_notify_enabled{false};
std::atomic<bool> s_ble_congested{false};
std::atomic<bool> s_advertising{false};
std::atomic<bool> s_deiniting{false};
std::atomic<uint16_t> s_ble_mtu{23};
std::atomic<uint8_t> s_adv_cfg_mask{0};

SemaphoreHandle_t s_ble_tx_mutex = nullptr;
char s_ble_name[32] = CONFIG_DSPROAMP_BT_DEFAULT_NAME;

// Réassemblage des lignes reçues (ligne trop longue ignorée puis signalée, jamais exécutée)
protocol::LineAssembler s_ble_rx{};

esp_ble_adv_params_t s_adv_params = []() {
    esp_ble_adv_params_t p{};
    // Intervalles détendus (640 ms .. 1280 ms) pour préserver 100% du budget RF A2DP
    p.adv_int_min = 0x0400;
    p.adv_int_max = 0x0800;
    p.adv_type = ADV_TYPE_IND;
    p.own_addr_type = BLE_ADDR_TYPE_PUBLIC;
    p.channel_map = ADV_CHNL_ALL;
    p.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
    return p;
}();

esp_ble_adv_data_t s_adv_data = []() {
    esp_ble_adv_data_t d{};
    d.set_scan_rsp = false;
    d.include_name = false;
    d.include_txpower = false;
    d.min_interval = 0x0028;  // 50 ms (unités de 1.25 ms)
    d.max_interval = 0x0040;  // 80 ms
    d.appearance = 0;
    d.service_uuid_len = sizeof(kNusServiceUuid128);
    d.p_service_uuid = const_cast<uint8_t *>(kNusServiceUuid128);
    d.flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT);
    return d;
}();

esp_ble_adv_data_t s_scan_rsp_data = []() {
    esp_ble_adv_data_t d{};
    d.set_scan_rsp = true;
    d.include_name = true;
    return d;
}();

void configure_adv_payloads() {
    s_adv_cfg_mask.store(0);
    esp_ble_gap_config_adv_data(&s_adv_data);
    esp_ble_gap_config_adv_data(&s_scan_rsp_data);
}

void start_adv_if_idle() {
    if (!s_deiniting.load() && !s_ble_connected.load() && !s_advertising.load()) {
        esp_err_t err = esp_ble_gap_start_advertising(&s_adv_params);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "esp_ble_gap_start_advertising : %s", esp_err_to_name(err));
        }
    }
}

void gap_ble_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
        case ESP_GAP_BLE_SEC_REQ_EVT: {
            // Demande d'appairage BLE : acceptée seulement pendant la fenêtre d'appairage
            const bool accept = detail::pairing_is_open();
            esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, accept);
            ESP_LOGI(kTag, "Demande d'appairage BLE %s",
                     accept ? "acceptee (fenetre d'appairage)" : "REFUSEE (fenetre d'appairage fermee)");
            break;
        }

        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            if (param->ble_security.auth_cmpl.success) {
                ESP_LOGI(kTag, "Lien BLE chiffre (appareil appaire)");
            } else {
                ESP_LOGW(kTag, "Echec appairage / chiffrement BLE (reason=0x%x)",
                         static_cast<unsigned>(param->ble_security.auth_cmpl.fail_reason));
            }
            break;

        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT: {
            const uint8_t mask = s_adv_cfg_mask.fetch_or(0x01) | 0x01;
            if ((mask & 0x03U) == 0x03U) {
                start_adv_if_idle();
            }
            break;
        }

        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT: {
            const uint8_t mask = s_adv_cfg_mask.fetch_or(0x02) | 0x02;
            if ((mask & 0x03U) == 0x03U) {
                start_adv_if_idle();
            }
            break;
        }

        case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
            if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
                s_advertising.store(true);
                ESP_LOGI(kTag, "Advertising BLE NUS actif (640-1280 ms, nom='%s')", s_ble_name);
            } else {
                s_advertising.store(false);
                ESP_LOGE(kTag, "Echec demarrage advertising BLE (status=%d)",
                         static_cast<int>(param->adv_start_cmpl.status));
            }
            break;

        case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
            s_advertising.store(false);
            break;

        case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
            ESP_LOGI(kTag,
                     "Params connexion BLE maj (status=%d, int=%.2f ms, latency=%u, tout=%u ms)",
                     static_cast<int>(param->update_conn_params.status),
                     static_cast<double>(param->update_conn_params.conn_int) * 1.25,
                     param->update_conn_params.latency,
                     static_cast<unsigned>(param->update_conn_params.timeout) * 10U);
            break;

        default:
            break;
    }
}

void gatts_cb(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
              esp_ble_gatts_cb_param_t *param) {
    if (event == ESP_GATTS_REG_EVT) {
        if (param->reg.status != ESP_GATT_OK) {
            ESP_LOGE(kTag, "Echec enregistrement app GATTS (status=%d)",
                     static_cast<int>(param->reg.status));
            return;
        }
        s_gatts_if = gatts_if;
        esp_ble_gap_set_device_name(s_ble_name);
        configure_adv_payloads();

        esp_err_t tab_err = esp_ble_gatts_create_attr_tab(
            s_nus_attr_db, gatts_if, IDX_NB, kNusSvcInstId);
        if (tab_err != ESP_OK) {
            ESP_LOGE(kTag, "esp_ble_gatts_create_attr_tab echoue : %s", esp_err_to_name(tab_err));
        }
        return;
    }

    if (gatts_if != ESP_GATT_IF_NONE && gatts_if != s_gatts_if) {
        return;
    }

    switch (event) {
        case ESP_GATTS_CREAT_ATTR_TAB_EVT:
            if (param->add_attr_tab.status != ESP_GATT_OK) {
                ESP_LOGE(kTag, "Echec creation table attributs NUS (0x%x)",
                         param->add_attr_tab.status);
            } else if (param->add_attr_tab.num_handle != IDX_NB) {
                ESP_LOGE(kTag, "Nombre de handles NUS inattendu : %u != %u",
                         param->add_attr_tab.num_handle, static_cast<unsigned>(IDX_NB));
            } else {
                std::memcpy(s_handles, param->add_attr_tab.handles, sizeof(s_handles));
                esp_ble_gatts_start_service(s_handles[IDX_SVC]);
            }
            break;

        case ESP_GATTS_START_EVT:
            if (param->start.status == ESP_GATT_OK) {
                ESP_LOGI(kTag, "Service GATT Nordic UART demarre (handle=%u)",
                         param->start.service_handle);
            }
            break;

        case ESP_GATTS_CONNECT_EVT: {
            s_conn_id = param->connect.conn_id;
            s_ble_connected.store(true);
            s_advertising.store(false);
            s_ble_notify_enabled.store(false);
            s_ble_congested.store(false);
            s_ble_mtu.store(23);
            s_ble_rx.reset();

            // Intervalle 50-80 ms + slave latency 4 pour zero perturbation audio A2DP
            esp_ble_conn_update_params_t conn_params{};
            std::memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
            conn_params.min_int = 40;   // 50 ms
            conn_params.max_int = 64;   // 80 ms
            conn_params.latency = 4;
            conn_params.timeout = 400;  // 4000 ms
            esp_ble_gap_update_conn_params(&conn_params);

            ESP_LOGI(kTag, "Client BLE connecte (conn_id=%u, %02X:%02X:%02X:%02X:%02X:%02X)",
                     s_conn_id, param->connect.remote_bda[0], param->connect.remote_bda[1],
                     param->connect.remote_bda[2], param->connect.remote_bda[3],
                     param->connect.remote_bda[4], param->connect.remote_bda[5]);
            break;
        }

        case ESP_GATTS_DISCONNECT_EVT:
            s_ble_connected.store(false);
            s_ble_notify_enabled.store(false);
            s_ble_congested.store(false);
            s_ble_mtu.store(23);
            s_ble_rx.reset();
            ESP_LOGI(kTag, "Client BLE deconnecte (reason=0x%x)",
                     static_cast<unsigned>(param->disconnect.reason));
            start_adv_if_idle();
            break;

        case ESP_GATTS_MTU_EVT:
            s_ble_mtu.store(param->mtu.mtu);
            ESP_LOGI(kTag, "MTU BLE negocie : %u octets", param->mtu.mtu);
            break;

        case ESP_GATTS_WRITE_EVT:
            if (!param->write.is_prep) {
                if (param->write.handle == s_handles[IDX_CHAR_TX_CCCD] && param->write.len == 2) {
                    const uint16_t cccd = static_cast<uint16_t>(param->write.value[0]) |
                                          (static_cast<uint16_t>(param->write.value[1]) << 8);
                    s_ble_notify_enabled.store(cccd == 0x0001U);
                    ESP_LOGI(kTag, "Notifications BLE TX %s",
                             s_ble_notify_enabled.load() ? "activees" : "desactivees");
                } else if (param->write.handle == s_handles[IDX_CHAR_RX_VAL] &&
                           param->write.len > 0) {
                    // Réassemblage par ligne (\n / \r) pour supporter les paquets fragmentés (MTU 23..256)
                    s_ble_rx.feed(
                        reinterpret_cast<const char *>(param->write.value), param->write.len,
                        [](const char *line, size_t len) {
                            detail::enqueue_command(protocol::CommandChannel::BleNus, line, len);
                        },
                        []() { detail::enqueue_line_too_long(protocol::CommandChannel::BleNus); });
                }
            }
            break;

        case ESP_GATTS_CONGEST_EVT:
            if (param->congest.conn_id == s_conn_id) {
                s_ble_congested.store(param->congest.congested);
            }
            break;

        default:
            break;
    }
}
}  // namespace
#endif  // CONFIG_BT_BLE_ENABLED && CONFIG_BT_GATTS_ENABLE

namespace detail {

esp_err_t ble_nus_init(const char *device_name) {
#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
    s_deiniting.store(false);
    s_ble_connected.store(false);
    s_ble_notify_enabled.store(false);
    s_ble_congested.store(false);
    s_advertising.store(false);
    s_ble_mtu.store(23);

    if (s_ble_tx_mutex == nullptr) {
        s_ble_tx_mutex = xSemaphoreCreateMutex();
        if (s_ble_tx_mutex == nullptr) {
            return ESP_ERR_NO_MEM;
        }
    }

    if (device_name != nullptr && device_name[0] != '\0') {
        const size_t n = std::min(std::strlen(device_name), sizeof(s_ble_name) - 1);
        std::memcpy(s_ble_name, device_name, n);
        s_ble_name[n] = '\0';
    }

    esp_err_t err = esp_ble_gatt_set_local_mtu(256);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "esp_ble_gatt_set_local_mtu(256) : %s", esp_err_to_name(err));
    }

    err = esp_ble_gap_register_callback(gap_ble_cb);
    if (err != ESP_OK) {
        return err;
    }

    // Sécurité BLE : appairage « Just Works » avec mémorisation (bonding), possible seulement
    // pendant la fenêtre d'appairage (ESP_GAP_BLE_SEC_REQ_EVT) ; écritures sur lien chiffré.
    {
        esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND;
        esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
        uint8_t key_size = 16;
        uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
        uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
        esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(auth_req));
        esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));
        esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
        esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));
    }
    err = esp_ble_gatts_register_callback(gatts_cb);
    if (err != ESP_OK) {
        return err;
    }
    return esp_ble_gatts_app_register(kNusAppId);
#else
    (void)device_name;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t ble_nus_deinit() {
#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
    s_deiniting.store(true);
    if (s_advertising.load()) {
        esp_ble_gap_stop_advertising();
        s_advertising.store(false);
    }
    if (s_gatts_if != ESP_GATT_IF_NONE) {
        esp_ble_gatts_app_unregister(s_gatts_if);
        s_gatts_if = ESP_GATT_IF_NONE;
    }
    s_ble_connected.store(false);
    s_ble_notify_enabled.store(false);
    if (s_ble_tx_mutex != nullptr) {
        vSemaphoreDelete(s_ble_tx_mutex);
        s_ble_tx_mutex = nullptr;
    }
    return ESP_OK;
#else
    return ESP_OK;
#endif
}

esp_err_t ble_nus_update_name(const char *new_name) {
#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
    if (new_name == nullptr || new_name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    const size_t n = std::min(std::strlen(new_name), sizeof(s_ble_name) - 1);
    std::memcpy(s_ble_name, new_name, n);
    s_ble_name[n] = '\0';

    if (s_advertising.load()) {
        esp_ble_gap_stop_advertising();
        s_advertising.store(false);
    }
    esp_err_t err = esp_ble_gap_set_device_name(s_ble_name);
    configure_adv_payloads();
    return err;
#else
    (void)new_name;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t ble_nus_send(const uint8_t *data, size_t len) {
#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
    if (data == nullptr || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_gatts_if == ESP_GATT_IF_NONE || !s_ble_connected.load() ||
        !s_ble_notify_enabled.load()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_ble_tx_mutex == nullptr ||
        xSemaphoreTake(s_ble_tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    const size_t mtu = s_ble_mtu.load();
    const size_t max_chunk = std::clamp<size_t>((mtu > 3) ? (mtu - 3) : 20, 20, 244);

    esp_err_t result = ESP_OK;
    uint8_t chunk[244];
    size_t offset = 0;
    while (offset < len) {
        int wait_ms = 0;
        while (s_ble_congested.load() && s_ble_connected.load() &&
               s_ble_notify_enabled.load() && wait_ms < 150) {
            vTaskDelay(pdMS_TO_TICKS(10));
            wait_ms += 10;
        }
        if (!s_ble_connected.load() || !s_ble_notify_enabled.load()) {
            result = ESP_ERR_INVALID_STATE;
            break;
        }
        if (s_ble_congested.load()) {
            result = ESP_ERR_TIMEOUT;
            break;
        }
        const size_t n = std::min(max_chunk, len - offset);
        std::memcpy(chunk, data + offset, n);
        result = esp_ble_gatts_send_indicate(
            s_gatts_if, s_conn_id, s_handles[IDX_CHAR_TX_VAL],
            static_cast<uint16_t>(n), chunk, false);
        if (result != ESP_OK) {
            break;
        }
        offset += n;
        if (offset < len) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    xSemaphoreGive(s_ble_tx_mutex);
    return result;
#else
    (void)data;
    (void)len;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

bool ble_nus_is_connected() {
#if defined(CONFIG_BT_BLE_ENABLED) && defined(CONFIG_BT_GATTS_ENABLE)
    return s_ble_connected.load();
#else
    return false;
#endif
}

}  // namespace detail

esp_err_t BtSubsystem::send_ble_notify(const uint8_t *data, size_t len) {
    if (!initialized_) {
        return ESP_ERR_INVALID_STATE;
    }
    return detail::ble_nus_send(data, len);
}

}  // namespace dsproamp::bt
