// Reconnexion automatique au dernier appareil A2DP (2026-12-07).
//
// Comme l'ancien firmware Arduino (ESP32-A2DP, set_auto_reconnect), l'ampli mémorise en NVS
// l'adresse du dernier appareil connecté en A2DP et s'y reconnecte de lui-même au démarrage
// (et après un redémarrage du Bluetooth, par ex. un changement de nom). Seul un appareil encore
// appairé (clés de liaison présentes) est rappelé ; quelques essais espacés, puis abandon.

#include "bt_internal.hpp"

#include <atomic>
#include <cstring>
#include "esp_a2dp_api.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

namespace dsproamp::bt::detail {

namespace {
constexpr const char *kTag = "bt_reconnect";
constexpr const char *kNvsNamespace = "bt_sub";
constexpr const char *kNvsKeyPeer = "last_peer";
constexpr int kMaxAttempts = 4;
constexpr uint64_t kFirstDelayUs = 2ULL * 1000000ULL;   // pile A2DP prête
constexpr uint64_t kRetryDelayUs = 10ULL * 1000000ULL;  // > durée d'une recherche (~5 s)
constexpr int kMaxBonded = 16;

esp_bd_addr_t s_peer = {};
bool s_peer_known = false;  // s_peer reflète le contenu de la NVS
std::atomic<int> s_attempts_left{0};
esp_timer_handle_t s_timer = nullptr;

bool load_peer(esp_bd_addr_t out) {
    nvs_handle_t h = 0;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t len = sizeof(esp_bd_addr_t);
    const esp_err_t err = nvs_get_blob(h, kNvsKeyPeer, out, &len);
    nvs_close(h);
    return err == ESP_OK && len == sizeof(esp_bd_addr_t);
}

bool is_bonded(const esp_bd_addr_t bda) {
    int count = esp_bt_gap_get_bond_device_num();
    if (count <= 0) {
        return false;
    }
    if (count > kMaxBonded) {
        count = kMaxBonded;
    }
    esp_bd_addr_t list[kMaxBonded] = {};
    if (esp_bt_gap_get_bond_device_list(&count, list) != ESP_OK) {
        return false;
    }
    for (int i = 0; i < count; ++i) {
        if (std::memcmp(list[i], bda, sizeof(esp_bd_addr_t)) == 0) {
            return true;
        }
    }
    return false;
}

void attempt_cb(void * /*arg*/) {
    BtSubsystem *bt = active_instance();
    if (bt == nullptr || bt->is_a2dp_connected()) {
        s_attempts_left.store(0);
        return;
    }
    const int left = s_attempts_left.fetch_sub(1);
    if (left <= 0) {
        s_attempts_left.store(0);
        return;
    }
    const esp_err_t err = esp_a2d_sink_connect(s_peer);
    ESP_LOGI(kTag, "Reconnexion A2DP %02X:%02X:%02X:%02X:%02X:%02X (essai %d/%d) : %s",
             s_peer[0], s_peer[1], s_peer[2], s_peer[3], s_peer[4], s_peer[5],
             kMaxAttempts - left + 1, kMaxAttempts, esp_err_to_name(err));
    if (left > 1 && s_timer != nullptr) {
        esp_timer_start_once(s_timer, kRetryDelayUs);
    }
}
}  // namespace

void reconnect_start() {
    reconnect_stop();
    if (!load_peer(s_peer)) {
        ESP_LOGI(kTag, "Aucun appareil memorise : pas de reconnexion automatique");
        return;
    }
    s_peer_known = true;
    if (!is_bonded(s_peer)) {
        ESP_LOGI(kTag, "Dernier appareil plus appaire : pas de reconnexion automatique");
        return;
    }
    if (s_timer == nullptr) {
        esp_timer_create_args_t args = {};
        args.callback = &attempt_cb;
        args.name = "bt_reconnect";
        if (esp_timer_create(&args, &s_timer) != ESP_OK) {
            s_timer = nullptr;
            return;
        }
    }
    s_attempts_left.store(kMaxAttempts);
    esp_timer_start_once(s_timer, kFirstDelayUs);
}

void reconnect_stop() {
    s_attempts_left.store(0);
    if (s_timer != nullptr) {
        esp_timer_stop(s_timer);  // ESP_ERR_INVALID_STATE si déjà arrêté : sans importance
    }
}

void reconnect_remember_peer(const uint8_t bda[6]) {
    reconnect_stop();  // connecté : plus d'essai à faire
    if (s_peer_known && std::memcmp(s_peer, bda, sizeof(esp_bd_addr_t)) == 0) {
        return;  // déjà mémorisé : pas d'écriture flash inutile
    }
    nvs_handle_t h = 0;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (nvs_set_blob(h, kNvsKeyPeer, bda, sizeof(esp_bd_addr_t)) == ESP_OK &&
        nvs_commit(h) == ESP_OK) {
        std::memcpy(s_peer, bda, sizeof(esp_bd_addr_t));
        s_peer_known = true;
        ESP_LOGI(kTag, "Appareil memorise pour la reconnexion automatique");
    }
    nvs_close(h);
}

}  // namespace dsproamp::bt::detail
