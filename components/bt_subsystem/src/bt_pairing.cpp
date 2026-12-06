// Fenêtre d'appairage Bluetooth (revue 2026-12-06, TODO 1.4).
//
// Un NOUVEL appareil (Classic : A2DP / SPP, BLE : NUS) ne peut s'appairer que pendant la fenêtre :
// 2 minutes après la mise sous tension, ou après un appui sur « Appairer » dans la page Bluetooth
// de l'écran. Hors fenêtre, l'ampli n'est plus découvrable et refuse toute demande d'appairage ;
// les appareils déjà appairés (clés en NVS) se reconnectent normalement. Le SPP exige un lien
// authentifié et la caractéristique BLE un lien chiffré : un appareil inconnu ne peut donc envoyer
// aucune commande.

#include "bt_internal.hpp"

#include <atomic>
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace dsproamp::bt::detail {

namespace {
constexpr const char *kTag = "bt_pairing";

std::atomic<int64_t> s_open_until_us{0};
esp_timer_handle_t s_close_timer = nullptr;

void close_timer_cb(void * /*arg*/) {
    pairing_close();
}
}  // namespace

void pairing_open(uint32_t seconds) {
    if (seconds == 0) {
        pairing_close();
        return;
    }
    if (s_close_timer == nullptr) {
        esp_timer_create_args_t args = {};
        args.callback = &close_timer_cb;
        args.name = "bt_pairing";
        if (esp_timer_create(&args, &s_close_timer) != ESP_OK) {
            s_close_timer = nullptr;
        }
    }
    s_open_until_us.store(esp_timer_get_time() + static_cast<int64_t>(seconds) * 1000000LL);
    if (s_close_timer != nullptr) {
        esp_timer_stop(s_close_timer);  // ESP_ERR_INVALID_STATE si déjà arrêté : sans importance
        esp_timer_start_once(s_close_timer, static_cast<uint64_t>(seconds) * 1000000ULL);
    }
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
    ESP_LOGI(kTag, "Fenetre d'appairage ouverte (%lu s)", static_cast<unsigned long>(seconds));
}

void pairing_close() {
    const bool was_open = pairing_is_open();
    s_open_until_us.store(0);
    if (s_close_timer != nullptr) {
        esp_timer_stop(s_close_timer);
    }
    // Toujours connectable (appareils appairés), plus découvrable
    esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
    if (was_open) {
        ESP_LOGI(kTag, "Fenetre d'appairage fermee");
    }
}

bool pairing_is_open() {
    return esp_timer_get_time() < s_open_until_us.load();
}

uint32_t pairing_seconds_left() {
    const int64_t left_us = s_open_until_us.load() - esp_timer_get_time();
    return (left_us > 0) ? static_cast<uint32_t>((left_us + 999999) / 1000000) : 0U;
}

}  // namespace dsproamp::bt::detail
