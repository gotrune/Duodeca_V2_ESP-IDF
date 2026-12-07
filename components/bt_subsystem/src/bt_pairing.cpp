// Fenêtre d'appairage Bluetooth (revue 2026-12-06, TODO 1.4).
//
// Une demande Classic (SSP) reçue pendant la fenêtre n'est plus acceptée d'office : son code à
// 6 chiffres s'affiche à l'écran de l'ampli et l'utilisateur l'accepte ou la refuse (2026-12-07).
//
// Un NOUVEL appareil (Classic : A2DP / SPP, BLE : NUS) ne peut s'appairer que pendant la fenêtre :
// 2 minutes après la mise sous tension, ou après un appui sur « Appairer » dans la page Bluetooth
// de l'écran. Hors fenêtre, l'ampli n'est plus découvrable et refuse toute demande d'appairage ;
// les appareils déjà appairés (clés en NVS) se reconnectent normalement. Le SPP exige un lien
// authentifié et la caractéristique BLE un lien chiffré : un appareil inconnu ne peut donc envoyer
// aucune commande.

#include "bt_internal.hpp"

#include <atomic>
#include <cstring>
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

namespace dsproamp::bt::detail {

namespace {
constexpr const char *kTag = "bt_pairing";

std::atomic<int64_t> s_open_until_us{0};
esp_timer_handle_t s_close_timer = nullptr;

void close_timer_cb(void * /*arg*/) {
    pairing_close();
}

// Demande d'appairage Classic affichée à l'écran : refusée sans réponse au bout de 30 s
// (les téléphones abandonnent d'eux-mêmes vers 30 s)
constexpr uint64_t kConfirmTimeoutUs = 30ULL * 1000000ULL;
portMUX_TYPE s_req_lock = portMUX_INITIALIZER_UNLOCKED;
bool s_req_pending = false;
esp_bd_addr_t s_req_bda = {};
uint32_t s_req_code = 0;
esp_timer_handle_t s_req_timer = nullptr;

void req_timeout_cb(void * /*arg*/) {
    ESP_LOGW(kTag, "Demande d'appairage sans reponse : refusee");
    pairing_request_answer(false);
}
}  // namespace

void pairing_request_post(const uint8_t bda[6], uint32_t code) {
    esp_bd_addr_t previous = {};
    bool replaced = false;
    taskENTER_CRITICAL(&s_req_lock);
    if (s_req_pending && std::memcmp(s_req_bda, bda, sizeof(s_req_bda)) != 0) {
        std::memcpy(previous, s_req_bda, sizeof(previous));
        replaced = true;
    }
    std::memcpy(s_req_bda, bda, sizeof(s_req_bda));
    s_req_code = code;
    s_req_pending = true;
    taskEXIT_CRITICAL(&s_req_lock);

    if (replaced) {
        // Un seul code affiché à la fois : la demande précédente d'un autre appareil est refusée
        esp_bt_gap_ssp_confirm_reply(previous, false);
    }
    if (s_req_timer == nullptr) {
        esp_timer_create_args_t args = {};
        args.callback = &req_timeout_cb;
        args.name = "bt_pair_req";
        if (esp_timer_create(&args, &s_req_timer) != ESP_OK) {
            s_req_timer = nullptr;
        }
    }
    if (s_req_timer != nullptr) {
        esp_timer_stop(s_req_timer);
        esp_timer_start_once(s_req_timer, kConfirmTimeoutUs);
    }
}

bool pairing_request_pending(uint32_t &out_code) {
    taskENTER_CRITICAL(&s_req_lock);
    const bool pending = s_req_pending;
    out_code = s_req_code;
    taskEXIT_CRITICAL(&s_req_lock);
    return pending;
}

void pairing_request_answer(bool accept) {
    esp_bd_addr_t bda = {};
    uint32_t code = 0;
    taskENTER_CRITICAL(&s_req_lock);
    const bool pending = s_req_pending;
    s_req_pending = false;
    std::memcpy(bda, s_req_bda, sizeof(bda));
    code = s_req_code;
    taskEXIT_CRITICAL(&s_req_lock);
    if (!pending) {
        return;
    }
    if (s_req_timer != nullptr) {
        esp_timer_stop(s_req_timer);
    }
    esp_bt_gap_ssp_confirm_reply(bda, accept);
    ESP_LOGI(kTag, "Appairage (code=%06lu) %s a l'ecran", static_cast<unsigned long>(code),
             accept ? "ACCEPTE" : "REFUSE");
}

void pairing_request_clear() {
    taskENTER_CRITICAL(&s_req_lock);
    s_req_pending = false;
    taskEXIT_CRITICAL(&s_req_lock);
    if (s_req_timer != nullptr) {
        esp_timer_stop(s_req_timer);
    }
}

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
