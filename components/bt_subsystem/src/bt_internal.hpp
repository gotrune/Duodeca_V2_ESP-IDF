#pragma once

#include <cstddef>
#include <cstdint>
#include "bt_subsystem.hpp"
#include "line_assembler.hpp"
#include "protocol_types.hpp"
#include "esp_err.h"

namespace dsproamp::bt::detail {

BtSubsystem *active_instance();
void set_active_instance(BtSubsystem *instance);

void enqueue_command(protocol::CommandChannel channel, const char *data, size_t len);
/** Signale au répartiteur une ligne trop longue (ignorée) : il répondra une erreur au client. */
void enqueue_line_too_long(protocol::CommandChannel channel);

void update_a2dp_connected(bool connected);
void update_playback_state(bool playing);
void update_metadata_field(uint8_t attr_id, const uint8_t *text, int len);
void clear_metadata();
bool is_playing_cached();

// Fenêtre d'appairage (bt_pairing.cpp) : seuls les nouveaux appairages sont limités
void pairing_open(uint32_t seconds);
void pairing_close();
bool pairing_is_open();
uint32_t pairing_seconds_left();

// Confirmation à l'écran d'une demande d'appairage Classic (code SSP à 6 chiffres)
void pairing_request_post(const uint8_t bda[6], uint32_t code);
bool pairing_request_pending(uint32_t &out_code);
void pairing_request_answer(bool accept);
void pairing_request_clear();

// Reconnexion automatique au dernier appareil A2DP (bt_reconnect.cpp)
void reconnect_start();
void reconnect_stop();
void reconnect_remember_peer(const uint8_t bda[6]);

// Sous-module AVRCP 1.6 (bt_avrcp.cpp)
esp_err_t avrcp_init();
esp_err_t avrcp_deinit();
esp_err_t avrcp_send_passthrough(uint8_t key_code);
bool avrcp_is_connected();
/** Gain AVRCP « volume absolu » du téléphone, en Q12 (4096 = 0 dB, 0 = muet). */
int32_t avrcp_volume_gain_q12();

// Sous-module BLE GATT Server Nordic UART Service (ble_gatts_nus.cpp)
esp_err_t ble_nus_init(const char *device_name);
esp_err_t ble_nus_deinit();
esp_err_t ble_nus_update_name(const char *new_name);
esp_err_t ble_nus_send(const uint8_t *data, size_t len);
bool ble_nus_is_connected();

// Sous-module Classic Bluetooth SPP (bt_spp.cpp)
esp_err_t spp_init();
esp_err_t spp_deinit();
esp_err_t spp_send(const uint8_t *data, size_t len);
bool spp_is_connected();

}  // namespace dsproamp::bt::detail
