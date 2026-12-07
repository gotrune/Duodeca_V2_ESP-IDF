#pragma once

#include <cstddef>
#include <cstdint>
#include "audio_manager.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace dsproamp::bt {

// UUIDs Nordic UART Service (BLE GATT Server)
inline constexpr const char *kNusServiceUuid = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
inline constexpr const char *kNusCharRxUuid = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E";
inline constexpr const char *kNusCharTxUuid = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E";

struct BtMetadata {
    char title[128] = {};
    char artist[128] = {};
    char album[128] = {};
    bool playing = false;
    bool connected = false;
    bool dirty = false;
};

struct BtAudioStats {
    uint32_t rx_packets = 0;
    uint32_t rx_bytes = 0;
    uint32_t i2s_frames = 0;
    uint32_t ringbuf_drops = 0;
    uint32_t ringbuf_underruns = 0;
    uint32_t ringbuf_peak_bytes = 0;
    uint32_t i2s_write_errors = 0;
    uint32_t sample_rate_hz = CONFIG_DSPROAMP_I2S_SAMPLE_RATE;
};

/**
 * @brief Sous-système Bluetooth Dual Mode (Bluedroid BTDM : A2DP Sink + AVRCP 1.6 + BLE NUS + SPP).
 */
class BtSubsystem {
public:
    esp_err_t init(const char *device_name, QueueHandle_t command_queue,
                   audio::AudioManager *audio);
    esp_err_t deinit();
    esp_err_t restart_with_name(const char *new_name);

    /**
     * @brief Autorise ou coupe l'envoi PCM vers I2S0 selon la source audio sélectionnée.
     *        Respecte la règle anti-grésillement : I2S0 ne tourne que si activé ET A2DP actif.
     */
    void set_audio_output_enabled(bool enabled);
    bool is_audio_output_enabled() const;

    esp_err_t send_ble_notify(const uint8_t *data, size_t len);
    esp_err_t send_spp(const uint8_t *data, size_t len);
    esp_err_t avrcp_play_pause();
    esp_err_t avrcp_next();
    esp_err_t avrcp_prev();

    bool get_metadata(BtMetadata &out_meta) const;
    bool consume_metadata_if_dirty(BtMetadata &out_meta);

    bool is_a2dp_connected() const;
    bool is_a2dp_streaming() const;
    bool is_ble_connected() const;
    bool is_spp_connected() const;
    bool get_device_mac(char out_str[18]) const;

    BtAudioStats get_audio_stats() const;
    void reset_audio_stats();

    RingbufHandle_t audio_ringbuf() const { return audio_ringbuf_; }
    QueueHandle_t command_queue() const { return command_queue_; }
    audio::AudioManager *audio_manager() const { return audio_; }
    SemaphoreHandle_t meta_mutex() const { return meta_mutex_; }
    BtMetadata &metadata_storage() { return metadata_; }
    const BtMetadata &metadata_storage() const { return metadata_; }
    bool is_initialized() const { return initialized_; }

    /**
     * @brief Fenêtre d'appairage : un nouvel appareil ne peut s'appairer (A2DP, SPP, BLE) que
     *        pendant `seconds` secondes. Ouverte automatiquement au démarrage (kBootPairingSeconds)
     *        et depuis l'écran ; jamais par une commande à distance.
     */
    static constexpr uint32_t kBootPairingSeconds = 120;

    /**
     * @brief Nombre de commandes reçues sur le canal (protocol::CommandChannel en entier) puis
     *        perdues parce que la file de commandes était pleine, remis à zéro par l'appel.
     *        Le répartiteur répond alors une erreur au client pour qu'il renvoie ses commandes.
     */
    static uint32_t take_dropped_commands(uint8_t channel);
    void open_pairing_window(uint32_t seconds = kBootPairingSeconds);
    void close_pairing_window();
    bool is_pairing_open() const;
    uint32_t pairing_seconds_left() const;

    /**
     * @brief Demande d'appairage Classic (A2DP / SPP) en attente de confirmation : `out_code` reçoit
     *        le code à 6 chiffres affiché aussi par l'appareil. Faux si rien n'attend.
     */
    bool pairing_request(uint32_t &out_code) const;
    /** @brief Réponse de l'utilisateur à la demande affichée (sans effet si plus rien n'attend). */
    void answer_pairing_request(bool accept);

private:
    RingbufHandle_t audio_ringbuf_ = nullptr;
    QueueHandle_t command_queue_ = nullptr;
    audio::AudioManager *audio_ = nullptr;
    SemaphoreHandle_t meta_mutex_ = nullptr;
    TaskHandle_t i2s_task_handle_ = nullptr;
    BtMetadata metadata_{};
    char device_name_[32] = {};
    bool initialized_ = false;
};

}  // namespace dsproamp::bt
