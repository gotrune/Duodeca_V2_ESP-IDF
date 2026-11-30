#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include "adau1701.hpp"
#include "config_manager.hpp"
#include "driver/i2s_types.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "si5351.hpp"
#include "tas5760m.hpp"

namespace dsproamp::audio {

enum class AudioSource : uint8_t {
    Analog = 0,
    Bluetooth = 1,
    Usb = 2,
    Spdif = 3,
};

enum class SampleRate : uint8_t {
    Rate44k1 = 0,
    Rate48k = 1,
    Rate88k2 = 2,
    Rate96k = 3,
};

using BtAudioEnableCallback = void (*)(bool enabled, void *user_ctx);

/** @brief Notification asynchrone vers les applis (ligne ASCII sans '\n', ex. "EVT:FS,3"). */
using AudioEventCallback = void (*)(const char *line, void *user_ctx);

/** @brief Familles de fréquences autorisées par la map DSP active (cf. DDMP META). */
inline constexpr uint8_t kMapRate48kOnly = 0;
inline constexpr uint8_t kMapRateUpTo96k = 1;

/**
 * @brief Gestionnaire audio central (bus I2S0 i2s_std, routage des 4 sources,
 *        volume différentiel, bascule de cadence sans "plop" et sync USB STM32F446).
 */
class AudioManager {
public:
    AudioManager() = default;
    ~AudioManager();

    AudioManager(const AudioManager &) = delete;
    AudioManager &operator=(const AudioManager &) = delete;

    esp_err_t attach_devices(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps,
                             clock::Si5351Clock *clock, cfg::ConfigManager *config);
    void set_bt_audio_callback(BtAudioEnableCallback cb, void *user_ctx);

    /**
     * @brief Initialise le canal I2S0 Master TX (32-bit stéréo Philips, APLL).
     *
     * RÈGLE ANTI-GRÉSILLEMENT : le canal reste DÉSACTIVÉ à l'issue de init_i2s()
     * afin d'éviter tout rayonnement BCLK sur l'entrée analogique de l'ADAU1701
     * tant que la source Bluetooth (index 1) n'est pas active et en streaming.
     */
    esp_err_t init_i2s(uint32_t sample_rate_hz = CONFIG_DSPROAMP_I2S_SAMPLE_RATE);
    esp_err_t deinit_i2s();

    esp_err_t start_i2s();
    esp_err_t stop_i2s();
    esp_err_t set_i2s_sample_rate(uint32_t sample_rate_hz);
    uint32_t i2s_sample_rate_hz() const { return sample_rate_hz_; }
    bool is_i2s_running() const { return i2s_running_; }
    bool is_i2s_initialized() const { return tx_handle_ != nullptr; }

    esp_err_t write_pcm(const void *data, size_t size_bytes, size_t *bytes_written,
                        uint32_t timeout_ms = 100);
    esp_err_t write_pcm_16bit_as_32bit(const int16_t *samples, size_t frame_count,
                                       uint32_t timeout_ms = 100);

    esp_err_t select_source(AudioSource source);
    /**
     * @brief Volume général et balance. Si la map porte les rôles VOL_MASTER_L/R (50/51), ils
     *        sont appliqués par ce bloc DSP (sortie analogique comprise) et les TAS5760M restent
     *        à 0 dB ; sinon, comme avant, par les registres de volume des TAS5760M.
     */
    esp_err_t set_volume_balance(float vol_db, float bal_db);

    /** @brief Coupe / rétablit le son (bits mute des TAS5760M, et volume maître DSP s'il existe). */
    esp_err_t set_mute(bool muted);
    bool is_muted() const { return muted_.load(); }

    /** @brief true si la map active pilote le volume par les rôles VOL_MASTER_L/R. */
    bool master_volume_in_dsp() const;
    esp_err_t select_sample_rate(SampleRate rate, bool is_boot);
    esp_err_t apply_eq_band(uint8_t band_index, const dsp::EqBandConfig &band);
    esp_err_t apply_all_eq_bands();
    esp_err_t set_delay_ms(uint8_t delay_cell, float delay_ms);

    /**
     * @brief Volume analogique DSP (rôles 48/49) : bit0 = G, bit1 = D. La valeur est
     *        mémorisée (NVS) et réappliquée après chaque rechargement de map / changement
     *        de fréquence. ESP_ERR_NOT_SUPPORTED si aucune voie demandée n'existe dans la map.
     */
    esp_err_t set_analog_volume_db(uint8_t channel_mask, float gain_db);

    /**
     * @brief Volume analogique courant de la voie (0 = G, 1 = D) : valeur réglée par
     *        l'utilisateur, sinon celle compilée dans la map. false si le rôle est absent.
     */
    bool analog_volume_db(uint8_t channel, float &out_db) const;
    bool has_analog_volume(uint8_t channel) const;

    /**
     * @brief Écriture Safeload de mots Parameter RAM sous verrou audio (jamais pendant un
     *        rechargement de map). Utilisé par les contrôles génériques de la map (CTRL).
     */
    esp_err_t write_dsp_params(uint16_t addr, const int32_t *words, size_t count);

    /**
     * @brief Rappel exécuté après chaque réapplication EQ / délais / volumes (chargement de
     *        map, changement de fréquence), verrou audio tenu : il ne doit pas rappeler
     *        AudioManager. Sert à réécrire les contrôles génériques de la map.
     */
    /**
     * @brief Entrée du sélecteur DSP (rôle SOURCE_MUX) pour l'entrée physique `phys`
     *        (0 = Ana, 1 = BT, 2 = USB, 3 = SPDIF), telle que décrite par la map active
     *        (HmiSource.mux_index). Sans résolveur : 0, 1, 2, 2 (câblage historique).
     */
    uint8_t mux_index_for(uint8_t phys) const {
        if (mux_resolver_ != nullptr) {
            return mux_resolver_(phys, mux_resolver_ctx_);
        }
        return (phys >= 3) ? 2 : phys;
    }
    void set_mux_resolver(uint8_t (*fn)(uint8_t phys, void *ctx), void *ctx) {
        mux_resolver_ = fn;
        mux_resolver_ctx_ = ctx;
    }

    void set_post_apply_callback(void (*cb)(void *ctx), void *ctx) {
        post_apply_cb_ = cb;
        post_apply_ctx_ = ctx;
    }

    /**
     * @brief Exécute un rechargement DSP complet sous verrou audio_mutex_ :
     *        mute amplis -> loader_fn(ctx) -> pre_apply_fn(pre_apply_ctx) -> réapplication
     *        EQ/délais/source/vol analogique -> démute.
     *        `pre_apply_fn` (optionnel) bascule les réglages mémorisés sur ceux de la map
     *        chargée (ConfigManager::activate_map_profile) ; il ne doit pas appeler
     *        AudioManager (verrou tenu).
     */
    esp_err_t execute_dsp_reload(esp_err_t (*loader_fn)(void *ctx), void *ctx,
                                 bool force_double_speed_sync = false,
                                 uint8_t map_sr_mode = 0,
                                 uint8_t map_rate_family = kMapRateUpTo96k,
                                 void (*pre_apply_fn)(void *ctx) = nullptr,
                                 void *pre_apply_ctx = nullptr);

    /**
     * @brief Familles de fréquences autorisées par la map active. Une map de plus de
     *        512 instructions (kMapRate48kOnly) interdit 88,2 / 96 kHz : la demande est
     *        refusée et, si elle vient de la source USB/SPDIF, les amplis restent en veille.
     */
    void set_map_rate_family(uint8_t family) { map_rate_family_.store(family); }
    uint8_t map_rate_family() const { return map_rate_family_.load(); }
    bool rate_blocked() const { return rate_blocked_.load(); }

    void set_event_callback(AudioEventCallback cb, void *user_ctx) {
        event_cb_ = cb;
        event_cb_ctx_ = user_ctx;
    }

    esp_err_t start_usb_rate_sync_task();
    esp_err_t stop_usb_rate_sync_task();

    AudioSource current_source() const {
        return static_cast<AudioSource>(current_source_.load());
    }
    SampleRate current_sample_rate() const {
        return static_cast<SampleRate>(current_rate_.load());
    }
    bool usb_rate_sync_should_stop() const { return usb_rate_task_stop_.load(); }

    static uint8_t read_stm32_rate_code();
    static float rate_to_hz(SampleRate rate);
    static const char *source_name(AudioSource source);
    static const char *rate_name(SampleRate rate);

private:
    esp_err_t select_sample_rate_locked(SampleRate rate, bool is_boot);
    esp_err_t apply_all_eq_and_delays_locked();
    /** Écrit volume / balance / mute (DSP ou TAS selon la map), verrou audio tenu. */
    esp_err_t apply_volume_locked(float vol_db, float bal_db);

    std::atomic<bool> muted_{false};

    i2s_chan_handle_t tx_handle_ = nullptr;
    bool i2s_running_ = false;
    uint32_t sample_rate_hz_ = CONFIG_DSPROAMP_I2S_SAMPLE_RATE;

    dsp::Adau1701Dsp *dsp_ = nullptr;
    amp::Tas5760mAmp *amps_ = nullptr;
    clock::Si5351Clock *clock_ = nullptr;
    cfg::ConfigManager *config_ = nullptr;

    BtAudioEnableCallback bt_audio_cb_ = nullptr;
    void *bt_audio_cb_ctx_ = nullptr;
    AudioEventCallback event_cb_ = nullptr;
    void *event_cb_ctx_ = nullptr;
    void (*post_apply_cb_)(void *ctx) = nullptr;
    uint8_t (*mux_resolver_)(uint8_t phys, void *ctx) = nullptr;
    void *mux_resolver_ctx_ = nullptr;
    void *post_apply_ctx_ = nullptr;
    std::atomic<uint8_t> map_rate_family_{kMapRateUpTo96k};
    std::atomic<bool> rate_blocked_{false};

    void emit_event(const char *line) {
        if (event_cb_ != nullptr) {
            event_cb_(line, event_cb_ctx_);
        }
    }

    SemaphoreHandle_t audio_mutex_ = nullptr;
    TaskHandle_t usb_rate_task_ = nullptr;
    std::atomic<bool> usb_rate_task_stop_{false};
    std::atomic<uint8_t> current_source_{1};
    std::atomic<uint8_t> current_rate_{1};
};

}  // namespace dsproamp::audio
