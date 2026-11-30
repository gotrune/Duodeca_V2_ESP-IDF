#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include "adau1701.hpp"
#include "audio_manager.hpp"
#include "config_manager.hpp"
#include "dspmap_format.hpp"
#include "dspmap_store.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "hmi_profile.hpp"
#include "tas5760m.hpp"

namespace dsproamp::dspmap {

enum class MapOrigin : uint8_t {
    Builtin = 0,
    Flash = 1,
    Ram = 2,
};

/**
 * @brief Service des maps DSP DDMP v1/v2 et des paramètres temps réel.
 *
 * - boot : map flash (use_flash) ou map d'usine embarquée ;
 * - transfert d'une map : DSPMAP:BEGIN/DATA/END puis LOAD (RAM) / SAVE (flash) ;
 * - relecture par les applis : DSPMAP:INFO, DSPMAP:READ, DSPPARAM:READ, DSPPARAM:CRC ;
 * - contrôle générique de n'importe quel bloc : DSPPARAM:<addr>,<mots> (Safeload) ;
 * - persistance : DSPPARAM:COMMIT (et commit automatique 3 s après la dernière écriture)
 *   recopie la Parameter RAM courante dans la map active (nouveau slot flash) ;
 * - schéma embarqué : DSPDESIGN:BEGIN/DATA/END remplace l'enregistrement DESIGN
 *   (ou, avec `DSPDESIGN:BEGIN,<len>,<crc>,6`, l'enregistrement HMI) ;
 * - écran de l'ampli : profil IHM de la map active (libellés, rôles présents) et réglages
 *   EQ / délais / source mémorisés PAR MAP (ConfigManager::activate_map_profile).
 */
class DspMapService {
public:
    static constexpr size_t kChunkMaxBytes = 48;
    static constexpr int64_t kAutoCommitDelayMs = 3000;
    static constexpr size_t kMaxDesignBytes = 24576;

    DspMapService() = default;
    ~DspMapService();

    DspMapService(const DspMapService &) = delete;
    DspMapService &operator=(const DspMapService &) = delete;

    esp_err_t init(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps,
                   audio::AudioManager *audio, cfg::ConfigManager *config);

    /**
     * @brief Charge la map au démarrage :
     *        - si NVS use_flash == 1 et slot flash valide : charge depuis la flash,
     *        - sinon (ou en cas d'échec) : repli automatique sur la map d'usine embarquée.
     */
    esp_err_t load_at_boot();

    /**
     * @brief Traite une ligne "DSPMAP:", "DSPPARAM:" ou "DSPDESIGN:" et formate la
     *        réponse ASCII terminée par '\n' dans reply_buf.
     */
    esp_err_t handle_command(const char *line, char *reply_buf, size_t reply_buf_sz);

    /**
     * @brief À appeler périodiquement (tâche du répartiteur de commandes) :
     *        commit automatique des paramètres modifiés. Retourne true si un commit a eu lieu.
     */
    bool poll(int64_t now_ms);

    /** @brief Copie du profil IHM de la map active (appelable depuis la tâche IHM). */
    void hmi_snapshot(HmiProfile &out) const;
    /** @brief Change à chaque nouveau profil IHM (comparaison peu coûteuse par l'IHM). */
    uint32_t hmi_generation() const { return hmi_gen_.load(); }

private:
    /** @brief Recalcule le profil IHM de la map active (buffer DDMP validé ou nullptr). */
    void refresh_hmi(const uint8_t *buf, size_t len);
    /** @brief Bascule les réglages mémorisés sur ceux de `pending_hmi_`. */
    void activate_pending_profile();
    /** @brief Source mémorisée absente de la map : première source disponible. */
    void clamp_source_to_pending();
    /** @brief Après rechargement : sélectionne la source mémorisée pour la nouvelle map. */
    void apply_source_after_reload();
    static void pre_apply_profile_cb(void *ctx);
    static void seed_from_hmi(cfg::AppConfig &cfg, void *ctx);

    void free_staging();
    void free_design_staging();
    void free_ram_map();
    void set_active_builtin();
    void set_active_ddmp(MapOrigin origin, const ddmp::DdmpHeader &hdr, size_t total_len,
                         uint32_t seq, const uint8_t *buf);

    /** @brief Lit `len` octets de la map active (usine embarquée, flash ou RAM). */
    esp_err_t read_active_bytes(size_t offset, uint8_t *out, size_t len) const;
    /** @brief Copie la map active dans un buffer alloué (taille `extra` octets en plus). */
    uint8_t *copy_active_map(size_t &out_len, size_t extra = 0) const;
    /** @brief Recopie la Parameter RAM courante (shadow) dans l'enregistrement params. */
    void patch_params_from_shadow(uint8_t *buf, size_t len) const;
    uint32_t shadow_crc32() const;
    /** @brief Persiste un buffer DDMP complet : flash (origine usine/flash) ou RAM. */
    esp_err_t persist_map(uint8_t *buf, size_t len, bool buf_owned_by_caller, uint32_t &out_seq);
    esp_err_t commit_params(uint32_t &out_seq);

    esp_err_t handle_dspmap(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_begin(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_data(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_end(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_load(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_save(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_abort(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_default(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_info(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_read(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_dspparam(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_dspdesign(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t apply_design(char *reply_buf, size_t reply_buf_sz);

    static esp_err_t loader_ddmp_cb(void *ctx);
    static esp_err_t loader_builtin_cb(void *ctx);

    dsp::Adau1701Dsp *dsp_ = nullptr;
    amp::Tas5760mAmp *amps_ = nullptr;
    audio::AudioManager *audio_ = nullptr;
    cfg::ConfigManager *config_ = nullptr;
    DspMapStore store_{};

    // Tampon de réception d'une map (alloué dynamiquement, max 32768 o)
    uint8_t *staging_buf_ = nullptr;
    size_t expected_len_ = 0;
    uint32_t expected_crc32_ = 0;
    size_t received_len_ = 0;
    size_t last_chunk_offset_ = 0;
    size_t last_chunk_len_ = 0;
    bool has_last_chunk_ = false;
    bool transfer_active_ = false;
    bool staging_validated_ = false;
    ddmp::DdmpHeader staging_hdr_{};
    uint16_t staging_records_ = 0;

    // Tampon de réception d'un schéma (DSPDESIGN)
    uint8_t *design_buf_ = nullptr;
    size_t design_expected_len_ = 0;
    uint32_t design_expected_crc_ = 0;
    size_t design_received_ = 0;
    uint8_t design_rec_type_ = 5;  // 5 = DESIGN, 6 = HMI

    // Profil IHM de la map active (lu par la tâche IHM sous hmi_mutex_) et profil de travail
    HmiProfile hmi_{};
    HmiProfile pending_hmi_{};
    mutable SemaphoreHandle_t hmi_mutex_ = nullptr;
    std::atomic<uint32_t> hmi_gen_{0};

    // Map active
    MapOrigin active_origin_ = MapOrigin::Builtin;
    uint8_t *ram_map_ = nullptr;      // map chargée en RAM (LOAD sans SAVE)
    size_t flash_slot_offset_ = 0;    // slot flash de la map active (origine Flash)
    char active_name_[32] = "Duodeca Factory";
    uint32_t active_payload_crc32_ = 0;
    size_t active_len_ = 0;
    uint32_t active_seq_ = 0;
    uint16_t active_roles_ = 24;
    uint16_t active_version_ = 2;
    ddmp::DdmpMeta active_meta_{};
    bool flash_valid_ = false;

    // Commit automatique des paramètres
    bool params_dirty_ = false;
    int64_t params_dirty_since_ms_ = 0;
};

}  // namespace dsproamp::dspmap
