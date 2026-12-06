#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include "adau1701.hpp"
#include "audio_manager.hpp"
#include "config_manager.hpp"
#include "ctrl_table.hpp"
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
 * RÈGLE : l'ESP32 n'est jamais l'auteur d'une map. Il reçoit, valide, stocke et exécute des
 * maps construites par l'appli, octet pour octet (seul le numéro de séquence du slot flash
 * est écrit dans l'en-tête). Les réglages faits depuis l'ampli vont en Parameter RAM et en NVS.
 *
 * - boot : map flash (use_flash) ou map d'usine embarquée ;
 * - transfert : DSPMAP:BEGIN/DATA/END puis LOAD (RAM) / SAVE (flash) / UPDATE (même
 *   programme : la map remplace la map active sans recharger le DSP, ex. nouveaux libellés,
 *   nouveau schéma ou nouvelles valeurs initiales enregistrés par l'appli) ;
 * - relecture : DSPMAP:INFO, DSPMAP:READ, DSPPARAM:READ, DSPPARAM:CRC ;
 * - réglage temps réel des blocs de l'appli : DSPPARAM:<addr>,<mots> (Parameter RAM seule,
 *   refusé sur les adresses des rôles et des contrôles, qui appartiennent au firmware) ;
 * - contrôles génériques (enregistrement CTRL) : CTRL:LIST / GET / SET, page « Modules »
 *   de l'écran, valeurs mémorisées PAR MAP en NVS ;
 * - écran : profil IHM de la map active et réglages EQ / délais / source mémorisés par map.
 */
class DspMapService {
public:
    static constexpr size_t kChunkMaxBytes = 48;
    static constexpr int64_t kCtrlSaveDelayMs = 2000;
    static constexpr size_t kMaxCtrlProfiles = 6;

    using EventFn = void (*)(const char *line, void *ctx);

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
     * @brief Traite une ligne "DSPMAP:" ou "DSPPARAM:" et formate la réponse ASCII terminée
     *        par '\n' dans reply_buf. "DSPDESIGN:" est refusé (le firmware ne modifie pas les maps).
     */
    esp_err_t handle_command(const char *line, char *reply_buf, size_t reply_buf_sz);

    /**
     * @brief Traite une ligne "CTRL:" ; chaque ligne de réponse est passée à `emit`.
     *        CTRL:LIST -> CTRL:ITEM,<id>,<famille>,<min>,<max>,<pas>,<valeur>,<libellé> ... CTRL:END,<n>
     *        CTRL:GET,<id> -> CTRL:VAL,<id>,<valeur> ; CTRL:SET,<id>,<valeur> -> CTRL:VAL,<id>,<valeur>
     */
    esp_err_t handle_ctrl(const char *line, EventFn emit, void *emit_ctx);

    /** @brief À appeler périodiquement : sauvegarde différée des contrôles en NVS. */
    void poll(int64_t now_ms);

    /** @brief Événements spontanés (EVT:CTRL,<id>,<valeur>) diffusés aux applis connectées. */
    void set_event_callback(EventFn cb, void *ctx) {
        event_cb_ = cb;
        event_ctx_ = ctx;
    }

    /** @brief Copie du profil IHM de la map active (appelable depuis la tâche IHM). */
    void hmi_snapshot(HmiProfile &out) const;
    /** @brief Change à chaque nouveau profil IHM (comparaison peu coûteuse par l'IHM). */
    uint32_t hmi_generation() const { return hmi_gen_.load(); }

    // --- Contrôles génériques (appelables depuis la tâche IHM) ---
    /** @brief Change à chaque nouvelle table de contrôles. */
    uint32_t ctrl_generation() const { return ctrl_gen_.load(); }
    uint8_t ctrl_count() const;
    /** @brief n-ième contrôle et sa valeur courante. */
    bool ctrl_at(uint8_t index, CtrlItem &out_item, float &out_value) const;
    bool ctrl_get(uint16_t id, float &out_value) const;
    /** @brief Règle un contrôle : Parameter RAM (Safeload) + mémorisation NVS. */
    esp_err_t ctrl_set(uint16_t id, float value);

private:
    /** @brief Recalcule le profil IHM de la map active (buffer DDMP validé ou nullptr). */
    void refresh_hmi(const uint8_t *buf, size_t len);
    /** @brief Bascule les réglages mémorisés sur ceux de `pending_hmi_` / `pending_ctrl_`. */
    void activate_pending_profile();
    /** @brief Source mémorisée absente de la map : première source disponible. */
    void clamp_source_to_pending();
    /** @brief Après rechargement : sélectionne la source mémorisée pour la nouvelle map. */
    void apply_source_after_reload();
    static void pre_apply_profile_cb(void *ctx);
    static void seed_from_hmi(cfg::AppConfig &cfg, void *ctx);

    /** @brief Prépare la table de contrôles de la map `buf` (pending_ctrl_). */
    void stage_ctrl(const uint8_t *buf, size_t len);
    /**
     * @brief Installe pending_ctrl_ pour le profil `profile_id`. Valeur conservée si un
     *        contrôle de même id / adresse / valeur initiale existait (map active si
     *        `carry_current`, sinon NVS), sinon valeur initiale de la map.
     */
    void activate_ctrl(uint32_t profile_id, bool carry_current);
    /** @brief Écrit tous les contrôles (appelé par AudioManager après EQ/délais, verrou audio tenu). */
    static void apply_all_controls_cb(void *ctx);
    void apply_all_controls();
    void save_ctrl_values_now();
    /** @brief Table entrée physique -> entrée du sélecteur, d'après les sources de la map. */
    void update_mux_map(const HmiProfile &p);
    static uint8_t mux_resolver_cb(uint8_t phys, void *ctx);
    bool fw_owns_addr(uint16_t addr) const;
    void emit_event(const char *line);

    void free_staging();
    void free_ram_map();
    /** @brief Map reçue (en flash, slot staging_slot_) ; nullptr si aucune. */
    const uint8_t *staging_data() const;
    /** @brief Map d'essai active (origine Ram, en flash, slot ram_slot_) ; nullptr si effacée. */
    const uint8_t *ram_map_data() const;
    void set_active_builtin();
    void set_active_ddmp(MapOrigin origin, const ddmp::DdmpHeader &hdr, size_t total_len,
                         uint32_t seq, const uint8_t *buf);

    /** @brief Lit `len` octets de la map active (usine embarquée, flash ou RAM). */
    esp_err_t read_active_bytes(size_t offset, uint8_t *out, size_t len) const;
    uint32_t shadow_crc32() const;

    esp_err_t handle_dspmap(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_begin(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_data(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_end(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_load(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_save(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_update(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_abort(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_default(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_info(char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_read(const char *arg, char *reply_buf, size_t reply_buf_sz);
    esp_err_t handle_dspparam(const char *arg, char *reply_buf, size_t reply_buf_sz);

    static esp_err_t loader_ddmp_cb(void *ctx);
    static esp_err_t loader_builtin_cb(void *ctx);

    dsp::Adau1701Dsp *dsp_ = nullptr;
    amp::Tas5760mAmp *amps_ = nullptr;
    audio::AudioManager *audio_ = nullptr;
    cfg::ConfigManager *config_ = nullptr;
    DspMapStore store_{};
    EventFn event_cb_ = nullptr;
    void *event_ctx_ = nullptr;

    // Réception d'une map : écrite directement dans un slot flash libre (aucun tampon en RAM,
    // seul l'en-tête de 64 octets est gardé ici car ses champs seq / CRC restent effacés en flash)
    bool staging_open_ = false;
    bool staging_committed_ = false;  // enregistrée par DSPMAP:SAVE avant DSPMAP:LOAD
    size_t staging_slot_ = 0;
    uint8_t staging_hdr_raw_[ddmp::kHeaderSize] = {};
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

    // Profil IHM de la map active (lu par la tâche IHM sous hmi_mutex_) et profil de travail
    HmiProfile hmi_{};
    HmiProfile pending_hmi_{};
    mutable SemaphoreHandle_t hmi_mutex_ = nullptr;
    std::atomic<uint32_t> hmi_gen_{0};

    // Contrôles génériques de la map active (sous ctrl_mutex_) et table de travail
    CtrlTable ctrl_{};
    CtrlTable pending_ctrl_{};
    float ctrl_vals_[kCtrlMaxItems] = {};
    uint32_t ctrl_profile_id_ = 0;
    bool ctrl_profile_known_ = false;
    bool ctrl_dirty_ = false;
    int64_t ctrl_dirty_since_ms_ = 0;
    mutable SemaphoreHandle_t ctrl_mutex_ = nullptr;
    std::atomic<uint32_t> ctrl_gen_{0};

    // Entrée physique (0..3) -> entrée du sélecteur DSP (HmiSource.mux_index de la map)
    std::atomic<uint8_t> mux_map_[4] = {{0}, {1}, {2}, {2}};

    // Map active
    MapOrigin active_origin_ = MapOrigin::Builtin;
    // Map d'essai (LOAD sans SAVE) : reste dans son slot flash, non enregistrée (pas de seq)
    bool ram_map_valid_ = false;
    size_t ram_slot_ = 0;
    uint8_t ram_hdr_raw_[ddmp::kHeaderSize] = {};
    uint32_t active_prog_digest_ = 0;  // programme DSP de la map active (DSPMAP:UPDATE)
    size_t flash_slot_offset_ = 0;    // slot flash de la map active (origine Flash)
    char active_name_[32] = "Duodeca Factory";
    uint32_t active_payload_crc32_ = 0;
    size_t active_len_ = 0;
    uint32_t active_seq_ = 0;
    uint16_t active_roles_ = 24;
    uint16_t active_version_ = 2;
    ddmp::DdmpMeta active_meta_{};
    bool flash_valid_ = false;
};

}  // namespace dsproamp::dspmap
