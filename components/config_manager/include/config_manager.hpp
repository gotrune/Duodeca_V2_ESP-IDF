#pragma once

#include <cstdint>
#include "config_schema.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace dsproamp::cfg {

struct NvsStats {
    uint32_t saves_count = 0;
    uint32_t keys_written = 0;
    uint32_t pending_mask = 0;
    int64_t last_save_ms = 0;
    bool first_boot_applied = false;
    bool task_running = false;
};

/**
 * @brief Gestionnaire de configuration persistante en Flash NVS avec
 *        détection de premier démarrage et tâche de sauvegarde paresseuse anti-usure.
 */
class ConfigManager {
public:
    static constexpr uint32_t kSaveDebounceMs = 2000;

    ConfigManager() = default;
    ~ConfigManager();

    ConfigManager(const ConfigManager &) = delete;
    ConfigManager &operator=(const ConfigManager &) = delete;

    esp_err_t init_nvs();
    esp_err_t load_all();
    void load_factory_defaults();

    void mark_dirty(SaveMask mask);
    void clear_dirty();
    uint32_t pending_dirty_mask() const;
    esp_err_t flush_pending();
    esp_err_t save_all_now();
    esp_err_t factory_reset();

    esp_err_t start_lazy_saver_task(BaseType_t core_id = 1, UBaseType_t priority = 2);
    esp_err_t stop_lazy_saver_task();
    bool is_saver_running() const { return saver_task_handle_ != nullptr; }
    NvsStats get_stats() const;

    static constexpr uint32_t kLockTimeoutMs = 200;

    /**
     * @brief Modification verrouillée de la configuration : `fn(AppConfig &)` puis mark_dirty(mask)
     *        (sauvegarde NVS différée). Seule façon de modifier la configuration hors démarrage.
     * @return ESP_OK, ou ESP_ERR_TIMEOUT (journalisé) si le verrou n'a pas été obtenu.
     */
    template <typename Fn>
    esp_err_t update(SaveMask mask, Fn &&fn, uint32_t timeout_ms = kLockTimeoutMs) {
        if (!lock(timeout_ms, "update")) {
            return ESP_ERR_TIMEOUT;
        }
        fn(config_);
        unlock();
        if (mask != SaveMask::None) {
            mark_dirty(mask);
        }
        return ESP_OK;
    }

    /** @brief Lecture verrouillée : `fn(const AppConfig &)`. false (journalisé) si verrou non obtenu. */
    template <typename Fn>
    bool read(Fn &&fn, uint32_t timeout_ms = kLockTimeoutMs) const {
        if (!lock(timeout_ms, "read")) {
            return false;
        }
        fn(static_cast<const AppConfig &>(config_));
        unlock();
        return true;
    }

    /** @brief Copie verrouillée de toute la configuration. */
    bool snapshot(AppConfig &out, uint32_t timeout_ms = kLockTimeoutMs) const {
        return read([&](const AppConfig &c) { out = c; }, timeout_ms);
    }

    /** @brief Accès direct SANS verrou : réservé à l'initialisation (une seule tâche). */
    const AppConfig &config() const { return config_; }

    /**
     * @brief Rappel appelé à chaque modification de réglage (mark_dirty), depuis la tâche
     *        appelante. Utilisé pour notifier les applis connectées (EVT:STATE).
     *        Le rappel doit être court et non bloquant.
     */
    using ChangeCallback = void (*)(uint32_t mask, void *user_ctx);

    /** @brief Écrit les valeurs initiales d'une map (EQ, délais, source) dans `cfg`. */
    using MapSeedFn = void (*)(AppConfig &cfg, void *ctx);

    /**
     * @brief Bascule les réglages EQ / délais / source sur ceux de la map `profile_id`.
     *
     * - même map qu'avant : rien ne change, sauf si l'appli a envoyé de nouvelles valeurs
     *   initiales (`defaults_crc` différent) : elles sont alors appliquées ;
     * - autre map : les réglages courants sont rangés sous la map sortante, puis ceux de la
     *   map entrante sont restaurés ou, map jamais vue, initialisés par `seed` ;
     * - aucune map mémorisée (mise à jour depuis un firmware sans réglages par map) : les
     *   réglages courants deviennent ceux de cette map.
     * `seed` peut être nullptr (map sans valeurs initiales : réglages courants conservés).
     * Appelé pendant le rechargement DSP, AVANT la réécriture des rôles.
     */
    esp_err_t activate_map_profile(uint32_t profile_id, uint32_t defaults_crc,
                                   MapSeedFn seed, void *seed_ctx, bool *out_changed = nullptr);

    /** @brief Nouvelle identité pour la map active (libellés mis à jour), réglages conservés. */
    esp_err_t rekey_map_profile(uint32_t profile_id, uint32_t defaults_crc);

    uint32_t active_map_profile() const { return map_profile_id_; }
    void set_change_callback(ChangeCallback cb, void *user_ctx) {
        change_cb_ = cb;
        change_cb_ctx_ = user_ctx;
    }

private:
    bool lock(uint32_t timeout_ms, const char *what) const;
    void unlock() const;

    ChangeCallback change_cb_ = nullptr;
    void *change_cb_ctx_ = nullptr;

    static void lazy_saver_task_entry(void *arg);
    void lazy_saver_loop();

    AppConfig config_{};
    SemaphoreHandle_t state_mutex_ = nullptr;
    mutable portMUX_TYPE dirty_lock_ = portMUX_INITIALIZER_UNLOCKED;

    uint32_t dirty_mask_ = 0;
    int64_t last_modif_ms_ = 0;
    bool nvs_ready_ = false;
    bool first_boot_applied_ = false;

    uint32_t saves_count_ = 0;
    uint32_t keys_written_ = 0;
    int64_t last_save_ms_ = 0;

    esp_err_t load_map_profile_state();

    bool map_profile_loaded_ = false;
    bool map_profile_known_ = false;
    uint32_t map_profile_id_ = 0;
    uint32_t map_profile_crc_ = 0;

    TaskHandle_t saver_task_handle_ = nullptr;
    volatile bool stop_saver_ = false;
};

}  // namespace dsproamp::cfg
