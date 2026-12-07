#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include "adau1701.hpp"
#include "audio_manager.hpp"
#include "ctrl_table.hpp"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace dsproamp::dspmap {

/**
 * @brief Contrôles génériques de la map active (enregistrement CTRL) : valeurs courantes, écriture
 *        en Parameter RAM, mémorisation PAR MAP en NVS (namespace « dspctrl »), commandes CTRL:.
 *
 * Partie de DspMapService (TODO 2.1) : le service décide quand une map change ; cette classe garde
 * les valeurs. Lecture possible depuis la tâche IHM (verrou interne).
 */
class CtrlService {
public:
    using EventFn = void (*)(const char *line, void *ctx);

    static constexpr int64_t kSaveDelayMs = 2000;
    static constexpr size_t kMaxProfiles = 6;

    CtrlService() = default;
    CtrlService(const CtrlService &) = delete;
    CtrlService &operator=(const CtrlService &) = delete;

    void init(dsp::Adau1701Dsp *dsp, audio::AudioManager *audio);
    void set_event_callback(EventFn cb, void *ctx) {
        event_cb_ = cb;
        event_ctx_ = ctx;
    }

    /** @brief Prépare la table de la map `buf` (invalide -> aucun contrôle). */
    void stage(const uint8_t *buf, size_t len);
    /** @brief Comme stage(), mais signale un enregistrement CTRL invalide (DSPMAP:END). */
    bool stage_checked(const uint8_t *buf, size_t len);
    /**
     * @brief Installe la table préparée pour le profil `profile_id`. Valeur conservée si un contrôle
     *        de même id / adresse / valeur initiale existait (map active si `carry_current`, sinon NVS).
     */
    void activate(uint32_t profile_id, bool carry_current);
    /** @brief Écrit tous les contrôles (appelé par AudioManager après EQ/délais, verrou audio tenu). */
    void apply_all();
    static void apply_all_cb(void *ctx) { static_cast<CtrlService *>(ctx)->apply_all(); }
    /** @brief Sauvegarde différée : à appeler périodiquement. */
    void poll(int64_t now_ms);
    void save_now();

    uint32_t generation() const { return gen_.load(); }
    uint8_t count() const;
    bool at(uint8_t index, CtrlItem &out_item, float &out_value) const;
    bool get(uint16_t id, float &out_value) const;
    /** @brief Règle un contrôle : Parameter RAM (Safeload) + mémorisation NVS + EVT:CTRL. */
    esp_err_t set(uint16_t id, float value);
    /** @brief Vrai si `addr` appartient à un contrôle (refusée à DSPPARAM). */
    bool owns_addr(uint16_t addr) const;

    /** @brief Ligne « CTRL: » (LIST / GET / SET) ; chaque ligne de réponse est passée à `emit`. */
    esp_err_t handle_line(const char *line, EventFn emit, void *emit_ctx);

private:
    void lock() const;
    void unlock() const;

    dsp::Adau1701Dsp *dsp_ = nullptr;
    audio::AudioManager *audio_ = nullptr;
    EventFn event_cb_ = nullptr;
    void *event_ctx_ = nullptr;

    CtrlTable table_{};
    CtrlTable pending_{};
    float vals_[kCtrlMaxItems] = {};
    uint32_t profile_id_ = 0;
    bool profile_known_ = false;
    bool dirty_ = false;
    int64_t dirty_since_ms_ = 0;
    mutable SemaphoreHandle_t mutex_ = nullptr;
    std::atomic<uint32_t> gen_{0};
};

}  // namespace dsproamp::dspmap
