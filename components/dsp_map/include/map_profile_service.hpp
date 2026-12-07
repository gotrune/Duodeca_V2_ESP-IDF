#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include "audio_manager.hpp"
#include "config_manager.hpp"
#include "ctrl_service.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "hmi_profile.hpp"

namespace dsproamp::dspmap {

/**
 * @brief Profil écran (IHM) de la map active et réglages mémorisés PAR MAP.
 *
 * Partie de DspMapService (TODO 2.1). Cycle d'un changement de map :
 *   stage() / stage_legacy()      profil de la map qui va être chargée (profil de travail) ;
 *   activate_pending()            bascule réglages EQ / délais / source et contrôles sur ce profil
 *                                 (appelé par AudioManager avant d'écrire EQ / délais) ;
 *   publish()                     la map est active : profil lu par la tâche IHM ;
 *   apply_source_after_reload()   sélectionne la source mémorisée pour la nouvelle map.
 * snapshot() / generation() sont appelables depuis la tâche IHM (verrou interne).
 */
class MapProfileService {
public:
    MapProfileService() = default;
    MapProfileService(const MapProfileService &) = delete;
    MapProfileService &operator=(const MapProfileService &) = delete;

    void init(audio::AudioManager *audio, cfg::ConfigManager *config, CtrlService *ctrl);

    /** @brief Profil de travail d'après la map `buf` (DDMP validé). */
    void stage(const uint8_t *buf, size_t len) { build_hmi_profile(buf, len, pending_); }
    /** @brief Profil de travail déduit des rôles (map sans enregistrement HMI). */
    void stage_legacy() { build_legacy_profile(pending_); }
    /** @brief Profil de travail = profil publié. */
    void stage_from_active() { pending_ = active_; }

    /** @brief Bascule les réglages mémorisés (config + contrôles) sur le profil de travail. */
    void activate_pending();
    static void activate_pending_cb(void *ctx) { static_cast<MapProfileService *>(ctx)->activate_pending(); }

    /** @brief Map active mise à jour sans rechargement (DSPMAP:UPDATE) : réglages conservés. */
    void rekey_active();

    /** @brief Publie le profil de la map active (`buf` == nullptr : profil déduit des rôles). */
    void publish(const uint8_t *buf, size_t len, const char *map_name);
    void snapshot(HmiProfile &out) const;
    uint32_t generation() const { return gen_.load(); }
    /** @brief Profil de réglages de la map active (tâche du service seulement). */
    uint32_t active_profile_id() const { return active_.profile_id; }

    void apply_source_after_reload();
    /** @brief Entrée physique (0..3) -> entrée du sélecteur DSP de la map active. */
    static uint8_t mux_resolver_cb(uint8_t phys, void *ctx);

private:
    static void seed_from_hmi(cfg::AppConfig &cfg, void *ctx);
    void clamp_source_to_pending();
    void update_mux_map(const HmiProfile &p);
    void lock() const;
    void unlock() const;

    audio::AudioManager *audio_ = nullptr;
    cfg::ConfigManager *config_ = nullptr;
    CtrlService *ctrl_ = nullptr;

    HmiProfile active_{};
    HmiProfile pending_{};
    mutable SemaphoreHandle_t mutex_ = nullptr;
    std::atomic<uint32_t> gen_{0};
    // Entrée physique (0..3) -> entrée du sélecteur DSP (HmiSource.mux_index de la map)
    std::atomic<uint8_t> mux_map_[4] = {{0}, {1}, {2}, {2}};
};

}  // namespace dsproamp::dspmap
