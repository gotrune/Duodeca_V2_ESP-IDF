#pragma once

/**
 * @file hmi_profile.hpp
 * @brief Ce que l'écran de l'ampli (TFT / LCD 16x2) doit afficher pour la map DSP active.
 *
 * Construit à partir de l'enregistrement REC_HMI (= 6) généré par l'appli PC
 * (duodeca_dsp/dspmap/hmi.py, format décrit dans docs/06_PROTOCOLE_DSPMAP.md §2.6) ou, pour une
 * map qui n'en contient pas, déduit de sa table de rôles avec les libellés historiques.
 */

#include <cstddef>
#include <cstdint>
#include "ddmp_constants.hpp"

namespace dsproamp::dspmap {

inline constexpr uint8_t kHmiVersion = ddmp_spec::kContentVersionHmi;  // ddmp_spec.json
inline constexpr size_t kHmiLabelLen = 17;  // 16 caractères + '\0'
inline constexpr size_t kHmiMaxItems = 26;  // 18 bandes + 3 délais + source + 2 volumes (+ marge)
inline constexpr size_t kHmiMaxSources = 4;

enum class HmiGroup : uint8_t {
    Eq = 0,      // bandes utilisateur (rôles 1..12)
    Filter = 1,  // filtres de sortie / crossover (rôles 13..18)
    Delay = 2,
    Source = 3,
    Volume = 4,
};

/** @brief Valeurs initiales d'une bande (type = dsp::FilterType, identique à l'appli). */
struct HmiEqDefault {
    uint8_t type = 0;
    uint8_t enabled = 0;
    float freq = 1000.0f;
    float q = 0.707f;
    float gain = 0.0f;
    float boost = 0.0f;
    float s = 0.707f;
    float bandwidth = 2.0f;
};

struct HmiItem {
    uint16_t role_id = 0;
    HmiGroup group = HmiGroup::Eq;
    char label[kHmiLabelLen] = {};
    bool has_default = false;
    HmiEqDefault eq{};      // groupes Eq / Filter
    float delay_ms = 0.0f;  // groupe Delay
    uint16_t delay_limit = 0;  // échantillons max (champ `limit` du ROLE), 0 = 2048
};

struct HmiSource {
    uint8_t mux_index = 0;
    uint8_t phys_input = 0;  // 0=Analogique, 1=Bluetooth, 2=USB, 3=SPDIF (AppConfig.src)
    char label[kHmiLabelLen] = {};
};

struct HmiProfile {
    bool embedded = false;       // true : REC_HMI présent dans la map
    uint32_t profile_id = 0;     // clé des réglages mémorisés pour cette map
    uint32_t defaults_crc = 0;   // change si l'appli envoie de nouvelles valeurs initiales
    uint32_t generation = 0;     // incrémenté à chaque changement (pour l'IHM)
    char map_name[32] = {};

    uint8_t item_count = 0;
    HmiItem items[kHmiMaxItems]{};

    uint8_t source_count = 0;
    HmiSource sources[kHmiMaxSources]{};
    bool has_initial_source = false;
    uint8_t initial_source = 0;

    const HmiItem *find(uint16_t role_id) const;
    uint8_t count(HmiGroup group) const;
    /** @brief n-ième élément du groupe (ordre croissant des rôles), nullptr si absent. */
    const HmiItem *nth(HmiGroup group, uint8_t n) const;
    bool has_source(uint8_t phys_input) const;
};

/** @brief Libellés historiques (maps sans REC_HMI). */
const char *default_eq_label(uint8_t band, char *buf, size_t buf_sz);
const char *default_delay_label(uint8_t cell);
const char *default_source_label(uint8_t phys_input);

/**
 * @brief Construit le profil de la map `buf` (DDMP déjà validée).
 *        REC_HMI s'il est présent et lisible, sinon profil de repli déduit des rôles.
 *        Les limites des délais (ROLE.limit) sont toujours reprises de la table des rôles.
 */
void build_hmi_profile(const uint8_t *buf, size_t len, HmiProfile &out);

/** @brief Profil de la map d'usine historique (24 rôles, sans buffer DDMP relisible). */
void build_legacy_profile(HmiProfile &out);

/** @brief Parse un enregistrement REC_HMI seul (false si invalide ; `out` est alors inchangé). */
bool parse_hmi_record(const uint8_t *data, size_t len, HmiProfile &out);

}  // namespace dsproamp::dspmap
