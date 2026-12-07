#pragma once

/**
 * @file ctrl_table.hpp
 * @brief Contrôles génériques d'une map (enregistrement CTRL = 7) : réglages de blocs sans rôle
 *        firmware que l'écran et les applis peuvent piloter.
 *
 * La map décrit, pour chaque réglage exposé, l'adresse Parameter RAM et la conversion à
 * appliquer. Le firmware ne modifie jamais la map : il écrit la Parameter RAM (Safeload) et
 * mémorise les valeurs en NVS. Format : docs/06_PROTOCOLE_DSPMAP.md §2.7 et
 * duodeca_dsp/dspmap/controls.py (implémentation de référence, mêmes conversions).
 */

#include <cstddef>
#include <cstdint>
#include "ddmp_constants.hpp"
#include "filter_codec.hpp"

namespace dsproamp::dspmap {

inline constexpr uint8_t kCtrlVersion = ddmp_spec::kContentVersionCtrl;  // ddmp_spec.json
inline constexpr size_t kCtrlMaxItems = 64;
inline constexpr uint16_t kCtrlIdBase = 256;
inline constexpr uint16_t kMaxCtrlRecordLen = 4096;
inline constexpr size_t kCtrlLabelLen = 17;  // 16 caractères + '\0'

enum class CtrlFamily : uint8_t {
    GainDb = 1,   // dB -> 5.23 linéaire (+ décalage)
    Bool = 2,     // 0/1 -> 5.23, entier ou signe ±1.0
    Index = 3,    // entier 0..N-1
    DelayMs = 4,  // ms -> échantillons (fs courante), borné par la limite du bloc
    FilterFreq = 5,  // Hz -> coefficients du filtre recalculés (fs courante), plusieurs mots
    CompThreshold = 6,  // seuil dB -> table de 34 mots du compresseur RMS (ratio dans l'extra)
};

/** Mots de la table du compresseur RMS MonoAlg (-90 .. +9 dB, pas de 3 dB). */
inline constexpr size_t kCompLutWords = 34;

/** Mots Parameter RAM au plus pour un contrôle (table du compresseur : 34, filtre d'ordre 12 : 30). */
inline constexpr size_t kCtrlMaxWords = 40;
static_assert(kCtrlMaxWords >= filt::kMaxFilterWords && kCtrlMaxWords >= kCompLutWords, "kCtrlMaxWords");

enum class CtrlBoolEnc : uint8_t {
    Fixed523 = 0,
    Integer = 1,
    Sign = 2,
};

inline constexpr uint8_t kCtrlFlagVisible = 0x01;

struct CtrlItem {
    uint16_t id = 0;
    CtrlFamily family = CtrlFamily::GainDb;
    uint8_t flags = 0;
    uint16_t addr = 0;
    uint8_t word_count = 1;
    uint8_t group = 0;
    float min = 0.0f;
    float max = 0.0f;
    float step = 1.0f;
    float def = 0.0f;
    char label[kCtrlLabelLen] = {};
    float gain_offset_db = 0.0f;
    CtrlBoolEnc bool_enc = CtrlBoolEnc::Fixed523;
    bool bool_inverted = false;
    uint16_t delay_limit = 0;
    filt::FilterSpec filter{};
    float comp_ratio = 1.0f;  // CompThreshold

    float clamp(float v) const;
};

struct CtrlTable {
    uint8_t count = 0;
    CtrlItem items[kCtrlMaxItems]{};

    const CtrlItem *find(uint16_t id) const;
    int index_of(uint16_t id) const;
    /** @brief true si `addr` appartient à un contrôle de la table. */
    bool owns_addr(uint16_t addr) const;
};

/**
 * @brief Parse et valide un enregistrement CTRL. `reserved` (optionnel) : adresses déjà
 *        possédées par les rôles (refusées). false si invalide (`out` vidé).
 */
bool parse_ctrl_record(const uint8_t *data, size_t len, CtrlTable &out,
                       bool (*reserved)(uint16_t addr, void *ctx) = nullptr, void *ctx = nullptr);

/**
 * @brief Extrait et valide l'enregistrement CTRL d'une map DDMP validée (table vide si absent).
 *        Les adresses des rôles de la même map sont refusées. false si CTRL présent mais invalide.
 */
bool build_ctrl_table(const uint8_t *ddmp_buf, size_t len, CtrlTable &out);

/**
 * @brief Mot(s) Parameter RAM pour la valeur `value` (bornée) à la fréquence `fs_hz`.
 *        Retourne le nombre de mots écrits dans `out_words` (0 si erreur).
 */
size_t encode_ctrl_value(const CtrlItem &item, float value, float fs_hz, int32_t *out_words, size_t cap);

/** @brief Texte court : « -6.0 dB », « On », « 2 », « 3.5 ms », « 120 Hz ». */
void format_ctrl_value(const CtrlItem &item, float value, char *out, size_t out_sz);

}  // namespace dsproamp::dspmap
