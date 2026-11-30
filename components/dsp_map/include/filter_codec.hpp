#pragma once

/**
 * @file filter_codec.hpp
 * @brief Recalcul des coefficients des filtres exposés en contrôle (famille CTRL FILTER_FREQ = 5).
 *
 * Portage exact (double précision) de la référence Python `duodeca_dsp/library/dsp_math.py`
 * (`compute_biquad`, `compute_first_order_coeffs`, `compute_nth_order_biquads`) et de l'ordre des
 * mots de `registry.compute_params`. Sans dépendance ESP-IDF : compilé aussi sur PC par
 * `tests/test_ctrl_codec_cpp.py`, qui compare les mots au Python.
 */

#include <cstddef>
#include <cstdint>

namespace dsproamp::dspmap::filt {

enum class FilterKind : uint8_t {
    Biquad = 0,      // 1 biquad (EQ1940Single / EQ1940Dual à 1 bande) : 5 mots b0 b1 b2 a1 a2
    FirstOrder = 1,  // FistOrderSingle : 3 mots b0 b1 a1
    NthOrder = 2,    // NthOrderDouble : 5 mots par étage
    Crossover = 3,   // CrossoverFilter2WayAlgDP : 21 mots (inversion + 4 biquads b0 b1 a1 b2 a2)
};

inline constexpr uint8_t kFlagPhaseInv = 0x01;
inline constexpr uint8_t kFlagHighpass = 0x02;  // NthOrder / FirstOrder : passe-haut
inline constexpr uint8_t kFlagEnabled = 0x04;
inline constexpr size_t kMaxFilterWords = 32;   // ordre 12 : 6 étages x 5 mots = 30
inline constexpr size_t kFilterExtraLen = 28;   // octets de l'extra CTRL

struct FilterSpec {
    FilterKind kind = FilterKind::Biquad;
    uint8_t a = 0;      // Biquad : code de type (0..11) ; NthOrder : famille (0 Butterworth, 1 Cheb 1, 2 Cheb 2) ;
                        // Crossover : 1 = voie basse inversée
    uint8_t b = 0;      // NthOrder : ordre (2..12)
    uint8_t flags = kFlagEnabled;
    float q = 1.41f;
    float boost = 0.0f;
    float gain = 0.0f;  // dB
    float s = 1.0f;
    float bw = 2.0f;
    float ripple = 1.0f;
};

/** Nombre de mots Parameter RAM du filtre (0 si la description est invalide). */
size_t filter_word_count(const FilterSpec &spec);

/** Lit / écrit l'extra CTRL (kFilterExtraLen octets, little-endian). */
bool parse_filter_extra(const uint8_t *x, size_t len, FilterSpec &out);

/**
 * Mots 5.23 (28 bits utiles) du filtre à la fréquence `freq_hz` et à `fs_hz`.
 * Retourne le nombre de mots écrits (0 si `cap` est trop petit ou la description invalide).
 */
size_t encode_filter(const FilterSpec &spec, double freq_hz, double fs_hz, int32_t *out, size_t cap);

/** float -> 5.23 sur 28 bits, arrondi au pair le plus proche (comme `fixedpoint.float_to_523`). */
int32_t to_523(double value);

}  // namespace dsproamp::dspmap::filt
