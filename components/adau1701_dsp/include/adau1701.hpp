#pragma once

#include <cstddef>
#include <cstdint>
#include "SigmaDSP_parameters.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace dsproamp::dsp {

inline constexpr uint8_t kNumEqBands = 19;
inline constexpr uint8_t kNumUserEqBands = 12;

inline constexpr uint16_t kCoreRegAddr = 0x081C;
inline constexpr uint16_t kSafeloadDataBase = 0x0810;
inline constexpr uint16_t kSafeloadAddrBase = 0x0815;
inline constexpr uint8_t kCoreRegIstMask = 0x20;  // Initiate Safeload Transfer (bit 5 octet bas)

inline constexpr size_t kMaxRoles = 64;

/** @brief Identifiants de rôles standard pour les maps DSP personnalisées (DDMP v1). */
namespace role_id {
inline constexpr uint16_t kEqBandBase = 1;  // 1..18
inline constexpr uint16_t kDelay1 = 32;
inline constexpr uint16_t kDelay2 = 33;
inline constexpr uint16_t kDelay3 = 34;
inline constexpr uint16_t kSourceMux = 40;
inline constexpr uint16_t kVolAnalogL = 48;
inline constexpr uint16_t kVolAnalogR = 49;
// Volume maître G/D (gain du DSP) : quand la map les porte, le volume et la balance passent par
// ces blocs (sortie analogique comprise) et les TAS5760M restent à 0 dB.
inline constexpr uint16_t kVolMasterL = 50;
inline constexpr uint16_t kVolMasterR = 51;
}  // namespace role_id

/** Niveau (dB) en dessous duquel le volume maître écrit un gain nul (mute). */
inline constexpr float kMasterMuteDb = -120.0f;

inline constexpr uint16_t kParamRamWords = 1024;
inline constexpr int32_t kMaxDelayTicks = 2048;

struct RoleEntry {
    uint16_t role_id = 0;
    uint16_t addr = 0;
    uint16_t word_count = 0;
    uint16_t limit = 0;  // rôles DELAY : délai max (échantillons) du tampon du bloc, 0 = 2048
};

// --- Enregistrements DDMP (types identiques à dsp_map::ddmp::RecordType et au format Python) ---
inline constexpr size_t kDdmpHeaderSize = 64;
inline constexpr size_t kDdmpMaxSize = 32768;
inline constexpr uint8_t kDdmpRecWrite = 1;
inline constexpr uint8_t kDdmpRecDelay = 2;
inline constexpr uint8_t kDdmpRecRole = 3;
inline constexpr uint8_t kDdmpRecMeta = 4;
inline constexpr uint8_t kDdmpRecDesign = 5;
inline constexpr uint8_t kDdmpRecHmi = 6;
inline constexpr uint8_t kDdmpRecCtrl = 7;

enum class DdmpCheck : uint8_t { Ok = 0, BadHeader, Truncated, BadRecord, UnknownRecord };

/**
 * @brief Vérifie en-tête et enregistrements d'une map avant tout accès au DSP (aucune écriture
 *        partielle si la map est refusée). Les enregistrements META, DESIGN, HMI et CTRL sont
 *        acceptés : ils servent aux applis et au service des maps, pas au DSP.
 */
DdmpCheck check_ddmp_records(const uint8_t *buf, size_t total_len);

/** @brief Map d'usine DDMP v2 embarquée dans le firmware (générée par tools/gen_builtin_map.py). */
const uint8_t *builtin_map_data();
size_t builtin_map_size();

enum class FilterType : uint8_t {
    Peaking = 0,
    Parametric = 1,
    LowShelf = 2,
    HighShelf = 3,
    Lowpass = 4,
    Highpass = 5,
    Bandpass = 6,
    Bandstop = 7,
    ButterworthLowpass = 8,
    ButterworthHighpass = 9,
    BesselLowpass = 10,
    BesselHighpass = 11,
};

enum class EqPhase : uint8_t {
    Deg0 = 0,
    Deg180 = 1,
};

enum class EqState : uint8_t {
    Off = 0,
    On = 1,
};

struct EqBandConfig {
    float Q = 1.41f;
    float S = 0.0f;
    float bandwidth = 0.0f;
    float boost = 0.0f;
    float freq = 1000.0f;
    float gain = 0.0f;
    FilterType filter_type = FilterType::Peaking;
    EqPhase phase = EqPhase::Deg0;
    EqState state = EqState::On;
};

// Coefficients en double précision, comme la référence Python (dsp_math.compute_biquad) : la
// conversion en 5.23 se fait sans passer par float, pour écrire les mêmes mots que l'appli compile.
struct BiquadCoeffs {
    double b0 = 1.0;
    double b1 = 0.0;
    double b2 = 0.0;
    double a1 = 0.0;
    double a2 = 0.0;
};

/**
 * @brief Configurations CoreRegister/HW (0x081C..0x0833) Single-Speed (0x1C) et Double-Speed (0x1D)
 *        conservant ADM=1 et DAM=1 (ADCs et DACs démutés).
 */
extern const uint8_t kDspCoreConfig[2][HARDWARE_CONF_SIZE];

/** @brief Calcule les coefficients biquad RBJ pour une bande EQ à la fréquence fs_hz. */
BiquadCoeffs compute_biquad(const EqBandConfig &band, float sample_rate_hz);

/**
 * @brief Convertit une valeur [-16.0, +16.0) au format ADAU1701 5.23 sur 28 bits (masqué, comme les
 *        mots des maps). Arrondi au pair le plus proche : identique à `fixedpoint.float_to_523`.
 */
int32_t float_to_5_23(double value);

/** @brief Gain en dB -> mot 5.23 linéaire ; <= -120 dB : 0 (coupé). Comme `controls.encode_value`. */
int32_t db_to_5_23(double db);

/**
 * @brief Délai en ms -> échantillons à `fs_hz`, tronqué et borné à [0, kMaxDelayTicks], comme
 *        l'ampli de référence de l'appli (mock_transport._apply_delay).
 */
int32_t delay_ms_to_ticks(double ms, double fs_hz);

/**
 * @brief Pilote I2C natif ESP-IDF du DSP Analog Devices ADAU1701 (0x34).
 */
class Adau1701Dsp {
public:
    Adau1701Dsp();
    ~Adau1701Dsp();

    Adau1701Dsp(const Adau1701Dsp &) = delete;
    Adau1701Dsp &operator=(const Adau1701Dsp &) = delete;

    esp_err_t init();
    esp_err_t probe();
    esp_err_t deinit();

    bool is_present() const { return present_; }
    void set_sample_rate_hz(float fs_hz) { fs_hz_ = fs_hz; }
    float sample_rate_hz() const { return fs_hz_; }

    /** @brief Charge la map d'usine intégrée et installe la table des rôles builtin. */
    esp_err_t load_program();

    /**
     * @brief Exécute un buffer DDMP v1 déjà validé (WRITE, DELAY, installation ROLE)
     *        sous protection du mutex DSP.
     */
    esp_err_t load_ddmp_buffer(const uint8_t *ddmp_buf, size_t total_len);

    /**
     * @brief Écrit une transaction ou un bloc de mots bruts vers le DSP.
     *        - len == word_size (<= 32) : transaction I2C unique.
     *        - len > word_size (1 <= word_size <= 8, len % word_size == 0) : mot par mot.
     */
    esp_err_t write_raw_transaction(uint16_t addr, const uint8_t *data,
                                    uint16_t len, uint8_t word_size);

    /** @brief Installe une table de rôles personnalisée (réinitialise le suivi des logs). */
    void set_role_table(const RoleEntry *roles, size_t count);

    /** @brief Restaure la table des rôles de la map d'usine embarquée (DDMP). */
    void use_builtin_roles();

    /**
     * @brief Installe la table des rôles d'un buffer DDMP validé SANS recharger le DSP
     *        (DSPMAP:UPDATE : même programme, rôles éventuellement réassignés).
     */
    void install_roles_from_ddmp(const uint8_t *ddmp_buf, size_t total_len);

    /** @brief Résout l'adresse et le nombre de mots d'un rôle dans la table active. */
    bool role_addr(uint16_t role_id, uint16_t *out_addr, uint16_t *out_words = nullptr) const;
    size_t role_count() const;

    /**
     * @brief Configure le mode Single-Speed / Double-Speed sur l'ADAU1701.
     *
     * Limitation connue : réécrit les 24 octets complets de kDspCoreConfig d'usine
     * (registres 0x081C..0x0833 / hw_config), ce qui écrase un éventuel hw_config
     * personnalisé issu d'une map DDMP si la fréquence bascule.
     */
    esp_err_t set_double_speed(bool double_speed);

    esp_err_t set_mux(uint16_t param_addr, uint8_t input_index);

    /** @brief Sélectionne la source sur le MUX via le rôle 40 (SOURCE_MUX). */
    esp_err_t set_source_mux(uint8_t input_index);

    /** @brief Applique une bande EQ (band_index 1..18, 0 ignoré) via les rôles 1..18. */
    esp_err_t apply_eq_band(uint8_t band_index, const EqBandConfig &band);

    /** @brief Applique un délai audio en ms sur une cellule (delay_cell 1..3) via les rôles 32..34. */
    esp_err_t set_delay_ms(uint8_t delay_cell, float delay_ms);

    /** @brief Règle le volume analogique DSP (bit0=L, bit1=R) via les rôles 48..49. */
    esp_err_t set_analog_volume_db(uint8_t channel_mask, float gain_db);

    /** @brief Réapplique le dernier volume analogique mémorisé en RAM après rechargement DSP. */
    esp_err_t reapply_analog_volume();

    /**
     * @brief Volume analogique actuellement en Parameter RAM (copie shadow) pour la voie
     *        `channel` (0 = G / rôle 48, 1 = D / rôle 49). false si le rôle est absent de la map.
     */
    bool read_analog_volume_db(uint8_t channel, float *out_db) const;

    /** @brief true si la map active porte le rôle de volume analogique de la voie (0 = G, 1 = D). */
    bool has_analog_volume(uint8_t channel) const;

    /** @brief true si la map active porte au moins un rôle de volume maître (50 / 51). */
    bool has_master_volume() const;

    /**
     * @brief Écrit le volume maître G/D (rôles 50/51, mot 0 du bloc, gain linéaire 5.23).
     *        Un niveau <= kMasterMuteDb écrit 0 (coupé). Sans journal si le rôle est absent :
     *        ESP_ERR_NOT_SUPPORTED si aucune des deux voies n'existe dans la map.
     */
    esp_err_t set_master_volume_db(float left_db, float right_db);

    /**
     * @brief Écriture sécurisée via registres Safeload (0x0810..0x0819).
     *
     * Relit impérativement CoreRegister (0x081C) avant d'appliquer le masque IST (0x20)
     * sur l'octet de poids faible afin de préserver les bits ADM, DAM, CR et SR[1:0].
     */
    esp_err_t safeload_write(uint16_t start_param_addr, const int32_t *words_5_23, size_t count);

    esp_err_t write_register(uint16_t reg_addr, const uint8_t *data, size_t len);
    esp_err_t read_register(uint16_t reg_addr, uint8_t *data, size_t len);

    /**
     * @brief Copie (shadow) de la Parameter RAM : initialisée au chargement d'une map,
     *        tenue à jour à chaque écriture Safeload (rôles firmware et DSPPARAM).
     *        Sert à la relecture par les applis (DSPPARAM:READ / CRC) et au COMMIT flash.
     */
    void read_param_shadow(uint16_t start_addr, int32_t *out_words, size_t count) const;

    /** @brief Copie la table des rôles active (retourne le nombre d'entrées copiées). */
    size_t copy_roles(RoleEntry *out, size_t max_count) const;

private:
    void install_roles_from_ddmp_unlocked(const uint8_t *ddmp_buf, size_t total_len);
    esp_err_t load_legacy_program_unlocked();
    void use_legacy_builtin_roles_unlocked();

    bool lock_dsp() const;
    void unlock_dsp() const;

    esp_err_t write_register_unlocked(uint16_t reg_addr, const uint8_t *data, size_t len);
    esp_err_t read_register_unlocked(uint16_t reg_addr, uint8_t *data, size_t len);
    esp_err_t write_register_block_unlocked(uint16_t start_addr, const uint8_t *data,
                                            size_t total_bytes, uint8_t word_size);
    esp_err_t write_raw_transaction_unlocked(uint16_t addr, const uint8_t *data,
                                             uint16_t len, uint8_t word_size);
    esp_err_t safeload_write_unlocked(uint16_t start_param_addr, const int32_t *words_5_23,
                                      size_t count);

    void set_role_table_unlocked(const RoleEntry *roles, size_t count);
    void use_builtin_roles_unlocked();
    bool find_role_unlocked(uint16_t role_id, uint16_t *out_addr, uint16_t *out_words) const;
    bool resolve_role_or_log_unlocked(uint16_t role_id, uint16_t min_words, uint16_t &out_addr);
    uint16_t eq_band_to_addr(uint8_t band_index);

    i2c_master_dev_handle_t i2c_dev_ = nullptr;
    mutable SemaphoreHandle_t dsp_mutex_ = nullptr;
    bool present_ = false;
    float fs_hz_ = 48000.0f;

    RoleEntry roles_[kMaxRoles] = {};
    size_t role_count_ = 0;
    int32_t param_shadow_[kParamRamWords] = {};
    uint64_t missing_logged_mask_ = 0;
    bool missing_high_logged_ = false;

    bool has_analog_vol_l_ = false;
    bool has_analog_vol_r_ = false;
    float analog_vol_l_db_ = 0.0f;
    float analog_vol_r_db_ = 0.0f;
};

}  // namespace dsproamp::dsp
