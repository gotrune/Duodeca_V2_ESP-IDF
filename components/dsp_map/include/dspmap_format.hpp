#pragma once

#include <cstddef>
#include <cstdint>
#include "ddmp_constants.hpp"  // source unique : Python/duodeca_dsp/dspmap/ddmp_spec.json

namespace dsproamp::dspmap::ddmp {

namespace spec = dsproamp::ddmp_spec;

inline constexpr uint8_t kMagic[4] = {spec::kMagic[0], spec::kMagic[1], spec::kMagic[2], spec::kMagic[3]};
inline constexpr uint16_t kVersion = spec::kVersion;        // version écrite par l'appli (DDMP v2 auto-descriptive)
inline constexpr uint16_t kVersionMin = spec::kVersionMin;  // les maps v1 restent acceptées
inline constexpr uint16_t kHeaderSize = spec::kHeaderSize;
inline constexpr size_t kMaxMapSize = spec::kMaxMapSize;    // = taille d'un slot flash (partition dspmap 2 x 32 Ko)
inline constexpr uint16_t kMaxParamRamAddr = spec::kMaxParamRamAddr;
inline constexpr uint8_t kMaxSampleRateMode = spec::kMaxSampleRateMode;  // 0 = 44,1/48 kHz, 1 = 88,2/96 kHz

inline constexpr uint8_t kFlagHasRoles = spec::kFlagHasRoles;
inline constexpr uint8_t kFlagHasMeta = spec::kFlagHasMeta;
inline constexpr uint8_t kFlagHasDesign = spec::kFlagHasDesign;
inline constexpr uint8_t kFlagHasHmi = spec::kFlagHasHmi;
inline constexpr uint8_t kFlagHasCtrl = spec::kFlagHasCtrl;

enum class RecordType : uint8_t {
    Write = spec::kRecWrite,
    Delay = spec::kRecDelay,
    Role = spec::kRecRole,
    Meta = spec::kRecMeta,      // charge DSP + familles de fréquences autorisées (20 octets)
    Design = spec::kRecDesign,  // schéma compressé (zlib + JSON) : stocké tel quel, jamais interprété
    Hmi = spec::kRecHmi,        // description de l'écran (libellés, rôles présents, valeurs initiales)
    Ctrl = spec::kRecCtrl,      // contrôles génériques réglables depuis l'ampli : ctrl_table.hpp
};

inline constexpr uint16_t kMaxHmiRecordLen = spec::kLenMaxHmi;
inline constexpr uint16_t kMaxCtrlRecordLen = spec::kLenMaxCtrl;

inline constexpr uint16_t kRoleV1Len = spec::kLenRoleV1;  // role_id, word_count
inline constexpr uint16_t kRoleV2Len = spec::kLenRoleV2;  // role_id, word_count, limit
inline constexpr uint16_t kMetaLen = spec::kLenMeta;

/** @brief Familles de fréquences autorisées par une map (champ META.max_rate_family). */
inline constexpr uint8_t kRateFamily48kOnly = spec::kRateFamily48kOnly;   // programme > 512 instructions
inline constexpr uint8_t kRateFamilyUpTo96k = spec::kRateFamilyUpTo96k;

struct DdmpHeader {
    char magic[4] = {};
    uint16_t version = 0;
    uint16_t header_size = 0;
    uint32_t payload_len = 0;
    uint32_t payload_crc32 = 0;
    uint32_t seq = 0;
    uint8_t sample_rate_mode = 0;
    uint8_t flags = 0;
    uint16_t role_count = 0;
    char name[32] = {};
    uint32_t header_crc32 = 0;
    uint32_t reserved = 0;
};

/** @brief Contenu de l'enregistrement META (absent des maps v1 : valeurs permissives). */
struct DdmpMeta {
    bool present = false;
    uint16_t instructions_used = 0;
    uint16_t data_ram_used = 0;
    uint16_t param_ram_used = 0;
    uint32_t compile_fs = 48000;
    uint8_t sample_rate_mode = 0;
    uint8_t max_rate_family = kRateFamilyUpTo96k;
    uint32_t design_crc32 = 0;
};

/** @brief Position des enregistrements utiles dans un buffer DDMP validé (offsets absolus). */
struct DdmpLayout {
    size_t params_data_offset = 0;  // données du WRITE @0x0000 ws=4 (0 si absent)
    size_t params_data_len = 0;
    size_t meta_data_offset = 0;    // données META (0 si absent)
    size_t design_rec_offset = 0;   // en-tête de l'enregistrement DESIGN (0 si absent)
    size_t design_data_offset = 0;
    size_t design_data_len = 0;
    size_t hmi_rec_offset = 0;      // en-tête de l'enregistrement HMI (0 si absent)
    size_t hmi_data_offset = 0;
    size_t hmi_data_len = 0;
};

enum class ValidateError : uint8_t {
    Ok = 0,
    NullArg,
    TooSmall,
    TooLarge,
    BadMagic,
    BadVersion,
    BadHeaderSize,
    BadSize,
    BadSampleRateMode,
    BadHeaderCrc,
    BadPayloadCrc,
    BadRecord,
    RoleCountMismatch,
};

/** @brief CRC-32 logiciel standard (polynôme 0xEDB88320, init 0xFFFFFFFF, xor final 0xFFFFFFFF). */
uint32_t crc32_update(uint32_t running_crc, const uint8_t *data, size_t len);
uint32_t crc32(const uint8_t *data, size_t len);

/** @brief Chaîne courte décrivant une erreur de validation DDMP (pour logs/réponses). */
const char *validate_error_str(ValidateError err);

/**
 * @brief Parse et valide uniquement l'en-tête fixe de 64 octets (incluant header_crc32).
 *        N'accède pas au payload.
 */
ValidateError parse_and_validate_header(const uint8_t *buf, size_t buf_len, DdmpHeader &out_hdr);

/**
 * @brief Validation stricte complète d'un buffer DDMP v1/v2 (en-tête, taille max, CRC,
 *        enregistrements WRITE/DELAY/ROLE/META/DESIGN/HMI/CTRL et role_count).
 */
ValidateError validate_ddmp(const uint8_t *buf, size_t buf_len,
                            DdmpHeader *out_hdr = nullptr,
                            uint16_t *out_record_count = nullptr);

/**
 * @brief Comme validate_ddmp, mais l'en-tête de 64 octets est lu dans `header` (copie en RAM)
 *        et les enregistrements dans `buf` (map reçue en flash, dont les champs seq et
 *        header_crc32 restent effacés tant qu'elle n'est pas enregistrée).
 */
ValidateError validate_ddmp_split(const uint8_t *header, const uint8_t *buf, size_t buf_len,
                                  DdmpHeader *out_hdr = nullptr,
                                  uint16_t *out_record_count = nullptr);

/** @brief Localise params / META / DESIGN dans un buffer DDMP déjà validé. */
void locate_records(const uint8_t *buf, size_t buf_len, DdmpLayout &out_layout);

/** @brief Lit l'enregistrement META (valeurs par défaut permissives si absent). */
DdmpMeta read_meta(const uint8_t *buf, size_t buf_len);

/**
 * @brief Met à jour le champ seq (offset 16 LE) et recalcule header_crc32 (octets 0..55).
 */
void update_header_seq_and_crc(uint8_t *buf, size_t buf_len, uint32_t new_seq);

/**
 * @brief true si les deux maps (validées) portent le même programme DSP : mêmes
 *        enregistrements WRITE hors Parameter RAM (core, programme, hw_config), même DELAY
 *        et même sample_rate_mode. Seuls les paramètres, rôles et méta-données peuvent différer.
 */
bool same_dsp_program(const uint8_t *a, size_t a_len, const uint8_t *b, size_t b_len);

/**
 * @brief Empreinte (CRC-32) du programme DSP d'une map : sample_rate_mode et enregistrements
 *        utilisés par same_dsp_program. Deux maps de même empreinte portent le même programme.
 *        Permet de comparer avec la map active sans la garder en RAM.
 */
uint32_t program_digest(const uint8_t *buf, size_t len);

/**
 * @brief Extrait un nom sans virgules ni caractères de contrôle pour DSPMAP:INFO.
 */
void sanitize_name(const char (&raw_name)[32], char *out, size_t out_sz);

// Note : le firmware ne réécrit jamais le contenu d'une map (pas de fonction de remplacement
// d'enregistrement ni de recalcul de CRC du payload). Seul l'en-tête reçoit le numéro de
// séquence du slot flash au moment de l'enregistrement (update_header_seq_and_crc).

/** @brief Écriture little-endian utilitaire. */
void write_le16(uint8_t *p, uint16_t val);
void write_le32(uint8_t *p, uint32_t val);
uint16_t read_le16(const uint8_t *p);
uint32_t read_le32(const uint8_t *p);

}  // namespace dsproamp::dspmap::ddmp
