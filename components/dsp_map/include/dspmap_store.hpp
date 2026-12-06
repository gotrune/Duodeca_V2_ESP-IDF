#pragma once

#include <cstddef>
#include <cstdint>
#include "dspmap_format.hpp"
#include "esp_err.h"
#include "esp_partition.h"

namespace dsproamp::dspmap {

inline constexpr uint8_t kPartitionSubTypeDspMap = 0x40;
inline constexpr const char *kPartitionLabel = "dspmap";
inline constexpr size_t kSlotSize = 32768;
inline constexpr size_t kSlotAOffset = 0x0000;
inline constexpr size_t kSlotBOffset = 0x8000;

inline constexpr const char *kNvsNamespace = "dspmap";
inline constexpr const char *kNvsKeyUseFlash = "use_flash";

struct SlotInfo {
    bool valid = false;
    ddmp::DdmpHeader header{};
    size_t offset = 0;
};

/**
 * @brief Gestionnaire de stockage Flash double-slot A/B (2 x 32 Ko) et NVS (use_flash)
 *        pour les maps DDMP v1/v2.
 *
 * Aucune copie de map n'est allouée en RAM (l'ESP32 de l'ampli n'a pas de PSRAM et, avec le
 * Bluetooth, il ne reste pas de bloc libre de la taille d'une map) :
 * - la partition est projetée en mémoire (lecture directe des maps par le DSP, l'écran, les
 *   contrôles et la relecture par les applis) ;
 * - une map reçue (DSPMAP:BEGIN/DATA) est écrite directement dans un slot libre. Les champs
 *   seq et header_crc32 de son en-tête restent effacés : le slot reste invalide au démarrage
 *   tant que la map n'est pas enregistrée (commit_staging, DSPMAP:SAVE / UPDATE).
 */
class DspMapStore {
public:
    static constexpr size_t kNoSlot = static_cast<size_t>(-1);

    esp_err_t init();
    bool is_ready() const { return partition_ != nullptr && base_ != nullptr; }

    esp_err_t get_use_flash(bool &out_use_flash) const;
    esp_err_t set_use_flash(bool use_flash);

    esp_err_t probe_slots(SlotInfo &out_a, SlotInfo &out_b) const;
    bool find_active_slot(SlotInfo &out_active, size_t *out_offset = nullptr) const;

    /** @brief Début du slot (offset kSlotAOffset ou kSlotBOffset) en mémoire projetée. */
    const uint8_t *slot_data(size_t slot_offset) const;

    /**
     * @brief Map du slot actif (seq le plus élevé), validée (CRC complet), lue en place :
     *        `out_buf` pointe dans la flash projetée, rien n'est alloué.
     */
    esp_err_t map_active_slot(const uint8_t *&out_buf, size_t &out_len, ddmp::DdmpHeader &out_hdr,
                              uint16_t &out_records, size_t &out_offset) const;

    /** @brief Lit `len` octets d'un slot (relecture de la map active par les applis). */
    esp_err_t read_slot_bytes(size_t slot_offset, size_t offset, uint8_t *out, size_t len) const;

    /**
     * @brief Choisit le slot qui recevra une map : jamais `keep_a` / `keep_b` (map enregistrée
     *        utilisée au démarrage, map flash active). Évite si possible `avoid` (map d'essai en
     *        cours, qui reste ainsi relisible), puis préfère un slot invalide ou le plus ancien.
     * @return kNoSlot si aucun slot n'est libre.
     */
    size_t pick_staging_slot(size_t keep_a, size_t keep_b, size_t avoid) const;

    /** @brief Efface le début du slot (secteurs couvrant `len` octets) avant réception. */
    esp_err_t erase_for_staging(size_t slot_offset, size_t len);

    /**
     * @brief Écrit des octets reçus à `offset` dans le slot (zone déjà effacée). Les champs seq
     *        (octets 16..19) et header_crc32 (56..59) de l'en-tête ne sont pas écrits.
     */
    esp_err_t write_staging(size_t slot_offset, size_t offset, const uint8_t *data, size_t len);

    /**
     * @brief Enregistre la map reçue dans le slot : seq = seq de l'autre slot + 1 et
     *        header_crc32 recalculé sur `header` (en-tête reçu, gardé en RAM), écrits dans les
     *        champs laissés effacés. Le slot devient la map flash active au démarrage.
     *        Sans effet (succès) si le slot porte déjà ces valeurs.
     */
    esp_err_t commit_staging(size_t slot_offset, const uint8_t *header, uint32_t &out_seq);

private:
    esp_err_t probe_single_slot(size_t slot_offset, SlotInfo &out_info) const;

    const esp_partition_t *partition_ = nullptr;
    const uint8_t *base_ = nullptr;
    esp_partition_mmap_handle_t mmap_handle_ = 0;
};

}  // namespace dsproamp::dspmap
