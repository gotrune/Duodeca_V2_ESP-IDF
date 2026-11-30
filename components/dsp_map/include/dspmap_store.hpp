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
 * Aucune copie complète de map n'est allouée : la validation des slots et la vérification
 * après écriture se font par blocs de 256 octets (l'ESP32 de l'ampli n'a pas de PSRAM).
 */
class DspMapStore {
public:
    esp_err_t init();
    bool is_ready() const { return partition_ != nullptr; }

    esp_err_t get_use_flash(bool &out_use_flash) const;
    esp_err_t set_use_flash(bool use_flash);

    esp_err_t probe_slots(SlotInfo &out_a, SlotInfo &out_b) const;
    bool find_active_slot(SlotInfo &out_active, size_t *out_offset = nullptr) const;

    /**
     * @brief Lit et valide le slot flash actif dans un buffer alloué dynamiquement.
     *        L'appelant doit libérer *out_buf via std::free().
     */
    esp_err_t read_active_map(uint8_t **out_buf, size_t &out_len,
                              ddmp::DdmpHeader &out_hdr, uint16_t &out_records) const;

    /** @brief Lit `len` octets d'un slot (relecture de la map active par les applis). */
    esp_err_t read_slot_bytes(size_t slot_offset, size_t offset, uint8_t *out, size_t len) const;

    /**
     * @brief Écrit atomiquement la map dans le slot inactif. Le buffer fourni est MODIFIÉ
     *        en place (seq incrémenté, header_crc32 recalculé) puis écrit et relu par blocs.
     */
    esp_err_t save_map(uint8_t *ddmp_buf, size_t len, uint32_t &out_seq, size_t *out_offset = nullptr);

private:
    esp_err_t probe_single_slot(size_t slot_offset, SlotInfo &out_info) const;

    const esp_partition_t *partition_ = nullptr;
};

}  // namespace dsproamp::dspmap
