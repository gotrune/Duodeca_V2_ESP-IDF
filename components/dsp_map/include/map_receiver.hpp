#pragma once

#include <cstddef>
#include <cstdint>
#include "ctrl_service.hpp"
#include "dspmap_format.hpp"
#include "dspmap_store.hpp"
#include "esp_err.h"

namespace dsproamp::dspmap {

/**
 * @brief Réception d'une map (DSPMAP:BEGIN / DATA / END), écrite directement dans un slot flash
 *        libre : aucun tampon en RAM, seul l'en-tête de 64 octets est gardé ici car ses champs
 *        seq / CRC restent effacés en flash jusqu'à l'enregistrement.
 *
 * Partie de DspMapService (TODO 2.1) : le service choisit le slot (il connaît les maps à
 * préserver) puis appelle open() ; LOAD / SAVE / UPDATE lisent la map reçue via data().
 */
class MapReceiver {
public:
    static constexpr size_t kChunkMaxBytes = 48;

    MapReceiver() = default;
    MapReceiver(const MapReceiver &) = delete;
    MapReceiver &operator=(const MapReceiver &) = delete;

    void init(DspMapStore *store, CtrlService *ctrl) {
        store_ = store;
        ctrl_ = ctrl;
    }

    /** @brief Lit « <longueur>,<crc32 hex> » de DSPMAP:BEGIN ; réponse d'erreur dans reply_buf. */
    static esp_err_t parse_begin(const char *arg, uint32_t &total_len, uint32_t &crc32,
                                 char *reply_buf, size_t reply_buf_sz);
    /** @brief Ouvre la réception dans `slot` (déjà effacé). */
    void open(size_t slot, uint32_t total_len, uint32_t crc32);
    /** @brief DSPMAP:DATA,<offset>,<hex> (renvoi du dernier bloc accepté). */
    esp_err_t data(const char *arg, char *reply_buf, size_t reply_buf_sz);
    /** @brief DSPMAP:END : longueur, CRC, validation DDMP et CTRL. */
    esp_err_t end(char *reply_buf, size_t reply_buf_sz);
    /** @brief Abandon / map consommée. */
    void reset();

    /** @brief Map reçue (en flash, slot slot()) ; nullptr si aucune. */
    const uint8_t *data() const;
    /** @brief Vrai si une map complète et validée (END) attend LOAD / SAVE / UPDATE. */
    bool validated() const { return data() != nullptr && validated_; }
    size_t length() const { return expected_len_; }
    size_t slot() const { return slot_; }
    const uint8_t *header_raw() const { return hdr_raw_; }
    const ddmp::DdmpHeader &header() const { return hdr_; }
    /** @brief Enregistrée par DSPMAP:SAVE avant DSPMAP:LOAD. */
    bool committed() const { return committed_; }
    void mark_committed() { committed_ = true; }

private:
    DspMapStore *store_ = nullptr;
    CtrlService *ctrl_ = nullptr;

    bool open_ = false;
    bool committed_ = false;
    size_t slot_ = 0;
    uint8_t hdr_raw_[ddmp::kHeaderSize] = {};
    size_t expected_len_ = 0;
    uint32_t expected_crc32_ = 0;
    size_t received_len_ = 0;
    size_t last_chunk_offset_ = 0;
    size_t last_chunk_len_ = 0;
    bool has_last_chunk_ = false;
    bool transfer_active_ = false;
    bool validated_ = false;
    ddmp::DdmpHeader hdr_{};
    uint16_t records_ = 0;
};

}  // namespace dsproamp::dspmap
