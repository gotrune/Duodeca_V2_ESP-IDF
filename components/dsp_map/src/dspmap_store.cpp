#include "dspmap_store.hpp"

#include <cstdlib>
#include <cstring>
#include "esp_log.h"
#include "nvs.h"

namespace dsproamp::dspmap {

namespace {
constexpr const char *kTag = "dspmap_store";
constexpr size_t kIoChunk = 256;
}  // namespace

esp_err_t DspMapStore::init() {
    partition_ = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA,
        static_cast<esp_partition_subtype_t>(kPartitionSubTypeDspMap),
        kPartitionLabel);
    if (partition_ == nullptr) {
        ESP_LOGE(kTag, "Partition '%s' (type=data, subtype=0x%02X) introuvable",
                 kPartitionLabel, kPartitionSubTypeDspMap);
        return ESP_ERR_NOT_FOUND;
    }
    if (partition_->size < 2 * kSlotSize) {
        ESP_LOGE(kTag, "Taille partition '%s' insuffisante (%lu o < %u o)",
                 kPartitionLabel, static_cast<unsigned long>(partition_->size),
                 static_cast<unsigned>(2 * kSlotSize));
        partition_ = nullptr;
        return ESP_ERR_INVALID_SIZE;
    }
    // Projection en mémoire : les maps sont lues en place (aucune copie en RAM)
    const void *ptr = nullptr;
    esp_err_t err = esp_partition_mmap(partition_, 0, 2 * kSlotSize, ESP_PARTITION_MMAP_DATA, &ptr,
                                       &mmap_handle_);
    if (err != ESP_OK || ptr == nullptr) {
        ESP_LOGE(kTag, "Projection de la partition '%s' impossible (%s)", kPartitionLabel,
                 esp_err_to_name(err));
        partition_ = nullptr;
        return (err != ESP_OK) ? err : ESP_FAIL;
    }
    base_ = static_cast<const uint8_t *>(ptr);
    ESP_LOGI(kTag, "Partition '%s' prete @0x%06lX (%lu o, slots A=0x%X B=0x%X, projetee)",
             partition_->label, static_cast<unsigned long>(partition_->address),
             static_cast<unsigned long>(partition_->size),
             static_cast<unsigned>(kSlotAOffset), static_cast<unsigned>(kSlotBOffset));
    return ESP_OK;
}

const uint8_t *DspMapStore::slot_data(size_t slot_offset) const {
    if (base_ == nullptr || (slot_offset != kSlotAOffset && slot_offset != kSlotBOffset)) {
        return nullptr;
    }
    return base_ + slot_offset;
}

esp_err_t DspMapStore::get_use_flash(bool &out_use_flash) const {
    out_use_flash = false;
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    uint8_t val = 0;
    err = nvs_get_u8(handle, kNvsKeyUseFlash, &val);
    nvs_close(handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        out_use_flash = false;
        return ESP_OK;
    }
    if (err == ESP_OK) {
        out_use_flash = (val != 0);
    }
    return err;
}

esp_err_t DspMapStore::set_use_flash(bool use_flash) {
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, kNvsKeyUseFlash, use_flash ? 1U : 0U);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t DspMapStore::read_slot_bytes(size_t slot_offset, size_t offset, uint8_t *out, size_t len) const {
    if (partition_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (out == nullptr || offset + len > kSlotSize) {
        return ESP_ERR_INVALID_ARG;
    }
    return esp_partition_read(partition_, slot_offset + offset, out, len);
}

esp_err_t DspMapStore::probe_single_slot(size_t slot_offset, SlotInfo &out_info) const {
    out_info = SlotInfo{};
    out_info.offset = slot_offset;
    if (partition_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t hdr_raw[ddmp::kHeaderSize]{};
    esp_err_t err = esp_partition_read(partition_, slot_offset, hdr_raw, sizeof(hdr_raw));
    if (err != ESP_OK) {
        return err;
    }

    ddmp::DdmpHeader hdr{};
    if (ddmp::parse_and_validate_header(hdr_raw, sizeof(hdr_raw), hdr) != ddmp::ValidateError::Ok) {
        return ESP_OK;
    }

    // CRC du payload calculé par blocs (pas d'allocation de la map complète)
    uint8_t chunk[kIoChunk];
    uint32_t crc = 0;
    size_t done = 0;
    while (done < hdr.payload_len) {
        const size_t n = (hdr.payload_len - done < kIoChunk) ? (hdr.payload_len - done) : kIoChunk;
        err = esp_partition_read(partition_, slot_offset + ddmp::kHeaderSize + done, chunk, n);
        if (err != ESP_OK) {
            return err;
        }
        crc = ddmp::crc32_update(crc, chunk, n);
        done += n;
    }
    if (crc == hdr.payload_crc32) {
        out_info.valid = true;
        out_info.header = hdr;
    }
    return ESP_OK;
}

esp_err_t DspMapStore::probe_slots(SlotInfo &out_a, SlotInfo &out_b) const {
    esp_err_t err_a = probe_single_slot(kSlotAOffset, out_a);
    if (err_a != ESP_OK) {
        return err_a;
    }
    return probe_single_slot(kSlotBOffset, out_b);
}

bool DspMapStore::find_active_slot(SlotInfo &out_active, size_t *out_offset) const {
    out_active = SlotInfo{};
    SlotInfo a{};
    SlotInfo b{};
    if (probe_slots(a, b) != ESP_OK) {
        return false;
    }
    if (!a.valid && !b.valid) {
        return false;
    }
    if (a.valid && (!b.valid || a.header.seq >= b.header.seq)) {
        out_active = a;
    } else {
        out_active = b;
    }
    if (out_offset != nullptr) {
        *out_offset = out_active.offset;
    }
    return true;
}

esp_err_t DspMapStore::map_active_slot(const uint8_t *&out_buf, size_t &out_len, ddmp::DdmpHeader &out_hdr,
                                       uint16_t &out_records, size_t &out_offset) const {
    out_buf = nullptr;
    out_len = 0;
    if (!is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    SlotInfo active{};
    size_t offset = 0;
    if (!find_active_slot(active, &offset)) {
        return ESP_ERR_NOT_FOUND;
    }
    const size_t total_len = static_cast<size_t>(ddmp::kHeaderSize) +
                             static_cast<size_t>(active.header.payload_len);
    const uint8_t *buf = slot_data(offset);
    if (buf == nullptr || total_len > kSlotSize ||
        ddmp::validate_ddmp(buf, total_len, &out_hdr, &out_records) != ddmp::ValidateError::Ok) {
        return ESP_ERR_INVALID_CRC;
    }
    out_buf = buf;
    out_len = total_len;
    out_offset = offset;
    return ESP_OK;
}

size_t DspMapStore::pick_staging_slot(size_t keep_a, size_t keep_b, size_t avoid) const {
    SlotInfo info[2]{};
    if (probe_slots(info[0], info[1]) != ESP_OK) {
        return kNoSlot;
    }
    const size_t offs[2] = {kSlotAOffset, kSlotBOffset};
    size_t best = kNoSlot;
    int best_score = -1;
    for (size_t i = 0; i < 2; ++i) {
        if (offs[i] == keep_a || offs[i] == keep_b) {
            continue;
        }
        // 4 : pas la map d'essai ; 2 : slot invalide ; 1 : seq le plus ancien des deux
        int score = (offs[i] != avoid) ? 4 : 0;
        if (!info[i].valid) {
            score += 2;
        } else if (info[1 - i].valid && info[i].header.seq < info[1 - i].header.seq) {
            score += 1;
        }
        if (score > best_score) {
            best_score = score;
            best = offs[i];
        }
    }
    return best;
}

esp_err_t DspMapStore::erase_for_staging(size_t slot_offset, size_t len) {
    if (!is_ready() || slot_data(slot_offset) == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (len <= ddmp::kHeaderSize || len > kSlotSize) {
        return ESP_ERR_INVALID_SIZE;
    }
    const size_t sector = (partition_->erase_size != 0) ? partition_->erase_size : 4096U;
    const size_t span = ((len + sector - 1) / sector) * sector;
    return esp_partition_erase_range(partition_, slot_offset, (span < kSlotSize) ? span : kSlotSize);
}

esp_err_t DspMapStore::write_staging(size_t slot_offset, size_t offset, const uint8_t *data, size_t len) {
    if (!is_ready() || slot_data(slot_offset) == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (data == nullptr || offset + len > kSlotSize) {
        return ESP_ERR_INVALID_ARG;
    }
    // Champs laissés effacés jusqu'à l'enregistrement : seq [16,20) et header_crc32 [56,60)
    constexpr size_t kHole[2][2] = {{16, 20}, {56, 60}};
    size_t pos = offset;
    const size_t end = offset + len;
    while (pos < end) {
        size_t run_end = end;
        bool in_hole = false;
        for (const auto &h : kHole) {
            if (pos >= h[0] && pos < h[1]) {
                in_hole = true;
                run_end = (h[1] < end) ? h[1] : end;
                break;
            }
            if (pos < h[0] && h[0] < run_end) {
                run_end = h[0];
            }
        }
        if (!in_hole) {
            esp_err_t err = esp_partition_write(partition_, slot_offset + pos, data + (pos - offset),
                                                run_end - pos);
            if (err != ESP_OK) {
                return err;
            }
        }
        pos = run_end;
    }
    return ESP_OK;
}

esp_err_t DspMapStore::commit_staging(size_t slot_offset, const uint8_t *header, uint32_t &out_seq) {
    const uint8_t *slot = slot_data(slot_offset);
    if (!is_ready() || slot == nullptr || header == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    SlotInfo other{};
    esp_err_t err = probe_single_slot((slot_offset == kSlotAOffset) ? kSlotBOffset : kSlotAOffset, other);
    if (err != ESP_OK) {
        return err;
    }
    const uint32_t new_seq = other.valid ? other.header.seq + 1U : 1U;
    uint8_t hdr[ddmp::kHeaderSize];
    std::memcpy(hdr, header, sizeof(hdr));
    ddmp::update_header_seq_and_crc(hdr, sizeof(hdr), new_seq);

    const bool already = std::memcmp(slot + 16, hdr + 16, 4) == 0 && std::memcmp(slot + 56, hdr + 56, 4) == 0;
    if (!already) {
        static constexpr uint8_t kErased[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        if (std::memcmp(slot + 16, kErased, 4) != 0 || std::memcmp(slot + 56, kErased, 4) != 0) {
            ESP_LOGE(kTag, "Slot 0x%X deja enregistre : nouvelle reception necessaire",
                     static_cast<unsigned>(slot_offset));
            return ESP_ERR_INVALID_STATE;
        }
        err = esp_partition_write(partition_, slot_offset + 16, hdr + 16, 4);
        if (err == ESP_OK) {
            err = esp_partition_write(partition_, slot_offset + 56, hdr + 56, 4);
        }
        if (err != ESP_OK) {
            return err;
        }
    }

    SlotInfo saved{};
    err = probe_single_slot(slot_offset, saved);
    if (err != ESP_OK) {
        return err;
    }
    if (!saved.valid || saved.header.seq != new_seq) {
        ESP_LOGE(kTag, "Verification du slot 0x%X apres enregistrement echouee",
                 static_cast<unsigned>(slot_offset));
        return ESP_ERR_INVALID_CRC;
    }
    out_seq = new_seq;
    ESP_LOGI(kTag, "Map DDMP enregistree en flash (slot=%s, len=%u, seq=%lu)",
             (slot_offset == kSlotAOffset) ? "A" : "B",
             static_cast<unsigned>(ddmp::kHeaderSize + saved.header.payload_len),
             static_cast<unsigned long>(new_seq));
    return ESP_OK;
}

}  // namespace dsproamp::dspmap
