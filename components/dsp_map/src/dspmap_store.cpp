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
    ESP_LOGI(kTag, "Partition '%s' prete @0x%06lX (%lu o, slots A=0x%X B=0x%X)",
             partition_->label, static_cast<unsigned long>(partition_->address),
             static_cast<unsigned long>(partition_->size),
             static_cast<unsigned>(kSlotAOffset), static_cast<unsigned>(kSlotBOffset));
    return ESP_OK;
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

esp_err_t DspMapStore::read_active_map(uint8_t **out_buf, size_t &out_len,
                                       ddmp::DdmpHeader &out_hdr, uint16_t &out_records) const {
    if (out_buf == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_buf = nullptr;
    out_len = 0;

    if (partition_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    SlotInfo active{};
    size_t offset = 0;
    if (!find_active_slot(active, &offset)) {
        return ESP_ERR_NOT_FOUND;
    }

    const size_t total_len = static_cast<size_t>(ddmp::kHeaderSize) +
                             static_cast<size_t>(active.header.payload_len);
    uint8_t *buf = static_cast<uint8_t *>(std::malloc(total_len));
    if (buf == nullptr) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = esp_partition_read(partition_, offset, buf, total_len);
    if (err != ESP_OK) {
        std::free(buf);
        return err;
    }

    if (ddmp::validate_ddmp(buf, total_len, &out_hdr, &out_records) != ddmp::ValidateError::Ok) {
        std::free(buf);
        return ESP_ERR_INVALID_CRC;
    }

    *out_buf = buf;
    out_len = total_len;
    return ESP_OK;
}

esp_err_t DspMapStore::save_map(uint8_t *ddmp_buf, size_t len, uint32_t &out_seq, size_t *out_offset) {
    if (partition_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ddmp_buf == nullptr || len <= ddmp::kHeaderSize || len > ddmp::kMaxMapSize || len > kSlotSize) {
        return ESP_ERR_INVALID_ARG;
    }
    if (ddmp::validate_ddmp(ddmp_buf, len) != ddmp::ValidateError::Ok) {
        return ESP_ERR_INVALID_ARG;
    }

    SlotInfo a{};
    SlotInfo b{};
    esp_err_t err = probe_slots(a, b);
    if (err != ESP_OK) {
        return err;
    }

    size_t target_offset = kSlotAOffset;
    uint32_t new_seq = 1;
    if (!a.valid && !b.valid) {
        target_offset = kSlotAOffset;
        new_seq = 1;
    } else if (a.valid && !b.valid) {
        target_offset = kSlotBOffset;
        new_seq = a.header.seq + 1U;
    } else if (!a.valid && b.valid) {
        target_offset = kSlotAOffset;
        new_seq = b.header.seq + 1U;
    } else if (a.header.seq >= b.header.seq) {
        target_offset = kSlotBOffset;
        new_seq = a.header.seq + 1U;
    } else {
        target_offset = kSlotAOffset;
        new_seq = b.header.seq + 1U;
    }

    ddmp::update_header_seq_and_crc(ddmp_buf, len, new_seq);

    err = esp_partition_erase_range(partition_, target_offset, kSlotSize);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_partition_write(partition_, target_offset, ddmp_buf, len);
    if (err != ESP_OK) {
        return err;
    }

    // Relecture et comparaison par blocs (aucune copie complète en RAM)
    uint8_t chunk[kIoChunk];
    for (size_t done = 0; done < len && err == ESP_OK;) {
        const size_t n = (len - done < kIoChunk) ? (len - done) : kIoChunk;
        err = esp_partition_read(partition_, target_offset + done, chunk, n);
        if (err == ESP_OK && std::memcmp(chunk, ddmp_buf + done, n) != 0) {
            err = ESP_ERR_INVALID_CRC;
        }
        done += n;
    }

    if (err == ESP_OK) {
        out_seq = new_seq;
        if (out_offset != nullptr) {
            *out_offset = target_offset;
        }
        ESP_LOGI(kTag, "Map DDMP ecrite en flash (slot=%s, offset=0x%X, len=%u, seq=%lu)",
                 (target_offset == kSlotAOffset) ? "A" : "B",
                 static_cast<unsigned>(target_offset),
                 static_cast<unsigned>(len),
                 static_cast<unsigned long>(new_seq));
    }
    return err;
}

}  // namespace dsproamp::dspmap
