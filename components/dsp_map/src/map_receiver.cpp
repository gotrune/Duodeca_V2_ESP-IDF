#include "map_receiver.hpp"

#include <cstdio>
#include <cstring>
#include "dspmap_text.hpp"
#include "esp_log.h"

namespace dsproamp::dspmap {

namespace {
constexpr const char *kTag = "dspmap_rx";
using text::decode_hex;
using text::parse_hex_u32;
using text::parse_u32_dec;
using text::split2;
}  // namespace

void MapReceiver::reset() {
    open_ = false;
    committed_ = false;
    expected_len_ = 0;
    expected_crc32_ = 0;
    received_len_ = 0;
    last_chunk_offset_ = 0;
    last_chunk_len_ = 0;
    has_last_chunk_ = false;
    transfer_active_ = false;
    validated_ = false;
    hdr_ = ddmp::DdmpHeader{};
    records_ = 0;
}

const uint8_t *MapReceiver::data() const {
    return (open_ && store_ != nullptr) ? store_->slot_data(slot_) : nullptr;
}

esp_err_t MapReceiver::parse_begin(const char *arg, uint32_t &total_len, uint32_t &crc32,
                                   char *reply_buf, size_t reply_buf_sz) {
    const char *len_str = nullptr;
    size_t len_len = 0;
    const char *crc_str = nullptr;
    if (!split2(arg, len_str, len_len, crc_str)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (!parse_u32_dec(len_str, len_len, total_len)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_LEN\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (total_len <= ddmp::kHeaderSize || total_len > ddmp::kMaxMapSize) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,LEN_RANGE\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (!parse_hex_u32(crc_str, std::strlen(crc_str), 8, 8, crc32)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_CRC\n");
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

void MapReceiver::open(size_t slot, uint32_t total_len, uint32_t crc32) {
    reset();
    slot_ = slot;
    open_ = true;
    std::memset(hdr_raw_, 0xFF, sizeof(hdr_raw_));
    expected_len_ = total_len;
    expected_crc32_ = crc32;
    transfer_active_ = true;
}

esp_err_t MapReceiver::data(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *staged = data();
    if (!transfer_active_ || staged == nullptr) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,NO_TRANSFER\n");
        return ESP_ERR_INVALID_STATE;
    }

    const char *off_str = nullptr;
    size_t off_len = 0;
    const char *hex_str = nullptr;
    if (!split2(arg, off_str, off_len, hex_str)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t offset = 0;
    if (!parse_u32_dec(off_str, off_len, offset)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,BAD_OFFSET\n");
        return ESP_ERR_INVALID_ARG;
    }

    const size_t hex_len = std::strlen(hex_str);
    if (hex_len == 0 || (hex_len % 2) != 0 || hex_len > kChunkMaxBytes * 2) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,BAD_HEX_LEN\n");
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t chunk[kChunkMaxBytes]{};
    const size_t chunk_len = hex_len / 2;
    if (!decode_hex(hex_str, hex_len, chunk)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,BAD_HEX\n");
        return ESP_ERR_INVALID_ARG;
    }

    // Idempotence exacte du chunk immédiatement précédent (en-tête relu dans sa copie en RAM)
    bool same_as_last = has_last_chunk_ && offset == last_chunk_offset_ && chunk_len == last_chunk_len_;
    for (size_t i = 0; same_as_last && i < chunk_len; ++i) {
        const size_t at = offset + i;
        same_as_last = ((at < ddmp::kHeaderSize) ? hdr_raw_[at] : staged[at]) == chunk[i];
    }
    if (same_as_last) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DATA,%u\n",
                      static_cast<unsigned>(last_chunk_offset_ + last_chunk_len_));
        return ESP_OK;
    }

    if (offset != received_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,OFFSET,%u\n",
                      static_cast<unsigned>(received_len_));
        return ESP_ERR_INVALID_ARG;
    }

    if (received_len_ + chunk_len > expected_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,OVERFLOW\n");
        return ESP_ERR_INVALID_SIZE;
    }

    const esp_err_t werr = store_->write_staging(slot_, received_len_, chunk, chunk_len);
    if (werr != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,%s\n", esp_err_to_name(werr));
        return werr;
    }
    for (size_t i = 0; i < chunk_len && received_len_ + i < ddmp::kHeaderSize; ++i) {
        hdr_raw_[received_len_ + i] = chunk[i];
    }
    last_chunk_offset_ = received_len_;
    last_chunk_len_ = chunk_len;
    has_last_chunk_ = true;
    received_len_ += chunk_len;

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DATA,%u\n",
                  static_cast<unsigned>(received_len_));
    return ESP_OK;
}

esp_err_t MapReceiver::end(char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *staged = data();
    if (staged == nullptr || (!transfer_active_ && !validated_)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,NO_TRANSFER\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (received_len_ != expected_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,INCOMPLETE\n");
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t file_crc = ddmp::crc32_update(0, hdr_raw_, ddmp::kHeaderSize);
    file_crc = ddmp::crc32_update(file_crc, staged + ddmp::kHeaderSize, expected_len_ - ddmp::kHeaderSize);
    if (file_crc != expected_crc32_) {
        ESP_LOGW(kTag, "DSPMAP:END CRC mismatch (got=0x%08lX exp=0x%08lX)",
                 static_cast<unsigned long>(file_crc),
                 static_cast<unsigned long>(expected_crc32_));
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,CRC_MISMATCH\n");
        return ESP_ERR_INVALID_CRC;
    }

    ddmp::DdmpHeader hdr{};
    uint16_t rec_count = 0;
    const ddmp::ValidateError verr =
        ddmp::validate_ddmp_split(hdr_raw_, staged, expected_len_, &hdr, &rec_count);
    if (verr != ddmp::ValidateError::Ok) {
        ESP_LOGW(kTag, "DSPMAP:END validation echouee : %s", ddmp::validate_error_str(verr));
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,%s\n", ddmp::validate_error_str(verr));
        return ESP_ERR_INVALID_ARG;
    }

    // Table de préchargement réutilisée (reconstruite au LOAD / UPDATE) : pas de 3e table statique
    if (ctrl_ != nullptr && !ctrl_->stage_checked(staged, expected_len_)) {
        ESP_LOGW(kTag, "DSPMAP:END enregistrement CTRL invalide");
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,BAD_CTRL\n");
        return ESP_ERR_INVALID_ARG;
    }

    transfer_active_ = false;
    validated_ = true;
    hdr_ = hdr;
    records_ = rec_count;

    ESP_LOGI(kTag, "DSPMAP:END OK (%u o, %u rec, %u roles)",
             static_cast<unsigned>(expected_len_), static_cast<unsigned>(rec_count),
             static_cast<unsigned>(hdr.role_count));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,END,%u,%u\n",
                  static_cast<unsigned>(rec_count), static_cast<unsigned>(hdr.role_count));
    return ESP_OK;
}

}  // namespace dsproamp::dspmap
