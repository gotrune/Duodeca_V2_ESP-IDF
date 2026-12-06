#include "dspmap_format.hpp"

#include <cstring>

namespace dsproamp::dspmap::ddmp {

uint16_t read_le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

void write_le16(uint8_t *p, uint16_t val) {
    p[0] = static_cast<uint8_t>(val & 0xFFU);
    p[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
}

void write_le32(uint8_t *p, uint32_t val) {
    p[0] = static_cast<uint8_t>(val & 0xFFU);
    p[1] = static_cast<uint8_t>((val >> 8) & 0xFFU);
    p[2] = static_cast<uint8_t>((val >> 16) & 0xFFU);
    p[3] = static_cast<uint8_t>((val >> 24) & 0xFFU);
}

uint32_t crc32_update(uint32_t running_crc, const uint8_t *data, size_t len) {
    if (data == nullptr || len == 0) {
        return running_crc;
    }
    uint32_t crc = running_crc ^ 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t mask = static_cast<uint32_t>(-static_cast<int32_t>(crc & 1U));
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return crc ^ 0xFFFFFFFFU;
}

uint32_t crc32(const uint8_t *data, size_t len) {
    return crc32_update(0U, data, len);
}

const char *validate_error_str(ValidateError err) {
    switch (err) {
        case ValidateError::Ok:
            return "OK";
        case ValidateError::NullArg:
            return "NULL_ARG";
        case ValidateError::TooSmall:
            return "TOO_SMALL";
        case ValidateError::TooLarge:
            return "TOO_LARGE";
        case ValidateError::BadMagic:
            return "BAD_MAGIC";
        case ValidateError::BadVersion:
            return "BAD_VERSION";
        case ValidateError::BadHeaderSize:
            return "BAD_HDR_SIZE";
        case ValidateError::BadSize:
            return "BAD_SIZE";
        case ValidateError::BadSampleRateMode:
            return "BAD_SR_MODE";
        case ValidateError::BadHeaderCrc:
            return "BAD_HDR_CRC";
        case ValidateError::BadPayloadCrc:
            return "BAD_PAYLOAD_CRC";
        case ValidateError::BadRecord:
            return "BAD_RECORD";
        case ValidateError::RoleCountMismatch:
            return "BAD_ROLE_COUNT";
        default:
            return "UNKNOWN";
    }
}

ValidateError parse_and_validate_header(const uint8_t *buf, size_t buf_len, DdmpHeader &out_hdr) {
    if (buf == nullptr) {
        return ValidateError::NullArg;
    }
    if (buf_len < kHeaderSize) {
        return ValidateError::TooSmall;
    }

    std::memcpy(out_hdr.magic, buf + 0, 4);
    if (std::memcmp(out_hdr.magic, kMagic, 4) != 0) {
        return ValidateError::BadMagic;
    }

    out_hdr.version = read_le16(buf + 4);
    if (out_hdr.version < kVersionMin || out_hdr.version > kVersion) {
        return ValidateError::BadVersion;
    }

    out_hdr.header_size = read_le16(buf + 6);
    if (out_hdr.header_size != kHeaderSize) {
        return ValidateError::BadHeaderSize;
    }

    out_hdr.payload_len = read_le32(buf + 8);
    if (out_hdr.payload_len == 0 ||
        static_cast<size_t>(kHeaderSize) + static_cast<size_t>(out_hdr.payload_len) > kMaxMapSize) {
        return ValidateError::BadSize;
    }

    out_hdr.payload_crc32 = read_le32(buf + 12);
    out_hdr.seq = read_le32(buf + 16);
    out_hdr.sample_rate_mode = buf[20];
    if (out_hdr.sample_rate_mode > kMaxSampleRateMode) {
        return ValidateError::BadSampleRateMode;
    }

    out_hdr.flags = buf[21];
    out_hdr.role_count = read_le16(buf + 22);
    std::memcpy(out_hdr.name, buf + 24, sizeof(out_hdr.name));
    out_hdr.header_crc32 = read_le32(buf + 56);
    out_hdr.reserved = read_le32(buf + 60);

    const uint32_t calc_hdr_crc = crc32(buf, 56);
    if (calc_hdr_crc != out_hdr.header_crc32) {
        return ValidateError::BadHeaderCrc;
    }

    return ValidateError::Ok;
}

ValidateError validate_ddmp(const uint8_t *buf, size_t buf_len,
                            DdmpHeader *out_hdr, uint16_t *out_record_count) {
    return validate_ddmp_split(buf, buf, buf_len, out_hdr, out_record_count);
}

ValidateError validate_ddmp_split(const uint8_t *header, const uint8_t *buf, size_t buf_len,
                                  DdmpHeader *out_hdr, uint16_t *out_record_count) {
    if (header == nullptr || buf == nullptr) {
        return ValidateError::NullArg;
    }
    if (buf_len <= kHeaderSize) {
        return ValidateError::TooSmall;
    }
    if (buf_len > kMaxMapSize) {
        return ValidateError::TooLarge;
    }

    DdmpHeader hdr{};
    ValidateError herr = parse_and_validate_header(header, kHeaderSize, hdr);
    if (herr != ValidateError::Ok) {
        return herr;
    }

    const size_t expected_total = static_cast<size_t>(kHeaderSize) +
                                  static_cast<size_t>(hdr.payload_len);
    if (expected_total != buf_len) {
        return ValidateError::BadSize;
    }

    const uint8_t *payload = buf + kHeaderSize;
    const uint32_t calc_payload_crc = crc32(payload, hdr.payload_len);
    if (calc_payload_crc != hdr.payload_crc32) {
        return ValidateError::BadPayloadCrc;
    }

    size_t pos = 0;
    const size_t end = hdr.payload_len;
    uint16_t record_count = 0;
    uint16_t role_seen = 0;

    while (pos < end) {
        if (pos + 6 > end) {
            return ValidateError::BadRecord;
        }
        const uint8_t rec_type = payload[pos + 0];
        const uint8_t word_size = payload[pos + 1];
        const uint16_t addr = read_le16(payload + pos + 2);
        const uint16_t len = read_le16(payload + pos + 4);
        pos += 6;

        if (pos + len > end) {
            return ValidateError::BadRecord;
        }

        switch (static_cast<RecordType>(rec_type)) {
            case RecordType::Write:
                if (len == 0 || word_size == 0) {
                    return ValidateError::BadRecord;
                }
                if (len == word_size) {
                    if (len > 32) {
                        return ValidateError::BadRecord;
                    }
                } else if (len > word_size) {
                    if (word_size > 8 || (len % word_size) != 0) {
                        return ValidateError::BadRecord;
                    }
                } else {
                    return ValidateError::BadRecord;
                }
                break;
            case RecordType::Delay:
                if (word_size != 0 || len != 2) {
                    return ValidateError::BadRecord;
                }
                break;
            case RecordType::Role: {
                if (word_size != 0 || addr > kMaxParamRamAddr ||
                    (len != kRoleV1Len && len != kRoleV2Len)) {
                    return ValidateError::BadRecord;
                }
                const uint16_t wcount = read_le16(payload + pos + 2);
                if (wcount == 0) {
                    return ValidateError::BadRecord;
                }
                ++role_seen;
                break;
            }
            case RecordType::Meta:
                if (word_size != 0 || len != kMetaLen) {
                    return ValidateError::BadRecord;
                }
                break;
            case RecordType::Design:
                if (word_size != 0 || len == 0) {
                    return ValidateError::BadRecord;
                }
                break;
            case RecordType::Hmi:
                if (word_size != 0 || len == 0 || len > kMaxHmiRecordLen) {
                    return ValidateError::BadRecord;
                }
                break;
            case RecordType::Ctrl:
                if (word_size != 0 || len == 0 || len > kMaxCtrlRecordLen) {
                    return ValidateError::BadRecord;
                }
                break;
            default:
                return ValidateError::BadRecord;
        }

        pos += len;
        ++record_count;
    }

    if (pos != end) {
        return ValidateError::BadRecord;
    }
    if (role_seen != hdr.role_count) {
        return ValidateError::RoleCountMismatch;
    }

    if (out_hdr != nullptr) {
        *out_hdr = hdr;
    }
    if (out_record_count != nullptr) {
        *out_record_count = record_count;
    }
    return ValidateError::Ok;
}

void locate_records(const uint8_t *buf, size_t buf_len, DdmpLayout &out_layout) {
    out_layout = DdmpLayout{};
    if (buf == nullptr || buf_len <= kHeaderSize) {
        return;
    }
    size_t pos = kHeaderSize;
    while (pos + 6 <= buf_len) {
        const uint8_t rec_type = buf[pos + 0];
        const uint8_t word_size = buf[pos + 1];
        const uint16_t addr = read_le16(buf + pos + 2);
        const uint16_t len = read_le16(buf + pos + 4);
        const size_t data_off = pos + 6;
        if (data_off + len > buf_len) {
            return;
        }
        if (rec_type == static_cast<uint8_t>(RecordType::Write) && addr == 0x0000 && word_size == 4 &&
            len > word_size) {
            out_layout.params_data_offset = data_off;
            out_layout.params_data_len = len;
        } else if (rec_type == static_cast<uint8_t>(RecordType::Meta) && len == kMetaLen) {
            out_layout.meta_data_offset = data_off;
        } else if (rec_type == static_cast<uint8_t>(RecordType::Design)) {
            out_layout.design_rec_offset = pos;
            out_layout.design_data_offset = data_off;
            out_layout.design_data_len = len;
        } else if (rec_type == static_cast<uint8_t>(RecordType::Hmi)) {
            out_layout.hmi_rec_offset = pos;
            out_layout.hmi_data_offset = data_off;
            out_layout.hmi_data_len = len;
        }
        pos = data_off + len;
    }
}

DdmpMeta read_meta(const uint8_t *buf, size_t buf_len) {
    DdmpMeta meta{};
    DdmpLayout lay{};
    locate_records(buf, buf_len, lay);
    if (lay.meta_data_offset == 0) {
        return meta;
    }
    const uint8_t *m = buf + lay.meta_data_offset;
    meta.present = true;
    meta.instructions_used = read_le16(m + 0);
    meta.data_ram_used = read_le16(m + 2);
    meta.param_ram_used = read_le16(m + 4);
    meta.compile_fs = read_le32(m + 6);
    meta.sample_rate_mode = m[10];
    meta.max_rate_family = m[11];
    meta.design_crc32 = read_le32(m + 12);
    return meta;
}

void update_header_seq_and_crc(uint8_t *buf, size_t buf_len, uint32_t new_seq) {
    if (buf == nullptr || buf_len < kHeaderSize) {
        return;
    }
    write_le32(buf + 16, new_seq);
    const uint32_t hdr_crc = crc32(buf, 56);
    write_le32(buf + 56, hdr_crc);
}

namespace {
/** @brief Enregistrement suivant qui décrit le programme (WRITE hors params, DELAY). */
bool next_program_record(const uint8_t *buf, size_t len, size_t &pos, const uint8_t *&rec, size_t &rec_len) {
    while (pos + 6 <= len) {
        const uint8_t type = buf[pos];
        const uint8_t ws = buf[pos + 1];
        const uint16_t addr = read_le16(buf + pos + 2);
        const uint16_t dlen = read_le16(buf + pos + 4);
        const size_t total = 6U + dlen;
        if (pos + total > len) {
            return false;
        }
        const size_t here = pos;
        pos += total;
        const bool is_params = (type == static_cast<uint8_t>(RecordType::Write) && addr == 0x0000 && ws == 4);
        if ((type == static_cast<uint8_t>(RecordType::Write) && !is_params) ||
            type == static_cast<uint8_t>(RecordType::Delay)) {
            rec = buf + here;
            rec_len = total;
            return true;
        }
    }
    return false;
}
}  // namespace

bool same_dsp_program(const uint8_t *a, size_t a_len, const uint8_t *b, size_t b_len) {
    if (a == nullptr || b == nullptr || a_len <= kHeaderSize || b_len <= kHeaderSize ||
        a[20] != b[20]) {  // sample_rate_mode
        return false;
    }
    size_t pa = kHeaderSize;
    size_t pb = kHeaderSize;
    for (;;) {
        const uint8_t *ra = nullptr;
        const uint8_t *rb = nullptr;
        size_t la = 0;
        size_t lb = 0;
        const bool ha = next_program_record(a, a_len, pa, ra, la);
        const bool hb = next_program_record(b, b_len, pb, rb, lb);
        if (ha != hb) {
            return false;
        }
        if (!ha) {
            return true;
        }
        if (la != lb || std::memcmp(ra, rb, la) != 0) {
            return false;
        }
    }
}

uint32_t program_digest(const uint8_t *buf, size_t len) {
    if (buf == nullptr || len <= kHeaderSize) {
        return 0;
    }
    uint32_t crc = crc32_update(0, buf + 20, 1);  // sample_rate_mode
    size_t pos = kHeaderSize;
    const uint8_t *rec = nullptr;
    size_t rec_len = 0;
    while (next_program_record(buf, len, pos, rec, rec_len)) {
        crc = crc32_update(crc, rec, rec_len);
    }
    return crc;
}

void sanitize_name(const char (&raw_name)[32], char *out, size_t out_sz) {
    if (out == nullptr || out_sz == 0) {
        return;
    }
    size_t len = 0;
    const size_t max_copy = (out_sz - 1 < sizeof(raw_name)) ? (out_sz - 1) : sizeof(raw_name);
    for (size_t i = 0; i < max_copy; ++i) {
        const unsigned char c = static_cast<unsigned char>(raw_name[i]);
        if (c == '\0') {
            break;
        }
        if (c == ',' || c < 0x20 || c == 0x7F) {
            out[len++] = '_';
        } else {
            out[len++] = static_cast<char>(c);
        }
    }
    if (len == 0) {
        std::strncpy(out, "unnamed", out_sz - 1);
        out[out_sz - 1] = '\0';
    } else {
        out[len] = '\0';
    }
}

}  // namespace dsproamp::dspmap::ddmp
