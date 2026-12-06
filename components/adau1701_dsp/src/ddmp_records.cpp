// Validation des enregistrements d'une map DDMP avant chargement dans le DSP (sans accès matériel :
// compilé aussi sur PC par le banc de parité, test/host).
#include "adau1701.hpp"

#include <cstring>

namespace dsproamp::dsp {

namespace {

uint16_t le16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t le32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

}  // namespace

DdmpCheck check_ddmp_records(const uint8_t *buf, size_t total_len) {
    if (buf == nullptr || total_len <= kDdmpHeaderSize || total_len > kDdmpMaxSize ||
        std::memcmp(buf, "DDMP", 4) != 0) {
        return DdmpCheck::BadHeader;
    }
    const uint16_t version = le16(buf + 4);
    const uint16_t header_size = le16(buf + 6);
    const uint32_t payload_len = le32(buf + 8);
    if (version < 1 || version > 2 || header_size != kDdmpHeaderSize ||
        static_cast<size_t>(header_size) + static_cast<size_t>(payload_len) != total_len) {
        return DdmpCheck::BadHeader;
    }
    size_t pos = header_size;
    while (pos < total_len) {
        if (pos + 6 > total_len) {
            return DdmpCheck::Truncated;
        }
        const uint8_t type = buf[pos];
        const uint8_t word_size = buf[pos + 1];
        const uint16_t addr = le16(buf + pos + 2);
        const uint16_t len = le16(buf + pos + 4);
        pos += 6;
        if (pos + len > total_len) {
            return DdmpCheck::Truncated;
        }
        switch (type) {
            case kDdmpRecWrite:
                if (word_size == 0 || len == 0) {
                    return DdmpCheck::BadRecord;
                }
                break;
            case kDdmpRecDelay:
                if (word_size != 0 || len != 2) {
                    return DdmpCheck::BadRecord;
                }
                break;
            case kDdmpRecRole:
                if (word_size != 0 || (len != 4 && len != 6) || addr > 0x03FFU) {
                    return DdmpCheck::BadRecord;
                }
                break;
            // Stockés pour les applis et le service des maps (écran, contrôles) : rien n'est écrit au DSP
            case kDdmpRecMeta:
            case kDdmpRecDesign:
            case kDdmpRecHmi:
            case kDdmpRecCtrl:
                break;
            default:
                return DdmpCheck::UnknownRecord;
        }
        pos += len;
    }
    return DdmpCheck::Ok;
}

}  // namespace dsproamp::dsp
