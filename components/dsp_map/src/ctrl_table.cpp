#include "ctrl_table.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "adau1701.hpp"
#include "dspmap_format.hpp"

namespace dsproamp::dspmap {

namespace {

constexpr size_t kItemHdrLen = 24;  // u16 id, u8 fam, u8 flags, u16 addr, u8 wc, u8 group, 4 x f32

float read_f32(const uint8_t *p) {
    const uint32_t u = ddmp::read_le32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

size_t extra_len_for(uint8_t family) {
    switch (static_cast<CtrlFamily>(family)) {
        case CtrlFamily::GainDb: return 4;
        case CtrlFamily::Bool: return 2;
        case CtrlFamily::Index: return 0;
        case CtrlFamily::DelayMs: return 2;
        case CtrlFamily::FilterFreq: return filt::kFilterExtraLen;
        case CtrlFamily::CompThreshold: return 4;
        default: return SIZE_MAX;
    }
}

struct RoleRange {
    uint16_t addr;
    uint16_t words;
};

struct RoleRanges {
    RoleRange r[dsp::kMaxRoles];
    size_t n = 0;
};

bool in_role_ranges(uint16_t addr, void *ctx) {
    const auto *rr = static_cast<const RoleRanges *>(ctx);
    for (size_t i = 0; i < rr->n; ++i) {
        if (addr >= rr->r[i].addr && addr < static_cast<uint32_t>(rr->r[i].addr) + rr->r[i].words) {
            return true;
        }
    }
    return false;
}

}  // namespace

float CtrlItem::clamp(float v) const {
    if (!std::isfinite(v)) {
        return def;
    }
    return std::clamp(v, min, max);
}

const CtrlItem *CtrlTable::find(uint16_t id) const {
    const int i = index_of(id);
    return (i >= 0) ? &items[i] : nullptr;
}

int CtrlTable::index_of(uint16_t id) const {
    for (uint8_t i = 0; i < count; ++i) {
        if (items[i].id == id) {
            return i;
        }
    }
    return -1;
}

bool CtrlTable::owns_addr(uint16_t addr) const {
    for (uint8_t i = 0; i < count; ++i) {
        if (addr >= items[i].addr && addr < static_cast<uint32_t>(items[i].addr) + items[i].word_count) {
            return true;
        }
    }
    return false;
}

bool parse_ctrl_record(const uint8_t *d, size_t len, CtrlTable &out,
                       bool (*reserved)(uint16_t addr, void *ctx), void *ctx) {
    out.count = 0;
    if (d == nullptr || len < 2 || len > kMaxCtrlRecordLen || d[0] != kCtrlVersion || d[1] > kCtrlMaxItems) {
        return false;
    }
    const uint8_t count = d[1];
    size_t pos = 2;
    for (uint8_t i = 0; i < count; ++i) {
        if (pos + kItemHdrLen + 1 > len) {
            out.count = 0;
            return false;
        }
        CtrlItem it{};
        it.id = ddmp::read_le16(d + pos);
        const uint8_t fam = d[pos + 2];
        it.flags = d[pos + 3];
        it.addr = ddmp::read_le16(d + pos + 4);
        it.word_count = d[pos + 6];
        it.group = d[pos + 7];
        it.min = read_f32(d + pos + 8);
        it.max = read_f32(d + pos + 12);
        it.step = read_f32(d + pos + 16);
        it.def = read_f32(d + pos + 20);
        pos += kItemHdrLen;

        const uint8_t label_len = d[pos++];
        if (pos + label_len + 1 > len) {
            out.count = 0;
            return false;
        }
        const size_t n = std::min<size_t>(label_len, kCtrlLabelLen - 1);
        for (size_t k = 0; k < n; ++k) {
            const char c = static_cast<char>(d[pos + k]);
            it.label[k] = (c >= 0x20 && c < 0x7F && c != ',') ? c : ' ';
        }
        it.label[n] = '\0';
        pos += label_len;

        const uint8_t xlen = d[pos++];
        if (pos + xlen > len || xlen != extra_len_for(fam)) {
            out.count = 0;
            return false;
        }
        const uint8_t *x = d + pos;
        pos += xlen;

        it.family = static_cast<CtrlFamily>(fam);
        const bool bounds_ok = std::isfinite(it.min) && std::isfinite(it.max) && std::isfinite(it.step) &&
                               std::isfinite(it.def) && it.min <= it.max && it.step > 0.0f &&
                               it.def >= it.min && it.def <= it.max;
        // Filtre : plusieurs mots, nombre imposé par sa description ; autres familles : 1 mot
        size_t expected_words = 1;
        if (it.family == CtrlFamily::FilterFreq) {
            if (!filt::parse_filter_extra(x, xlen, it.filter)) {
                out.count = 0;
                return false;
            }
            expected_words = filt::filter_word_count(it.filter);
        } else if (it.family == CtrlFamily::CompThreshold) {
            it.comp_ratio = read_f32(x);
            if (!std::isfinite(it.comp_ratio) || it.comp_ratio < 1.0f) {
                out.count = 0;
                return false;
            }
            expected_words = kCompLutWords;
        }
        bool range_free = it.word_count == expected_words && expected_words <= kCtrlMaxWords &&
                          static_cast<uint32_t>(it.addr) + it.word_count - 1U <= ddmp::kMaxParamRamAddr;
        for (uint32_t a = it.addr; range_free && a < static_cast<uint32_t>(it.addr) + it.word_count; ++a) {
            range_free = !out.owns_addr(static_cast<uint16_t>(a)) &&
                         (reserved == nullptr || !reserved(static_cast<uint16_t>(a), ctx));
        }
        if (it.id < kCtrlIdBase || it.addr > ddmp::kMaxParamRamAddr || !bounds_ok || !range_free ||
            out.find(it.id) != nullptr) {
            out.count = 0;
            return false;
        }
        switch (it.family) {
            case CtrlFamily::GainDb:
                it.gain_offset_db = read_f32(x);
                if (!std::isfinite(it.gain_offset_db)) {
                    out.count = 0;
                    return false;
                }
                break;
            case CtrlFamily::Bool:
                if (x[0] > static_cast<uint8_t>(CtrlBoolEnc::Sign)) {
                    out.count = 0;
                    return false;
                }
                it.bool_enc = static_cast<CtrlBoolEnc>(x[0]);
                it.bool_inverted = (x[1] != 0);
                break;
            case CtrlFamily::DelayMs:
                it.delay_limit = ddmp::read_le16(x);
                break;
            case CtrlFamily::FilterFreq:  // extra déjà lu
            case CtrlFamily::CompThreshold:
            case CtrlFamily::Index:
            default:
                break;
        }
        out.items[out.count++] = it;
    }
    if (pos != len) {
        out.count = 0;
        return false;
    }
    return true;
}

bool build_ctrl_table(const uint8_t *buf, size_t len, CtrlTable &out) {
    out.count = 0;
    if (buf == nullptr || len <= ddmp::kHeaderSize) {
        return true;
    }
    static RoleRanges roles;  // hors pile (appels séquentiels du service des maps)
    roles.n = 0;
    const uint8_t *ctrl = nullptr;
    size_t ctrl_len = 0;
    size_t pos = ddmp::kHeaderSize;
    while (pos + 6 <= len) {
        const uint8_t type = buf[pos];
        const uint16_t addr = ddmp::read_le16(buf + pos + 2);
        const uint16_t rec_len = ddmp::read_le16(buf + pos + 4);
        if (pos + 6U + rec_len > len) {
            break;
        }
        if (type == static_cast<uint8_t>(ddmp::RecordType::Role) && rec_len >= 4 && roles.n < dsp::kMaxRoles) {
            roles.r[roles.n++] = {addr, ddmp::read_le16(buf + pos + 6 + 2)};
        } else if (type == static_cast<uint8_t>(ddmp::RecordType::Ctrl)) {
            ctrl = buf + pos + 6;
            ctrl_len = rec_len;
        }
        pos += 6U + rec_len;
    }
    if (ctrl == nullptr) {
        return true;
    }
    return parse_ctrl_record(ctrl, ctrl_len, out, &in_role_ranges, &roles);
}

size_t encode_ctrl_value(const CtrlItem &item, float value, float fs_hz, int32_t *out_words, size_t cap) {
    if (out_words == nullptr || cap < 1) {
        return 0;
    }
    const float v = item.clamp(value);
    switch (item.family) {
        case CtrlFamily::GainDb: {
            out_words[0] = dsp::db_to_5_23(static_cast<double>(v) + static_cast<double>(item.gain_offset_db));
            return 1;
        }
        case CtrlFamily::Bool: {
            const bool on = (v >= 0.5f) != item.bool_inverted;
            switch (item.bool_enc) {
                case CtrlBoolEnc::Integer: out_words[0] = on ? 1 : 0; break;
                case CtrlBoolEnc::Sign: out_words[0] = dsp::float_to_5_23(on ? -1.0f : 1.0f); break;
                case CtrlBoolEnc::Fixed523:
                default: out_words[0] = dsp::float_to_5_23(on ? 1.0f : 0.0f); break;
            }
            return 1;
        }
        case CtrlFamily::Index:
            out_words[0] = static_cast<int32_t>(std::lround(v));
            return 1;
        case CtrlFamily::DelayMs: {
            const int32_t limit = (item.delay_limit > 0)
                                      ? std::min<int32_t>(item.delay_limit, dsp::kMaxDelayTicks)
                                      : dsp::kMaxDelayTicks;
            // Arrondi au pair en double précision, comme controls.encode_value (round() de Python)
            const int32_t samples = static_cast<int32_t>(
                std::nearbyint(static_cast<double>(v) * static_cast<double>(fs_hz) / 1000.0));
            out_words[0] = std::clamp<int32_t>(samples, 0, limit);
            return 1;
        }
        case CtrlFamily::FilterFreq:
            return filt::encode_filter(item.filter, static_cast<double>(v), static_cast<double>(fs_hz),
                                       out_words, cap);
        case CtrlFamily::CompThreshold: {
            // Portage de dsp_math.compute_std_compressor_lut : gain de la table pour chaque niveau
            // d'entrée -90 .. +9 dB, limité à 15,9 (linéaire)
            if (cap < kCompLutWords) {
                return 0;
            }
            const double thr = static_cast<double>(v);
            const double r = std::max(1.0, static_cast<double>(item.comp_ratio));
            for (size_t i = 0; i < kCompLutWords; ++i) {
                const double in_db = -90.0 + 3.0 * static_cast<double>(i);
                const double gain_db = (in_db <= thr || r <= 1.0001) ? 0.0 : -((in_db - thr) * (1.0 - 1.0 / r));
                out_words[i] = dsp::float_to_5_23(std::min(15.9, std::pow(10.0, gain_db / 20.0)));
            }
            return kCompLutWords;
        }
        default:
            return 0;
    }
}

void format_ctrl_value(const CtrlItem &item, float value, char *out, size_t out_sz) {
    if (out == nullptr || out_sz == 0) {
        return;
    }
    switch (item.family) {
        case CtrlFamily::GainDb:
        case CtrlFamily::CompThreshold:
            std::snprintf(out, out_sz, "%+.1f dB", static_cast<double>(value));
            break;
        case CtrlFamily::Bool:
            std::snprintf(out, out_sz, "%s", (value >= 0.5f) ? "On" : "Off");
            break;
        case CtrlFamily::Index:
            std::snprintf(out, out_sz, "%ld", static_cast<long>(std::lround(value)) + 1);
            break;
        case CtrlFamily::FilterFreq:
            std::snprintf(out, out_sz, "%.0f Hz", static_cast<double>(value));
            break;
        case CtrlFamily::DelayMs:
        default:
            std::snprintf(out, out_sz, "%.1f ms", static_cast<double>(value));
            break;
    }
}

}  // namespace dsproamp::dspmap
