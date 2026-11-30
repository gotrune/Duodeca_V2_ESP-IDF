#include "hmi_profile.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "adau1701.hpp"
#include "dspmap_format.hpp"

namespace dsproamp::dspmap {

namespace {

struct RoleTriple {
    uint16_t role_id;
    uint16_t word_count;
    uint16_t limit;
};

constexpr size_t kHmiHeaderLen = 11;  // u8 ver, u8 flags, u32 profile_id, u32 defaults_crc, u8 count
constexpr size_t kEqDefaultLen = 26;
constexpr size_t kDelayDefaultLen = 4;

float read_f32(const uint8_t *p) {
    const uint32_t u = ddmp::read_le32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

void copy_label(char (&dst)[kHmiLabelLen], const uint8_t *src, size_t n) {
    n = std::min(n, kHmiLabelLen - 1);
    size_t w = 0;
    for (size_t i = 0; i < n; ++i) {
        const char c = static_cast<char>(src[i]);
        dst[w++] = (c >= 0x20 && c < 0x7F && c != ',') ? c : ' ';
    }
    dst[w] = '\0';
}

void copy_label(char (&dst)[kHmiLabelLen], const char *src) {
    std::strncpy(dst, src, kHmiLabelLen - 1);
    dst[kHmiLabelLen - 1] = '\0';
}

/** @brief Rôles de la map (triés par role_id) ; retourne leur nombre. */
size_t collect_roles(const uint8_t *buf, size_t len, RoleTriple *out, size_t cap) {
    size_t n = 0;
    size_t pos = ddmp::kHeaderSize;
    while (buf != nullptr && pos + 6 <= len) {
        const uint8_t type = buf[pos];
        const uint16_t addr = ddmp::read_le16(buf + pos + 2);
        const uint16_t rec_len = ddmp::read_le16(buf + pos + 4);
        (void)addr;
        if (pos + 6U + rec_len > len) {
            break;
        }
        if (type == static_cast<uint8_t>(ddmp::RecordType::Role) && n < cap &&
            (rec_len == ddmp::kRoleV1Len || rec_len == ddmp::kRoleV2Len)) {
            const uint8_t *d = buf + pos + 6;
            out[n].role_id = ddmp::read_le16(d);
            out[n].word_count = ddmp::read_le16(d + 2);
            out[n].limit = (rec_len == ddmp::kRoleV2Len) ? ddmp::read_le16(d + 4) : 0;
            ++n;
        }
        pos += 6U + rec_len;
    }
    std::sort(out, out + n, [](const RoleTriple &a, const RoleTriple &b) { return a.role_id < b.role_id; });
    return n;
}

void add_default_sources(HmiProfile &p) {
    static constexpr uint8_t kMux[4] = {0, 1, 2, 2};
    p.source_count = 0;
    for (uint8_t phys = 0; phys < 4; ++phys) {
        HmiSource &s = p.sources[p.source_count++];
        s.mux_index = kMux[phys];
        s.phys_input = phys;
        copy_label(s.label, default_source_label(phys));
    }
}

void fallback_from_roles(const RoleTriple *roles, size_t n, HmiProfile &p) {
    p.embedded = false;
    p.item_count = 0;
    p.source_count = 0;
    p.has_initial_source = false;
    p.defaults_crc = 0;
    // Hors pile (tâches à 6 Ko) : appelé séquentiellement par le service des maps
    static uint8_t crc_src[6 * dsp::kMaxRoles];
    size_t crc_len = 0;
    for (size_t i = 0; i < n; ++i) {
        ddmp::write_le16(crc_src + crc_len, roles[i].role_id);
        ddmp::write_le16(crc_src + crc_len + 2, roles[i].word_count);
        ddmp::write_le16(crc_src + crc_len + 4, roles[i].limit);
        crc_len += 6;

        const uint16_t rid = roles[i].role_id;
        if (p.item_count >= kHmiMaxItems) {
            continue;
        }
        HmiItem &it = p.items[p.item_count];
        it = HmiItem{};
        it.role_id = rid;
        char tmp[kHmiLabelLen];
        if (rid >= 1 && rid <= 18) {
            it.group = (rid <= dsp::kNumUserEqBands) ? HmiGroup::Eq : HmiGroup::Filter;
            copy_label(it.label, default_eq_label(static_cast<uint8_t>(rid), tmp, sizeof(tmp)));
        } else if (rid >= dsp::role_id::kDelay1 && rid <= dsp::role_id::kDelay3) {
            it.group = HmiGroup::Delay;
            copy_label(it.label, default_delay_label(static_cast<uint8_t>(rid - dsp::role_id::kDelay1 + 1)));
            it.delay_limit = roles[i].limit;
        } else if (rid == dsp::role_id::kSourceMux) {
            it.group = HmiGroup::Source;
            copy_label(it.label, "Source");
            add_default_sources(p);
        } else if (rid == dsp::role_id::kVolAnalogL || rid == dsp::role_id::kVolAnalogR) {
            it.group = HmiGroup::Volume;
            copy_label(it.label, (rid == dsp::role_id::kVolAnalogL) ? "Vol. analog G" : "Vol. analog D");
        } else {
            continue;
        }
        ++p.item_count;
    }
    p.profile_id = ddmp::crc32(crc_src, crc_len);
}

/** @brief Analyse REC_HMI ; `out == nullptr` = validation seule. */
bool parse_impl(const uint8_t *d, size_t len, HmiProfile *out) {
    if (d == nullptr || len < kHmiHeaderLen || d[0] != kHmiVersion) {
        return false;
    }
    const uint8_t count = d[10];
    if (out != nullptr) {
        out->embedded = true;
        out->profile_id = ddmp::read_le32(d + 2);
        out->defaults_crc = ddmp::read_le32(d + 6);
        out->item_count = 0;
        out->source_count = 0;
        out->has_initial_source = false;
    }
    size_t pos = kHmiHeaderLen;
    for (uint8_t i = 0; i < count; ++i) {
        if (pos + 4 > len) {
            return false;
        }
        const uint16_t rid = ddmp::read_le16(d + pos);
        const uint8_t group = d[pos + 2];
        const uint8_t label_len = d[pos + 3];
        pos += 4;
        if (pos + label_len + 1 > len || group > static_cast<uint8_t>(HmiGroup::Volume)) {
            return false;
        }
        const uint8_t *label = d + pos;
        pos += label_len;
        const uint8_t def_len = d[pos++];
        if (pos + def_len > len) {
            return false;
        }
        const uint8_t *def = d + pos;
        pos += def_len;

        if (group == static_cast<uint8_t>(HmiGroup::Source) && def_len >= 2) {
            // u8 source initiale, u8 n, n x {u8 mux, u8 phys, u8 len, label}
            size_t p = 2;
            for (uint8_t k = 0; k < def[1]; ++k) {
                if (p + 3 > def_len || p + 3U + def[p + 2] > def_len) {
                    return false;
                }
                if (out != nullptr && out->source_count < kHmiMaxSources && def[p + 1] <= 3) {
                    HmiSource &s = out->sources[out->source_count++];
                    s.mux_index = def[p];
                    s.phys_input = def[p + 1];
                    copy_label(s.label, def + p + 3, def[p + 2]);
                }
                p += 3U + def[p + 2];
            }
            if (out != nullptr && def[0] <= 3) {
                out->has_initial_source = true;
                out->initial_source = def[0];
            }
        }
        if (out == nullptr || out->item_count >= kHmiMaxItems) {
            continue;
        }
        HmiItem &it = out->items[out->item_count++];
        it = HmiItem{};
        it.role_id = rid;
        it.group = static_cast<HmiGroup>(group);
        copy_label(it.label, label, label_len);
        if ((it.group == HmiGroup::Eq || it.group == HmiGroup::Filter) && def_len == kEqDefaultLen) {
            it.has_default = true;
            it.eq.type = def[0];
            it.eq.enabled = def[1];
            it.eq.freq = read_f32(def + 2);
            it.eq.q = read_f32(def + 6);
            it.eq.gain = read_f32(def + 10);
            it.eq.boost = read_f32(def + 14);
            it.eq.s = read_f32(def + 18);
            it.eq.bandwidth = read_f32(def + 22);
        } else if (it.group == HmiGroup::Delay && def_len == kDelayDefaultLen) {
            it.has_default = true;
            it.delay_ms = read_f32(def);
        }
    }
    return pos == len;
}

}  // namespace

const HmiItem *HmiProfile::find(uint16_t role_id) const {
    for (uint8_t i = 0; i < item_count; ++i) {
        if (items[i].role_id == role_id) {
            return &items[i];
        }
    }
    return nullptr;
}

uint8_t HmiProfile::count(HmiGroup group) const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < item_count; ++i) {
        if (items[i].group == group) {
            ++n;
        }
    }
    return n;
}

const HmiItem *HmiProfile::nth(HmiGroup group, uint8_t n) const {
    for (uint8_t i = 0; i < item_count; ++i) {
        if (items[i].group == group) {
            if (n == 0) {
                return &items[i];
            }
            --n;
        }
    }
    return nullptr;
}

bool HmiProfile::has_source(uint8_t phys_input) const {
    if (source_count == 0) {
        return find(dsp::role_id::kSourceMux) == nullptr;  // pas de sélecteur : on ne restreint rien
    }
    for (uint8_t i = 0; i < source_count; ++i) {
        if (sources[i].phys_input == phys_input) {
            return true;
        }
    }
    return false;
}

const char *default_eq_label(uint8_t band, char *buf, size_t buf_sz) {
    // 7 caractères au plus (page Filtres du LCD 16x2) ; identiques à duodeca_dsp/dspmap/hmi.py
    static constexpr const char *kFilter[6] = {"PB Ana", "PH Ana", "PB Amp2",
                                               "PH Amp2", "PB Amp1", "PH Amp1"};
    if (band >= 13 && band <= 18) {
        return kFilter[band - 13];
    }
    std::snprintf(buf, buf_sz, "EQ %u", static_cast<unsigned>(band));
    return buf;
}

const char *default_delay_label(uint8_t cell) {
    switch (cell) {
        case 1: return "Ampli 1";
        case 2: return "Ampli 2";
        case 3: return "Analogique";
        default: return "Delai";
    }
}

const char *default_source_label(uint8_t phys_input) {
    static constexpr const char *kNames[4] = {"Analogique", "Bluetooth", "USB", "SPDIF"};
    return (phys_input < 4) ? kNames[phys_input] : "?";
}

bool parse_hmi_record(const uint8_t *data, size_t len, HmiProfile &out) {
    if (!parse_impl(data, len, nullptr)) {
        return false;
    }
    return parse_impl(data, len, &out);
}

void build_hmi_profile(const uint8_t *buf, size_t len, HmiProfile &out) {
    static RoleTriple roles[dsp::kMaxRoles];  // hors pile (appels séquentiels du service)
    const size_t n = collect_roles(buf, len, roles, dsp::kMaxRoles);

    ddmp::DdmpLayout lay{};
    ddmp::locate_records(buf, len, lay);
    const bool ok = lay.hmi_data_offset != 0 &&
                    parse_hmi_record(buf + lay.hmi_data_offset, lay.hmi_data_len, out);
    if (!ok) {
        fallback_from_roles(roles, n, out);
    }
    // Limites des délais : toujours celles de la table des rôles (tampon réel du bloc)
    for (uint8_t i = 0; i < out.item_count; ++i) {
        HmiItem &it = out.items[i];
        if (it.group != HmiGroup::Delay) {
            continue;
        }
        for (size_t k = 0; k < n; ++k) {
            if (roles[k].role_id == it.role_id) {
                it.delay_limit = roles[k].limit;
            }
        }
    }
    if (out.source_count == 0 && out.find(dsp::role_id::kSourceMux) != nullptr) {
        add_default_sources(out);
    }
}

void build_legacy_profile(HmiProfile &out) {
    RoleTriple roles[24];
    size_t n = 0;
    for (uint16_t b = 1; b <= 18; ++b) {
        roles[n++] = {b, 5, 0};
    }
    for (uint16_t r : {dsp::role_id::kDelay1, dsp::role_id::kDelay2, dsp::role_id::kDelay3,
                       dsp::role_id::kSourceMux, dsp::role_id::kVolAnalogL, dsp::role_id::kVolAnalogR}) {
        roles[n++] = {r, 1, 0};
    }
    fallback_from_roles(roles, n, out);
}

}  // namespace dsproamp::dspmap
