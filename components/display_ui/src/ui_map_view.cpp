#include "ui_map_view.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "dspmap_service.hpp"
#include "hmi_profile.hpp"

namespace dsproamp::ui {

namespace {

UiMapView s_view{};
bool s_view_built = false;
dspmap::HmiProfile s_profile{};  // copie de travail (tâche IHM uniquement)

void copy_label(char (&dst)[17], const char *src) {
    std::strncpy(dst, src, sizeof(dst) - 1);
    dst[sizeof(dst) - 1] = '\0';
}

void build_view(const dspmap::HmiProfile &p, UiMapView &v) {
    const uint32_t gen = v.generation;
    v = UiMapView{};
    v.generation = gen;
    std::snprintf(v.map_name, sizeof(v.map_name), "%s", p.map_name);

    for (uint8_t i = 0; i < p.item_count; ++i) {
        const dspmap::HmiItem &it = p.items[i];
        if ((it.group == dspmap::HmiGroup::Eq || it.group == dspmap::HmiGroup::Filter) &&
            it.role_id >= 1 && it.role_id <= 18 && v.band_count < 18) {
            v.bands[v.band_count] = static_cast<uint8_t>(it.role_id);
            v.band_group[v.band_count] = (it.group == dspmap::HmiGroup::Eq) ? kGroupEq : kGroupFilter;
            copy_label(v.band_labels[v.band_count], it.label);
            ++v.band_count;
        } else if (it.group == dspmap::HmiGroup::Delay && it.role_id >= dsp::role_id::kDelay1 &&
                   it.role_id <= dsp::role_id::kDelay3 && v.delay_count < 3) {
            v.delay_cells[v.delay_count] = static_cast<uint8_t>(it.role_id - dsp::role_id::kDelay1 + 1);
            v.delay_limits[v.delay_count] = it.delay_limit;
            copy_label(v.delay_labels[v.delay_count], it.label);
            ++v.delay_count;
        } else if (it.group == dspmap::HmiGroup::Volume &&
                   (it.role_id == dsp::role_id::kVolAnalogL || it.role_id == dsp::role_id::kVolAnalogR) &&
                   v.vol_count < 2) {
            v.vol_channels[v.vol_count] = (it.role_id == dsp::role_id::kVolAnalogL) ? 0 : 1;
            copy_label(v.vol_labels[v.vol_count], it.label);
            ++v.vol_count;
        }
    }
    // Ordre croissant des rôles (le profil l'est déjà en principe)
    for (uint8_t i = 1; i < v.band_count; ++i) {
        for (uint8_t j = i; j > 0 && v.bands[j - 1] > v.bands[j]; --j) {
            std::swap(v.bands[j - 1], v.bands[j]);
            std::swap(v.band_group[j - 1], v.band_group[j]);
            char tmp[17];
            std::memcpy(tmp, v.band_labels[j - 1], sizeof(tmp));
            std::memcpy(v.band_labels[j - 1], v.band_labels[j], sizeof(tmp));
            std::memcpy(v.band_labels[j], tmp, sizeof(tmp));
        }
    }

    if (p.source_count > 0) {
        for (uint8_t i = 0; i < p.source_count && v.source_count < 4; ++i) {
            v.source_phys[v.source_count] = p.sources[i].phys_input;
            copy_label(v.source_labels[v.source_count], p.sources[i].label);
            ++v.source_count;
        }
    } else {
        // Map sans sélecteur de source : les 4 entrées physiques restent sélectionnables
        for (uint8_t phys = 0; phys < 4; ++phys) {
            v.source_phys[v.source_count] = phys;
            copy_label(v.source_labels[v.source_count], dspmap::default_source_label(phys));
            ++v.source_count;
        }
    }
}

int band_pos(uint8_t band) {
    for (uint8_t i = 0; i < s_view.band_count; ++i) {
        if (s_view.bands[i] == band) {
            return i;
        }
    }
    return -1;
}

bool in_group(uint8_t pos, int group) {
    return group == kGroupAll || s_view.band_group[pos] == group;
}

int source_pos(uint8_t phys) {
    for (uint8_t i = 0; i < s_view.source_count; ++i) {
        if (s_view.source_phys[i] == phys) {
            return i;
        }
    }
    return -1;
}

}  // namespace

bool map_view_refresh(const UiServices &svc) {
    if (svc.dsp_map == nullptr) {
        if (!s_view_built) {
            dspmap::build_legacy_profile(s_profile);
            build_view(s_profile, s_view);
            s_view.generation = 1;
            s_view_built = true;
            return true;
        }
        return false;
    }
    const uint32_t gen = svc.dsp_map->hmi_generation();
    if (s_view_built && gen == s_view.generation) {
        return false;
    }
    svc.dsp_map->hmi_snapshot(s_profile);
    build_view(s_profile, s_view);
    s_view.generation = gen;
    s_view_built = true;
    return true;
}

const UiMapView &map_view() {
    return s_view;
}

bool mv_has_band(uint8_t band, int group) {
    const int pos = band_pos(band);
    return pos >= 0 && in_group(static_cast<uint8_t>(pos), group);
}

uint8_t mv_band_count(int group) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < s_view.band_count; ++i) {
        if (in_group(i, group)) {
            ++n;
        }
    }
    return n;
}

uint8_t mv_first_band(int group) {
    for (uint8_t i = 0; i < s_view.band_count; ++i) {
        if (in_group(i, group)) {
            return s_view.bands[i];
        }
    }
    return 0;
}

uint8_t mv_step_band(uint8_t cur, int dir, int group) {
    const int n = s_view.band_count;
    if (mv_band_count(group) == 0) {
        return 0;
    }
    const int pos = band_pos(cur);
    if (pos < 0 || !in_group(static_cast<uint8_t>(pos), group)) {
        return mv_first_band(group);
    }
    const int step = (dir >= 0) ? 1 : -1;
    int p = pos;
    for (int k = 0; k < n; ++k) {
        p = ((p + step) % n + n) % n;
        if (in_group(static_cast<uint8_t>(p), group)) {
            return s_view.bands[p];
        }
    }
    return cur;
}

const char *mv_band_label(uint8_t band) {
    const int pos = band_pos(band);
    if (pos >= 0) {
        return s_view.band_labels[pos];
    }
    static char buf[17];
    return dspmap::default_eq_label(band, buf, sizeof(buf));
}

const char *mv_delay_label(int slot) {
    if (slot >= 0 && slot < s_view.delay_count) {
        return s_view.delay_labels[slot];
    }
    return "";
}

uint8_t mv_delay_cell(int slot) {
    if (slot >= 0 && slot < s_view.delay_count) {
        return s_view.delay_cells[slot];
    }
    return 0;
}

float mv_delay_max_ms(int slot, uint8_t framerate) {
    static constexpr float kFs[4] = {44100.0f, 48000.0f, 88200.0f, 96000.0f};
    const float fs = kFs[(framerate <= 3) ? framerate : 1];
    const uint16_t limit = (slot >= 0 && slot < s_view.delay_count) ? s_view.delay_limits[slot] : 0;
    const float samples = (limit > 0) ? static_cast<float>(limit) : static_cast<float>(dsp::kMaxDelayTicks);
    return std::min(280.0f, samples * 1000.0f / fs);
}

const char *mv_vol_label(int slot) {
    if (slot >= 0 && slot < s_view.vol_count) {
        return s_view.vol_labels[slot];
    }
    return "";
}

uint8_t mv_vol_channel(int slot) {
    if (slot >= 0 && slot < s_view.vol_count) {
        return s_view.vol_channels[slot];
    }
    return 0xFF;
}

uint8_t mv_step_source(uint8_t cur_phys, int dir) {
    const int n = s_view.source_count;
    if (n == 0) {
        return cur_phys;
    }
    int pos = source_pos(cur_phys);
    if (pos < 0) {
        return s_view.source_phys[0];
    }
    pos = ((pos + ((dir >= 0) ? 1 : -1)) % n + n) % n;
    return s_view.source_phys[pos];
}

const char *mv_source_label(uint8_t phys) {
    const int pos = source_pos(phys);
    return (pos >= 0) ? s_view.source_labels[pos] : dspmap::default_source_label(phys);
}

const char *mv_source_short(uint8_t phys, char (&buf)[5]) {
    static constexpr const char *kShort[4] = {"Ana ", "BT  ", "USB ", "SPDI"};
    const char *label = mv_source_label(phys);
    if (phys < 4 && std::strcmp(label, dspmap::default_source_label(phys)) == 0) {
        return kShort[phys];  // libellé d'origine : abréviation historique
    }
    std::snprintf(buf, sizeof(buf), "%-4.4s", label);
    return buf;
}

}  // namespace dsproamp::ui
