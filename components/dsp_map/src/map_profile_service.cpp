#include "map_profile_service.hpp"
#include "dspmap_format.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include "esp_log.h"

namespace dsproamp::dspmap {

namespace {
constexpr const char *kTag = "dspmap_profile";
}  // namespace

void MapProfileService::init(audio::AudioManager *audio, cfg::ConfigManager *config, CtrlService *ctrl) {
    audio_ = audio;
    config_ = config;
    ctrl_ = ctrl;
    if (mutex_ == nullptr) {
        mutex_ = xSemaphoreCreateMutex();
    }
}

void MapProfileService::lock() const {
    if (mutex_ != nullptr) {
        xSemaphoreTake(mutex_, portMAX_DELAY);
    }
}

void MapProfileService::unlock() const {
    if (mutex_ != nullptr) {
        xSemaphoreGive(mutex_);
    }
}

void MapProfileService::publish(const uint8_t *buf, size_t len, const char *map_name) {
    if (buf != nullptr && len > ddmp::kHeaderSize) {
        build_hmi_profile(buf, len, pending_);
    } else {
        build_legacy_profile(pending_);
    }
    std::snprintf(pending_.map_name, sizeof(pending_.map_name), "%s", map_name != nullptr ? map_name : "");
    lock();
    pending_.generation = active_.generation;
    const bool changed = std::memcmp(&pending_, &active_, sizeof(HmiProfile)) != 0;
    if (changed) {
        active_ = pending_;
        active_.generation = gen_.load() + 1U;
    }
    unlock();
    if (changed) {
        gen_.store(active_.generation);
        ESP_LOGI(kTag, "Profil IHM '%s' : %u elements, %u sources, profil %08lx%s",
                 active_.map_name, static_cast<unsigned>(active_.item_count),
                 static_cast<unsigned>(active_.source_count),
                 static_cast<unsigned long>(active_.profile_id), active_.embedded ? "" : " (deduit des roles)");
    }
}

void MapProfileService::snapshot(HmiProfile &out) const {
    lock();
    out = active_;
    unlock();
}

void MapProfileService::seed_from_hmi(cfg::AppConfig &cfg, void *ctx) {
    const auto *p = static_cast<const HmiProfile *>(ctx);
    for (uint8_t i = 0; i < p->item_count; ++i) {
        const HmiItem &it = p->items[i];
        if (!it.has_default) {
            continue;
        }
        if ((it.group == HmiGroup::Eq || it.group == HmiGroup::Filter) && it.role_id >= 1 &&
            it.role_id < dsp::kNumEqBands) {
            dsp::EqBandConfig &b = cfg.eq_bands[it.role_id];
            b.filter_type = static_cast<dsp::FilterType>((it.eq.type <= 11) ? it.eq.type : 0);
            b.state = it.eq.enabled ? dsp::EqState::On : dsp::EqState::Off;
            b.phase = dsp::EqPhase::Deg0;
            b.freq = std::clamp(it.eq.freq, 20.0f, 20000.0f);
            b.Q = std::clamp(it.eq.q, 0.1f, 10.0f);
            b.gain = std::clamp(it.eq.gain, -15.0f, 15.0f);
            b.boost = std::clamp(it.eq.boost, -15.0f, 15.0f);
            b.S = std::clamp(it.eq.s, 0.1f, 10.0f);
            b.bandwidth = std::clamp(it.eq.bandwidth, 0.1f, 10.0f);
        } else if (it.group == HmiGroup::Delay && it.role_id >= dsp::role_id::kDelay1 &&
                   it.role_id <= dsp::role_id::kDelay3) {
            cfg.delays_ms[it.role_id - dsp::role_id::kDelay1] = std::clamp(it.delay_ms, 0.0f, 280.0f);
        }
    }
    if (p->has_initial_source) {
        cfg.src = p->initial_source;
    }
}

void MapProfileService::clamp_source_to_pending() {
    if (config_ == nullptr || pending_.source_count == 0) {
        return;
    }
    bool ok = true;
    if (!config_->read([&](const cfg::AppConfig &c) { ok = pending_.has_source(c.src); })) {
        return;
    }
    if (!ok) {
        const uint8_t first = pending_.sources[0].phys_input;
        config_->update(cfg::SaveMask::Source, [&](cfg::AppConfig &c) {
            if (!pending_.has_source(c.src)) {
                c.src = first;
            }
        });
    }
}

void MapProfileService::update_mux_map(const HmiProfile &p) {
    static constexpr uint8_t kDefault[4] = {0, 1, 2, 2};
    for (uint8_t phys = 0; phys < 4; ++phys) {
        uint8_t mux = kDefault[phys];
        for (uint8_t i = 0; i < p.source_count; ++i) {
            if (p.sources[i].phys_input == phys) {
                mux = p.sources[i].mux_index;
                break;
            }
        }
        mux_map_[phys].store(mux);
    }
}

uint8_t MapProfileService::mux_resolver_cb(uint8_t phys, void *ctx) {
    const auto *self = static_cast<const MapProfileService *>(ctx);
    return (phys < 4) ? self->mux_map_[phys].load() : 2;
}

void MapProfileService::activate_pending() {
    update_mux_map(pending_);  // avant la sélection de source du rechargement
    if (ctrl_ != nullptr) {
        ctrl_->activate(pending_.profile_id, false);
    }
    if (config_ == nullptr) {
        return;
    }
    const esp_err_t err = config_->activate_map_profile(
        pending_.profile_id, pending_.defaults_crc,
        pending_.embedded ? &MapProfileService::seed_from_hmi : nullptr, &pending_);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "Reglages par map : %s", esp_err_to_name(err));
    }
    clamp_source_to_pending();
}

void MapProfileService::rekey_active() {
    if (config_ != nullptr) {
        // Libellés / structure mis à jour par l'appli : les réglages en cours sont conservés
        config_->rekey_map_profile(active_.profile_id, active_.defaults_crc);
    }
    update_mux_map(active_);
    if (ctrl_ != nullptr) {
        ctrl_->activate(active_.profile_id, true);
    }
}

void MapProfileService::apply_source_after_reload() {
    if (audio_ == nullptr || config_ == nullptr) {
        return;
    }
    uint8_t src = 1;
    config_->read([&](const cfg::AppConfig &c) { src = c.src; });
    if (src <= 3 && static_cast<uint8_t>(audio_->current_source()) != src) {
        audio_->select_source(static_cast<audio::AudioSource>(src));
    }
}

}  // namespace dsproamp::dspmap
