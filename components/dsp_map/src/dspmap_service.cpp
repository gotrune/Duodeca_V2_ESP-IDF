#include "dspmap_service.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace dsproamp::dspmap {

namespace {
constexpr const char *kTag = "dspmap_service";

bool starts_with_ci(const char *s, const char *prefix) {
    while (*prefix != '\0') {
        if (*s == '\0') {
            return false;
        }
        if (std::tolower(static_cast<unsigned char>(*s)) !=
            std::tolower(static_cast<unsigned char>(*prefix))) {
            return false;
        }
        ++s;
        ++prefix;
    }
    return true;
}

bool equals_ci(const char *s, const char *word) {
    return starts_with_ci(s, word) && s[std::strlen(word)] == '\0';
}

int hex_val(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

bool parse_u32_dec(const char *s, size_t len, uint32_t &out_val) {
    if (s == nullptr || len == 0 || len > 10) {
        return false;
    }
    uint64_t acc = 0;
    for (size_t i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') {
            return false;
        }
        acc = acc * 10ULL + static_cast<uint64_t>(s[i] - '0');
        if (acc > 0xFFFFFFFFULL) {
            return false;
        }
    }
    out_val = static_cast<uint32_t>(acc);
    return true;
}

bool parse_hex_u32(const char *s, size_t len, size_t min_digits, size_t max_digits, uint32_t &out_val) {
    if (s == nullptr || len < min_digits || len > max_digits) {
        return false;
    }
    uint32_t acc = 0;
    for (size_t i = 0; i < len; ++i) {
        const int v = hex_val(s[i]);
        if (v < 0) {
            return false;
        }
        acc = (acc << 4) | static_cast<uint32_t>(v);
    }
    out_val = acc;
    return true;
}

/** Découpe "a,b" en deux champs ; retourne false si la virgule manque ou s'il y en a plus. */
bool split2(const char *arg, const char *&first, size_t &first_len, const char *&second) {
    const char *comma = std::strchr(arg, ',');
    if (comma == nullptr || std::strchr(comma + 1, ',') != nullptr) {
        return false;
    }
    first = arg;
    first_len = static_cast<size_t>(comma - arg);
    second = comma + 1;
    return true;
}

/** Décode une chaîne hexadécimale (longueur paire) dans `out`. */
bool decode_hex(const char *hex, size_t hex_len, uint8_t *out) {
    for (size_t i = 0; i < hex_len / 2; ++i) {
        const int hi = hex_val(hex[2 * i]);
        const int lo = hex_val(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

const char *origin_str(MapOrigin o) {
    switch (o) {
        case MapOrigin::Flash:
            return "flash";
        case MapOrigin::Ram:
            return "ram";
        case MapOrigin::Builtin:
        default:
            return "builtin";
    }
}

int64_t now_ms() {
    return esp_timer_get_time() / 1000;
}

struct DdmpLoaderCtx {
    dsp::Adau1701Dsp *dsp = nullptr;
    const uint8_t *buf = nullptr;
    size_t len = 0;
};
}  // namespace

DspMapService::~DspMapService() {
    free_staging();
    free_design_staging();
    free_ram_map();
}

void DspMapService::free_staging() {
    if (staging_buf_ != nullptr) {
        std::free(staging_buf_);
        staging_buf_ = nullptr;
    }
    expected_len_ = 0;
    expected_crc32_ = 0;
    received_len_ = 0;
    last_chunk_offset_ = 0;
    last_chunk_len_ = 0;
    has_last_chunk_ = false;
    transfer_active_ = false;
    staging_validated_ = false;
    staging_hdr_ = ddmp::DdmpHeader{};
    staging_records_ = 0;
}

void DspMapService::free_design_staging() {
    if (design_buf_ != nullptr) {
        std::free(design_buf_);
        design_buf_ = nullptr;
    }
    design_expected_len_ = 0;
    design_expected_crc_ = 0;
    design_received_ = 0;
}

void DspMapService::free_ram_map() {
    if (ram_map_ != nullptr) {
        std::free(ram_map_);
        ram_map_ = nullptr;
    }
}

void DspMapService::set_active_builtin() {
    free_ram_map();
    active_origin_ = MapOrigin::Builtin;
    const uint8_t *buf = dsp::builtin_map_data();
    const size_t len = dsp::builtin_map_size();
    ddmp::DdmpHeader hdr{};
    if (ddmp::validate_ddmp(buf, len, &hdr) == ddmp::ValidateError::Ok) {
        ddmp::sanitize_name(hdr.name, active_name_, sizeof(active_name_));
        active_payload_crc32_ = hdr.payload_crc32;
        active_len_ = len;
        active_roles_ = hdr.role_count;
        active_version_ = hdr.version;
        active_meta_ = ddmp::read_meta(buf, len);
        refresh_hmi(buf, len);
    } else {
        // Map embarquée absente/corrompue : image SigmaStudio historique (non relisible)
        std::snprintf(active_name_, sizeof(active_name_), "Duodeca Factory (legacy)");
        active_payload_crc32_ = 0;
        active_len_ = 0;
        active_roles_ = static_cast<uint16_t>((dsp_ != nullptr) ? dsp_->role_count() : 24);
        active_version_ = 1;
        active_meta_ = ddmp::DdmpMeta{};
        refresh_hmi(nullptr, 0);
    }
    active_seq_ = 0;
    if (audio_ != nullptr) {
        audio_->set_map_rate_family(active_meta_.max_rate_family);
    }
}

void DspMapService::set_active_ddmp(MapOrigin origin, const ddmp::DdmpHeader &hdr,
                                    size_t total_len, uint32_t seq, const uint8_t *buf) {
    active_origin_ = origin;
    ddmp::sanitize_name(hdr.name, active_name_, sizeof(active_name_));
    active_payload_crc32_ = hdr.payload_crc32;
    active_len_ = total_len;
    active_seq_ = seq;
    active_roles_ = hdr.role_count;
    active_version_ = hdr.version;
    active_meta_ = (buf != nullptr) ? ddmp::read_meta(buf, total_len) : ddmp::DdmpMeta{};
    if (buf != nullptr) {
        refresh_hmi(buf, total_len);
    }
    if (audio_ != nullptr) {
        audio_->set_map_rate_family(active_meta_.max_rate_family);
    }
}

// ---------------------------------------------------------------------------
// Profil IHM et réglages par map
// ---------------------------------------------------------------------------

void DspMapService::refresh_hmi(const uint8_t *buf, size_t len) {
    if (buf != nullptr && len > ddmp::kHeaderSize) {
        build_hmi_profile(buf, len, pending_hmi_);
    } else {
        build_legacy_profile(pending_hmi_);
    }
    std::snprintf(pending_hmi_.map_name, sizeof(pending_hmi_.map_name), "%s", active_name_);
    if (hmi_mutex_ != nullptr) {
        xSemaphoreTake(hmi_mutex_, portMAX_DELAY);
    }
    pending_hmi_.generation = hmi_.generation;
    const bool changed = std::memcmp(&pending_hmi_, &hmi_, sizeof(HmiProfile)) != 0;
    if (changed) {
        hmi_ = pending_hmi_;
        hmi_.generation = hmi_gen_.load() + 1U;
    }
    if (hmi_mutex_ != nullptr) {
        xSemaphoreGive(hmi_mutex_);
    }
    if (changed) {
        hmi_gen_.store(hmi_.generation);
        ESP_LOGI(kTag, "Profil IHM '%s' : %u elements, %u sources, profil %08lx%s",
                 hmi_.map_name, static_cast<unsigned>(hmi_.item_count),
                 static_cast<unsigned>(hmi_.source_count),
                 static_cast<unsigned long>(hmi_.profile_id), hmi_.embedded ? "" : " (deduit des roles)");
    }
}

void DspMapService::hmi_snapshot(HmiProfile &out) const {
    if (hmi_mutex_ != nullptr) {
        xSemaphoreTake(hmi_mutex_, portMAX_DELAY);
    }
    out = hmi_;
    if (hmi_mutex_ != nullptr) {
        xSemaphoreGive(hmi_mutex_);
    }
}

void DspMapService::seed_from_hmi(cfg::AppConfig &cfg, void *ctx) {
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

void DspMapService::clamp_source_to_pending() {
    if (config_ == nullptr || pending_hmi_.source_count == 0) {
        return;
    }
    SemaphoreHandle_t mtx = config_->mutex();
    if (mtx != nullptr && xSemaphoreTake(mtx, pdMS_TO_TICKS(100)) != pdTRUE) {
        return;
    }
    const uint8_t cur = config_->config().src;
    const bool ok = pending_hmi_.has_source(cur);
    if (!ok) {
        config_->config().src = pending_hmi_.sources[0].phys_input;
    }
    if (mtx != nullptr) {
        xSemaphoreGive(mtx);
    }
    if (!ok) {
        config_->mark_dirty(cfg::SaveMask::Source);
    }
}

void DspMapService::activate_pending_profile() {
    if (config_ == nullptr) {
        return;
    }
    const esp_err_t err = config_->activate_map_profile(
        pending_hmi_.profile_id, pending_hmi_.defaults_crc,
        pending_hmi_.embedded ? &DspMapService::seed_from_hmi : nullptr, &pending_hmi_);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "Reglages par map : %s", esp_err_to_name(err));
    }
    clamp_source_to_pending();
}

void DspMapService::pre_apply_profile_cb(void *ctx) {
    static_cast<DspMapService *>(ctx)->activate_pending_profile();
}

void DspMapService::apply_source_after_reload() {
    if (audio_ == nullptr || config_ == nullptr) {
        return;
    }
    uint8_t src = 1;
    SemaphoreHandle_t mtx = config_->mutex();
    if (mtx == nullptr || xSemaphoreTake(mtx, pdMS_TO_TICKS(100)) == pdTRUE) {
        src = config_->config().src;
        if (mtx != nullptr) {
            xSemaphoreGive(mtx);
        }
    }
    if (src <= 3 && static_cast<uint8_t>(audio_->current_source()) != src) {
        audio_->select_source(static_cast<audio::AudioSource>(src));
    }
}

esp_err_t DspMapService::init(dsp::Adau1701Dsp *dsp, amp::Tas5760mAmp *amps,
                              audio::AudioManager *audio, cfg::ConfigManager *config) {
    dsp_ = dsp;
    amps_ = amps;
    audio_ = audio;
    config_ = config;
    if (hmi_mutex_ == nullptr) {
        hmi_mutex_ = xSemaphoreCreateMutex();
    }
    set_active_builtin();
    return store_.init();
}

esp_err_t DspMapService::load_at_boot() {
    bool use_flash = false;
    SlotInfo active_slot{};
    if (store_.is_ready()) {
        esp_err_t nvs_err = store_.get_use_flash(use_flash);
        if (nvs_err != ESP_OK) {
            ESP_LOGW(kTag, "Lecture NVS use_flash echouee (%s), repli usine",
                     esp_err_to_name(nvs_err));
            use_flash = false;
        }
        flash_valid_ = store_.find_active_slot(active_slot);
    }

    if (use_flash && store_.is_ready() && flash_valid_) {
        uint8_t *flash_buf = nullptr;
        size_t flash_len = 0;
        ddmp::DdmpHeader hdr{};
        uint16_t rec_count = 0;
        esp_err_t read_err = store_.read_active_map(&flash_buf, flash_len, hdr, rec_count);
        if (read_err == ESP_OK && flash_buf != nullptr) {
            const ddmp::DdmpMeta meta = ddmp::read_meta(flash_buf, flash_len);
            if (dsp_ != nullptr && dsp_->is_present()) {
                esp_err_t load_err = dsp_->load_ddmp_buffer(flash_buf, flash_len);
                if (load_err == ESP_OK) {
                    // Réglages mémorisés pour cette map (appliqués ensuite par AudioManager)
                    build_hmi_profile(flash_buf, flash_len, pending_hmi_);
                    activate_pending_profile();
                    set_active_ddmp(MapOrigin::Flash, hdr, flash_len, hdr.seq, flash_buf);
                    flash_slot_offset_ = active_slot.offset;
                    std::free(flash_buf);
                    ESP_LOGI(kTag, "Map flash active chargee ('%s', %u o, seq=%lu, roles=%u, %u instr)",
                             active_name_, static_cast<unsigned>(flash_len),
                             static_cast<unsigned long>(hdr.seq),
                             static_cast<unsigned>(hdr.role_count),
                             static_cast<unsigned>(meta.instructions_used));
                    return ESP_OK;
                }
                std::free(flash_buf);
                ESP_LOGW(kTag, "Echec chargement map flash vers ADAU1701 (%s) — repli usine",
                         esp_err_to_name(load_err));
            } else {
                set_active_ddmp(MapOrigin::Flash, hdr, flash_len, hdr.seq, flash_buf);
                flash_slot_offset_ = active_slot.offset;
                std::free(flash_buf);
                return ESP_ERR_NOT_FOUND;
            }
        } else {
            if (flash_buf != nullptr) {
                std::free(flash_buf);
            }
            ESP_LOGW(kTag, "Slot flash DDMP invalide (%s) — repli usine",
                     esp_err_to_name(read_err));
        }
    } else if (use_flash) {
        ESP_LOGW(kTag, "use_flash=1 mais aucun slot flash valide — repli usine");
    }

    esp_err_t err = ESP_OK;
    if (dsp_ != nullptr) {
        if (dsp_->is_present()) {
            err = dsp_->load_program();
        } else {
            dsp_->use_builtin_roles();
            err = ESP_ERR_NOT_FOUND;
        }
    }
    set_active_builtin();
    pending_hmi_ = hmi_;
    activate_pending_profile();
    return err;
}

esp_err_t DspMapService::loader_ddmp_cb(void *ctx) {
    auto *c = static_cast<DdmpLoaderCtx *>(ctx);
    if (c == nullptr || c->dsp == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    return c->dsp->load_ddmp_buffer(c->buf, c->len);
}

esp_err_t DspMapService::loader_builtin_cb(void *ctx) {
    auto *dsp = static_cast<dsp::Adau1701Dsp *>(ctx);
    if (dsp == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    return dsp->load_program();
}

// ---------------------------------------------------------------------------
// Accès à la map active (relecture par les applis, COMMIT, DSPDESIGN)
// ---------------------------------------------------------------------------

esp_err_t DspMapService::read_active_bytes(size_t offset, uint8_t *out, size_t len) const {
    if (out == nullptr || offset + len > active_len_) {
        return ESP_ERR_INVALID_ARG;
    }
    switch (active_origin_) {
        case MapOrigin::Builtin:
            if (active_len_ == 0) {
                return ESP_ERR_NOT_FOUND;
            }
            std::memcpy(out, dsp::builtin_map_data() + offset, len);
            return ESP_OK;
        case MapOrigin::Ram:
            if (ram_map_ == nullptr) {
                return ESP_ERR_NOT_FOUND;
            }
            std::memcpy(out, ram_map_ + offset, len);
            return ESP_OK;
        case MapOrigin::Flash:
        default:
            return store_.read_slot_bytes(flash_slot_offset_, offset, out, len);
    }
}

uint8_t *DspMapService::copy_active_map(size_t &out_len, size_t extra) const {
    out_len = 0;
    if (active_len_ == 0) {
        return nullptr;
    }
    uint8_t *buf = static_cast<uint8_t *>(std::malloc(active_len_ + extra));
    if (buf == nullptr) {
        return nullptr;
    }
    if (read_active_bytes(0, buf, active_len_) != ESP_OK) {
        std::free(buf);
        return nullptr;
    }
    out_len = active_len_;
    return buf;
}

void DspMapService::patch_params_from_shadow(uint8_t *buf, size_t len) const {
    if (dsp_ == nullptr) {
        return;
    }
    ddmp::DdmpLayout lay{};
    ddmp::locate_records(buf, len, lay);
    if (lay.params_data_offset == 0) {
        return;
    }
    const size_t n_words = std::min<size_t>(lay.params_data_len / 4U, dsp::kParamRamWords);
    // Les adresses à rôle appartiennent au firmware (réécrites depuis la NVS à chaque
    // chargement) : elles gardent la valeur de la map, seules les autres sont recopiées.
    dsp::RoleEntry roles[dsp::kMaxRoles];
    const size_t n_roles = dsp_->copy_roles(roles, dsp::kMaxRoles);
    auto is_role_addr = [&](size_t a) {
        for (size_t r = 0; r < n_roles; ++r) {
            if (a >= roles[r].addr && a < static_cast<size_t>(roles[r].addr) + roles[r].word_count) {
                return true;
            }
        }
        return false;
    };
    int32_t words[8];
    for (size_t base = 0; base < n_words; base += 8) {
        const size_t n = std::min<size_t>(8, n_words - base);
        dsp_->read_param_shadow(static_cast<uint16_t>(base), words, n);
        for (size_t i = 0; i < n; ++i) {
            if (is_role_addr(base + i)) {
                continue;
            }
            uint8_t *p = buf + lay.params_data_offset + 4 * (base + i);
            const uint32_t w = static_cast<uint32_t>(words[i]);
            p[0] = static_cast<uint8_t>(w >> 24);
            p[1] = static_cast<uint8_t>(w >> 16);
            p[2] = static_cast<uint8_t>(w >> 8);
            p[3] = static_cast<uint8_t>(w);
        }
    }
}

uint32_t DspMapService::shadow_crc32() const {
    uint32_t crc = 0;
    if (dsp_ == nullptr) {
        return crc;
    }
    int32_t words[8];
    uint8_t bytes[32];
    for (size_t base = 0; base < dsp::kParamRamWords; base += 8) {
        dsp_->read_param_shadow(static_cast<uint16_t>(base), words, 8);
        for (size_t i = 0; i < 8; ++i) {
            const uint32_t w = static_cast<uint32_t>(words[i]);
            bytes[4 * i + 0] = static_cast<uint8_t>(w >> 24);
            bytes[4 * i + 1] = static_cast<uint8_t>(w >> 16);
            bytes[4 * i + 2] = static_cast<uint8_t>(w >> 8);
            bytes[4 * i + 3] = static_cast<uint8_t>(w);
        }
        crc = ddmp::crc32_update(crc, bytes, sizeof(bytes));
    }
    return crc;
}

esp_err_t DspMapService::persist_map(uint8_t *buf, size_t len, bool buf_owned_by_caller, uint32_t &out_seq) {
    ddmp::refresh_crcs(buf, len);
    ddmp::DdmpHeader hdr{};
    if (ddmp::validate_ddmp(buf, len, &hdr) != ddmp::ValidateError::Ok) {
        if (!buf_owned_by_caller) {
            std::free(buf);
        }
        return ESP_ERR_INVALID_ARG;
    }

    if (active_origin_ == MapOrigin::Ram) {
        // Map d'essai en RAM : mise à jour en mémoire seulement (pas d'écriture flash)
        if (buf != ram_map_) {
            free_ram_map();
            ram_map_ = buf;
        }
        set_active_ddmp(MapOrigin::Ram, hdr, len, 0, ram_map_);
        out_seq = 0;
        return ESP_OK;
    }

    if (!store_.is_ready()) {
        if (!buf_owned_by_caller) {
            std::free(buf);
        }
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t seq = 0;
    size_t slot = 0;
    esp_err_t err = store_.save_map(buf, len, seq, &slot);
    if (err == ESP_OK) {
        err = store_.set_use_flash(true);
    }
    if (err == ESP_OK) {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(buf, len, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, seq, buf);
        flash_slot_offset_ = slot;
        flash_valid_ = true;
        out_seq = seq;
    }
    if (!buf_owned_by_caller) {
        std::free(buf);
    }
    return err;
}

esp_err_t DspMapService::commit_params(uint32_t &out_seq) {
    params_dirty_ = false;
    if (active_origin_ == MapOrigin::Ram && ram_map_ != nullptr) {
        patch_params_from_shadow(ram_map_, active_len_);
        return persist_map(ram_map_, active_len_, true, out_seq);
    }
    size_t len = 0;
    uint8_t *buf = copy_active_map(len);
    if (buf == nullptr) {
        return (active_len_ == 0) ? ESP_ERR_NOT_SUPPORTED : ESP_ERR_NO_MEM;
    }
    patch_params_from_shadow(buf, len);
    const esp_err_t err = persist_map(buf, len, false, out_seq);
    ESP_LOGI(kTag, "COMMIT parametres -> %s (seq=%lu, heap libre=%u o) : %s",
             origin_str(active_origin_), static_cast<unsigned long>(out_seq),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)), esp_err_to_name(err));
    return err;
}

bool DspMapService::poll(int64_t now) {
    if (!params_dirty_ || transfer_active_) {
        return false;
    }
    if (now - params_dirty_since_ms_ < kAutoCommitDelayMs) {
        return false;
    }
    uint32_t seq = 0;
    return commit_params(seq) == ESP_OK;
}

// ---------------------------------------------------------------------------
// Commandes
// ---------------------------------------------------------------------------

esp_err_t DspMapService::handle_command(const char *line, char *reply_buf, size_t reply_buf_sz) {
    if (line == nullptr || reply_buf == nullptr || reply_buf_sz == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    reply_buf[0] = '\0';

    while (*line == ' ' || *line == '\t' || *line == '\r' || *line == '\n') {
        ++line;
    }
    size_t raw_len = std::strlen(line);
    while (raw_len > 0 && (line[raw_len - 1] == ' ' || line[raw_len - 1] == '\t' ||
                           line[raw_len - 1] == '\r' || line[raw_len - 1] == '\n')) {
        --raw_len;
    }

    char clean[128];
    if (raw_len >= sizeof(clean)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LINE_TOO_LONG\n");
        return ESP_ERR_INVALID_SIZE;
    }
    std::memcpy(clean, line, raw_len);
    clean[raw_len] = '\0';

    if (starts_with_ci(clean, "DSPMAP:")) {
        return handle_dspmap(clean + 7, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(clean, "DSPPARAM:")) {
        return handle_dspparam(clean + 9, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(clean, "DSPDESIGN:")) {
        return handle_dspdesign(clean + 10, reply_buf, reply_buf_sz);
    }

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UNKNOWN\n");
    return ESP_ERR_INVALID_ARG;
}

esp_err_t DspMapService::handle_dspmap(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    if (starts_with_ci(arg, "BEGIN,")) {
        return handle_begin(arg + 6, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(arg, "DATA,")) {
        return handle_data(arg + 5, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(arg, "READ,")) {
        return handle_read(arg + 5, reply_buf, reply_buf_sz);
    }
    if (starts_with_ci(arg, "END")) {
        if (arg[3] != '\0') {
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        return handle_end(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "LOAD")) {
        return handle_load(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "SAVE")) {
        return handle_save(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "ABORT")) {
        return handle_abort(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "DEFAULT")) {
        return handle_default(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "INFO")) {
        return handle_info(reply_buf, reply_buf_sz);
    }

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,CMD_INCONNUE\n");
    return ESP_ERR_INVALID_ARG;
}

esp_err_t DspMapService::handle_begin(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    const char *len_str = nullptr;
    size_t len_len = 0;
    const char *crc_str = nullptr;
    if (!split2(arg, len_str, len_len, crc_str)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t total_len = 0;
    if (!parse_u32_dec(len_str, len_len, total_len)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_LEN\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (total_len <= ddmp::kHeaderSize || total_len > ddmp::kMaxMapSize) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,LEN_RANGE\n");
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t crc_val = 0;
    if (!parse_hex_u32(crc_str, std::strlen(crc_str), 8, 8, crc_val)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,BAD_CRC\n");
        return ESP_ERR_INVALID_ARG;
    }

    free_staging();
    staging_buf_ = static_cast<uint8_t *>(std::malloc(total_len));
    if (staging_buf_ == nullptr) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,NO_MEM\n");
        return ESP_ERR_NO_MEM;
    }

    expected_len_ = total_len;
    expected_crc32_ = crc_val;
    transfer_active_ = true;

    ESP_LOGI(kTag, "DSPMAP:BEGIN len=%lu crc=0x%08lX (heap libre=%u o)",
             static_cast<unsigned long>(total_len), static_cast<unsigned long>(crc_val),
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,BEGIN,%u\n",
                  static_cast<unsigned>(kChunkMaxBytes));
    return ESP_OK;
}

esp_err_t DspMapService::handle_data(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    if (!transfer_active_ || staging_buf_ == nullptr) {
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

    // Idempotence exacte du chunk immédiatement précédent
    if (has_last_chunk_ && offset == last_chunk_offset_ && chunk_len == last_chunk_len_ &&
        std::memcmp(staging_buf_ + last_chunk_offset_, chunk, chunk_len) == 0) {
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

    std::memcpy(staging_buf_ + received_len_, chunk, chunk_len);
    last_chunk_offset_ = received_len_;
    last_chunk_len_ = chunk_len;
    has_last_chunk_ = true;
    received_len_ += chunk_len;

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DATA,%u\n",
                  static_cast<unsigned>(received_len_));
    return ESP_OK;
}

esp_err_t DspMapService::handle_end(char *reply_buf, size_t reply_buf_sz) {
    if (staging_buf_ == nullptr || (!transfer_active_ && !staging_validated_)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,NO_TRANSFER\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (received_len_ != expected_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,INCOMPLETE\n");
        return ESP_ERR_INVALID_SIZE;
    }

    const uint32_t file_crc = ddmp::crc32(staging_buf_, expected_len_);
    if (file_crc != expected_crc32_) {
        ESP_LOGW(kTag, "DSPMAP:END CRC mismatch (got=0x%08lX exp=0x%08lX)",
                 static_cast<unsigned long>(file_crc),
                 static_cast<unsigned long>(expected_crc32_));
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,CRC_MISMATCH\n");
        return ESP_ERR_INVALID_CRC;
    }

    ddmp::DdmpHeader hdr{};
    uint16_t rec_count = 0;
    const ddmp::ValidateError verr = ddmp::validate_ddmp(staging_buf_, expected_len_, &hdr, &rec_count);
    if (verr != ddmp::ValidateError::Ok) {
        ESP_LOGW(kTag, "DSPMAP:END validation echouee : %s", ddmp::validate_error_str(verr));
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,%s\n", ddmp::validate_error_str(verr));
        return ESP_ERR_INVALID_ARG;
    }

    transfer_active_ = false;
    staging_validated_ = true;
    staging_hdr_ = hdr;
    staging_records_ = rec_count;

    ESP_LOGI(kTag, "DSPMAP:END OK (%u o, %u rec, %u roles)",
             static_cast<unsigned>(expected_len_), static_cast<unsigned>(rec_count),
             static_cast<unsigned>(hdr.role_count));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,END,%u,%u\n",
                  static_cast<unsigned>(rec_count), static_cast<unsigned>(hdr.role_count));
    return ESP_OK;
}

esp_err_t DspMapService::handle_load(char *reply_buf, size_t reply_buf_sz) {
    if (staging_buf_ == nullptr || !staging_validated_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (dsp_ == nullptr || !dsp_->is_present()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_DSP\n");
        return ESP_ERR_NOT_FOUND;
    }

    const ddmp::DdmpMeta meta = ddmp::read_meta(staging_buf_, expected_len_);
    DdmpLoaderCtx ctx{dsp_, staging_buf_, expected_len_};
    build_hmi_profile(staging_buf_, expected_len_, pending_hmi_);
    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->execute_dsp_reload(loader_ddmp_cb, &ctx, false,
                                         staging_hdr_.sample_rate_mode, meta.max_rate_family,
                                         &DspMapService::pre_apply_profile_cb, this);
    } else {
        if (amps_ != nullptr) {
            amps_->set_sleep(true);
        }
        err = loader_ddmp_cb(&ctx);
        if (amps_ != nullptr && err == ESP_OK) {
            amps_->set_sleep(false);
        }
    }

    if (err == ESP_ERR_NOT_SUPPORTED) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,TOO_HEAVY_FOR_96K\n");
        return err;
    }
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,%s\n", esp_err_to_name(err));
        return err;
    }

    // La map d'essai devient la map active en RAM (le tampon de réception lui est transféré)
    free_ram_map();
    ram_map_ = staging_buf_;
    const size_t len = expected_len_;
    const ddmp::DdmpHeader hdr = staging_hdr_;
    staging_buf_ = nullptr;
    free_staging();
    set_active_ddmp(MapOrigin::Ram, hdr, len, 0, ram_map_);
    params_dirty_ = false;
    apply_source_after_reload();
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,LOAD\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_save(char *reply_buf, size_t reply_buf_sz) {
    uint8_t *src = nullptr;
    size_t len = 0;
    ddmp::DdmpHeader hdr{};
    bool from_ram_map = false;
    if (staging_buf_ != nullptr && staging_validated_) {
        src = staging_buf_;
        len = expected_len_;
        hdr = staging_hdr_;
    } else if (active_origin_ == MapOrigin::Ram && ram_map_ != nullptr) {
        src = ram_map_;
        len = active_len_;
        ddmp::parse_and_validate_header(src, len, hdr);
        from_ram_map = true;
    } else {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (!store_.is_ready()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,NO_PART\n");
        return ESP_ERR_INVALID_STATE;
    }

    // La map active en RAM emporte ses réglages courants (Parameter RAM) en flash
    if (from_ram_map) {
        patch_params_from_shadow(src, len);
        ddmp::refresh_crcs(src, len);
    }

    uint32_t seq = 0;
    size_t slot = 0;
    esp_err_t err = store_.save_map(src, len, seq, &slot);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,%s\n", esp_err_to_name(err));
        return err;
    }

    err = store_.set_use_flash(true);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,NVS_ERR\n");
        return err;
    }

    flash_valid_ = true;
    if (from_ram_map) {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(src, len, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, seq, src);
        flash_slot_offset_ = slot;
        free_ram_map();
    }
    params_dirty_ = false;

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,SAVE,%lu\n", static_cast<unsigned long>(seq));
    return ESP_OK;
}

esp_err_t DspMapService::handle_abort(char *reply_buf, size_t reply_buf_sz) {
    free_staging();
    free_design_staging();
    ESP_LOGI(kTag, "DSPMAP:ABORT");
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,ABORT\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_default(char *reply_buf, size_t reply_buf_sz) {
    esp_err_t nvs_err = store_.set_use_flash(false);
    if (nvs_err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DEFAULT,NVS_ERR\n");
        return nvs_err;
    }

    if (dsp_ == nullptr || !dsp_->is_present()) {
        if (dsp_ != nullptr) {
            dsp_->use_builtin_roles();
        }
        set_active_builtin();
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DEFAULT,NO_DSP\n");
        return ESP_ERR_NOT_FOUND;
    }

    const ddmp::DdmpMeta meta = ddmp::read_meta(dsp::builtin_map_data(), dsp::builtin_map_size());
    if (ddmp::validate_ddmp(dsp::builtin_map_data(), dsp::builtin_map_size()) == ddmp::ValidateError::Ok) {
        build_hmi_profile(dsp::builtin_map_data(), dsp::builtin_map_size(), pending_hmi_);
    } else {
        build_legacy_profile(pending_hmi_);
    }
    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->execute_dsp_reload(loader_builtin_cb, dsp_, true, 0, meta.max_rate_family,
                                         &DspMapService::pre_apply_profile_cb, this);
    } else {
        if (amps_ != nullptr) {
            amps_->set_sleep(true);
        }
        err = loader_builtin_cb(dsp_);
        if (amps_ != nullptr && err == ESP_OK) {
            amps_->set_sleep(false);
        }
    }

    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DEFAULT,%s\n", esp_err_to_name(err));
        return err;
    }

    set_active_builtin();
    params_dirty_ = false;
    apply_source_after_reload();
    ESP_LOGI(kTag, "DSPMAP:DEFAULT applique (use_flash=0)");
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DEFAULT\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_info(char *reply_buf, size_t reply_buf_sz) {
    // Champs 1..7 : format historique (compatibilité). Champs 8..12 : ajouts DDMP v2.
    // Champs 13..14 : version IHM gérée (REC_HMI accepté) et profil de réglages actif.
    std::snprintf(reply_buf, reply_buf_sz,
                  "DSPMAP:INFO,%s,%s,%08lX,%u,%lu,%u,%u,%u,%u,%u,%08lX,%08lX,%u,%08lX\n",
                  origin_str(active_origin_),
                  active_name_,
                  static_cast<unsigned long>(active_payload_crc32_),
                  static_cast<unsigned>(active_len_),
                  static_cast<unsigned long>(active_seq_),
                  static_cast<unsigned>(active_roles_),
                  flash_valid_ ? 1U : 0U,
                  static_cast<unsigned>(active_version_),
                  static_cast<unsigned>(active_meta_.instructions_used),
                  static_cast<unsigned>(active_meta_.max_rate_family),
                  static_cast<unsigned long>(shadow_crc32()),
                  static_cast<unsigned long>(active_meta_.design_crc32),
                  static_cast<unsigned>(kHmiVersion),
                  static_cast<unsigned long>(hmi_.profile_id));
    return ESP_OK;
}

esp_err_t DspMapService::handle_read(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    const char *off_str = nullptr;
    size_t off_len = 0;
    const char *len_str = nullptr;
    uint32_t offset = 0;
    uint32_t len = 0;
    if (!split2(arg, off_str, off_len, len_str) || !parse_u32_dec(off_str, off_len, offset) ||
        !parse_u32_dec(len_str, std::strlen(len_str), len) || len == 0 || len > kChunkMaxBytes) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,READ,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }
    if (active_len_ == 0) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,READ,NOT_AVAILABLE\n");
        return ESP_ERR_NOT_FOUND;
    }
    if (offset >= active_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,READ,RANGE\n");
        return ESP_ERR_INVALID_ARG;
    }
    len = std::min<uint32_t>(len, static_cast<uint32_t>(active_len_ - offset));

    uint8_t data[kChunkMaxBytes];
    const esp_err_t err = read_active_bytes(offset, data, len);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,READ,%s\n", esp_err_to_name(err));
        return err;
    }
    int n = std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:CHUNK,%lu,", static_cast<unsigned long>(offset));
    static const char kHex[] = "0123456789ABCDEF";
    for (uint32_t i = 0; i < len && static_cast<size_t>(n) + 3 < reply_buf_sz; ++i) {
        reply_buf[n++] = kHex[data[i] >> 4];
        reply_buf[n++] = kHex[data[i] & 0x0F];
    }
    reply_buf[n++] = '\n';
    reply_buf[n] = '\0';
    return ESP_OK;
}

esp_err_t DspMapService::handle_dspparam(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    if (dsp_ == nullptr || !dsp_->is_present()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,NO_DSP\n");
        return ESP_ERR_NOT_FOUND;
    }

    if (equals_ci(arg, "CRC")) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:CRC,%08lX\n",
                      static_cast<unsigned long>(shadow_crc32()));
        return ESP_OK;
    }
    if (equals_ci(arg, "COMMIT")) {
        uint32_t seq = 0;
        const esp_err_t err = commit_params(seq);
        if (err != ESP_OK) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,COMMIT,%s\n",
                          err == ESP_ERR_NOT_SUPPORTED ? "LEGACY_MAP" : esp_err_to_name(err));
            return err;
        }
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:COMMITTED,%s,%lu\n",
                      origin_str(active_origin_), static_cast<unsigned long>(seq));
        return ESP_OK;
    }
    if (starts_with_ci(arg, "READ,")) {
        const char *addr_str = nullptr;
        size_t addr_len = 0;
        const char *n_str = nullptr;
        uint32_t addr = 0;
        uint32_t count = 0;
        if (!split2(arg + 5, addr_str, addr_len, n_str) || !parse_hex_u32(addr_str, addr_len, 1, 4, addr) ||
            !parse_u32_dec(n_str, std::strlen(n_str), count) || count == 0 || count > 8 ||
            addr + count > dsp::kParamRamWords) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,READ,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        int32_t words[8]{};
        dsp_->read_param_shadow(static_cast<uint16_t>(addr), words, count);
        int n = std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:VAL,%04X", static_cast<unsigned>(addr));
        for (uint32_t i = 0; i < count; ++i) {
            n += std::snprintf(reply_buf + n, reply_buf_sz - static_cast<size_t>(n), ",%08lX",
                               static_cast<unsigned long>(static_cast<uint32_t>(words[i])));
        }
        std::snprintf(reply_buf + n, reply_buf_sz - static_cast<size_t>(n), "\n");
        return ESP_OK;
    }

    // Écriture temps réel : DSPPARAM:<addr hex>,<mot hex>[,<mot hex>...] (1..8 mots)
    const char *comma = std::strchr(arg, ',');
    if (comma == nullptr) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,BAD_ARGS\n");
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t addr_u32 = 0;
    if (!parse_hex_u32(arg, static_cast<size_t>(comma - arg), 1, 4, addr_u32) ||
        addr_u32 > ddmp::kMaxParamRamAddr) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,BAD_ADDR\n");
        return ESP_ERR_INVALID_ARG;
    }

    int32_t words[8]{};
    size_t count = 0;
    const char *p = comma + 1;
    while (*p != '\0') {
        if (count >= 8) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,TOO_MANY_WORDS\n");
            return ESP_ERR_INVALID_ARG;
        }
        const char *next_comma = std::strchr(p, ',');
        const size_t tok_len = (next_comma != nullptr) ? static_cast<size_t>(next_comma - p) : std::strlen(p);
        uint32_t w_u32 = 0;
        if (!parse_hex_u32(p, tok_len, 8, 8, w_u32)) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,BAD_WORD\n");
            return ESP_ERR_INVALID_ARG;
        }
        words[count++] = static_cast<int32_t>(w_u32);
        if (next_comma == nullptr) {
            break;
        }
        p = next_comma + 1;
        if (*p == '\0') {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,TRAILING_COMMA\n");
            return ESP_ERR_INVALID_ARG;
        }
    }

    if (count == 0) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,NO_WORDS\n");
        return ESP_ERR_INVALID_ARG;
    }

    const uint16_t start_addr = static_cast<uint16_t>(addr_u32);
    if (static_cast<uint32_t>(start_addr) + count > static_cast<uint32_t>(ddmp::kMaxParamRamAddr) + 1U) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,ADDR_RANGE\n");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = dsp_->safeload_write(start_addr, words, count);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,%s\n", esp_err_to_name(err));
        return err;
    }

    params_dirty_ = true;
    params_dirty_since_ms_ = now_ms();
    std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:OK,%04X,%u\n",
                  static_cast<unsigned>(start_addr), static_cast<unsigned>(count));
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Schéma embarqué (DSPDESIGN:BEGIN,<len>,<crc> / DATA,<off>,<hex> / END)
// ---------------------------------------------------------------------------

esp_err_t DspMapService::handle_dspdesign(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    if (starts_with_ci(arg, "BEGIN,")) {
        const char *len_str = nullptr;
        size_t len_len = 0;
        const char *crc_str = nullptr;
        uint32_t len = 0;
        uint32_t crc = 0;
        uint32_t rec_type = static_cast<uint32_t>(ddmp::RecordType::Design);
        bool ok = split2(arg + 6, len_str, len_len, crc_str) && parse_u32_dec(len_str, len_len, len);
        if (ok) {
            // `<crc>` ou `<crc>,<type>` (5 = DESIGN, 6 = HMI)
            const char *comma = std::strchr(crc_str, ',');
            const size_t crc_len = (comma != nullptr) ? static_cast<size_t>(comma - crc_str) : std::strlen(crc_str);
            ok = parse_hex_u32(crc_str, crc_len, 8, 8, crc);
            if (ok && comma != nullptr) {
                ok = parse_u32_dec(comma + 1, std::strlen(comma + 1), rec_type);
            }
        }
        const bool is_hmi = (rec_type == static_cast<uint32_t>(ddmp::RecordType::Hmi));
        const size_t max_len = is_hmi ? ddmp::kMaxHmiRecordLen : kMaxDesignBytes;
        if (!ok || len == 0 || len > max_len ||
            (!is_hmi && rec_type != static_cast<uint32_t>(ddmp::RecordType::Design))) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,BEGIN,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        if (active_len_ == 0) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,BEGIN,LEGACY_MAP\n");
            return ESP_ERR_NOT_SUPPORTED;
        }
        free_design_staging();
        design_buf_ = static_cast<uint8_t *>(std::malloc(len));
        if (design_buf_ == nullptr) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,BEGIN,NO_MEM\n");
            return ESP_ERR_NO_MEM;
        }
        design_expected_len_ = len;
        design_expected_crc_ = crc;
        design_rec_type_ = static_cast<uint8_t>(rec_type);
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:OK,BEGIN,%u\n", static_cast<unsigned>(kChunkMaxBytes));
        return ESP_OK;
    }
    if (starts_with_ci(arg, "DATA,")) {
        const char *off_str = nullptr;
        size_t off_len = 0;
        const char *hex = nullptr;
        uint32_t offset = 0;
        if (design_buf_ == nullptr) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,NO_TRANSFER\n");
            return ESP_ERR_INVALID_STATE;
        }
        if (!split2(arg + 5, off_str, off_len, hex) || !parse_u32_dec(off_str, off_len, offset)) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,BAD_ARGS\n");
            return ESP_ERR_INVALID_ARG;
        }
        const size_t hex_len = std::strlen(hex);
        const size_t n = hex_len / 2;
        if (hex_len == 0 || (hex_len % 2) != 0 || n > kChunkMaxBytes) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,BAD_HEX_LEN\n");
            return ESP_ERR_INVALID_ARG;
        }
        if (offset + n == design_received_ && offset < design_received_) {
            // Renvoi idempotent du dernier bloc
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:OK,DATA,%u\n", static_cast<unsigned>(design_received_));
            return ESP_OK;
        }
        if (offset != design_received_) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,OFFSET,%u\n",
                          static_cast<unsigned>(design_received_));
            return ESP_ERR_INVALID_ARG;
        }
        if (design_received_ + n > design_expected_len_) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,OVERFLOW\n");
            return ESP_ERR_INVALID_SIZE;
        }
        if (!decode_hex(hex, hex_len, design_buf_ + design_received_)) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,DATA,BAD_HEX\n");
            return ESP_ERR_INVALID_ARG;
        }
        design_received_ += n;
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:OK,DATA,%u\n", static_cast<unsigned>(design_received_));
        return ESP_OK;
    }
    if (equals_ci(arg, "END")) {
        return apply_design(reply_buf, reply_buf_sz);
    }
    if (equals_ci(arg, "ABORT")) {
        free_design_staging();
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:OK,ABORT\n");
        return ESP_OK;
    }
    std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,CMD_INCONNUE\n");
    return ESP_ERR_INVALID_ARG;
}

esp_err_t DspMapService::apply_design(char *reply_buf, size_t reply_buf_sz) {
    if (design_buf_ == nullptr || design_received_ != design_expected_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,INCOMPLETE\n");
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t crc = ddmp::crc32(design_buf_, design_expected_len_);
    if (crc != design_expected_crc_) {
        free_design_staging();
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,CRC_MISMATCH\n");
        return ESP_ERR_INVALID_CRC;
    }
    const bool is_hmi = (design_rec_type_ == static_cast<uint8_t>(ddmp::RecordType::Hmi));
    if (is_hmi && !parse_hmi_record(design_buf_, design_expected_len_, pending_hmi_)) {
        free_design_staging();
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,BAD_HMI\n");
        return ESP_ERR_INVALID_ARG;
    }

    size_t old_len = 0;
    uint8_t *old_map = copy_active_map(old_len, 0);
    if (old_map == nullptr) {
        free_design_staging();
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,NO_MEM\n");
        return ESP_ERR_NO_MEM;
    }
    const size_t cap = old_len + 6 + design_expected_len_;
    uint8_t *new_map = static_cast<uint8_t *>(std::malloc(cap));
    if (new_map == nullptr) {
        std::free(old_map);
        free_design_staging();
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,NO_MEM\n");
        return ESP_ERR_NO_MEM;
    }
    // Les autres enregistrements sont conservés tels quels, le nouveau est placé à la fin
    const size_t new_len = ddmp::replace_record(old_map, old_len,
                                                static_cast<ddmp::RecordType>(design_rec_type_),
                                                design_buf_, static_cast<uint16_t>(design_expected_len_),
                                                new_map, cap);
    std::free(old_map);
    free_design_staging();
    if (new_len == 0 || new_len > ddmp::kMaxMapSize) {
        std::free(new_map);
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,%s\n", new_len == 0 ? "LAYOUT" : "TOO_LARGE");
        return ESP_ERR_INVALID_SIZE;
    }

    // META.design_crc32 et paramètres courants
    ddmp::DdmpLayout lay{};
    ddmp::locate_records(new_map, new_len, lay);
    if (!is_hmi && lay.meta_data_offset != 0) {
        ddmp::write_le32(new_map + lay.meta_data_offset + 12, crc);
    }
    patch_params_from_shadow(new_map, new_len);
    params_dirty_ = false;

    uint32_t seq = 0;
    const bool is_ram = (active_origin_ == MapOrigin::Ram);
    if (is_ram) {
        // persist_map adopte le buffer comme nouvelle map RAM
        free_ram_map();
        ram_map_ = new_map;
    }
    const esp_err_t err = persist_map(new_map, new_len, is_ram, seq);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,END,%s\n", esp_err_to_name(err));
        return err;
    }
    if (is_hmi && config_ != nullptr) {
        // Libellés / structure mis à jour par l'appli : les réglages en cours sont conservés
        config_->rekey_map_profile(hmi_.profile_id, hmi_.defaults_crc);
    }
    std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:OK,END,%s,%lu\n",
                  origin_str(active_origin_), static_cast<unsigned long>(seq));
    return ESP_OK;
}

}  // namespace dsproamp::dspmap
