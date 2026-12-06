#include "dspmap_service.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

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

constexpr const char *kCtrlNvsNamespace = "dspctrl";
constexpr const char *kCtrlNvsLru = "lru";

/** @brief Valeur mémorisée d'un contrôle (blob NVS "c<profile_id>"). */
struct CtrlSaved {
    uint16_t id;
    uint16_t addr;
    float def;
    float val;
};

struct CtrlBlob {
    uint16_t version = 1;
    uint16_t count = 0;
    CtrlSaved e[kCtrlMaxItems]{};
};

void ctrl_key(uint32_t profile_id, char (&key)[12]) {
    std::snprintf(key, sizeof(key), "c%08lx", static_cast<unsigned long>(profile_id));
}

bool parse_float(const char *s, float &out) {
    if (s == nullptr || *s == '\0') {
        return false;
    }
    char *end = nullptr;
    const float v = std::strtof(s, &end);
    if (end == s || *end != '\0' || !std::isfinite(v)) {
        return false;
    }
    out = v;
    return true;
}

struct DdmpLoaderCtx {
    dsp::Adau1701Dsp *dsp = nullptr;
    const uint8_t *buf = nullptr;
    size_t len = 0;
};
}  // namespace

DspMapService::~DspMapService() {
    free_staging();
    free_ram_map();
}

void DspMapService::free_staging() {
    staging_open_ = false;
    staging_committed_ = false;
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

void DspMapService::free_ram_map() {
    ram_map_valid_ = false;
}

const uint8_t *DspMapService::staging_data() const {
    return staging_open_ ? store_.slot_data(staging_slot_) : nullptr;
}

const uint8_t *DspMapService::ram_map_data() const {
    return ram_map_valid_ ? store_.slot_data(ram_slot_) : nullptr;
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
        active_prog_digest_ = ddmp::program_digest(buf, len);
        refresh_hmi(buf, len);
    } else {
        // Map embarquée absente/corrompue : image SigmaStudio historique (non relisible)
        std::snprintf(active_name_, sizeof(active_name_), "Duodeca Factory (legacy)");
        active_payload_crc32_ = 0;
        active_len_ = 0;
        active_roles_ = static_cast<uint16_t>((dsp_ != nullptr) ? dsp_->role_count() : 24);
        active_version_ = 1;
        active_meta_ = ddmp::DdmpMeta{};
        active_prog_digest_ = 0;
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
    active_prog_digest_ = (buf != nullptr) ? ddmp::program_digest(buf, total_len) : 0;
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

void DspMapService::update_mux_map(const HmiProfile &p) {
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

uint8_t DspMapService::mux_resolver_cb(uint8_t phys, void *ctx) {
    const auto *self = static_cast<const DspMapService *>(ctx);
    return (phys < 4) ? self->mux_map_[phys].load() : 2;
}

void DspMapService::activate_pending_profile() {
    update_mux_map(pending_hmi_);  // avant la sélection de source du rechargement
    activate_ctrl(pending_hmi_.profile_id, false);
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
    if (ctrl_mutex_ == nullptr) {
        ctrl_mutex_ = xSemaphoreCreateMutex();
    }
    if (audio_ != nullptr) {
        // Les contrôles sont réécrits avec EQ / délais (chargement de map, changement de fs)
        audio_->set_post_apply_callback(&DspMapService::apply_all_controls_cb, this);
        audio_->set_mux_resolver(&DspMapService::mux_resolver_cb, this);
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
        const uint8_t *flash_buf = nullptr;
        size_t flash_len = 0;
        size_t flash_offset = 0;
        ddmp::DdmpHeader hdr{};
        uint16_t rec_count = 0;
        // Map lue en place dans la flash projetée : aucune allocation au démarrage
        esp_err_t read_err = store_.map_active_slot(flash_buf, flash_len, hdr, rec_count, flash_offset);
        if (read_err == ESP_OK && flash_buf != nullptr) {
            const ddmp::DdmpMeta meta = ddmp::read_meta(flash_buf, flash_len);
            if (dsp_ != nullptr && dsp_->is_present()) {
                esp_err_t load_err = dsp_->load_ddmp_buffer(flash_buf, flash_len);
                if (load_err == ESP_OK) {
                    // Réglages mémorisés pour cette map (appliqués ensuite par AudioManager)
                    build_hmi_profile(flash_buf, flash_len, pending_hmi_);
                    stage_ctrl(flash_buf, flash_len);
                    activate_pending_profile();
                    set_active_ddmp(MapOrigin::Flash, hdr, flash_len, hdr.seq, flash_buf);
                    flash_slot_offset_ = flash_offset;
                    ESP_LOGI(kTag, "Map flash active chargee ('%s', %u o, seq=%lu, roles=%u, %u instr)",
                             active_name_, static_cast<unsigned>(flash_len),
                             static_cast<unsigned long>(hdr.seq),
                             static_cast<unsigned>(hdr.role_count),
                             static_cast<unsigned>(meta.instructions_used));
                    return ESP_OK;
                }
                ESP_LOGW(kTag, "Echec chargement map flash vers ADAU1701 (%s) — repli usine",
                         esp_err_to_name(load_err));
            } else {
                set_active_ddmp(MapOrigin::Flash, hdr, flash_len, hdr.seq, flash_buf);
                flash_slot_offset_ = flash_offset;
                return ESP_ERR_NOT_FOUND;
            }
        } else {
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
    stage_ctrl(dsp::builtin_map_data(), dsp::builtin_map_size());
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
        case MapOrigin::Ram: {
            // En-tête tel que reçu (ses champs seq / CRC ne sont pas écrits en flash)
            const uint8_t *map = ram_map_data();
            if (map == nullptr) {
                return ESP_ERR_NOT_FOUND;
            }
            for (size_t i = 0; i < len; ++i) {
                const size_t at = offset + i;
                out[i] = (at < ddmp::kHeaderSize) ? ram_hdr_raw_[at] : map[at];
            }
            return ESP_OK;
        }
        case MapOrigin::Flash:
        default:
            return store_.read_slot_bytes(flash_slot_offset_, offset, out, len);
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

void DspMapService::poll(int64_t now) {
    bool due = false;
    if (ctrl_mutex_ == nullptr || xSemaphoreTake(ctrl_mutex_, 0) == pdTRUE) {
        due = ctrl_dirty_ && (now - ctrl_dirty_since_ms_) >= kCtrlSaveDelayMs;
        if (ctrl_mutex_ != nullptr) {
            xSemaphoreGive(ctrl_mutex_);
        }
    }
    if (due) {
        save_ctrl_values_now();
    }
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
        // Le firmware ne modifie jamais une map : l'appli renvoie la map complète (DSPMAP:UPDATE)
        std::snprintf(reply_buf, reply_buf_sz, "DSPDESIGN:ERR,UNSUPPORTED,USE_DSPMAP_UPDATE\n");
        return ESP_ERR_NOT_SUPPORTED;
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
    if (equals_ci(arg, "UPDATE")) {
        return handle_update(reply_buf, reply_buf_sz);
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
    if (!store_.is_ready()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,NO_PART\n");
        return ESP_ERR_INVALID_STATE;
    }

    // La map est reçue directement dans un slot flash (aucun tampon en RAM). Slots préservés :
    // la map enregistrée utilisée au démarrage et la map flash active.
    bool use_flash = true;
    if (store_.get_use_flash(use_flash) != ESP_OK) {
        use_flash = true;
    }
    size_t keep_boot = DspMapStore::kNoSlot;
    SlotInfo boot_slot{};
    size_t boot_offset = 0;
    if (use_flash && store_.find_active_slot(boot_slot, &boot_offset)) {
        keep_boot = boot_offset;
    }
    const size_t keep_active = (active_origin_ == MapOrigin::Flash) ? flash_slot_offset_ : DspMapStore::kNoSlot;
    const size_t slot = store_.pick_staging_slot(keep_boot, keep_active,
                                                 ram_map_valid_ ? ram_slot_ : DspMapStore::kNoSlot);
    if (slot == DspMapStore::kNoSlot) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,NO_SLOT\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (ram_map_valid_ && slot == ram_slot_) {
        // Map d'essai remplacée : elle joue toujours mais n'est plus relisible (DSPMAP:READ)
        free_ram_map();
    }
    const esp_err_t erase_err = store_.erase_for_staging(slot, total_len);
    SlotInfo still_valid{};
    flash_valid_ = store_.find_active_slot(still_valid);
    if (erase_err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,BEGIN,%s\n", esp_err_to_name(erase_err));
        return erase_err;
    }

    staging_slot_ = slot;
    staging_open_ = true;
    std::memset(staging_hdr_raw_, 0xFF, sizeof(staging_hdr_raw_));
    expected_len_ = total_len;
    expected_crc32_ = crc_val;
    transfer_active_ = true;

    ESP_LOGI(kTag, "DSPMAP:BEGIN len=%lu crc=0x%08lX -> slot %s (heap libre=%u o)",
             static_cast<unsigned long>(total_len), static_cast<unsigned long>(crc_val),
             (slot == kSlotAOffset) ? "A" : "B",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,BEGIN,%u\n",
                  static_cast<unsigned>(kChunkMaxBytes));
    return ESP_OK;
}

esp_err_t DspMapService::handle_data(const char *arg, char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *staged = staging_data();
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
        same_as_last = ((at < ddmp::kHeaderSize) ? staging_hdr_raw_[at] : staged[at]) == chunk[i];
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

    const esp_err_t werr = store_.write_staging(staging_slot_, received_len_, chunk, chunk_len);
    if (werr != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,DATA,%s\n", esp_err_to_name(werr));
        return werr;
    }
    for (size_t i = 0; i < chunk_len && received_len_ + i < ddmp::kHeaderSize; ++i) {
        staging_hdr_raw_[received_len_ + i] = chunk[i];
    }
    last_chunk_offset_ = received_len_;
    last_chunk_len_ = chunk_len;
    has_last_chunk_ = true;
    received_len_ += chunk_len;

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DATA,%u\n",
                  static_cast<unsigned>(received_len_));
    return ESP_OK;
}

esp_err_t DspMapService::handle_end(char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *staged = staging_data();
    if (staged == nullptr || (!transfer_active_ && !staging_validated_)) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,NO_TRANSFER\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (received_len_ != expected_len_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,INCOMPLETE\n");
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t file_crc = ddmp::crc32_update(0, staging_hdr_raw_, ddmp::kHeaderSize);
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
        ddmp::validate_ddmp_split(staging_hdr_raw_, staged, expected_len_, &hdr, &rec_count);
    if (verr != ddmp::ValidateError::Ok) {
        ESP_LOGW(kTag, "DSPMAP:END validation echouee : %s", ddmp::validate_error_str(verr));
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,%s\n", ddmp::validate_error_str(verr));
        return ESP_ERR_INVALID_ARG;
    }

    {
        // Table de préchargement réutilisée (reconstruite au LOAD / UPDATE) : pas de 3e table statique
        if (!build_ctrl_table(staged, expected_len_, pending_ctrl_)) {
            ESP_LOGW(kTag, "DSPMAP:END enregistrement CTRL invalide");
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,END,BAD_CTRL\n");
            return ESP_ERR_INVALID_ARG;
        }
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
    const uint8_t *staged = staging_data();
    if (staged == nullptr || !staging_validated_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (dsp_ == nullptr || !dsp_->is_present()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,LOAD,NO_DSP\n");
        return ESP_ERR_NOT_FOUND;
    }

    const ddmp::DdmpMeta meta = ddmp::read_meta(staged, expected_len_);
    DdmpLoaderCtx ctx{dsp_, staged, expected_len_};
    build_hmi_profile(staged, expected_len_, pending_hmi_);
    stage_ctrl(staged, expected_len_);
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

    // La map reçue devient la map active : map d'essai (origine RAM, son slot flash n'est pas
    // enregistré) ou, si DSPMAP:SAVE l'a déjà enregistrée, map flash active
    const size_t len = expected_len_;
    const ddmp::DdmpHeader hdr = staging_hdr_;
    free_ram_map();
    if (staging_committed_) {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(staged, ddmp::kHeaderSize, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, saved.seq, staged);
        flash_slot_offset_ = staging_slot_;
    } else {
        ram_slot_ = staging_slot_;
        std::memcpy(ram_hdr_raw_, staging_hdr_raw_, sizeof(ram_hdr_raw_));
        ram_map_valid_ = true;
        set_active_ddmp(MapOrigin::Ram, hdr, len, 0, staged);
    }
    free_staging();
    apply_source_after_reload();
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,LOAD\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_save(char *reply_buf, size_t reply_buf_sz) {
    size_t slot = 0;
    const uint8_t *hdr_raw = nullptr;
    size_t len = 0;
    bool from_ram_map = false;
    if (staging_data() != nullptr && staging_validated_) {
        slot = staging_slot_;
        hdr_raw = staging_hdr_raw_;
        len = expected_len_;
    } else if (active_origin_ == MapOrigin::Ram && ram_map_data() != nullptr) {
        slot = ram_slot_;
        hdr_raw = ram_hdr_raw_;
        len = active_len_;
        from_ram_map = true;
    } else {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (!store_.is_ready()) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,SAVE,NO_PART\n");
        return ESP_ERR_INVALID_STATE;
    }

    // La map est enregistrée telle que l'appli l'a construite (aucun réglage injecté) : elle est
    // déjà dans son slot, seuls seq et le CRC de l'en-tête sont écrits. Les réglages faits depuis
    // l'ampli restent en NVS et sont réappliqués au chargement.
    uint32_t seq = 0;
    esp_err_t err = store_.commit_staging(slot, hdr_raw, seq);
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
        const uint8_t *saved_buf = store_.slot_data(slot);
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(saved_buf, ddmp::kHeaderSize, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, seq, saved_buf);
        flash_slot_offset_ = slot;
        free_ram_map();
    } else {
        staging_committed_ = true;  // un DSPMAP:LOAD qui suit la rend map flash active
    }

    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,SAVE,%lu\n", static_cast<unsigned long>(seq));
    return ESP_OK;
}

esp_err_t DspMapService::handle_abort(char *reply_buf, size_t reply_buf_sz) {
    free_staging();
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
    stage_ctrl(dsp::builtin_map_data(), dsp::builtin_map_size());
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
    apply_source_after_reload();
    ESP_LOGI(kTag, "DSPMAP:DEFAULT applique (use_flash=0)");
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,DEFAULT\n");
    return ESP_OK;
}

esp_err_t DspMapService::handle_info(char *reply_buf, size_t reply_buf_sz) {
    // Champs 1..7 : format historique (compatibilité). Champs 8..12 : ajouts DDMP v2.
    // Champs 13..14 : version IHM gérée (REC_HMI accepté) et profil de réglages actif.
    // Champs 15..17 : 1 = DSPMAP:UPDATE géré (le firmware ne modifie jamais une map),
    //                 version CTRL gérée (REC_CTRL accepté), nombre de contrôles de la map active.
    std::snprintf(reply_buf, reply_buf_sz,
                  "DSPMAP:INFO,%s,%s,%08lX,%u,%lu,%u,%u,%u,%u,%u,%08lX,%08lX,%u,%08lX,1,%u,%u\n",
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
                  static_cast<unsigned long>(hmi_.profile_id),
                  static_cast<unsigned>(kCtrlVersion),
                  static_cast<unsigned>(ctrl_count()));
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
        // Supprimé : le firmware ne réécrit pas la map. L'appli reconstruit la map avec les
        // réglages courants et l'envoie (DSPMAP:BEGIN/DATA/END + UPDATE).
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,COMMIT,UNSUPPORTED\n");
        return ESP_ERR_NOT_SUPPORTED;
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

    // Les adresses des rôles et des contrôles appartiennent au firmware (valeurs NVS)
    for (size_t i = 0; i < count; ++i) {
        const uint16_t a = static_cast<uint16_t>(start_addr + i);
        if (fw_owns_addr(a)) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,FW_OWNED,%04X\n", static_cast<unsigned>(a));
            return ESP_ERR_INVALID_STATE;
        }
    }

    esp_err_t err = dsp_->safeload_write(start_addr, words, count);
    if (err != ESP_OK) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:ERR,%s\n", esp_err_to_name(err));
        return err;
    }

    std::snprintf(reply_buf, reply_buf_sz, "DSPPARAM:OK,%04X,%u\n",
                  static_cast<unsigned>(start_addr), static_cast<unsigned>(count));
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// DSPMAP:UPDATE — même programme DSP, nouvelle map construite par l'appli
// ---------------------------------------------------------------------------

esp_err_t DspMapService::handle_update(char *reply_buf, size_t reply_buf_sz) {
    const uint8_t *buf = staging_data();
    if (buf == nullptr || !staging_validated_) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,NO_MAP\n");
        return ESP_ERR_INVALID_STATE;
    }
    if (active_len_ == 0) {
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,LEGACY_MAP\n");
        return ESP_ERR_NOT_SUPPORTED;
    }
    // Empreinte mémorisée à l'activation : la map active n'est ni copiée ni relue
    if (ddmp::program_digest(buf, expected_len_) != active_prog_digest_) {
        // Programme différent : il faut un vrai chargement (DSPMAP:LOAD), avec coupure audio
        std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,PROGRAM_DIFFERS\n");
        return ESP_ERR_INVALID_STATE;
    }

    const size_t len = expected_len_;
    uint32_t seq = 0;
    const bool to_ram = (active_origin_ == MapOrigin::Ram);
    if (!to_ram) {
        if (!store_.is_ready()) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,NO_PART\n");
            return ESP_ERR_INVALID_STATE;
        }
        esp_err_t err = store_.commit_staging(staging_slot_, staging_hdr_raw_, seq);
        if (err == ESP_OK) {
            err = store_.set_use_flash(true);
        }
        if (err != ESP_OK) {
            std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:ERR,UPDATE,%s\n", esp_err_to_name(err));
            return err;
        }
    }

    // Rôles et contrôles de la nouvelle map (un bloc a pu recevoir un rôle ou être exposé
    // sans que le programme change). Le DSP n'est pas rechargé : pas de coupure audio.
    if (dsp_ != nullptr) {
        dsp_->install_roles_from_ddmp(buf, len);
    }
    stage_ctrl(buf, len);

    free_ram_map();
    if (to_ram) {
        ram_slot_ = staging_slot_;
        std::memcpy(ram_hdr_raw_, staging_hdr_raw_, sizeof(ram_hdr_raw_));
        ram_map_valid_ = true;
        set_active_ddmp(MapOrigin::Ram, staging_hdr_, len, 0, buf);
    } else {
        ddmp::DdmpHeader saved{};
        ddmp::parse_and_validate_header(buf, ddmp::kHeaderSize, saved);
        set_active_ddmp(MapOrigin::Flash, saved, len, seq, buf);
        flash_slot_offset_ = staging_slot_;
        flash_valid_ = true;
    }
    free_staging();

    if (config_ != nullptr) {
        // Libellés / structure mis à jour par l'appli : les réglages en cours sont conservés
        config_->rekey_map_profile(hmi_.profile_id, hmi_.defaults_crc);
    }
    update_mux_map(hmi_);
    activate_ctrl(hmi_.profile_id, true);
    if (audio_ != nullptr) {
        audio_->apply_all_eq_bands();  // rôles + contrôles réécrits depuis la NVS
    }
    ESP_LOGI(kTag, "DSPMAP:UPDATE '%s' (%s, seq=%lu, %u controles)", active_name_,
             origin_str(active_origin_), static_cast<unsigned long>(seq), static_cast<unsigned>(ctrl_count()));
    std::snprintf(reply_buf, reply_buf_sz, "DSPMAP:OK,UPDATE,%s,%lu\n", origin_str(active_origin_),
                  static_cast<unsigned long>(seq));
    return ESP_OK;
}

// ---------------------------------------------------------------------------
// Contrôles génériques (enregistrement CTRL)
// ---------------------------------------------------------------------------

void DspMapService::stage_ctrl(const uint8_t *buf, size_t len) {
    if (!build_ctrl_table(buf, len, pending_ctrl_)) {
        ESP_LOGW(kTag, "Enregistrement CTRL invalide : aucun controle pour cette map");
        pending_ctrl_.count = 0;
    }
}

void DspMapService::activate_ctrl(uint32_t profile_id, bool carry_current) {
    static CtrlBlob src;  // hors pile : appels séquentiels (tâche du répartiteur / boot)
    src.count = 0;

    bool same_profile = false;
    bool save_old = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    same_profile = ctrl_profile_known_ && ctrl_profile_id_ == profile_id;
    save_old = ctrl_dirty_ && ctrl_profile_known_ && !same_profile && !carry_current;
    if (carry_current || same_profile) {
        src.count = ctrl_.count;
        for (uint8_t i = 0; i < ctrl_.count; ++i) {
            src.e[i] = {ctrl_.items[i].id, ctrl_.items[i].addr, ctrl_.items[i].def, ctrl_vals_[i]};
        }
    }
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }

    if (save_old) {
        save_ctrl_values_now();  // réglages de la map sortante rangés avant la bascule
    }
    if (!carry_current && !same_profile) {
        nvs_handle_t h = 0;
        if (nvs_open(kCtrlNvsNamespace, NVS_READONLY, &h) == ESP_OK) {
            char key[12];
            ctrl_key(profile_id, key);
            size_t sz = sizeof(src);
            if (nvs_get_blob(h, key, &src, &sz) != ESP_OK || src.version != 1 ||
                src.count > kCtrlMaxItems || sz < offsetof(CtrlBlob, e) + src.count * sizeof(CtrlSaved)) {
                src.count = 0;
            }
            nvs_close(h);
        }
    }

    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    ctrl_ = pending_ctrl_;
    for (uint8_t i = 0; i < ctrl_.count; ++i) {
        const CtrlItem &it = ctrl_.items[i];
        float v = it.def;
        // Valeur conservée seulement si le réglage est le même (id, adresse) et que l'appli
        // n'a pas envoyé une nouvelle valeur initiale : sinon la valeur de la map gagne.
        for (uint16_t k = 0; k < src.count; ++k) {
            if (src.e[k].id == it.id && src.e[k].addr == it.addr && src.e[k].def == it.def) {
                v = it.clamp(src.e[k].val);
                break;
            }
        }
        ctrl_vals_[i] = v;
    }
    ctrl_profile_id_ = profile_id;
    ctrl_profile_known_ = true;
    ctrl_dirty_ = true;
    ctrl_dirty_since_ms_ = now_ms();
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    ctrl_gen_.fetch_add(1);
}

void DspMapService::apply_all_controls_cb(void *ctx) {
    static_cast<DspMapService *>(ctx)->apply_all_controls();
}

void DspMapService::apply_all_controls() {
    if (dsp_ == nullptr || !dsp_->is_present()) {
        return;
    }
    // Un contrôle à la fois : copie du contrôle et de sa valeur sous verrou, calcul des mots
    // (filtre, table de compresseur : plusieurs mots, à la fs courante) et écriture hors verrou.
    // Pas de tableau global : la mémoire reste disponible pour le tampon de réception des maps.
    const float fs = dsp_->sample_rate_hz();
    int32_t words[kCtrlMaxWords];
    for (uint8_t i = 0;; ++i) {
        CtrlItem item{};
        float value = 0.0f;
        bool have = false;
        if (ctrl_mutex_ != nullptr) {
            xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
        }
        if (i < ctrl_.count) {
            item = ctrl_.items[i];
            value = ctrl_vals_[i];
            have = true;
        }
        if (ctrl_mutex_ != nullptr) {
            xSemaphoreGive(ctrl_mutex_);
        }
        if (!have) {
            break;
        }
        const size_t n = encode_ctrl_value(item, value, fs, words, kCtrlMaxWords);
        if (n == 0) {
            continue;
        }
        const esp_err_t err = dsp_->safeload_write(item.addr, words, n);
        if (err != ESP_OK) {
            ESP_LOGW(kTag, "Controle @0x%03X non ecrit : %s", static_cast<unsigned>(item.addr), esp_err_to_name(err));
        }
    }
}

void DspMapService::save_ctrl_values_now() {
    static CtrlBlob blob;  // hors pile
    uint32_t pid = 0;
    bool known = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    blob.version = 1;
    blob.count = ctrl_.count;
    for (uint8_t i = 0; i < ctrl_.count; ++i) {
        blob.e[i] = {ctrl_.items[i].id, ctrl_.items[i].addr, ctrl_.items[i].def, ctrl_vals_[i]};
    }
    pid = ctrl_profile_id_;
    known = ctrl_profile_known_;
    ctrl_dirty_ = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    if (!known) {
        return;
    }

    nvs_handle_t h = 0;
    esp_err_t err = nvs_open(kCtrlNvsNamespace, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "NVS controles : ouverture impossible (%s)", esp_err_to_name(err));
        return;
    }
    char key[12];
    ctrl_key(pid, key);
    if (blob.count == 0) {
        nvs_erase_key(h, key);  // map sans contrôle : rien à mémoriser
    } else {
        err = nvs_set_blob(h, key, &blob, offsetof(CtrlBlob, e) + blob.count * sizeof(CtrlSaved));
    }

    // LRU des maps mémorisées : la plus ancienne est effacée au-delà de kMaxCtrlProfiles
    uint32_t lru[kMaxCtrlProfiles] = {};
    size_t lru_sz = sizeof(lru);
    if (nvs_get_blob(h, kCtrlNvsLru, lru, &lru_sz) != ESP_OK || lru_sz != sizeof(lru)) {
        std::memset(lru, 0, sizeof(lru));
    }
    uint32_t next[kMaxCtrlProfiles] = {};
    size_t w = 0;
    if (blob.count > 0) {
        next[w++] = pid;
    }
    for (size_t i = 0; i < kMaxCtrlProfiles; ++i) {
        if (lru[i] == 0 || lru[i] == pid) {
            continue;
        }
        if (w < kMaxCtrlProfiles) {
            next[w++] = lru[i];
        } else {
            char old_key[12];
            ctrl_key(lru[i], old_key);
            nvs_erase_key(h, old_key);
        }
    }
    nvs_set_blob(h, kCtrlNvsLru, next, sizeof(next));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(kTag, "NVS controles : sauvegarde echouee (%s)", esp_err_to_name(err));
    }
}

bool DspMapService::fw_owns_addr(uint16_t addr) const {
    if (dsp_ != nullptr) {
        dsp::RoleEntry roles[dsp::kMaxRoles];
        const size_t n = dsp_->copy_roles(roles, dsp::kMaxRoles);
        for (size_t i = 0; i < n; ++i) {
            if (addr >= roles[i].addr && addr < static_cast<uint32_t>(roles[i].addr) + roles[i].word_count) {
                return true;
            }
        }
    }
    bool owned = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    owned = ctrl_.owns_addr(addr);
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    return owned;
}

void DspMapService::emit_event(const char *line) {
    if (event_cb_ != nullptr) {
        event_cb_(line, event_ctx_);
    }
}

uint8_t DspMapService::ctrl_count() const {
    uint8_t n = 0;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    n = ctrl_.count;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    return n;
}

bool DspMapService::ctrl_at(uint8_t index, CtrlItem &out_item, float &out_value) const {
    bool ok = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    if (index < ctrl_.count) {
        out_item = ctrl_.items[index];
        out_value = ctrl_vals_[index];
        ok = true;
    }
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    return ok;
}

bool DspMapService::ctrl_get(uint16_t id, float &out_value) const {
    bool ok = false;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    const int i = ctrl_.index_of(id);
    if (i >= 0) {
        out_value = ctrl_vals_[i];
        ok = true;
    }
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    return ok;
}

esp_err_t DspMapService::ctrl_set(uint16_t id, float value) {
    uint16_t addr = 0;
    int32_t words[kCtrlMaxWords]{};
    size_t n_words = 0;
    float v = 0.0f;
    bool ok = false;
    const float fs = (dsp_ != nullptr) ? dsp_->sample_rate_hz() : 48000.0f;
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreTake(ctrl_mutex_, portMAX_DELAY);
    }
    const int i = ctrl_.index_of(id);
    if (i >= 0) {
        const CtrlItem &it = ctrl_.items[i];
        v = it.clamp(value);
        if (it.family == CtrlFamily::Bool) {
            v = (v >= 0.5f) ? 1.0f : 0.0f;
        } else if (it.family == CtrlFamily::Index) {
            v = std::round(v);
        }
        n_words = encode_ctrl_value(it, v, fs, words, kCtrlMaxWords);
        ok = n_words > 0;
        if (ok) {
            ctrl_vals_[i] = v;
            addr = it.addr;
            ctrl_dirty_ = true;
            ctrl_dirty_since_ms_ = now_ms();
        }
    }
    if (ctrl_mutex_ != nullptr) {
        xSemaphoreGive(ctrl_mutex_);
    }
    if (!ok) {
        return (i < 0) ? ESP_ERR_NOT_FOUND : ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = ESP_OK;
    if (audio_ != nullptr) {
        err = audio_->write_dsp_params(addr, words, n_words);  // sous verrou audio (pas pendant un rechargement)
    } else if (dsp_ != nullptr && dsp_->is_present()) {
        err = dsp_->safeload_write(addr, words, n_words);
    }
    char evt[48];
    std::snprintf(evt, sizeof(evt), "EVT:CTRL,%u,%.3f", static_cast<unsigned>(id), static_cast<double>(v));
    emit_event(evt);
    return err;
}

esp_err_t DspMapService::handle_ctrl(const char *line, EventFn emit, void *emit_ctx) {
    if (line == nullptr || emit == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    char clean[96];
    size_t n = std::strlen(line);
    while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == '\n' || line[n - 1] == ' ')) {
        --n;
    }
    if (n >= sizeof(clean)) {
        emit("CTRL:ERR,LINE_TOO_LONG\n", emit_ctx);
        return ESP_ERR_INVALID_SIZE;
    }
    std::memcpy(clean, line, n);
    clean[n] = '\0';
    const char *arg = clean + 5;  // après "CTRL:"
    char out[96];

    if (equals_ci(arg, "LIST")) {
        CtrlItem it{};
        float v = 0.0f;
        uint8_t count = 0;
        for (uint8_t i = 0; ctrl_at(i, it, v); ++i) {
            std::snprintf(out, sizeof(out), "CTRL:ITEM,%u,%u,%.3f,%.3f,%.3f,%.3f,%s\n",
                          static_cast<unsigned>(it.id), static_cast<unsigned>(it.family),
                          static_cast<double>(it.min), static_cast<double>(it.max),
                          static_cast<double>(it.step), static_cast<double>(v), it.label);
            emit(out, emit_ctx);
            ++count;
        }
        std::snprintf(out, sizeof(out), "CTRL:END,%u\n", static_cast<unsigned>(count));
        emit(out, emit_ctx);
        return ESP_OK;
    }

    const bool is_get = starts_with_ci(arg, "GET,");
    const bool is_set = starts_with_ci(arg, "SET,");
    if (!is_get && !is_set) {
        emit("CTRL:ERR,CMD_INCONNUE\n", emit_ctx);
        return ESP_ERR_INVALID_ARG;
    }
    const char *id_str = arg + 4;
    const char *comma = std::strchr(id_str, ',');
    const size_t id_len = (comma != nullptr) ? static_cast<size_t>(comma - id_str) : std::strlen(id_str);
    uint32_t id = 0;
    if (!parse_u32_dec(id_str, id_len, id) || id > 0xFFFF || (is_get && comma != nullptr) ||
        (is_set && comma == nullptr)) {
        emit(is_get ? "CTRL:ERR,GET,BAD_ARGS\n" : "CTRL:ERR,SET,BAD_ARGS\n", emit_ctx);
        return ESP_ERR_INVALID_ARG;
    }
    if (is_set) {
        float value = 0.0f;
        if (!parse_float(comma + 1, value)) {
            emit("CTRL:ERR,SET,BAD_VALUE\n", emit_ctx);
            return ESP_ERR_INVALID_ARG;
        }
        const esp_err_t err = ctrl_set(static_cast<uint16_t>(id), value);
        if (err == ESP_ERR_NOT_FOUND) {
            emit("CTRL:ERR,SET,UNKNOWN_ID\n", emit_ctx);
            return err;
        }
        if (err != ESP_OK) {
            std::snprintf(out, sizeof(out), "CTRL:ERR,SET,%s\n", esp_err_to_name(err));
            emit(out, emit_ctx);
            return err;
        }
    }
    float v = 0.0f;
    if (!ctrl_get(static_cast<uint16_t>(id), v)) {
        emit("CTRL:ERR,GET,UNKNOWN_ID\n", emit_ctx);
        return ESP_ERR_NOT_FOUND;
    }
    std::snprintf(out, sizeof(out), "CTRL:VAL,%u,%.3f\n", static_cast<unsigned>(id), static_cast<double>(v));
    emit(out, emit_ctx);
    return ESP_OK;
}

}  // namespace dsproamp::dspmap
